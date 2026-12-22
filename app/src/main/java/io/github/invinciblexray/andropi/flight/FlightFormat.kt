package io.github.invinciblexray.andropi.flight

import io.github.invinciblexray.andropi.core.ImuReading
import io.github.invinciblexray.andropi.core.model.CameraGeometry
import io.github.invinciblexray.andropi.core.model.CommandedMotion
import io.github.invinciblexray.andropi.vision.CameraTurn
import java.io.ByteArrayOutputStream
import java.io.EOFException
import java.io.IOException
import java.io.InputStream
import java.io.OutputStream
import kotlinx.serialization.Serializable
import kotlinx.serialization.json.Json

/** Everything the vision was given for one picture, and what it made of it. */
@Serializable
data class FlightFrame(
    val seq: Long,
    val tNs: Long,
    val w: Int,
    val h: Int,
    val rotation: Int = 0,
    val imu: FlightImu? = null,
    /** Gyro turns the vision asked for while it worked on this picture. */
    val turns: List<FlightTurn> = emptyList(),
    val camera: FlightCamera? = null,
    val command: FlightCommand? = null,
    val result: FlightResult? = null,
)

@Serializable
data class FlightTurn(
    val fromNs: Long, val toNs: Long,
    /** Turn to the left; null = the gyro did not know. */
    val rad: Double?,
    val pitchRad: Double = 0.0, val rollRad: Double = 0.0,
) {
    fun toTurn(): CameraTurn? = rad?.let { CameraTurn(it, pitchRad, rollRad) }
}

@Serializable
data class FlightImu(
    val axG: Float, val ayG: Float, val azG: Float, val pitchDeg: Float, val rollDeg: Float,
    val gyroX: Float?, val gyroY: Float?, val gyroZ: Float?, val yawRateDps: Float, val available: Boolean, val tNs: Long,
) {
    fun toReading() = ImuReading(
        axG = axG, ayG = ayG, azG = azG, pitchDeg = pitchDeg, rollDeg = rollDeg, gyroX = gyroX, gyroY = gyroY, gyroZ = gyroZ,
        yawRateDps = yawRateDps, isAvailable = available, timestampNs = tNs,
    )

    companion object {
        fun of(r: ImuReading) = FlightImu(
            r.axG, r.ayG, r.azG, r.pitchDeg, r.rollDeg, r.gyroX, r.gyroY, r.gyroZ, r.yawRateDps, r.isAvailable, r.timestampNs,
        )
    }
}

@Serializable
data class FlightCamera(val heightM: Float, val pitchDeg: Float, val hfovDeg: Float, val vfovDeg: Float, val calibrated: Boolean, val aheadM: Float = CameraGeometry.DEFAULT_AHEAD_M) {
    fun toGeometry() = CameraGeometry(heightM, pitchDeg, hfovDeg, vfovDeg, calibrated, aheadM)

    companion object {
        fun of(g: CameraGeometry) = FlightCamera(g.heightM, g.mountPitchDeg, g.hfovDeg, g.vfovDeg, g.isCalibrated, g.aheadM)
    }
}

/** The last command sent to the motors; its age because the clock of a replay is another one. */
@Serializable
data class FlightCommand(val v: Float, val w: Float, val estop: Boolean, val ageMs: Long) {
    fun toMotion(nowMs: Long) = CommandedMotion(v, w, estop, nowMs - ageMs)

    companion object {
        fun of(c: CommandedMotion, nowMs: Long) = FlightCommand(c.linearMps, c.angularRadS, c.emergencyStop, nowMs - c.sentAtMs)
    }
}

@Serializable
data class FlightResult(
    val x: Float, val y: Float, val yawDeg: Float, val tracking: String, val motion: String, val trust: String,
    val inliers: Int, val speedMps: Float?, val corridor: String, val ttcSec: Float?, val ms: Long,
)

/** What the control loop decided in one tick (10 per second). Read only, never replayed. */
@Serializable
data class FlightTick(
    val ms: Long, val state: String, val reason: String? = null,
    val x: Float, val y: Float, val yawDeg: Float,
    val goalX: Float? = null, val goalY: Float? = null,
    val askedV: Float, val askedW: Float, val sentV: Float, val sentW: Float,
    val gate: String? = null, val gateReasons: List<String> = emptyList(),
    val ultrasonicM: Float? = null, val tofM: Float? = null,
    val connected: Boolean, val estop: Boolean,
)

/** One entry of a recording: a JSON line, for a picture followed by [len] JPEG bytes. */
@Serializable
data class FlightEntry(
    val type: String,
    val version: Int? = null, val app: String? = null, val phone: String? = null, val simulated: Boolean? = null, val startedMs: Long? = null,
    val reason: String? = null,
    val frame: FlightFrame? = null, val len: Int? = null,
    val tick: FlightTick? = null,
    val frames: Int? = null, val dropped: Int? = null,
) {
    companion object {
        const val START = "start"
        const val FRAME = "frame"
        const val TICK = "tick"
        /** Position and map were forgotten here. */
        const val RESET = "reset"
        const val END = "end"
        const val VERSION = 1
    }
}

object FlightFormat {
    const val EXTENSION = ".flight"
    private const val MAX_LINE = 64 * 1024
    private const val MAX_JPEG = 8 * 1024 * 1024
    private val json = Json { ignoreUnknownKeys = true; allowSpecialFloatingPointValues = true }

    fun write(out: OutputStream, entry: FlightEntry, jpeg: ByteArray? = null) {
        out.write(json.encodeToString(FlightEntry.serializer(), entry.copy(len = jpeg?.size)).toByteArray())
        out.write('\n'.code)
        if (jpeg != null) out.write(jpeg)
    }

    /** Hands over every whole entry. A recording cut off by a crash ends at its last whole one. */
    fun read(input: InputStream, onEntry: (FlightEntry, ByteArray?) -> Unit) {
        var first = true
        while (true) {
            val line = readLine(input) ?: return
            val entry = runCatching { json.decodeFromString(FlightEntry.serializer(), line) }
                .getOrElse { throw IOException("Not a flight recording: ${it.message}") }
            if (first && (entry.type != FlightEntry.START || (entry.version ?: 0) > FlightEntry.VERSION)) {
                throw IOException("Not a flight recording this version can read")
            }
            first = false
            val jpeg = entry.len?.let { len ->
                if (len !in 1..MAX_JPEG) throw IOException("Bad picture size $len")
                try {
                    ByteArray(len).also { java.io.DataInputStream(input).readFully(it) }
                } catch (_: EOFException) {
                    return
                }
            }
            onEntry(entry, jpeg)
        }
    }

    private fun readLine(input: InputStream): String? {
        val out = ByteArrayOutputStream(1024)
        while (true) {
            val b = input.read()
            if (b < 0) return null // also a half-written line
            if (b == '\n'.code) return out.toString("UTF-8")
            if (out.size() >= MAX_LINE) throw IOException("Not a flight recording")
            out.write(b)
        }
    }
}
