package io.github.invinciblexray.andropi.sim

import io.github.invinciblexray.andropi.core.model.RoverSize
import java.io.BufferedInputStream
import java.io.IOException
import java.io.InputStream
import java.net.InetSocketAddress
import java.net.Socket
import kotlinx.coroutines.CancellationException
import kotlinx.coroutines.CoroutineScope
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.Job
import kotlinx.coroutines.channels.Channel
import kotlinx.coroutines.coroutineScope
import kotlinx.coroutines.currentCoroutineContext
import kotlinx.coroutines.delay
import kotlinx.coroutines.ensureActive
import kotlinx.coroutines.isActive
import kotlinx.coroutines.launch
import kotlinx.serialization.json.Json
import kotlinx.serialization.json.JsonObject
import kotlinx.serialization.json.JsonPrimitive
import kotlinx.serialization.json.booleanOrNull
import kotlinx.serialization.json.doubleOrNull
import kotlinx.serialization.json.floatOrNull
import kotlinx.serialization.json.intOrNull
import kotlinx.serialization.json.longOrNull

/** One picture from the simulated rover's camera, with the motion sensor reading of the same moment. */
class SimFrame(
    /** Changes when the simulated rover was put back to its start: everything learned so far is void. */
    val run: Int,
    val seq: Long,
    /** Simulation time. The only clock used for this frame and its motion reading. */
    val tMs: Long,
    val width: Int,
    val height: Int,
    val hfovDeg: Float,
    val vfovDeg: Float,
    val cameraHeightM: Float,
    val mountPitchDeg: Float,
    val cameraAheadM: Float,
    val roverWidthM: Float,
    val roverLengthM: Float,
    val yawRateDps: Float,
    val pitchDeg: Float,
    val rollDeg: Float,
    val forwardAccelMps2: Float,
    val lateralAccelMps2: Float,
    /** Every gyro sample added up since the start of this run, left positive; null from an older simulator. */
    val gyroYawDeg: Double?,
    /** Rocking of the phone; 0 from an older simulator. */
    val pitchRateDps: Float,
    val rollRateDps: Float,
    val jpeg: ByteArray,
)

/** The simulated gyro between two pictures: every sample added up since the start of [run], left positive. */
class SimGyro(val run: Int, val tMs: Long, val yawDeg: Double)

/** Wire format of the simulator's camera port: one JSON line, then `len` JPEG bytes for a frame. */
internal object SimFrameCodec {
    const val MAX_HEADER_BYTES = 4_096
    const val MAX_JPEG_BYTES = 1_048_576

    /** Next frame, or null for an idle line; gyro lines in between go to [onGyro]. Throws when the peer is not a simulator or breaks the format. */
    fun read(input: InputStream, onGyro: (SimGyro) -> Unit = {}): SimFrame? {
        while (true) {
            val json = header(input)
            if ((json["type"] as? JsonPrimitive)?.content != "gyro") return frame(json, input)
            val run = (json["run"] as? JsonPrimitive)?.intOrNull
            val tMs = (json["t_ms"] as? JsonPrimitive)?.longOrNull
            val yaw = (json["gyro_yaw_deg"] as? JsonPrimitive)?.doubleOrNull
            if (run == null || tMs == null || yaw == null || !yaw.isFinite()) throw IOException("Bad gyro line")
            onGyro(SimGyro(run, tMs, yaw))
        }
    }

    private fun header(input: InputStream): JsonObject {
        val json = Json.parseToJsonElement(readLine(input)) as? JsonObject ?: throw IOException("Bad header")
        if ((json["sim"] as? JsonPrimitive)?.booleanOrNull != true) throw IOException("Peer is not a simulator")
        return json
    }

    private fun frame(json: JsonObject, input: InputStream): SimFrame? {
        fun value(key: String) = json[key] as? JsonPrimitive
        fun number(key: String) = value(key)?.floatOrNull?.takeIf { it.isFinite() } ?: throw IOException("Missing $key")
        fun whole(key: String) = value(key)?.longOrNull ?: throw IOException("Missing $key")
        if (value("type")?.content != "frame") return null
        val len = value("len")?.intOrNull ?: throw IOException("Missing len")
        val width = whole("w")
        val height = whole("h")
        if (len !in 1..MAX_JPEG_BYTES || width !in 16..1920 || height !in 16..1080) throw IOException("Bad frame size")
        val jpeg = ByteArray(len)
        var done = 0
        while (done < len) {
            val n = input.read(jpeg, done, len - done)
            if (n < 0) throw IOException("Camera stream ended")
            done += n
        }
        return SimFrame(
            run = whole("run").toInt(), seq = whole("seq"), tMs = whole("t_ms"),
            width = width.toInt(), height = height.toInt(),
            hfovDeg = number("hfov_deg"), vfovDeg = number("vfov_deg"),
            cameraHeightM = number("cam_height_m"), mountPitchDeg = number("mount_pitch_deg"),
            cameraAheadM = value("cam_ahead_m")?.floatOrNull?.takeIf { it.isFinite() } ?: io.github.invinciblexray.andropi.core.model.CameraGeometry.DEFAULT_AHEAD_M,
            roverWidthM = value("rover_width_m")?.floatOrNull ?: RoverSize.DEFAULT_WIDTH_M,
            roverLengthM = value("rover_length_m")?.floatOrNull ?: RoverSize.DEFAULT_LENGTH_M,
            yawRateDps = number("yaw_rate_dps"), pitchDeg = number("pitch_deg"), rollDeg = number("roll_deg"),
            forwardAccelMps2 = number("fwd_accel_mps2"), lateralAccelMps2 = number("lat_accel_mps2"),
            pitchRateDps = value("pitch_rate_dps")?.floatOrNull?.takeIf { it.isFinite() } ?: 0f,
            rollRateDps = value("roll_rate_dps")?.floatOrNull?.takeIf { it.isFinite() } ?: 0f,
            gyroYawDeg = value("gyro_yaw_deg")?.doubleOrNull?.takeIf { it.isFinite() },
            jpeg = jpeg,
        )
    }

    private fun readLine(input: InputStream): String {
        val out = java.io.ByteArrayOutputStream(256)
        while (true) {
            val b = input.read()
            if (b < 0) throw IOException("Camera stream ended")
            if (b == '\n'.code) return out.toString("UTF-8")
            if (out.size() >= MAX_HEADER_BYTES) throw IOException("Header too long")
            out.write(b)
        }
    }
}

/**
 * Connection to the simulator's camera port. Receives frames and sends back what the app believes.
 * Both directions keep only the newest item: an old picture or an old belief is worth nothing.
 */
internal class SimCameraLink(
    private val scope: CoroutineScope,
    private val port: Int = DEFAULT_PORT,
    private val onConnected: (Boolean) -> Unit,
    private val onIdle: () -> Unit,
    private val onFrame: (SimFrame) -> Unit,
    private val onGyro: (SimGyro) -> Unit = {},
    private val onLog: (String) -> Unit = {},
) {
    private var host: String? = null
    private var job: Job? = null
    @Volatile private var socket: Socket? = null
    private val outbox = Channel<String>(Channel.CONFLATED)

    /** Connects to [newHost] and stays connected; null disconnects. */
    @Synchronized
    fun configure(newHost: String?) {
        val target = newHost?.trim()?.ifEmpty { null }
        if (target == host && (target == null || job?.isActive == true)) return
        host = target
        job?.cancel()
        runCatching { socket?.close() }
        job = target?.let { scope.launch(Dispatchers.IO) { connectLoop(it) } }
    }

    fun send(line: String) {
        outbox.trySend(line)
    }

    private suspend fun connectLoop(target: String) {
        var lastError: String? = null
        while (currentCoroutineContext().isActive) {
            try {
                session(target)
            } catch (e: CancellationException) {
                throw e
            } catch (e: Exception) {
                val error = e.message ?: e::class.java.simpleName
                if (error != lastError) onLog("Simulator camera link: $error")
                lastError = error
            }
            delay(RETRY_MS)
        }
    }

    private suspend fun session(target: String) = coroutineScope {
        val sock = Socket()
        socket = sock
        val frames = Channel<SimFrame>(Channel.CONFLATED)
        var connected = false
        val processing = launch(Dispatchers.Default) {
            for (frame in frames) {
                runCatching { onFrame(frame) }.onFailure { onLog("Simulator frame #${frame.seq} failed: ${it.message}") }
            }
        }
        val writing = launch(Dispatchers.IO) {
            try {
                for (line in outbox) if (sock.isConnected) sock.getOutputStream().write((line + "\n").toByteArray())
            } catch (_: IOException) {
                runCatching { sock.close() } // unblocks the reader below
            }
        }
        try {
            sock.tcpNoDelay = true
            sock.soTimeout = READ_TIMEOUT_MS
            sock.connect(InetSocketAddress(target, port), CONNECT_TIMEOUT_MS)
            val input = BufferedInputStream(sock.getInputStream(), 1 shl 16)
            while (true) {
                ensureActive()
                val frame = SimFrameCodec.read(input, onGyro)
                ensureActive()
                if (!connected) {
                    connected = true
                    onConnected(true)
                }
                if (frame == null) onIdle() else frames.trySend(frame)
            }
        } finally {
            runCatching { sock.close() }
            processing.cancel()
            writing.cancel()
            onConnected(false)
        }
    }

    companion object {
        const val DEFAULT_PORT = 8091
        private const val CONNECT_TIMEOUT_MS = 1_000
        private const val READ_TIMEOUT_MS = 3_000 // the simulator sends at least one line a second
        private const val RETRY_MS = 1_000L
    }
}
