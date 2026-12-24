package io.github.invinciblexray.andropi.flight

import io.github.invinciblexray.andropi.core.model.CameraFrame
import io.github.invinciblexray.andropi.localization.KnownPlaces
import io.github.invinciblexray.andropi.localization.VisualInertialLocalizer
import io.github.invinciblexray.andropi.mapping.LocalSpatialMapper
import io.github.invinciblexray.andropi.sim.desktopLuma
import io.github.invinciblexray.andropi.vision.GeometricVisionPipeline
import io.github.invinciblexray.andropi.vision.GeometricVisionResult
import java.io.InputStream
import java.nio.ByteBuffer
import kotlin.math.abs
import kotlin.math.cos
import kotlin.math.hypot
import kotlin.math.sin

/** Runs today's vision over a recording and keeps what it says next to what the phone said. */
class FlightReplay {
    class Row(val phone: FlightResult, val pc: FlightResult, val jpeg: ByteArray, val tNs: Long, val rotation: Int)

    val rows = ArrayList<Row>()
    val ticks = ArrayList<FlightTick>()
    /** For each tick: how many pictures had a result before it. */
    val rowsBefore = ArrayList<Int>()
    var start: FlightEntry? = null
    var end: FlightEntry? = null
    var withoutResult = 0

    /** Called for each tick of the recording, with what this code knows at that moment. */
    var onTick: ((FlightTick, VisualInertialLocalizer, LocalSpatialMapper) -> Unit)? = null

    /** What the last picture showed. */
    var lastSeen: GeometricVisionResult? = null
        private set

    /** Changes the camera geometry of the recording: what if the app had been told something else? */
    var geometry: (io.github.invinciblexray.andropi.core.model.CameraGeometry) -> io.github.invinciblexray.andropi.core.model.CameraGeometry = { it }

    /** Is shown the floor of every picture, when given. */
    var places: KnownPlaces? = null

    /** Tilt error found in the drive (degrees), null = not enough seen. */
    var tiltErrorDeg: Float? = null

    fun run(input: InputStream): FlightReplay {
        // Rust, where there is a library, from the first picture on.
        io.github.invinciblexray.andropi.vision.NativeVision.awaitComparison()
        io.github.invinciblexray.andropi.rust.NativeBrain.awaitComparison()
        io.github.invinciblexray.andropi.rust.NativeSplit.awaitComparison()
        io.github.invinciblexray.andropi.rust.NativeMemory.awaitComparison()
        io.github.invinciblexray.andropi.rust.NativeDecide.awaitComparison()
        io.github.invinciblexray.andropi.rust.NativeGate.awaitComparison()
        val localizer = VisualInertialLocalizer()
        val mapper = LocalSpatialMapper.forHouse()
        val pipeline = GeometricVisionPipeline(localizer = localizer, spatialMapper = mapper, places = places)
        var now: FlightFrame? = null
        var result: GeometricVisionResult? = null
        pipeline.cameraGeometryProvider = { now?.camera?.toGeometry()?.let(geometry) }
        // Whether a stop has settled must not depend on how fast this PC is: then two runs would differ.
        pipeline.commandedMotionProvider = {
            now?.command?.let { it.copy(ageMs = if (it.ageMs >= STOP_SETTLED_MS) A_MINUTE_MS else -A_MINUTE_MS).toMotion(System.currentTimeMillis()) }
        }
        pipeline.gyroTurnProvider = { from, to -> now?.turns?.firstOrNull { it.fromNs == from && it.toNs == to }?.toTurn() }
        pipeline.onGeometricResult = { result = it; lastSeen = it }
        FlightFormat.read(input) { entry, jpeg ->
            when (entry.type) {
                FlightEntry.START -> start = entry
                FlightEntry.END -> end = entry
                FlightEntry.TICK -> entry.tick?.let { ticks.add(it); rowsBefore.add(rows.size); onTick?.invoke(it, localizer, mapper) }
                FlightEntry.RESET -> { pipeline.reset(); localizer.resetOrigin(); mapper.clear() }
                FlightEntry.FRAME -> {
                    val f = entry.frame!!
                    val y = ByteBuffer.allocateDirect(f.w * f.h)
                    check(desktopLuma.decode(jpeg!!, f.w, f.h, y)) { "Picture ${f.seq} cannot be read" }
                    y.rewind()
                    now = f
                    result = null
                    lastSeen = null
                    pipeline.processFrame(CameraFrame(f.seq, f.tNs, f.w, f.h, rotationDegrees = f.rotation, yBuffer = y), f.imu?.toReading())
                    val phone = f.result
                    val pc = result?.let { FlightTap.result(it, localizer.localPoseFlow.value, pipeline.lastMeasuredForwardSpeedMps) }
                    if (phone != null && pc != null) rows.add(Row(phone, pc, jpeg, f.tNs, f.rotation)) else withoutResult++
                }
            }
        }
        tiltErrorDeg = localizer.motionEstimator.tiltLearner.tiltErrorDeg
        return this
    }

    /** Pose since the first picture: a recording may start anywhere in a drive. */
    fun since(first: FlightResult, r: FlightResult): Triple<Double, Double, Double> {
        val a = Math.toRadians(first.yawDeg.toDouble())
        val dx = (r.x - first.x).toDouble()
        val dy = (r.y - first.y).toDouble()
        val turn = Math.toRadians((r.yawDeg - first.yawDeg).toDouble())
        return Triple(dx * cos(a) + dy * sin(a), -dx * sin(a) + dy * cos(a), Math.toDegrees(kotlin.math.atan2(sin(turn), cos(turn))))
    }

    class Difference(val positionM: Double, val yawDeg: Double, val inliers: Int, val sameTrust: Double, val sameCorridor: Double)

    /** Largest difference between phone and PC. Without the first picture: the phone knew the one before it, the PC does not. */
    fun difference(): Difference {
        val compared = rows.drop(1)
        if (compared.isEmpty()) return Difference(0.0, 0.0, 0, 0.0, 0.0)
        var pos = 0.0
        var yaw = 0.0
        var inliers = 0
        for (r in compared) {
            val a = since(rows[0].phone, r.phone)
            val b = since(rows[0].pc, r.pc)
            pos = maxOf(pos, hypot(a.first - b.first, a.second - b.second))
            yaw = maxOf(yaw, abs(a.third - b.third))
            inliers = maxOf(inliers, abs(r.phone.inliers - r.pc.inliers))
        }
        return Difference(
            pos, yaw, inliers,
            compared.count { it.phone.trust == it.pc.trust }.toDouble() / compared.size,
            compared.count { it.phone.corridor == it.pc.corridor }.toDouble() / compared.size,
        )
    }

    private companion object {
        /** As in PoseComplementaryFilter. */
        const val STOP_SETTLED_MS = 300L
        const val A_MINUTE_MS = 60_000L
    }
}
