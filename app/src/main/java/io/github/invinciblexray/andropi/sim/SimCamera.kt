package io.github.invinciblexray.andropi.sim

import io.github.invinciblexray.andropi.core.model.RoverSize
import io.github.invinciblexray.andropi.core.Availability
import io.github.invinciblexray.andropi.core.CameraRunState
import io.github.invinciblexray.andropi.core.CameraState
import io.github.invinciblexray.andropi.core.ImuReading
import io.github.invinciblexray.andropi.core.model.CameraFrame
import io.github.invinciblexray.andropi.core.model.CameraGeometry
import io.github.invinciblexray.andropi.core.model.PhoneSensorState
import io.github.invinciblexray.andropi.core.model.SensorStatus
import io.github.invinciblexray.andropi.sensors.VisibilityEstimator
import io.github.invinciblexray.andropi.sensors.VisibilityResult
import io.github.invinciblexray.andropi.vision.CameraTurn
import java.nio.ByteBuffer
import kotlinx.coroutines.CoroutineScope
import kotlinx.coroutines.flow.MutableStateFlow
import kotlinx.coroutines.flow.StateFlow
import kotlinx.coroutines.flow.asStateFlow
import kotlinx.coroutines.flow.update

/** What the simulated rover's phone camera and motion sensor report right now. */
data class SimCameraState(
    val connected: Boolean = false,
    /** Wall clock of the last processed picture, 0 = none on this connection. */
    val lastFrameAtMs: Long = 0L,
    val fps: Float = 0f,
    val framesProcessed: Long = 0L,
    val width: Int = 0,
    val height: Int = 0,
    val imu: ImuReading? = null,
    val visibility: VisibilityResult? = null,
    val jpeg: ByteArray? = null,
) {
    fun isStreaming(nowMs: Long = System.currentTimeMillis()): Boolean =
        connected && lastFrameAtMs > 0L && nowMs - lastFrameAtMs in 0..STREAM_TIMEOUT_MS

    /**
     * Fast enough to steer by. A browser slows a hidden page to about one picture per second: each
     * picture is then "fresh", but the rover crosses the room between two of them.
     */
    fun isSteady(nowMs: Long = System.currentTimeMillis()): Boolean =
        isStreaming(nowMs) && nowMs - lastFrameAtMs <= MAX_GAP_MS && fps >= MIN_FPS

    /** Age stamp for what the app saw: 0 (= stale, the safety gate stops) unless [isSteady]. */
    fun evidenceTimeMs(resultAtMs: Long, nowMs: Long): Long = if (isSteady(nowMs)) resultAtMs else 0L

    /** Operator text while the picture cannot be used, or null. */
    fun problem(nowMs: Long = System.currentTimeMillis()): String? = when {
        !isStreaming(nowMs) -> NOT_STREAMING
        !isSteady(nowMs) -> TOO_SLOW
        else -> null
    }

    fun phoneState(nowMs: Long): PhoneSensorState? =
        imu?.let { PhoneSensorState(imuStatus = SensorStatus.ACTIVE, imu = it, timestampMs = nowMs) }

    fun toCameraState(): CameraState {
        val live = isStreaming()
        return CameraState(
            availability = Availability.AVAILABLE,
            runState = if (live) CameraRunState.ACTIVE else CameraRunState.STARTING,
            visibility = visibility.takeIf { live },
            analysisFps = if (live) fps else 0f,
            framesAnalysed = framesProcessed,
            resolution = if (width > 0) "$width × $height" else "—",
            detail = problem() ?: "Simulated camera",
        )
    }

    companion object {
        const val STREAM_TIMEOUT_MS = 1_500L
        const val MAX_GAP_MS = 500L
        const val MIN_FPS = 5f
        const val NOT_STREAMING = "No picture from the simulator. Open its page on the PC and keep it open."
        const val TOO_SLOW = "Simulator video is too slow to drive by. Keep its page visible on the PC."
    }
}

/**
 * Stands in for the phone's camera and motion sensor in Simulator mode. Pictures and motion readings
 * carry simulation time, so network jitter does not distort the speeds the app measures from them.
 *
 * @param onFrame runs the same vision pipeline the real camera uses.
 * @param onRestart the rover was put back to its start: forget position, map and goal.
 */
class SimCamera(
    scope: CoroutineScope,
    private val decoder: JpegLumaDecoder,
    private val onFrame: (CameraFrame, ImuReading) -> Unit,
    private val onRestart: () -> Unit,
    private val frameIntervalMs: () -> Long = { 83L },
    port: Int = SimCameraLink.DEFAULT_PORT,
    private val onLog: (String) -> Unit = {},
) {
    private val _state = MutableStateFlow(SimCameraState())
    val state: StateFlow<SimCameraState> = _state.asStateFlow()

    /** Exact lens and mount of the simulated camera; null until the first picture. */
    @Volatile var geometry: CameraGeometry? = null
        private set

    /** Outline of the simulated rover. */
    @Volatile var roverSize = RoverSize()
        private set

    var onJpegFrame: ((jpeg: ByteArray, timestampMs: Long, width: Int, height: Int) -> Unit)? = null

    /** Simulation time at which the app's map origin (0, 0, 0°) was set. */
    @Volatile var originTMs: Long = 0L
        private set

    private val link = SimCameraLink(
        scope = scope,
        port = port,
        onConnected = { up ->
            if (up != _state.value.connected) onLog("Simulator camera ${if (up) "connected" else "disconnected"}")
            _state.update { SimCameraState(connected = up, framesProcessed = it.framesProcessed) }
        },
        onIdle = { _state.update { it.copy(fps = 0f) } }, // also makes observers re-check isStreaming
        onFrame = ::process,
        onGyro = ::takeGyro,
        onLog = onLog,
    )

    /** Which start of the simulated rover the app is following. */
    @Volatile var run: Int? = null
        private set
    @Volatile private var lastTMs = 0L
    private var lastVisibilityTMs = 0L
    private val recentTMs = ArrayDeque<Long>()

    // The pipeline keeps the previous frame, so a buffer must not be reused for the next one.
    private val buffers = arrayOfNulls<ByteBuffer>(3)
    private var nextBuffer = 0

    fun configure(host: String?) = link.configure(host)

    fun sendBelief(line: String) = link.send(line)

    // Gyro heading of the last pictures handed to the pipeline: (timestampNs, rad).
    private val headings = ArrayDeque<Pair<Long, Double>>()

    /** Turn between two pictures (rad, left positive) from every simulated gyro sample, or null. */
    fun turnBetween(fromNs: Long, toNs: Long): Double? = synchronized(headings) {
        val from = headings.firstOrNull { it.first == fromNs } ?: return null
        val to = headings.firstOrNull { it.first == toNs } ?: return null
        to.second - from.second
    }

    // How the rover rocked at those pictures: (timestampNs, pitch down, roll right) in degrees.
    private val rocking = ArrayDeque<Triple<Long, Float, Float>>()

    /** What a phone's gyro says about the camera between two pictures, or null. */
    fun cameraTurnBetween(fromNs: Long, toNs: Long): CameraTurn? {
        val yaw = turnBetween(fromNs, toNs) ?: return null
        val (from, to) = synchronized(headings) {
            (rocking.firstOrNull { it.first == fromNs } ?: return null) to (rocking.firstOrNull { it.first == toNs } ?: return null)
        }
        // A camera that looks down also leans over a little when the rover turns.
        val tilt = Math.toRadians((geometry?.mountPitchDeg ?: 0f).toDouble())
        return CameraTurn(
            yawRad = yaw * kotlin.math.cos(tilt),
            pitchRad = Math.toRadians((to.second - from.second).toDouble()),
            rollRad = Math.toRadians((to.third - from.third).toDouble()) - yaw * kotlin.math.sin(tilt),
        )
    }

    @Volatile private var lastGyro: SimGyro? = null
    @Volatile private var lastGyroAtNs = 0L

    private fun takeGyro(sample: SimGyro) {
        lastGyro = sample
        lastGyroAtNs = System.nanoTime()
    }

    /** Turn from one of the last pictures until now (rad, left positive), or null when unknown. */
    fun turnSince(fromNs: Long): Double? {
        val newest = lastGyro ?: return null
        if (newest.run != run || System.nanoTime() - lastGyroAtNs > MAX_GYRO_AGE_NS) return null
        if (newest.tMs * 1_000_000L < fromNs) return null
        val from = synchronized(headings) { headings.firstOrNull { it.first == fromNs } } ?: return null
        return Math.toRadians(newest.yawDeg) - from.second
    }

    /** Call when the app's position was reset by the operator. */
    fun markOrigin() {
        originTMs = lastTMs
    }

    @Synchronized
    private fun process(frame: SimFrame) {
        // A smaller time means the simulator itself was restarted.
        val restarted = frame.run != run || frame.tMs <= lastTMs
        // Pictures come every 50 ms of simulation time: take the one nearest to the wanted interval.
        if (!restarted && frame.tMs - lastTMs < frameIntervalMs() - HALF_SOURCE_INTERVAL_MS) return

        val size = frame.width * frame.height
        val slot = nextBuffer
        nextBuffer = (nextBuffer + 1) % buffers.size
        val buffer = buffers[slot]?.takeIf { it.capacity() == size } ?: ByteBuffer.allocateDirect(size).also { buffers[slot] = it }
        buffer.clear()
        if (!decoder.decode(frame.jpeg, frame.width, frame.height, buffer)) {
            onLog("Simulator frame #${frame.seq} could not be decoded")
            return
        }
        buffer.flip()

        if (restarted) {
            onRestart()
            originTMs = frame.tMs
            recentTMs.clear()
            synchronized(headings) { headings.clear(); rocking.clear() }
            lastVisibilityTMs = 0L
            run = frame.run
        }
        lastTMs = frame.tMs
        roverSize = RoverSize(
            RoverSize.sanitize(frame.roverWidthM, RoverSize.DEFAULT_WIDTH_M), RoverSize.sanitize(frame.roverLengthM, RoverSize.DEFAULT_LENGTH_M),
        )
        geometry = CameraGeometry(
            heightM = frame.cameraHeightM,
            mountPitchDeg = frame.mountPitchDeg,
            hfovDeg = frame.hfovDeg,
            vfovDeg = frame.vfovDeg,
            isCalibrated = true,
            aheadM = frame.cameraAheadM,
        )

        val now = System.currentTimeMillis()
        val timestampNs = frame.tMs * 1_000_000L
        val imu = ImuReading(
            ayG = frame.lateralAccelMps2 / G,
            azG = -frame.forwardAccelMps2 / G, // phone screen faces backwards: +Z is the rover's rear
            pitchDeg = frame.pitchDeg,
            // The simulator reports the rocking of the rover, like a phone after "Calibrate level":
            // the tilt of the mount is not in it.
            pitchOffsetDeg = frame.mountPitchDeg,
            rollDeg = frame.rollDeg,
            gyroX = Math.toRadians(frame.pitchRateDps.toDouble()).toFloat(),
            gyroY = Math.toRadians(frame.rollRateDps.toDouble()).toFloat(),
            gyroZ = Math.toRadians(frame.yawRateDps.toDouble()).toFloat(),
            yawRateDps = frame.yawRateDps,
            timestamp = now,
            timestampNs = timestampNs,
        )
        frame.gyroYawDeg?.let { deg ->
            synchronized(headings) {
                headings.addLast(timestampNs to Math.toRadians(deg))
                while (headings.size > 4) headings.removeFirst()
                rocking.addLast(Triple(timestampNs, frame.pitchDeg, frame.rollDeg))
                while (rocking.size > 4) rocking.removeFirst()
            }
        }
        var visibility = _state.value.visibility
        if (visibility == null || lastVisibilityTMs == 0L || frame.tMs - lastVisibilityTMs >= VisibilityEstimator.intervalMs) {
            visibility = VisibilityEstimator.fromLuminance(buffer, frame.width, frame.height, frame.width, 1, now) ?: visibility
            buffer.rewind()
            lastVisibilityTMs = frame.tMs
        }

        onFrame(
            CameraFrame(
                sequenceNumber = frame.seq,
                timestampNs = timestampNs,
                width = frame.width,
                height = frame.height,
                yBuffer = buffer.asReadOnlyBuffer(),
                jpegData = frame.jpeg,
            ),
            imu,
        )
        onJpegFrame?.invoke(frame.jpeg, now, frame.width, frame.height)

        recentTMs.addLast(frame.tMs)
        while (recentTMs.size > FPS_WINDOW) recentTMs.removeFirst()
        val span = recentTMs.last() - recentTMs.first()
        _state.update {
            it.copy(
                connected = true,
                lastFrameAtMs = now,
                fps = if (span > 0) (recentTMs.size - 1) * 1000f / span else 0f,
                framesProcessed = it.framesProcessed + 1,
                width = frame.width,
                height = frame.height,
                imu = imu,
                visibility = visibility,
                jpeg = frame.jpeg,
            )
        }
    }

    private companion object {
        const val G = 9.80665f
        const val FPS_WINDOW = 10
        const val HALF_SOURCE_INTERVAL_MS = 25L
        const val MAX_GYRO_AGE_NS = 150_000_000L
    }
}
