package io.github.invinciblexray.andropi.sensors

import android.Manifest
import android.content.Context
import android.content.pm.PackageManager
import android.media.Image
import android.opengl.EGL14
import android.opengl.EGLConfig
import android.opengl.EGLContext
import android.opengl.EGLDisplay
import android.opengl.EGLSurface
import android.opengl.GLES11Ext
import android.opengl.GLES20
import android.os.SystemClock
import android.view.Surface
import androidx.core.content.ContextCompat
import com.google.ar.core.ArCoreApk
import com.google.ar.core.Camera
import com.google.ar.core.CameraConfig
import com.google.ar.core.CameraConfigFilter
import com.google.ar.core.Config
import com.google.ar.core.Frame
import com.google.ar.core.Session
import com.google.ar.core.TrackingFailureReason
import com.google.ar.core.TrackingState
import com.google.ar.core.exceptions.CameraNotAvailableException
import com.google.ar.core.exceptions.DeadlineExceededException
import com.google.ar.core.exceptions.FatalException
import com.google.ar.core.exceptions.MissingGlContextException
import com.google.ar.core.exceptions.NotYetAvailableException
import com.google.ar.core.exceptions.ResourceExhaustedException
import com.google.ar.core.exceptions.SessionNotPausedException
import com.google.ar.core.exceptions.SessionPausedException
import com.google.ar.core.exceptions.TextureNotSetException
import com.google.ar.core.exceptions.UnavailableApkTooOldException
import com.google.ar.core.exceptions.UnavailableArcoreNotInstalledException
import com.google.ar.core.exceptions.UnavailableDeviceNotCompatibleException
import com.google.ar.core.exceptions.UnavailableException
import com.google.ar.core.exceptions.UnavailableSdkTooOldException
import com.google.ar.core.exceptions.UnavailableUserDeclinedInstallationException
import io.github.invinciblexray.andropi.core.model.CameraFrame
import java.nio.ByteBuffer
import java.util.concurrent.CountDownLatch
import java.util.concurrent.TimeUnit
import java.util.concurrent.atomic.AtomicBoolean
import kotlin.math.atan
import kotlin.math.atan2
import kotlin.math.hypot
import kotlin.math.sqrt

/**
 * ARCore camera pose expressed in AndroPi's horizontal floor frame relative to the first
 * tracking frame after [ArCoreCamera.start]: +x ahead (m), +y left (m), yaw left-positive (deg).
 */
data class ArPose(
    val timestampNs: Long,
    val xM: Float,
    val yM: Float,
    val yawDeg: Float,
    val isTracking: Boolean,
)

/** Lifecycle and tracking status reported by [ArCoreCamera]. */
sealed interface ArState {
    data object Off : ArState
    data object Starting : ArState
    data class Running(val fps: Float, val tracking: Boolean, val reason: String) : ArState
    data class NotSupported(val reason: String) : ArState
    data object NeedsInstall : ArState
    data class Failed(val reason: String) : ArState
}

/**
 * Pure ARCore-to-app pose math with no Android types so it can be unit-tested on the JVM.
 *
 * ARCore world is right-handed with +Y up and gravity-aligned XZ floor. The physical camera
 * looks along its local -Z axis regardless of portrait, landscape, roll, or pitch. Projecting
 * that -Z axis onto the floor yields a heading invariant to how the phone is mounted or tilted,
 * except when the lens points nearly straight up or down.
 */
object ArPoseMath {
    private const val MIN_QUAT_NORM = 1e-6
    /** cos(87 deg): rejects near-vertical gimbal singularities while allowing pitch well past 60 deg. */
    private const val MIN_HORIZONTAL_LENGTH = 0.05

    /** Horizontal origin and unit forward axis captured from the first tracking frame. */
    data class Origin(
        val worldX: Double,
        val worldZ: Double,
        val forwardX: Double,
        val forwardZ: Double,
    )

    /** Position and yaw in the origin's horizontal frame: +x ahead (m), +y left (m), yaw left-positive (deg). */
    data class LocalPose(
        val xM: Float,
        val yM: Float,
        val yawDeg: Float,
    )

    /**
     * Builds the zero reference frame from an ARCore camera pose (translation in metres,
     * rotation quaternion in ARCore [qx, qy, qz, qw] order). Returns null if the pose is
     * non-finite, degenerate, or aimed nearly straight up/down.
     */
    fun originFrom(
        tx: Float,
        ty: Float,
        tz: Float,
        qx: Float,
        qy: Float,
        qz: Float,
        qw: Float,
    ): Origin? {
        if (!tx.isFinite() || !ty.isFinite() || !tz.isFinite()) return null
        val forward = horizontalForward(qx, qy, qz, qw) ?: return null
        return Origin(
            worldX = tx.toDouble(),
            worldZ = tz.toDouble(),
            forwardX = forward.first,
            forwardZ = forward.second,
        )
    }

    /**
     * Converts an ARCore camera pose into [origin]'s horizontal frame.
     *
     * Because +Y is up, left on the floor is `UP x forward = (forwardZ, -forwardX)`. Both
     * displacement and heading are projected onto `(forward, left)` so yaw stays smoothly
     * wrapped in `(-180, 180]` without subtracting angles.
     */
    fun toLocal(
        origin: Origin,
        tx: Float,
        ty: Float,
        tz: Float,
        qx: Float,
        qy: Float,
        qz: Float,
        qw: Float,
    ): LocalPose? {
        if (!tx.isFinite() || !ty.isFinite() || !tz.isFinite()) return null
        val heading = horizontalForward(qx, qy, qz, qw) ?: return null
        val dx = tx.toDouble() - origin.worldX
        val dz = tz.toDouble() - origin.worldZ
        val fwdX = origin.forwardX
        val fwdZ = origin.forwardZ
        val leftX = fwdZ
        val leftZ = -fwdX

        val aheadM = dx * fwdX + dz * fwdZ
        val leftM = dx * leftX + dz * leftZ
        val hAhead = heading.first * fwdX + heading.second * fwdZ
        val hLeft = heading.first * leftX + heading.second * leftZ
        val yawDeg = Math.toDegrees(atan2(hLeft, hAhead))

        return LocalPose(
            xM = cleanZero(aheadM),
            yM = cleanZero(leftM),
            yawDeg = cleanZero(yawDeg),
        )
    }

    /**
     * Returns the normalized XZ projection of `R(q) * (0, 0, -1)` (the physical lens direction),
     * or null when the quaternion is invalid or nearly vertical.
     */
    internal fun horizontalForward(
        qx: Float,
        qy: Float,
        qz: Float,
        qw: Float,
    ): Pair<Double, Double>? {
        if (!qx.isFinite() || !qy.isFinite() || !qz.isFinite() || !qw.isFinite()) return null
        val xRaw = qx.toDouble()
        val yRaw = qy.toDouble()
        val zRaw = qz.toDouble()
        val wRaw = qw.toDouble()
        val norm = sqrt(xRaw * xRaw + yRaw * yRaw + zRaw * zRaw + wRaw * wRaw)
        if (!norm.isFinite() || norm < MIN_QUAT_NORM) return null

        val x = xRaw / norm
        val y = yRaw / norm
        val z = zRaw / norm
        val w = wRaw / norm

        // Third column of R(q) is R(q) * (0, 0, +1); negate it for the lens axis -Z.
        val fx = -2.0 * (x * z + w * y)
        val fz = 2.0 * (x * x + y * y) - 1.0
        val horizLen = hypot(fx, fz)
        if (!horizLen.isFinite() || horizLen < MIN_HORIZONTAL_LENGTH) return null
        return (fx / horizLen) to (fz / horizLen)
    }

    private fun cleanZero(value: Double): Float {
        val f = value.toFloat()
        return if (f == 0f) 0f else f
    }
}

/**
 * Optional ARCore-backed camera source that delivers CPU Y-plane [CameraFrame]s for AndroPi's
 * own vision alongside ARCore's pose for comparison.
 *
 * All EGL, OpenGL ES, and ARCore calls live strictly on one dedicated worker thread so callers
 * never block on camera startup and thread-affine ARCore/GL state stays isolated.
 */
class ArCoreCamera(
    private val context: Context,
    private val onFrame: (CameraFrame, ArPose?) -> Unit,
    private val onState: (ArState) -> Unit,
    /** Which way round the phone is held (0, 90, 180, 270 from gravity), null = not known: then sideways. */
    private val heldDegrees: () -> Int? = { null },
) {
    /**
     * Horizontal and vertical field of view in degrees derived from `camera.imageIntrinsics`
     * (unrotated sensor image axes). Null while stopped or before intrinsics are read.
     */
    @Volatile
    var imageFovDeg: Pair<Float, Float>? = null
        private set

    private val appContext: Context = context.applicationContext ?: context
    private val lifecycleLock = Any()

    private var activeRun: WorkerRun? = null
    private var stoppingRun: WorkerRun? = null
    private var dyingRun: WorkerRun? = null

    @Volatile
    private var intervalMs: Long = DEFAULT_INTERVAL_MS

    /**
     * Starts ARCore on a dedicated worker thread, delivering frames no faster than [intervalMs].
     * Safe to call again after [stop] or after a terminal failure/unsupported state.
     */
    fun start(intervalMs: Long) {
        val clamped = intervalMs.coerceAtLeast(0L)
        this.intervalMs = clamped

        val blockedByDying: Boolean
        val run: WorkerRun?
        synchronized(lifecycleLock) {
            if (stoppingRun?.thread?.isAlive == true || dyingRun?.thread?.isAlive == true) {
                blockedByDying = true
                run = null
            } else {
                dyingRun = null
                stoppingRun = null
                val existing = activeRun
                if (existing != null && !existing.stopRequested.get()) {
                    // Already starting or running; updated intervalMs takes effect on the next frame.
                    return
                }
                blockedByDying = false
                imageFovDeg = null
                val created = WorkerRun()
                val thread = Thread({ runWorker(created) }, WORKER_THREAD_NAME).apply {
                    isDaemon = true
                }
                created.thread = thread
                activeRun = created
                run = created
            }
        }

        if (blockedByDying) {
            onState(ArState.Failed("Previous ARCore session is still stopping"))
            return
        }

        // Emit Starting before launching the worker so fast terminal outcomes are never overwritten.
        onState(ArState.Starting)
        val created = run ?: return
        synchronized(lifecycleLock) {
            if (activeRun === created && !created.stopRequested.get()) {
                created.thread.start()
            }
        }
    }

    /**
     * Stops the loop, pauses and closes the ARCore session, frees EGL, and waits up to 2 s.
     * Safe to call during startup or when already stopped. False: it still holds the camera, call again.
     */
    fun stop(): Boolean {
        val run: WorkerRun?
        synchronized(lifecycleLock) {
            val candidate = activeRun ?: stoppingRun ?: dyingRun
            activeRun = null
            if (candidate != null) {
                candidate.stopRequested.set(true)
                candidate.stopLatch.countDown()
                stoppingRun = candidate
            }
            run = candidate
        }

        if (run != null && run.thread.isAlive && Thread.currentThread() !== run.thread) {
            try {
                run.thread.join(STOP_TIMEOUT_MS)
            } catch (_: InterruptedException) {
                Thread.currentThread().interrupt()
            }
        }

        val timedOut: Boolean
        synchronized(lifecycleLock) {
            if (run != null && stoppingRun === run) {
                stoppingRun = null
            }
            timedOut = run != null && run.thread.isAlive && Thread.currentThread() !== run.thread
            if (timedOut) {
                run.stopTimedOut.set(true)
                dyingRun = run
            } else if (run != null && dyingRun === run) {
                dyingRun = null
            }
        }

        if (timedOut) {
            onState(ArState.Failed("ARCore did not stop within 2 s"))
        } else {
            onState(ArState.Off)
        }
        return !timedOut
    }

    private fun runWorker(run: WorkerRun) {
        val egl = OffscreenEgl()
        var session: Session? = null
        var sessionResumed = false
        try {
            if (run.stopRequested.get()) return
            if (!hasCameraPermission()) {
                onState(ArState.Failed("Camera permission not granted"))
                return
            }

            if (!waitForAvailability(run)) return
            if (run.stopRequested.get()) return

            egl.initialize()
            if (run.stopRequested.get()) return

            val created = Session(appContext)
            session = created
            if (run.stopRequested.get()) return

            selectCameraConfig(created)?.let { created.cameraConfig = it }
            created.configure(buildConfig(created))
            sensorTurnDeg = sensorTurnOf(created.cameraConfig.cameraId)
            // Keep ARCore's viewport geometry non-zero for our 1x1 pbuffer; camera.pose is unaffected.
            created.setDisplayGeometry(Surface.ROTATION_0, PBUFFER_SIZE_PX, PBUFFER_SIZE_PX)
            if (run.stopRequested.get()) return

            created.resume()
            sessionResumed = true
            created.setCameraTextureName(egl.textureId)
            if (run.stopRequested.get()) return

            runLoop(run, created)
        } catch (e: SessionPausedException) {
            if (!run.stopRequested.get()) onState(ArState.Failed(shortReason("ARCore session paused", e)))
        } catch (e: Exception) {
            if (!run.stopRequested.get()) onState(mapException(e))
        } catch (e: UnsatisfiedLinkError) {
            if (!run.stopRequested.get()) {
                onState(ArState.NotSupported(shortReason("ARCore native library missing", e)))
            }
        } finally {
            imageFovDeg = null
            if (sessionResumed) {
                try {
                    session?.pause()
                } catch (_: Exception) {
                    // Best-effort teardown; device may have revoked the camera already.
                }
            }
            try {
                session?.close()
            } catch (_: Exception) {
                // Best-effort teardown.
            }
            egl.release()

            val emitLateOff: Boolean
            synchronized(lifecycleLock) {
                if (activeRun === run) activeRun = null
                if (dyingRun === run) dyingRun = null
                emitLateOff = run.stopTimedOut.get()
            }
            if (emitLateOff) {
                onState(ArState.Off)
            }
        }
    }

    /**
     * Polls [ArCoreApk.checkAvailability] for up to 5 s while it reports UNKNOWN_CHECKING.
     * Never calls requestInstall so the host app stays in control of user prompts.
     */
    private fun waitForAvailability(run: WorkerRun): Boolean {
        val deadlineMs = SystemClock.elapsedRealtime() + AVAILABILITY_TIMEOUT_MS
        while (!run.stopRequested.get()) {
            val availability = ArCoreApk.getInstance().checkAvailability(appContext)
            when (availability) {
                ArCoreApk.Availability.SUPPORTED_INSTALLED -> return true
                ArCoreApk.Availability.SUPPORTED_APK_TOO_OLD,
                ArCoreApk.Availability.SUPPORTED_NOT_INSTALLED,
                -> {
                    onState(ArState.NeedsInstall)
                    return false
                }
                ArCoreApk.Availability.UNSUPPORTED_DEVICE_NOT_CAPABLE -> {
                    onState(ArState.NotSupported("Device does not support ARCore"))
                    return false
                }
                ArCoreApk.Availability.UNKNOWN_CHECKING -> {
                    val remainingMs = deadlineMs - SystemClock.elapsedRealtime()
                    if (remainingMs <= 0L) {
                        onState(ArState.Failed("ARCore availability check timed out"))
                        return false
                    }
                    sleepInterruptible(run, minOf(AVAILABILITY_POLL_MS, remainingMs))
                }
                ArCoreApk.Availability.UNKNOWN_ERROR -> {
                    onState(ArState.Failed("ARCore availability check failed"))
                    return false
                }
                ArCoreApk.Availability.UNKNOWN_TIMED_OUT -> {
                    onState(ArState.Failed("ARCore availability check timed out"))
                    return false
                }
                else -> {
                    onState(ArState.Failed("Unknown ARCore availability: ${availability.name}"))
                    return false
                }
            }
        }
        return false
    }

    /** How the sensor sits in the phone, clockwise against its upright side. */
    private var sensorTurnDeg = USUAL_SENSOR_TURN_DEG

    private fun sensorTurnOf(cameraId: String): Int = runCatching {
        val manager = appContext.getSystemService(Context.CAMERA_SERVICE) as android.hardware.camera2.CameraManager
        manager.getCameraCharacteristics(cameraId).get(android.hardware.camera2.CameraCharacteristics.SENSOR_ORIENTATION)
    }.getOrNull() ?: USUAL_SENSOR_TURN_DEG

    /** Clockwise turn that makes the picture upright, as CameraX tells it for the plain camera. */
    private fun uprightTurn(): Int = Math.floorMod(sensorTurnDeg - (heldDegrees() ?: SIDEWAYS_DEG), 360)

    private fun buildConfig(session: Session): Config = session.config.apply {
        // LATEST_CAMERA_IMAGE keeps update() non-blocking so stop() cannot stall on a slow camera
        // HAL and vision always sees the newest frame instead of draining a backlog.
        updateMode = Config.UpdateMode.LATEST_CAMERA_IMAGE
        // FIXED keeps focal length constant and avoids AF hunting blur while driving.
        focusMode = Config.FocusMode.FIXED
        planeFindingMode = Config.PlaneFindingMode.DISABLED
        lightEstimationMode = Config.LightEstimationMode.DISABLED
        depthMode = Config.DepthMode.DISABLED
        cloudAnchorMode = Config.CloudAnchorMode.DISABLED
        instantPlacementMode = Config.InstantPlacementMode.DISABLED
    }

    /**
     * Picks a back-facing config with a 640x480 CPU image at 30 fps when offered, avoiding the
     * depth sensor and preferring the smallest GPU texture to cut memory bandwidth.
     */
    private fun selectCameraConfig(session: Session): CameraConfig? {
        val filter = CameraConfigFilter(session).apply {
            setFacingDirection(CameraConfig.FacingDirection.BACK)
        }
        val candidates = session.getSupportedCameraConfigs(filter)
        if (candidates.isEmpty()) return null
        val targetArea = TARGET_IMAGE_WIDTH.toLong() * TARGET_IMAGE_HEIGHT.toLong()
        return candidates.minWithOrNull(
            compareBy<CameraConfig>(
                { if (it.imageSize.width == TARGET_IMAGE_WIDTH && it.imageSize.height == TARGET_IMAGE_HEIGHT) 0 else 1 },
                {
                    when {
                        it.fpsRange.upper == TARGET_FPS -> 0
                        it.fpsRange.upper > TARGET_FPS -> 1
                        else -> 2
                    }
                },
                { if (it.depthSensorUsage == CameraConfig.DepthSensorUsage.DO_NOT_USE) 0 else 1 },
                { if (it.fpsRange.lower == TARGET_FPS && it.fpsRange.upper == TARGET_FPS) 0 else 1 },
                {
                    val area = it.imageSize.width.toLong() * it.imageSize.height.toLong()
                    if (area >= targetArea) area - targetArea else targetArea - area + SMALL_IMAGE_PENALTY
                },
                { it.textureSize.width.toLong() * it.textureSize.height.toLong() },
            ),
        )
    }

    private fun runLoop(run: WorkerRun, session: Session) {
        val yBufPool = Array<ByteBuffer?>(Y_BUFFER_POOL_SIZE) { null }
        var yBufIndex = 0
        var frameSeq = 0L
        var lastFrameTimestampNs = 0L
        var lastDeliveredTimestampNs = 0L
        var origin: ArPoseMath.Origin? = null
        var lastPose: ArPose? = null
        var lastFovWidth = 0
        var lastFovHeight = 0

        val fpsWindow = ArrayDeque<Long>()
        var emittedRunning = false
        var lastTracking = false
        var lastReason = ""
        var lastStateEmitMs = 0L

        while (!run.stopRequested.get()) {
            val frame = session.update()
            val camera = frame.camera
            val nowMs = SystemClock.elapsedRealtime()
            val isTracking = camera.trackingState == TrackingState.TRACKING
            val reason = statusReason(camera)

            if (!emittedRunning ||
                isTracking != lastTracking ||
                reason != lastReason ||
                nowMs - lastStateEmitMs >= STATE_EMIT_INTERVAL_MS
            ) {
                onState(ArState.Running(fps = currentFps(fpsWindow), tracking = isTracking, reason = reason))
                emittedRunning = true
                lastTracking = isTracking
                lastReason = reason
                lastStateEmitMs = nowMs
            }

            if (origin == null && isTracking) {
                val pose = camera.pose
                origin = ArPoseMath.originFrom(
                    pose.tx(), pose.ty(), pose.tz(),
                    pose.qx(), pose.qy(), pose.qz(), pose.qw(),
                )
            }

            val arTimestampNs = frame.timestamp
            if (arTimestampNs == 0L || arTimestampNs == lastFrameTimestampNs) {
                sleepInterruptible(run, UPDATE_POLL_MS)
                continue
            }

            val minStepNs = intervalMs * NS_PER_MS
            val elapsedNs = arTimestampNs - lastDeliveredTimestampNs
            val due = lastDeliveredTimestampNs == 0L || minStepNs <= 0L || elapsedNs < 0L || elapsedNs >= minStepNs
            if (!due) {
                lastFrameTimestampNs = arTimestampNs
                sleepInterruptible(run, UPDATE_POLL_MS)
                continue
            }

            val copied = acquireAndCopyY(frame, yBufPool, yBufIndex)
            if (copied == null) {
                // NotYetAvailableException is normal before the CPU image stream warms up; retry next tick.
                sleepInterruptible(run, UPDATE_POLL_MS)
                continue
            }

            lastFrameTimestampNs = arTimestampNs
            lastDeliveredTimestampNs = arTimestampNs
            yBufIndex = (yBufIndex + 1) % Y_BUFFER_POOL_SIZE
            frameSeq++

            if (imageFovDeg == null || copied.width != lastFovWidth || copied.height != lastFovHeight) {
                computeFovDeg(camera)?.let { fov ->
                    imageFovDeg = fov
                    lastFovWidth = copied.width
                    lastFovHeight = copied.height
                }
            }

            val monotonicTimestampNs = CameraFrameTimestamp.select(
                imageTimestampNs = copied.imageTimestampNs,
                elapsedRealtimeNs = SystemClock.elapsedRealtimeNanos(),
            )
            val turn = Math.floorMod(uprightTurn(), 360)
            val camFrame = CameraFrame(
                sequenceNumber = frameSeq,
                timestampNs = monotonicTimestampNs,
                width = copied.width,
                height = copied.height,
                rotationDegrees = turn,
                yBuffer = copied.yBuffer,
                yRowStride = copied.width,
                yPixelStride = 1,
                jpegData = null,
                format = CameraFrame.FrameFormat.YUV_420_888,
            )

            val arPose = buildArPose(origin, camera, isTracking, monotonicTimestampNs, lastPose)
            if (arPose != null) lastPose = arPose

            noteFps(fpsWindow, nowMs)
            onFrame(camFrame, arPose)
            sleepInterruptible(run, UPDATE_POLL_MS)
        }
    }

    private fun buildArPose(
        origin: ArPoseMath.Origin?,
        camera: Camera,
        isTracking: Boolean,
        timestampNs: Long,
        lastPose: ArPose?,
    ): ArPose? {
        if (origin == null) return null
        if (!isTracking) {
            return lastPose?.copy(timestampNs = timestampNs, isTracking = false)
        }
        val pose = camera.pose
        val local = ArPoseMath.toLocal(
            origin = origin,
            tx = pose.tx(), ty = pose.ty(), tz = pose.tz(),
            qx = pose.qx(), qy = pose.qy(), qz = pose.qz(), qw = pose.qw(),
        ) ?: return null
        return ArPose(
            timestampNs = timestampNs,
            xM = local.xM,
            yM = local.yM,
            yawDeg = local.yawDeg,
            isTracking = true,
        )
    }

    /**
     * Acquires the CPU camera image, copies its Y plane into a pooled direct buffer, and always
     * closes the [Image] before returning so slow downstream vision cannot stall the camera HAL.
     */
    private fun acquireAndCopyY(
        frame: Frame,
        yPool: Array<ByteBuffer?>,
        poolIndex: Int,
    ): CopiedImage? {
        var image: Image? = null
        return try {
            image = frame.acquireCameraImage()
            val width = image.width
            val height = image.height
            val yBuffer = copyYPlane(image, yPool, poolIndex) ?: return null
            CopiedImage(
                width = width,
                height = height,
                imageTimestampNs = image.timestamp,
                yBuffer = yBuffer,
            )
        } catch (_: NotYetAvailableException) {
            null
        } catch (_: DeadlineExceededException) {
            null
        } catch (_: ResourceExhaustedException) {
            null
        } finally {
            image?.close()
        }
    }

    private fun copyYPlane(
        image: Image,
        yPool: Array<ByteBuffer?>,
        poolIndex: Int,
    ): ByteBuffer? {
        val width = image.width
        val height = image.height
        if (width <= 0 || height <= 0) return null
        val targetSizeLong = width.toLong() * height.toLong()
        if (targetSizeLong > Int.MAX_VALUE.toLong()) return null
        val targetSize = targetSizeLong.toInt()

        val plane = image.planes.getOrNull(0) ?: return null
        val rowStride = plane.rowStride
        val pixelStride = plane.pixelStride
        if (rowStride <= 0 || pixelStride <= 0) return null

        val src = plane.buffer.duplicate()
        val srcLimit = src.limit()
        val lastOffsetLong = (height - 1).toLong() * rowStride.toLong() +
            (width - 1).toLong() * pixelStride.toLong()
        if (lastOffsetLong < 0L || lastOffsetLong >= srcLimit.toLong()) return null

        var target = yPool[poolIndex]
        if (target == null || target.capacity() < targetSize) {
            target = ByteBuffer.allocateDirect(targetSize)
            yPool[poolIndex] = target
        }
        target.clear()

        if (pixelStride == 1) {
            if (rowStride < width) return null
            if (rowStride == width) {
                src.position(0)
                src.limit(targetSize)
                target.put(src)
            } else {
                src.position(0)
                for (y in 0 until height) {
                    val rowStart = y * rowStride
                    // Raise limit before position so position never exceeds the previous row's limit.
                    src.limit(rowStart + width)
                    src.position(rowStart)
                    target.put(src)
                }
            }
        } else {
            for (y in 0 until height) {
                val rowStart = y * rowStride
                for (x in 0 until width) {
                    target.put(src.get(rowStart + x * pixelStride))
                }
            }
        }

        target.flip()
        return target.asReadOnlyBuffer()
    }

    private fun computeFovDeg(camera: Camera): Pair<Float, Float>? = try {
        val intrinsics = camera.imageIntrinsics
        val focal = intrinsics.getFocalLength()
        val dims = intrinsics.getImageDimensions()
        if (focal.size < 2 || dims.size < 2) {
            null
        } else {
            val fx = focal[0].toDouble()
            val fy = focal[1].toDouble()
            val w = dims[0].toDouble()
            val h = dims[1].toDouble()
            if (!fx.isFinite() || !fy.isFinite() || fx <= 0.0 || fy <= 0.0 || w <= 0.0 || h <= 0.0) {
                null
            } else {
                val hfov = Math.toDegrees(2.0 * atan(w / (2.0 * fx))).toFloat()
                val vfov = Math.toDegrees(2.0 * atan(h / (2.0 * fy))).toFloat()
                if (hfov.isFinite() && vfov.isFinite()) hfov to vfov else null
            }
        }
    } catch (_: Exception) {
        null
    }

    private fun statusReason(camera: Camera): String = when (camera.trackingState) {
        TrackingState.TRACKING -> ""
        TrackingState.STOPPED -> "Tracking stopped"
        TrackingState.PAUSED -> when (camera.trackingFailureReason) {
            TrackingFailureReason.NONE -> "Waiting for tracking"
            TrackingFailureReason.BAD_STATE -> "Tracking reset"
            TrackingFailureReason.INSUFFICIENT_LIGHT -> "Too dark"
            TrackingFailureReason.EXCESSIVE_MOTION -> "Moving too fast"
            TrackingFailureReason.INSUFFICIENT_FEATURES -> "Not enough texture"
            TrackingFailureReason.CAMERA_UNAVAILABLE -> "Camera unavailable"
            else -> "Tracking paused"
        }
        else -> "Waiting for tracking"
    }

    private fun mapException(error: Exception): ArState = when (error) {
        is UnavailableDeviceNotCompatibleException ->
            ArState.NotSupported("Device does not support ARCore")
        is UnavailableArcoreNotInstalledException,
        is UnavailableApkTooOldException,
        is UnavailableUserDeclinedInstallationException,
        -> ArState.NeedsInstall
        is UnavailableSdkTooOldException ->
            ArState.Failed("App ARCore library is too old")
        is UnavailableException ->
            ArState.Failed(shortReason("ARCore unavailable", error))
        is CameraNotAvailableException ->
            ArState.Failed("Camera is in use or unavailable")
        is SecurityException ->
            ArState.Failed("Camera permission not granted")
        is MissingGlContextException ->
            ArState.Failed("OpenGL context missing")
        is TextureNotSetException ->
            ArState.Failed("Camera texture not set")
        is SessionNotPausedException ->
            ArState.Failed("ARCore session state error")
        is FatalException ->
            ArState.Failed(shortReason("ARCore internal error", error))
        else -> ArState.Failed(shortReason("ARCore error", error))
    }

    private fun hasCameraPermission(): Boolean =
        ContextCompat.checkSelfPermission(appContext, Manifest.permission.CAMERA) ==
            PackageManager.PERMISSION_GRANTED

    private fun sleepInterruptible(run: WorkerRun, delayMs: Long) {
        if (delayMs <= 0L || run.stopRequested.get()) return
        try {
            run.stopLatch.await(delayMs, TimeUnit.MILLISECONDS)
        } catch (_: InterruptedException) {
            Thread.currentThread().interrupt()
        }
    }

    private fun noteFps(window: ArrayDeque<Long>, nowMs: Long) {
        window.addLast(nowMs)
        while (window.size > FPS_WINDOW) window.removeFirst()
    }

    private fun currentFps(window: ArrayDeque<Long>): Float {
        if (window.size < 2) return 0f
        val span = window.last() - window.first()
        if (span <= 0L) return 0f
        return (window.size - 1) * 1000f / span
    }

    private fun shortReason(prefix: String, error: Throwable): String {
        val msg = error.message?.trim()?.take(MAX_REASON_CHARS)
        return if (msg.isNullOrEmpty()) prefix else "$prefix: $msg"
    }

    private class WorkerRun {
        val stopRequested = AtomicBoolean(false)
        val stopTimedOut = AtomicBoolean(false)
        val stopLatch = CountDownLatch(1)
        lateinit var thread: Thread
    }

    private class CopiedImage(
        val width: Int,
        val height: Int,
        val imageTimestampNs: Long,
        val yBuffer: ByteBuffer,
    )

    /** Owns the offscreen EGL 1x1 pbuffer context and external OES camera texture on the worker thread. */
    private class OffscreenEgl {
        private var display: EGLDisplay = EGL14.EGL_NO_DISPLAY
        private var eglContext: EGLContext = EGL14.EGL_NO_CONTEXT
        private var surface: EGLSurface = EGL14.EGL_NO_SURFACE
        private var initialized = false
        var textureId: Int = 0
            private set

        fun initialize() {
            display = EGL14.eglGetDisplay(EGL14.EGL_DEFAULT_DISPLAY)
            if (display == EGL14.EGL_NO_DISPLAY) {
                throw IllegalStateException("EGL display unavailable")
            }
            val version = IntArray(2)
            if (!EGL14.eglInitialize(display, version, 0, version, 1)) {
                throw IllegalStateException("EGL init failed (0x${Integer.toHexString(EGL14.eglGetError())})")
            }
            initialized = true

            val configAttribs = intArrayOf(
                EGL14.EGL_RENDERABLE_TYPE, EGL14.EGL_OPENGL_ES2_BIT,
                EGL14.EGL_SURFACE_TYPE, EGL14.EGL_PBUFFER_BIT,
                EGL14.EGL_RED_SIZE, 8,
                EGL14.EGL_GREEN_SIZE, 8,
                EGL14.EGL_BLUE_SIZE, 8,
                EGL14.EGL_ALPHA_SIZE, 8,
                EGL14.EGL_NONE,
            )
            val configs = arrayOfNulls<EGLConfig>(1)
            val numConfigs = IntArray(1)
            if (!EGL14.eglChooseConfig(display, configAttribs, 0, configs, 0, 1, numConfigs, 0) ||
                numConfigs[0] <= 0
            ) {
                throw IllegalStateException("EGL config unavailable")
            }
            val config = configs[0] ?: throw IllegalStateException("EGL config unavailable")

            val contextAttribs = intArrayOf(
                EGL14.EGL_CONTEXT_CLIENT_VERSION, 2,
                EGL14.EGL_NONE,
            )
            eglContext = EGL14.eglCreateContext(display, config, EGL14.EGL_NO_CONTEXT, contextAttribs, 0)
            if (eglContext == EGL14.EGL_NO_CONTEXT) {
                throw IllegalStateException("EGL context failed (0x${Integer.toHexString(EGL14.eglGetError())})")
            }

            val surfaceAttribs = intArrayOf(
                EGL14.EGL_WIDTH, PBUFFER_SIZE_PX,
                EGL14.EGL_HEIGHT, PBUFFER_SIZE_PX,
                EGL14.EGL_NONE,
            )
            surface = EGL14.eglCreatePbufferSurface(display, config, surfaceAttribs, 0)
            if (surface == EGL14.EGL_NO_SURFACE) {
                throw IllegalStateException("EGL pbuffer failed (0x${Integer.toHexString(EGL14.eglGetError())})")
            }

            if (!EGL14.eglMakeCurrent(display, surface, surface, eglContext)) {
                throw IllegalStateException("EGL makeCurrent failed (0x${Integer.toHexString(EGL14.eglGetError())})")
            }

            val textures = IntArray(1)
            GLES20.glGenTextures(1, textures, 0)
            val id = textures[0]
            if (id == 0) {
                throw IllegalStateException("GL camera texture allocation failed")
            }
            GLES20.glBindTexture(GLES11Ext.GL_TEXTURE_EXTERNAL_OES, id)
            GLES20.glTexParameteri(GLES11Ext.GL_TEXTURE_EXTERNAL_OES, GLES20.GL_TEXTURE_WRAP_S, GLES20.GL_CLAMP_TO_EDGE)
            GLES20.glTexParameteri(GLES11Ext.GL_TEXTURE_EXTERNAL_OES, GLES20.GL_TEXTURE_WRAP_T, GLES20.GL_CLAMP_TO_EDGE)
            GLES20.glTexParameteri(GLES11Ext.GL_TEXTURE_EXTERNAL_OES, GLES20.GL_TEXTURE_MIN_FILTER, GLES20.GL_NEAREST)
            GLES20.glTexParameteri(GLES11Ext.GL_TEXTURE_EXTERNAL_OES, GLES20.GL_TEXTURE_MAG_FILTER, GLES20.GL_NEAREST)
            GLES20.glBindTexture(GLES11Ext.GL_TEXTURE_EXTERNAL_OES, 0)
            textureId = id
        }

        fun release() {
            if (textureId != 0 && display != EGL14.EGL_NO_DISPLAY && eglContext != EGL14.EGL_NO_CONTEXT) {
                try {
                    GLES20.glDeleteTextures(1, intArrayOf(textureId), 0)
                } catch (_: Exception) {
                }
                textureId = 0
            }
            if (display != EGL14.EGL_NO_DISPLAY) {
                try {
                    EGL14.eglMakeCurrent(display, EGL14.EGL_NO_SURFACE, EGL14.EGL_NO_SURFACE, EGL14.EGL_NO_CONTEXT)
                } catch (_: Exception) {
                }
                if (surface != EGL14.EGL_NO_SURFACE) {
                    try {
                        EGL14.eglDestroySurface(display, surface)
                    } catch (_: Exception) {
                    }
                    surface = EGL14.EGL_NO_SURFACE
                }
                if (eglContext != EGL14.EGL_NO_CONTEXT) {
                    try {
                        EGL14.eglDestroyContext(display, eglContext)
                    } catch (_: Exception) {
                    }
                    eglContext = EGL14.EGL_NO_CONTEXT
                }
                if (initialized) {
                    try {
                        EGL14.eglTerminate(display)
                    } catch (_: Exception) {
                    }
                    initialized = false
                }
                display = EGL14.EGL_NO_DISPLAY
            }
            try {
                EGL14.eglReleaseThread()
            } catch (_: Exception) {
            }
        }
    }

    private companion object {
        const val USUAL_SENSOR_TURN_DEG = 90
        const val SIDEWAYS_DEG = 90
        const val WORKER_THREAD_NAME = "AndroPiArCore"
        const val DEFAULT_INTERVAL_MS = 83L
        const val AVAILABILITY_TIMEOUT_MS = 5_000L
        const val AVAILABILITY_POLL_MS = 200L
        const val STOP_TIMEOUT_MS = 2_000L
        const val UPDATE_POLL_MS = 16L
        const val STATE_EMIT_INTERVAL_MS = 500L
        const val NS_PER_MS = 1_000_000L
        const val PBUFFER_SIZE_PX = 1
        const val Y_BUFFER_POOL_SIZE = 3
        const val TARGET_IMAGE_WIDTH = 640
        const val TARGET_IMAGE_HEIGHT = 480
        const val TARGET_FPS = 30
        const val SMALL_IMAGE_PENALTY = 1_000_000_000L
        const val FPS_WINDOW = 8
        const val MAX_REASON_CHARS = 80
    }
}
