package io.github.invinciblexray.andropi.localization

import io.github.invinciblexray.andropi.perception.DistanceEstimator
import io.github.invinciblexray.andropi.core.ImuReading
import io.github.invinciblexray.andropi.core.model.CameraFrame
import io.github.invinciblexray.andropi.core.model.CameraGeometry
import io.github.invinciblexray.andropi.core.model.CommandedMotion
import io.github.invinciblexray.andropi.core.model.RobotPose
import io.github.invinciblexray.andropi.mapping.Keyframe
import io.github.invinciblexray.andropi.vision.GeometryTrustLevel
import io.github.invinciblexray.andropi.vision.ImuRotationCompensator
import io.github.invinciblexray.andropi.vision.MotionState
import io.github.invinciblexray.andropi.vision.RansacResult
import io.github.invinciblexray.andropi.vision.RobustFoeEstimator
import kotlinx.coroutines.flow.MutableStateFlow
import kotlinx.coroutines.flow.StateFlow
import kotlinx.coroutines.flow.asStateFlow

/**
 * Concrete visual-inertial localizer implementing [LocalizationProvider].
 * Integrates visual motion estimation, complementary IMU yaw fusion,
 * landmark maintenance, and tracking quality state transitions.
 */
class VisualInertialLocalizer(
    val motionEstimator: VisualMotionEstimator = VisualMotionEstimator(),
    val filter: PoseComplementaryFilter = PoseComplementaryFilter(),
    val landmarkManager: LandmarkManager = LandmarkManager(),
    val relocalizer: LocalRelocalizer = LocalRelocalizer(),
) : LocalizationProvider {

    private val _localPoseFlow = MutableStateFlow(LocalPose.ORIGIN)
    val localPoseFlow: StateFlow<LocalPose> = _localPoseFlow.asStateFlow()

    private val _currentPose = MutableStateFlow(
        RobotPose(
            xM = 0.0f,
            yM = 0.0f,
            zM = 0.0f,
            yawDeg = 0.0f,
            confidence = 1.0f,
            frameId = "odom",
            timestampNs = System.nanoTime(),
        )
    )
    override val currentPose: StateFlow<RobotPose> = _currentPose.asStateFlow()

    /**
     * Last forward speed (m/s, + forward) MEASURED by ground-plane odometry, or null when the
     * last frame gave no metric measurement (no/invalid camera geometry, too few floor points,
     * tracking lost). Never derived from commanded motion.
     */
    val lastMeasuredForwardSpeedMps: Float?
        get() = motionEstimator.lastMeasuredForwardSpeedMps

    /**
     * Ingests vision results, IMU reading, and optional frame buffer to update rover pose.
     */
    fun update(
        ransacResult: RansacResult,
        foe: RobustFoeEstimator.FoeResult,
        compensatedFlow: ImuRotationCompensator.CompensatedFlow,
        motionState: MotionState,
        geometryTrust: GeometryTrustLevel,
        imageWidth: Int,
        imageHeight: Int,
        dtSec: Float,
        timestampNs: Long,
        imuReading: ImuReading?,
        isFreshImu: Boolean,
        frame: CameraFrame? = null,
        keyframes: List<Keyframe> = emptyList(),
        /** Camera mount geometry; null = unknown → translation is not measured. */
        cameraGeometry: CameraGeometry? = null,
        /** Last command sent to the ESP32 (context for ZUPT only), null = unknown. */
        commandedMotion: CommandedMotion? = null,
        /** Wall clock (System.currentTimeMillis()) used to age [commandedMotion]. */
        nowMs: Long = System.currentTimeMillis(),
        /** Turn since the previous picture from all gyro samples (rad, left positive), null = unknown. */
        gyroTurnRad: Float? = null,
    ): LocalPose {
        var currentLocal = _localPoseFlow.value

        // 1. Check for relocalization if tracking was lost
        if (currentLocal.trackingState == TrackingQuality.LOST && keyframes.isNotEmpty()) {
            val relocalResult = relocalizer.attemptRelocalization(
                currentPose = currentLocal,
                visibleLandmarks = landmarkManager.activeLandmarks,
                keyframes = keyframes,
            )
            if (relocalResult.isSuccess && relocalResult.targetPose != null) {
                currentLocal = relocalResult.targetPose
            }
        }

        // 2. Derive frame-to-frame body relative visual motion
        val hasFreshImu = isFreshImu && imuReading != null && imuReading.isAvailable
        val visualMotion = motionEstimator.estimate(
            ransacResult = ransacResult,
            foe = foe,
            compensatedFlow = compensatedFlow,
            motionState = motionState,
            geometryTrust = geometryTrust,
            imageWidth = imageWidth,
            imageHeight = imageHeight,
            dtSec = dtSec,
            timestampNs = timestampNs,
            cameraGeometry = cameraGeometry,
            // Pitch correction relative to the mount tilt, same rule as DistanceEstimator
            // (un-levelled IMU pitch is absolute and already contains the mount tilt).
            imuPitchDeg = if (hasFreshImu && cameraGeometry != null) {
                DistanceEstimator.effectiveCameraPitchDeg(cameraGeometry.mountPitchDeg, imuReading) - cameraGeometry.mountPitchDeg
            } else null,
            isRotationCompensated = hasFreshImu,
        )

        // 3. Complementary visual-inertial fusion
        val newPose = filter.update(
            prevPose = currentLocal,
            visualMotion = visualMotion,
            imu = imuReading,
            isFreshImu = isFreshImu,
            dtSec = dtSec,
            timestampNs = timestampNs,
            commandedMotion = commandedMotion,
            nowMs = nowMs,
            gyroTurnRad = gyroTurnRad,
        )

        // 4. Update visual landmark tracking
        if (newPose.trackingState != TrackingQuality.LOST) {
            landmarkManager.update(
                inliers = ransacResult.inliers,
                currentPose = newPose,
                frame = frame,
                timestampNs = timestampNs,
            )
        }

        // 5. Update state flows
        _localPoseFlow.value = newPose
        _currentPose.value = RobotPose(
            xM = newPose.xM,
            yM = newPose.yM,
            zM = 0.0f,
            yawDeg = newPose.yawDeg,
            confidence = newPose.confidence,
            frameId = "odom",
            timestampNs = timestampNs,
        )

        return newPose
    }

    override fun resetOrigin() {
        _localPoseFlow.value = LocalPose.ORIGIN
        _currentPose.value = RobotPose(
            xM = 0.0f,
            yM = 0.0f,
            zM = 0.0f,
            yawDeg = 0.0f,
            confidence = 1.0f,
            frameId = "odom",
            timestampNs = System.nanoTime(),
        )
        landmarkManager.clear()
    }
}

