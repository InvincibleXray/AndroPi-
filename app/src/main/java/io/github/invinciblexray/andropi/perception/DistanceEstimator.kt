package io.github.invinciblexray.andropi.perception

import io.github.invinciblexray.andropi.core.ImuReading
import io.github.invinciblexray.andropi.core.NormalizedRect
import io.github.invinciblexray.andropi.core.PerceptionObjectType
import io.github.invinciblexray.andropi.core.Units
import io.github.invinciblexray.andropi.core.model.CameraGeometry
import kotlin.math.abs
import kotlin.math.atan
import kotlin.math.tan

/**
 * Monocular Visual Distance Estimator.
 *
 * NOTE: This produces an ESTIMATED distance derived from ground-plane declination of the
 * bounding-box bottom edge (primary) and object prior dimensions (fallback only). It is
 * NEVER a physical RF radar / laser measurement and must be labeled as an estimate across
 * the system. Its metric scale is only as good as the configured camera height
 * ([CameraGeometry.isCalibrated]).
 *
 * Ground-plane model: the object stands on a flat floor; the bottom edge of its box is the
 * floor contact point. With the camera at height `h` and a total downward declination
 * `θ = atan(yNorm · tan(VFOV/2)) + pitch`, the floor distance is `d = h / tan(θ)`.
 * For a low rover camera (0.10–0.25 m) this is far more reliable than the size priors,
 * which are mine-site values (person 1.7 m, vehicle 2.4 m …) that do not fit indoor
 * objects such as chairs, boxes or shoes.
 */
object DistanceEstimator {

    // Assumed real-world physical heights in meters (mine-site priors; fallback only)
    private const val HEIGHT_PERSON_M = 1.70f
    private const val HEIGHT_VEHICLE_M = 2.40f
    private const val HEIGHT_LARGE_OBJECT_M = 3.20f
    private const val HEIGHT_ROAD_OBSTRUCTION_M = 0.65f
    private const val HEIGHT_GENERIC_OBSTACLE_M = 0.90f

    /**
     * Lower clamp. Was 0.5 m, which hid objects closer than 0.5 m from the semantic safety
     * gate on a small rover (stop distances are ~0.3–0.7 m). 0.10 m keeps near objects near.
     */
    const val MIN_DISTANCE_M = 0.10f
    const val MAX_DISTANCE_M = 40.0f

    /** Minimum total declination (~1.7°) for the ground-plane estimate to be usable. */
    private const val MIN_GROUND_DECLINATION_RAD = 0.03f

    /** Box bottom at/after this normalised y is treated as cut off by the frame edge. */
    private const val TRUNCATED_BOTTOM_NORM = 0.98f

    /**
     * Estimates range in meters from a camera-detected bounding box and the configured
     * camera geometry.
     *
     * @param geometry Camera mount geometry from settings (height, VFOV, static mount pitch).
     * @param imuPitchDeg Dynamic pitch from the IMU relative to the calibrated mount pose
     *   (positive = nose down). This overload adds [CameraGeometry.mountPitchDeg] itself, so
     *   pass only the IMU part. ([effectiveCameraPitchDeg] returns the TOTAL pitch and is meant
     *   for the cameraVfovDeg/mountHeightM overload, e.g. via the tracker.)
     */
    fun estimateDistanceM(
        boundingBox: NormalizedRect,
        type: PerceptionObjectType,
        geometry: CameraGeometry,
        imuPitchDeg: Float = 0.0f,
    ): Float = estimateDistanceM(
        boundingBox = boundingBox,
        type = type,
        cameraVfovDeg = geometry.vfovDeg,
        mountHeightM = geometry.heightM,
        imuPitchDeg = geometry.mountPitchDeg + imuPitchDeg,
    )

    /**
     * Estimates range in meters from a camera-detected bounding box and device context.
     *
     * @param boundingBox Normalized bounding box in range [0.0, 1.0]
     * @param type Detected object class
     * @param cameraVfovDeg Camera vertical field of view in degrees
     * @param mountHeightM Camera height above ground in meters. The legacy default 0.95 m is
     *   kept only so old call sites compile; the app passes the configured height.
     * @param imuPitchDeg TOTAL camera pitch in degrees (positive = looking down)
     * @return Estimated distance in meters, clamped to [MIN_DISTANCE_M, MAX_DISTANCE_M]
     */
    fun estimateDistanceM(
        boundingBox: NormalizedRect,
        type: PerceptionObjectType,
        cameraVfovDeg: Float = 52.0f,
        mountHeightM: Float = 0.95f,
        imuPitchDeg: Float = 0.0f,
    ): Float {
        val distFromSize = sizePriorDistanceM(boundingBox, type, cameraVfovDeg)
        val bottomY = boundingBox.bottom.coerceIn(0.0f, 1.0f)
        val distFromGround = groundPlaneDistanceM(bottomY, cameraVfovDeg, mountHeightM, imuPitchDeg)

        val sizeValid = distFromSize.isFinite() && distFromSize > 0f
        val estimate = when {
            distFromGround != null && bottomY >= TRUNCATED_BOTTOM_NORM -> {
                // The floor contact point is below the frame: the true distance is at most the
                // frame-bottom ground distance. Take the nearer (more conservative) value.
                if (sizeValid) minOf(distFromGround, distFromSize) else distFromGround
            }
            // Valid declination: the ground-plane geometry is the primary estimate. The size
            // prior is NOT blended in (it is a mine-site guess and would bias indoor objects).
            distFromGround != null -> distFromGround
            // Box bottom at/above the horizon: no floor geometry; fall back to size prior.
            sizeValid -> distFromSize
            else -> MAX_DISTANCE_M
        }

        return Units.round2(estimate.coerceIn(MIN_DISTANCE_M, MAX_DISTANCE_M))
    }

    /**
     * Pure ground-plane distance for a floor point seen at normalised image row [bottomNorm]
     * (0 = top, 1 = bottom). Returns null if the ray does not hit the floor in front of the
     * camera (declination too small / above horizon) or inputs are invalid.
     */
    fun groundPlaneDistanceM(
        bottomNorm: Float,
        cameraVfovDeg: Float,
        mountHeightM: Float,
        pitchDeg: Float,
    ): Float? {
        if (!mountHeightM.isFinite() || mountHeightM <= 0f) return null
        if (!cameraVfovDeg.isFinite() || cameraVfovDeg <= 1f) return null
        val tanHalfVfov = tan(((cameraVfovDeg * 0.5f) * Units.DEG_TO_RAD).toDouble())
        val normYFromCenter = (bottomNorm.coerceIn(0f, 1f) - 0.5f) * 2.0f // > 0 is below the optical axis
        val opticalDeclinationRad = atan(normYFromCenter * tanHalfVfov).toFloat()
        val totalDeclinationRad = opticalDeclinationRad + pitchDeg * Units.DEG_TO_RAD
        if (!totalDeclinationRad.isFinite() || totalDeclinationRad <= MIN_GROUND_DECLINATION_RAD) return null
        if (totalDeclinationRad >= (Math.PI / 2.0).toFloat()) return MIN_DISTANCE_M
        val d = (mountHeightM / tan(totalDeclinationRad.toDouble())).toFloat()
        return if (d.isFinite() && d > 0f) d else null
    }

    /**
     * Combines the static mount pitch from settings with the IMU pitch.
     *
     * - IMU level calibrated (`pitchOffsetDeg != 0`): IMU pitch is relative to the mount pose,
     *   so the total is `mountPitchDeg + imuPitch`.
     * - IMU level NOT calibrated: the IMU pitch is the absolute gravity tilt of the camera axis
     *   (0° = phone upright, camera horizontal) and already contains the mount tilt; adding
     *   [mountPitchDeg] would double count it. This matches the pre-settings behaviour.
     * - No IMU: only the mount pitch is known.
     */
    fun effectiveCameraPitchDeg(mountPitchDeg: Float, imu: ImuReading?): Float {
        if (imu == null || !imu.isAvailable) return mountPitchDeg
        val pitch = imu.pitchDeg
        if (!pitch.isFinite()) return mountPitchDeg
        val levelCalibrated = abs(imu.pitchOffsetDeg) > 0.01f
        return if (levelCalibrated) mountPitchDeg + pitch else pitch
    }

    /** How far down the camera really looks at this moment: settings, phone sensor and what the floor taught. */
    fun cameraPitchDeg(geometry: CameraGeometry, imu: ImuReading?): Float =
        effectiveCameraPitchDeg(geometry.mountPitchDeg, imu) + geometry.tiltTrimDeg

    private fun sizePriorDistanceM(
        boundingBox: NormalizedRect,
        type: PerceptionObjectType,
        cameraVfovDeg: Float,
    ): Float {
        val normHeight = boundingBox.height.coerceIn(0.01f, 1.0f)
        val tanHalfVfov = tan(((cameraVfovDeg * 0.5f) * Units.DEG_TO_RAD).toDouble())
        val assumedRealHeight = when (type) {
            PerceptionObjectType.PERSON -> HEIGHT_PERSON_M
            PerceptionObjectType.VEHICLE -> HEIGHT_VEHICLE_M
            PerceptionObjectType.LARGE_OBJECT -> HEIGHT_LARGE_OBJECT_M
            PerceptionObjectType.ROAD_OBSTRUCTION -> HEIGHT_ROAD_OBSTRUCTION_M
            PerceptionObjectType.OBSTACLE -> HEIGHT_GENERIC_OBSTACLE_M
        }
        return (assumedRealHeight / (normHeight * 2.0 * tanHalfVfov)).toFloat()
    }
}
