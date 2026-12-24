package io.github.invinciblexray.andropi.localization

import io.github.invinciblexray.andropi.rust.NativeBrain
import io.github.invinciblexray.andropi.core.model.CameraGeometry
import io.github.invinciblexray.andropi.vision.FlowVector
import io.github.invinciblexray.andropi.vision.GeometryTrustLevel
import io.github.invinciblexray.andropi.vision.ImuRotationCompensator
import io.github.invinciblexray.andropi.vision.MotionState
import io.github.invinciblexray.andropi.vision.RansacResult
import io.github.invinciblexray.andropi.vision.RobustFoeEstimator
import kotlin.math.abs
import kotlin.math.atan
import kotlin.math.max
import kotlin.math.tan

/**
 * One frame-to-frame ground-plane odometry measurement.
 */
data class GroundPlaneOdometryResult(
    /** Measured forward displacement of the camera along the floor, metres (+ = forward). */
    val forwardDisplacementM: Float,
    /** Ground points that agreed with the robust median. */
    val inlierCount: Int,
    /** Ground points that passed the below-horizon / range tests. */
    val groundPointCount: Int,
    /** Robust spread (scaled MAD) of the agreeing per-point displacements, metres. */
    val spreadM: Float,
    /** Measurement quality in [0, 1]. Does NOT include the uncalibrated-geometry penalty. */
    val confidence: Float,
    /** True when the [CameraGeometry] used was operator-calibrated. */
    val isGeometryCalibrated: Boolean,
    /** What single floor points said, for [TiltLearner]. */
    val floorSteps: List<TiltLearner.FloorStep> = emptyList(),
)

/**
 * Metric forward odometry from optical flow of floor points (monocular, no depth sensor).
 *
 * For a pinhole camera at height h above a flat floor, pitched down by θ (no roll), a floor
 * point imaged at row y has declination δ = θ + atan((y - cy) / fy) below the horizon and lies
 * at horizontal forward distance Z = h / tan(δ) (independent of x). Tracking the same point in two
 * frames gives Z_prev - Z_curr = forward camera displacement. A robust median over many points
 * rejects features that are not on the floor (walls, boxes, moving objects).
 *
 * Assumptions (documented, not verified on hardware):
 * - The analysed image is upright, as the rest of the vision pipeline already assumes:
 *   x grows to the right, y grows downwards, principal point at the image centre.
 * - The flow vectors are already rotation-compensated (gyro). Without compensation, pitch
 *   wobble looks like forward motion, so the confidence is reduced.
 * - The floor is flat and the camera has negligible roll.
 * - IMU pitch is the mount-calibrated dynamic tilt (positive = camera looking further down,
 *   same sign as [CameraGeometry.mountPitchDeg]). Values larger than
 *   [MAX_IMU_PITCH_CORRECTION_DEG] are treated as "not calibrated" and ignored.
 *
 * This is a measurement: if it cannot be made, callers must treat translation as unknown,
 * never substitute a nominal speed.
 */
object GroundPlaneOdometry {
    const val MIN_DECLINATION_DEG = 5.0f
    const val MAX_DECLINATION_DEG = 85.0f
    const val MAX_GROUND_RANGE_M = 6.0f
    const val MIN_GROUND_POINTS = 6
    const val MAX_PLAUSIBLE_SPEED_MPS = 1.5f
    const val MAX_IMU_PITCH_CORRECTION_DEG = 45.0f
    const val UNCOMPENSATED_CONFIDENCE_SCALE = 0.6f

    private const val MIN_FLOOR_GROUP = 4
    private const val COMMON_WITHIN = 0.15f
    private const val COMMON_TIMES = 5
    private const val MOST_BAD = 6
    private const val COMMON_SPAN = 1.6
    private const val MAD_TO_SIGMA = 1.4826f
    private const val MIN_SIGMA_M = 0.003f
    private const val OUTLIER_SIGMAS = 3.0f
    private const val MIN_INLIER_FRACTION = 0.5f
    private const val MAX_RELATIVE_SPREAD = 0.5f
    private const val ABSOLUTE_SPREAD_FLOOR_M = 0.01f
    private const val FULL_CONFIDENCE_POINTS = 15.0f

    /**
     * Returns the measured forward displacement for one frame pair, or null when the
     * measurement is not possible / not trustworthy (too few floor points, disagreement,
     * implausible speed).
     */
    fun estimate(
        vectors: List<FlowVector>,
        geometry: CameraGeometry,
        imuPitchDeg: Float?,
        imageWidth: Int,
        imageHeight: Int,
        dtSec: Float,
        isRotationCompensated: Boolean,
    ): GroundPlaneOdometryResult? {
        if (imageWidth <= 0 || imageHeight <= 0) return null
        if (!(geometry.heightM > 0f) || !(dtSec > 0f)) return null
        if (vectors.size < MIN_GROUND_POINTS) return null

        val fy = geometry.focalPxY(imageHeight)
        if (!fy.isFinite() || fy <= 0f) return null
        val cy = imageHeight / 2.0f

        val pitchCorrectionDeg = if (imuPitchDeg != null && imuPitchDeg.isFinite() &&
            abs(imuPitchDeg) <= MAX_IMU_PITCH_CORRECTION_DEG
        ) imuPitchDeg else 0.0f
        val valid = vectors.filter { it.isValid }
        val rows = FloatArray(valid.size * 2) { i -> valid[i / 2].let { if (i % 2 == 0) it.prevY else it.currY } }
        NativeBrain.floorStep(rows, geometry.mountPitchDeg + pitchCorrectionDeg, fy, cy, geometry.heightM, dtSec, isRotationCompensated)?.let { r ->
            if (r.isEmpty()) return null
            return GroundPlaneOdometryResult(
                forwardDisplacementM = r[0].toFloat(),
                inlierCount = r[1].toInt(),
                groundPointCount = r[2].toInt(),
                spreadM = r[3].toFloat(),
                confidence = r[4].toFloat(),
                isGeometryCalibrated = geometry.isCalibrated,
                floorSteps = List((r.size - 5) / 2) { TiltLearner.FloorStep(r[5 + 2 * it], r[6 + 2 * it]) },
            )
        }

        val basePitchRad = Math.toRadians((geometry.mountPitchDeg + pitchCorrectionDeg).toDouble())
        val minDeclRad = Math.toRadians(MIN_DECLINATION_DEG.toDouble())
        val maxDeclRad = Math.toRadians(MAX_DECLINATION_DEG.toDouble())
        val heightM = geometry.heightM.toDouble()

        val displacements = ArrayList<Float>(vectors.size)
        val angles = ArrayList<Double>(vectors.size)
        for (v in vectors) {
            if (!v.isValid) continue
            val declPrev = basePitchRad + atan(((v.prevY - cy) / fy).toDouble())
            val declCurr = basePitchRad + atan(((v.currY - cy) / fy).toDouble())
            // Only points clearly below the horizon can be floor points.
            if (declPrev < minDeclRad || declCurr < minDeclRad) continue
            if (declPrev > maxDeclRad || declCurr > maxDeclRad) continue
            val zPrev = heightM / tan(declPrev)
            val zCurr = heightM / tan(declCurr)
            if (zPrev > MAX_GROUND_RANGE_M || zCurr > MAX_GROUND_RANGE_M) continue
            val d = (zPrev - zCurr).toFloat()
            if (d.isFinite()) {
                displacements.add(d)
                angles.add((declPrev + declCurr) / 2)
            }
        }
        if (displacements.size < MIN_GROUND_POINTS) return null

        val floor = lowestAgreement(displacements, angles.map { heightM / tan(it) })
        if (floor != null) {
            val step = median(floor)
            // Larger steps are explained (points above the floor); smaller ones are not.
            val explained = displacements.count { abs(it) >= abs(step) * 0.8f && it * step > 0f }
            val share = explained.toFloat() / displacements.size
            if (floor.size < MIN_GROUND_POINTS || share < MIN_INLIER_FRACTION) return null
            if (abs(step) / dtSec > MAX_PLAUSIBLE_SPEED_MPS) return null
            return GroundPlaneOdometryResult(
                forwardDisplacementM = step,
                inlierCount = floor.size,
                groundPointCount = displacements.size,
                spreadM = MAD_TO_SIGMA * median(floor.map { abs(it - step) }),
                confidence = share * (floor.size / FULL_CONFIDENCE_POINTS).coerceIn(0.4f, 1.0f) *
                    (if (isRotationCompensated) 1.0f else UNCOMPENSATED_CONFIDENCE_SCALE),
                isGeometryCalibrated = geometry.isCalibrated,
            )
        }

        val firstMedian = median(displacements)
        val mad = median(displacements.map { abs(it - firstMedian) })
        val sigma = (MAD_TO_SIGMA * mad).coerceAtLeast(MIN_SIGMA_M)
        val inliers = displacements.filter { abs(it - firstMedian) <= OUTLIER_SIGMAS * sigma }
        if (inliers.size < MIN_GROUND_POINTS) return null
        val inlierFraction = inliers.size.toFloat() / displacements.size
        if (inlierFraction < MIN_INLIER_FRACTION) return null

        val estimateM = median(inliers)
        val spreadM = MAD_TO_SIGMA * median(inliers.map { abs(it - estimateM) })
        // Agreement test: floor points must agree on one forward step.
        if (spreadM > max(MAX_RELATIVE_SPREAD * abs(estimateM), ABSOLUTE_SPREAD_FLOOR_M)) return null

        val speedMps = abs(estimateM) / dtSec
        if (!speedMps.isFinite() || speedMps > MAX_PLAUSIBLE_SPEED_MPS) return null

        val countFactor = (inliers.size / FULL_CONFIDENCE_POINTS).coerceIn(0.4f, 1.0f)
        val relativeSpread = (spreadM / max(abs(estimateM), ABSOLUTE_SPREAD_FLOOR_M)).coerceIn(0.0f, 1.0f)
        val agreementFactor = 1.0f - 0.5f * relativeSpread
        val compensationFactor = if (isRotationCompensated) 1.0f else UNCOMPENSATED_CONFIDENCE_SCALE
        val confidence = (inlierFraction * countFactor * agreementFactor * compensationFactor).coerceIn(0.0f, 1.0f)

        // Wider than the agreement above: with a wrong tilt the far points make another step.
        val floorSteps = displacements.indices.filter { displacements[it] / estimateM in 0.5f..2f }
            .map { TiltLearner.FloorStep(angles[it], displacements[it].toDouble()) }
        return GroundPlaneOdometryResult(
            floorSteps = floorSteps,
            forwardDisplacementM = estimateM,
            inlierCount = inliers.size,
            groundPointCount = displacements.size,
            spreadM = spreadM,
            confidence = confidence,
            isGeometryCalibrated = geometry.isCalibrated,
        )
    }

    /**
     * A point above the floor (a box in front of the rover) always shows a LARGER step than the
     * floor: it is nearer than the floor seen at the same picture row. So when some points agree
     * closely on a step clearly below the common one, those are the floor and the rest is an
     * obstacle. Returns them (too few to measure with: the caller gives up instead of believing
     * the obstacle), or null when there is no such group.
     * [ranges]: how far away each point is if it lies on the floor.
     */
    private fun lowestAgreement(steps: List<Float>, ranges: List<Double>): List<Float>? {
        val common = median(steps)
        val sorted = steps.indices.filter { steps[it] * common > 0f && abs(steps[it]) >= MIN_SIGMA_M }.sortedBy { abs(steps[it]) }
        for (i in sorted.indices) {
            val lowest = abs(steps[sorted[i]])
            if (lowest > 0.7f * abs(common)) return null
            val limit = lowest * 1.2f + 0.0015f
            val group = sorted.drop(i).takeWhile { abs(steps[it]) <= limit }
            val said = group.map { steps[it] }
            if (group.size >= MIN_FLOOR_GROUP && abs(median(said)) <= 0.7f * abs(common)) {
                // Without those few there may still be true floor before a low thing.
                if (isCommonFloor(steps, ranges, common, group)) continue
                return said
            }
        }
        return null
    }

    /**
     * Whether the [common] step is the floor all the same, and [low] only a few badly followed points. At creep speed
     * one step is 8 mm, and four such points far away are soon found: then the whole floor passed for things standing
     * before the rover. Points of an upright front agree within [COMMON_WITHIN] only over 1.35 times the distance,
     * the floor does from near to far. What lies flat on the floor has true floor before it, nearer than itself.
     */
    private fun isCommonFloor(steps: List<Float>, ranges: List<Double>, common: Float, low: List<Int>): Boolean {
        val agreeing = steps.indices.filter { abs(steps[it] - common) <= COMMON_WITHIN * abs(common) }.map { ranges[it] }.sorted()
        if (low.size > MOST_BAD || agreeing.size < COMMON_TIMES * low.size) return false
        val near = agreeing[agreeing.size / 10]
        return agreeing[agreeing.size - 1 - agreeing.size / 10] >= COMMON_SPAN * near && low.count { ranges[it] < near } < 2
    }

    private fun median(values: List<Float>): Float {
        if (values.isEmpty()) return 0.0f
        val sorted = values.sorted()
        val mid = sorted.size / 2
        return if (sorted.size % 2 == 0) (sorted[mid - 1] + sorted[mid]) / 2.0f else sorted[mid]
    }
}

/**
 * Derives frame-to-frame body-relative visual displacement and rotation from
 * RANSAC consensus inliers and rotation-compensated flow.
 *
 * Translation is only reported when it is MEASURED by [GroundPlaneOdometry] (requires a
 * [CameraGeometry]). Otherwise translation is unknown: deltaX = deltaY = 0 with
 * translationConfidence = 0 and [MonocularScaleState.SCALE_UNKNOWN]. There is no nominal
 * crawl speed and no assumed ground distance (safety rule: predicted motion is not measured).
 * Rotation (yaw) is still estimated from the horizontal consensus flow.
 */
class VisualMotionEstimator(
    private val focalLengthScale: Float = 0.85f,
    private val minInliersForMotion: Int = 3,
    /** Translation confidence multiplier while the camera height is not operator-calibrated. */
    private val uncalibratedTranslationConfidenceScale: Float = 0.35f,
) {

    private val bridge = StepBridge()

    /** Watches while driving straight whether the assumed camera tilt fits what the floor does. */
    val tiltLearner = TiltLearner()

    /** Last ground-plane measurement (null when none could be made for the last frame). */
    @Volatile
    var lastGroundPlaneResult: GroundPlaneOdometryResult? = null
        private set

    /** Last measured forward speed in m/s (+ forward), or null when not measured. */
    @Volatile
    var lastMeasuredForwardSpeedMps: Float? = null
        private set

    /**
     * Estimates frame-to-frame relative motion in rover body coordinates.
     *
     * @param cameraGeometry mount geometry; null = unknown → translation not measured.
     * @param imuPitchDeg fresh, mount-calibrated IMU pitch (null when unavailable).
     * @param isRotationCompensated true when [compensatedFlow] had gyro compensation applied.
     */
    @Suppress("UNUSED_PARAMETER")
    fun estimate(
        ransacResult: RansacResult,
        foe: RobustFoeEstimator.FoeResult,
        compensatedFlow: ImuRotationCompensator.CompensatedFlow,
        motionState: MotionState,
        geometryTrust: GeometryTrustLevel,
        imageWidth: Int,
        imageHeight: Int,
        dtSec: Float,
        timestampNs: Long,
        cameraGeometry: CameraGeometry? = null,
        imuPitchDeg: Float? = null,
        isRotationCompensated: Boolean = false,
    ): VisualRelativeMotion {
        val inliers = ransacResult.inliers
        if (inliers.size < minInliersForMotion || motionState == MotionState.VISUAL_TRACKING_LOST || motionState == MotionState.UNKNOWN) {
            lastGroundPlaneResult = null
            lastMeasuredForwardSpeedMps = null
            bridge.reset()
            return VisualRelativeMotion(
                timestampNs = timestampNs,
                deltaXM = 0f,
                deltaYM = 0f,
                deltaYawRad = 0f,
                translationConfidence = 0f,
                rotationConfidence = 0f,
                overallConfidence = 0f,
                scaleState = MonocularScaleState.SCALE_UNKNOWN,
                isValid = false,
            )
        }

        val fx = (imageWidth * focalLengthScale).coerceAtLeast(100f)
        val boundedDt = dtSec.coerceIn(0.02f, 0.5f)

        // 1. Visual delta yaw: negative horizontal displacement divided by focal length
        val deltaYawRad = (ransacResult.consensusDx / fx).coerceIn(-0.5f, 0.5f)

        // 2. Ground-plane odometry (the only source of metric translation).
        //    UNTRUSTED scene geometry → do not attempt (scale unknown).
        val ground = if (cameraGeometry != null && geometryTrust != GeometryTrustLevel.UNTRUSTED) {
            GroundPlaneOdometry.estimate(
                vectors = compensatedFlow.compensatedVectors,
                geometry = cameraGeometry,
                imuPitchDeg = imuPitchDeg,
                imageWidth = imageWidth,
                imageHeight = imageHeight,
                dtSec = boundedDt,
                isRotationCompensated = isRotationCompensated,
            )
        } else null
        lastGroundPlaneResult = ground
        // Taking the rocking out takes most of a wrong tilt out as well; the pipeline reports those pictures itself.
        if (ground != null && motionState == MotionState.FORWARD_TRANSLATION && isRotationCompensated && !compensatedFlow.isShakeTakenOut) tiltLearner.add(ground.floorSteps)
        lastMeasuredForwardSpeedMps = ground?.let { it.forwardDisplacementM / boundedDt }

        val groundScaleState = when {
            ground == null -> MonocularScaleState.SCALE_UNKNOWN
            ground.isGeometryCalibrated && geometryTrust == GeometryTrustLevel.TRUSTED -> MonocularScaleState.SCALE_ESTIMATED
            else -> MonocularScaleState.SCALE_UNRELIABLE
        }

        // 3. Translational displacement
        var deltaX = 0.0f
        // Lateral displacement is not measured by ground-plane odometry → 0 (unknown, not invented).
        val deltaY = 0.0f
        var transConf = 0.0f
        var scaleState = MonocularScaleState.SCALE_UNKNOWN

        // "Stationary" is held for a few pictures after the rover sets off. A step that was measured
        // on the floor counts all the same: at every start it was lost, and things ahead seemed further off.
        val measuredSetOff = ground != null && Math.abs(ground.forwardDisplacementM) > DIRECTION_EPS_M
        if (motionState == MotionState.STATIONARY && !measuredSetOff) {
            // Vision classified the scene as static (no flow): zero displacement is observed,
            // independent of metric scale.
            deltaX = 0f
            bridge.standing(ground?.forwardDisplacementM ?: 0f, boundedDt)
            transConf = 0.90f
            scaleState = groundScaleState
        } else if (ground != null) {
            deltaX = ground.forwardDisplacementM + bridge.measured(ground.forwardDisplacementM, boundedDt)
            val calibrationFactor = if (ground.isGeometryCalibrated) 1.0f else uncalibratedTranslationConfidenceScale
            val trustFactor = if (geometryTrust == GeometryTrustLevel.TRUSTED) 1.0f else 0.6f
            val directionConflict =
                (motionState == MotionState.FORWARD_TRANSLATION && deltaX < -DIRECTION_EPS_M) ||
                    (motionState == MotionState.BACKWARD_TRANSLATION && deltaX > DIRECTION_EPS_M)
            val directionFactor = if (directionConflict) 0.5f else 1.0f
            transConf = (ground.confidence * calibrationFactor * trustFactor * directionFactor).coerceIn(0.0f, 1.0f)
            scaleState = groundScaleState
        } else {
            // Translation could not be measured: unknown, NOT a nominal crawl.
            deltaX = 0f
            bridge.notMeasured(boundedDt)
            transConf = 0f
            scaleState = MonocularScaleState.SCALE_UNKNOWN
        }

        val rotConf = (ransacResult.inlierRatio * compensatedFlow.confidenceMultiplier).coerceIn(0.1f, 1.0f)
        val overallConf = (transConf * 0.5f + rotConf * 0.5f).coerceIn(0.0f, 1.0f)

        return VisualRelativeMotion(
            timestampNs = timestampNs,
            deltaXM = deltaX,
            deltaYM = deltaY,
            deltaYawRad = deltaYawRad,
            translationConfidence = transConf,
            rotationConfidence = rotConf,
            overallConfidence = overallConf,
            scaleState = scaleState,
            isValid = true,
        )
    }

    private companion object {
        const val DIRECTION_EPS_M = 0.005f
    }
}
