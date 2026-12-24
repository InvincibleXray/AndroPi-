package io.github.invinciblexray.andropi.localization

import io.github.invinciblexray.andropi.core.model.CameraGeometry
import io.github.invinciblexray.andropi.vision.FlowVector
import io.github.invinciblexray.andropi.vision.GeometryTrustLevel
import io.github.invinciblexray.andropi.vision.ImuRotationCompensator
import io.github.invinciblexray.andropi.vision.MotionState
import io.github.invinciblexray.andropi.vision.RansacResult
import io.github.invinciblexray.andropi.vision.RobustFoeEstimator
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Before
import org.junit.Test
import kotlin.math.atan
import kotlin.math.cos
import kotlin.math.sin
import kotlin.math.tan

class VisualMotionEstimatorTest {

    private lateinit var estimator: VisualMotionEstimator

    private fun makeFoe(x: Float, y: Float, conf: Float, div: Boolean): RobustFoeEstimator.FoeResult {
        return RobustFoeEstimator.FoeResult(x = x, y = y, isDivergent = div, confidence = conf)
    }

    private fun makeComp(vectors: List<FlowVector>, confMult: Float, rotDom: Boolean): ImuRotationCompensator.CompensatedFlow {
        return ImuRotationCompensator.CompensatedFlow(
            compensatedVectors = vectors,
            estimatedRotationalDx = 0f,
            estimatedRotationalDy = 0f,
            yawRateDps = 0f,
            pitchRateDps = 0f,
            confidenceMultiplier = confMult,
            isRotationDominant = rotDom,
        )
    }

    // F10: rover-like calibrated mount used by the ground-plane tests (15 cm high, 20 deg down).
    private val calibratedGeometry = CameraGeometry(
        heightM = 0.15f,
        mountPitchDeg = 20.0f,
        hfovDeg = 68.0f,
        vfovDeg = 52.0f,
        isCalibrated = true,
    )

    /**
     * Synthetic optical flow of floor points for a camera that moves forward by [stepM]
     * (negative = backward). Exact pinhole projection: upright image, x right, y down,
     * principal point at the centre, camera pitched down by geometry.mountPitchDeg, no roll.
     */
    private fun groundFlow(
        geometry: CameraGeometry,
        width: Int,
        height: Int,
        stepM: Float,
        count: Int = 15,
    ): List<FlowVector> {
        val fx = geometry.focalPxX(width).toDouble()
        val fy = geometry.focalPxY(height).toDouble()
        val cx = width / 2.0
        val cy = height / 2.0
        val pitch = Math.toRadians(geometry.mountPitchDeg.toDouble())
        val h = geometry.heightM.toDouble()
        fun project(forwardM: Double, lateralM: Double): Pair<Float, Float> {
            val decl = atan(h / forwardM)
            val y = cy + fy * tan(decl - pitch)
            // depth along the optical axis of a floor point
            val depth = forwardM * cos(pitch) + h * sin(pitch)
            val x = cx + fx * lateralM / depth
            return Pair(x.toFloat(), y.toFloat())
        }
        return (0 until count).map { i ->
            val zPrev = 0.40 + 0.05 * i // 0.40 m .. 1.10 m ahead
            val lateral = listOf(-0.15, 0.0, 0.15)[i % 3]
            val (px, py) = project(zPrev, lateral)
            val (qx, qy) = project(zPrev - stepM, lateral)
            FlowVector(prevX = px, prevY = py, currX = qx, currY = qy, confidence = 0.9f)
        }
    }

    @Before
    fun setUp() {
        // F10: the fabricated `nominalGroundDistanceM` constructor parameter was removed
        // (translation is now only measured via ground-plane odometry).
        estimator = VisualMotionEstimator(
            focalLengthScale = 0.85f,
            minInliersForMotion = 3,
        )
    }

    @Test
    fun stationaryMotion_producesZeroDisplacement_andHighConfidence() {
        val ransac = RansacResult(
            inliers = listOf(
                FlowVector(100f, 100f, 100.1f, 100f, confidence = 0.9f),
                FlowVector(200f, 100f, 200f, 100.1f, confidence = 0.9f),
                FlowVector(150f, 150f, 150.1f, 150.1f, confidence = 0.9f),
            ),
            outliersCount = 0,
            consensusDx = 0.05f,
            consensusDy = 0.05f,
            inlierRatio = 1.0f,
            iterationsRun = 18,
        )
        val foe = makeFoe(160f, 120f, conf = 0.8f, div = false)
        val comp = makeComp(ransac.inliers, 1.0f, false)

        val motion = estimator.estimate(
            ransacResult = ransac,
            foe = foe,
            compensatedFlow = comp,
            motionState = MotionState.STATIONARY,
            geometryTrust = GeometryTrustLevel.TRUSTED,
            imageWidth = 640,
            imageHeight = 360,
            dtSec = 0.1f,
            timestampNs = 1000L,
        )

        assertTrue(motion.isValid)
        assertEquals(0.0f, motion.deltaXM, 0.001f)
        assertEquals(0.0f, motion.deltaYM, 0.001f)
        assertTrue(motion.translationConfidence >= 0.85f)
    }

    // F10: forward translation must now be MEASURED. Previously this test fed a symmetric
    // radial expansion with no camera geometry and got deltaX > 0 from an assumed 1.8 m ground
    // distance. It now feeds forward-moving floor flow with a calibrated geometry; the
    // asserted outcome (forward translation + SCALE_ESTIMATED) is unchanged.
    /** "Stationary" is held for a few pictures: what the floor says meanwhile must not get lost. */
    private fun whileStationary(stepM: Float): VisualRelativeMotion {
        val flow = groundFlow(calibratedGeometry, 640, 480, stepM)
        return estimator.estimate(
            ransacResult = RansacResult(inliers = flow, outliersCount = 0, consensusDx = 0f, consensusDy = 1f, inlierRatio = 1f, iterationsRun = 18),
            foe = makeFoe(320f, 60f, conf = 0.8f, div = true),
            compensatedFlow = makeComp(flow, 1.0f, false),
            motionState = MotionState.STATIONARY,
            geometryTrust = GeometryTrustLevel.TRUSTED,
            imageWidth = 640,
            imageHeight = 480,
            dtSec = 0.066f,
            timestampNs = 1L,
            cameraGeometry = calibratedGeometry,
        )
    }

    @Test
    fun aMeasuredStepWhileSettingOff_isCounted() {
        assertEquals(0.012f, whileStationary(0.012f).deltaXM, 0.002f)
        assertEquals(-0.012f, whileStationary(-0.012f).deltaXM, 0.002f)
    }

    @Test
    fun aTinyStepWhileStanding_isNoise() {
        assertEquals(0f, whileStationary(0.003f).deltaXM, 0f)
    }

    @Test
    fun forwardExpansion_producesForwardTranslation_andScaleEstimated() {
        val foeX = 320f
        val foeY = 180f
        val inliers = groundFlow(calibratedGeometry, 640, 360, stepM = 0.03f)
        val ransac = RansacResult(inliers, 0, 0f, 0f, 1.0f, 18)
        val foe = makeFoe(foeX, foeY, conf = 0.9f, div = true)
        val comp = makeComp(inliers, 1.0f, false)

        val motion = estimator.estimate(
            ransacResult = ransac,
            foe = foe,
            compensatedFlow = comp,
            motionState = MotionState.FORWARD_TRANSLATION,
            geometryTrust = GeometryTrustLevel.TRUSTED,
            imageWidth = 640,
            imageHeight = 360,
            dtSec = 0.1f,
            timestampNs = 2000L,
            cameraGeometry = calibratedGeometry,
            isRotationCompensated = true,
        )

        assertTrue(motion.isValid)
        assertTrue(motion.deltaXM > 0.0f)
        assertEquals(MonocularScaleState.SCALE_ESTIMATED, motion.scaleState)
    }

    @Test
    fun pureRotation_producesVisualYaw_andLowTranslation() {
        val inliers = listOf(
            FlowVector(100f, 100f, 130f, 100f, confidence = 0.9f),
            FlowVector(200f, 100f, 230f, 100f, confidence = 0.9f),
            FlowVector(300f, 100f, 330f, 100f, confidence = 0.9f),
            FlowVector(400f, 100f, 430f, 100f, confidence = 0.9f),
        )
        val ransac = RansacResult(inliers, 0, consensusDx = 30f, consensusDy = 0f, inlierRatio = 1.0f, iterationsRun = 18)
        val foe = makeFoe(320f, 180f, conf = 0.2f, div = false)
        val comp = makeComp(inliers, 0.4f, true)

        val motion = estimator.estimate(
            ransacResult = ransac,
            foe = foe,
            compensatedFlow = comp,
            motionState = MotionState.TURNING_LEFT,
            geometryTrust = GeometryTrustLevel.DEGRADED,
            imageWidth = 640,
            imageHeight = 360,
            dtSec = 0.1f,
            timestampNs = 3000L,
        )

        assertTrue(motion.isValid)
        // Turning left moves the picture to the right, and left is positive yaw everywhere in the app.
        assertTrue(motion.deltaYawRad > 0.0f)
        assertTrue(motion.deltaXM <= 0.01f)
    }

    @Test
    fun combinedMotion_producesForwardAndTurn() {
        val inliers = (1..8).map {
            FlowVector(100f * it, 100f, 100f * it + 15f, 110f, confidence = 0.85f)
        }
        val ransac = RansacResult(inliers, 0, consensusDx = 15f, consensusDy = 10f, inlierRatio = 0.9f, iterationsRun = 18)
        val foe = makeFoe(300f, 160f, conf = 0.7f, div = true)
        val comp = makeComp(inliers, 0.8f, false)

        val motion = estimator.estimate(
            ransacResult = ransac,
            foe = foe,
            compensatedFlow = comp,
            motionState = MotionState.COMBINED_MOTION,
            geometryTrust = GeometryTrustLevel.TRUSTED,
            imageWidth = 640,
            imageHeight = 360,
            dtSec = 0.1f,
            timestampNs = 4000L,
        )

        assertTrue(motion.isValid)
        assertTrue(motion.deltaXM >= 0f)
        assertTrue(motion.deltaYawRad != 0f)
    }

    @Test
    fun insufficientInliers_producesInvalidMotion() {
        val ransac = RansacResult(
            inliers = listOf(
                FlowVector(100f, 100f, 105f, 100f, confidence = 0.5f)
            ),
            outliersCount = 10,
            consensusDx = 5f,
            consensusDy = 0f,
            inlierRatio = 0.09f,
            iterationsRun = 18,
        )
        val foe = makeFoe(0f, 0f, conf = 0f, div = false)
        val comp = makeComp(ransac.inliers, 0.1f, false)

        val motion = estimator.estimate(
            ransacResult = ransac,
            foe = foe,
            compensatedFlow = comp,
            motionState = MotionState.VISUAL_TRACKING_LOST,
            geometryTrust = GeometryTrustLevel.UNTRUSTED,
            imageWidth = 640,
            imageHeight = 360,
            dtSec = 0.1f,
            timestampNs = 5000L,
        )

        assertFalse(motion.isValid)
        assertEquals(0.0f, motion.overallConfidence, 0.001f)
        assertEquals(MonocularScaleState.SCALE_UNKNOWN, motion.scaleState)
    }

    // F10: SCALE_ESTIMATED now requires a real ground-plane measurement with calibrated geometry,
    // so the synthetic flow was changed from an arbitrary diagonal shift to floor flow and the
    // geometry is supplied. Expectations unchanged.
    @Test
    fun monocularScale_trustedGeometryProducesScaleEstimated_untrustedProducesScaleUnknown() {
        val inliers = groundFlow(calibratedGeometry, 640, 360, stepM = 0.03f)
        val ransac = RansacResult(inliers, 0, 5f, 5f, 1.0f, 18)
        val foe = makeFoe(320f, 180f, conf = 0.8f, div = true)
        val comp = makeComp(inliers, 1.0f, false)

        val trustedMotion = estimator.estimate(
            ransacResult = ransac,
            foe = foe,
            compensatedFlow = comp,
            motionState = MotionState.FORWARD_TRANSLATION,
            geometryTrust = GeometryTrustLevel.TRUSTED,
            imageWidth = 640,
            imageHeight = 360,
            dtSec = 0.1f,
            timestampNs = 6000L,
            cameraGeometry = calibratedGeometry,
            isRotationCompensated = true,
        )
        assertEquals(MonocularScaleState.SCALE_ESTIMATED, trustedMotion.scaleState)

        val untrustedMotion = estimator.estimate(
            ransacResult = ransac,
            foe = foe,
            compensatedFlow = comp,
            motionState = MotionState.FORWARD_TRANSLATION,
            geometryTrust = GeometryTrustLevel.UNTRUSTED,
            imageWidth = 640,
            imageHeight = 360,
            dtSec = 0.1f,
            timestampNs = 6000L,
            cameraGeometry = calibratedGeometry,
            isRotationCompensated = true,
        )
        assertEquals(MonocularScaleState.SCALE_UNKNOWN, untrustedMotion.scaleState)
    }

    // F10: uniform 3 px downward shift is not a ground-plane motion (it is what a pitch wobble
    // looks like) and has no metric scale. The flow is now real floor flow for a 3 cm forward
    // step with a calibrated geometry; expectations unchanged.
    @Test
    fun downwardGroundFlow_withoutFoeDivergence_producesPositiveForwardTranslation() {
        val inliers = groundFlow(calibratedGeometry, 640, 360, stepM = 0.03f)
        val ransac = RansacResult(inliers, 0, 0.0f, 3.0f, 1.0f, 18)
        // Parallel downward flow: FOE is non-divergent or off-screen
        val foe = makeFoe(320f, -100f, conf = 0.0f, div = false)
        val comp = makeComp(inliers, 1.0f, false)

        val motion = estimator.estimate(
            ransacResult = ransac,
            foe = foe,
            compensatedFlow = comp,
            motionState = MotionState.FORWARD_TRANSLATION,
            geometryTrust = GeometryTrustLevel.TRUSTED,
            imageWidth = 640,
            imageHeight = 360,
            dtSec = 0.1f,
            timestampNs = 7000L,
            cameraGeometry = calibratedGeometry,
            isRotationCompensated = true,
        )

        assertTrue(motion.isValid)
        assertTrue("deltaXM must be positive for forward downward flow", motion.deltaXM > 0.0f)
        assertTrue("translationConfidence must be positive", motion.translationConfidence >= 0.5f)
    }

    // F10: backward translation now comes from floor flow of a 3 cm backward step with a
    // calibrated geometry (previously from an assumed ground distance). Expectation unchanged.
    @Test
    fun upwardGroundFlow_producesNegativeBackwardTranslation() {
        val inliers = groundFlow(calibratedGeometry, 640, 360, stepM = -0.03f)
        val ransac = RansacResult(inliers, 0, 0.0f, -3.0f, 1.0f, 18)
        val foe = makeFoe(320f, -100f, conf = 0.0f, div = false)
        val comp = makeComp(inliers, 1.0f, false)

        val motion = estimator.estimate(
            ransacResult = ransac,
            foe = foe,
            compensatedFlow = comp,
            motionState = MotionState.BACKWARD_TRANSLATION,
            geometryTrust = GeometryTrustLevel.TRUSTED,
            imageWidth = 640,
            imageHeight = 360,
            dtSec = 0.1f,
            timestampNs = 8000L,
            cameraGeometry = calibratedGeometry,
            isRotationCompensated = true,
        )

        assertTrue(motion.isValid)
        assertTrue("deltaXM must be negative for backward motion", motion.deltaXM < 0.0f)
    }

    // ---------------------------------------------------------------------------------------
    // F10: ground-plane odometry replaces fabricated translation
    // ---------------------------------------------------------------------------------------

    @Test
    fun groundPlaneOdometry_knownGeometry_recoversForwardStepWithin15Percent() {
        val trueStepM = 0.03f
        val inliers = groundFlow(calibratedGeometry, 640, 360, stepM = trueStepM)
        val ransac = RansacResult(inliers, 0, 0f, 2f, 1.0f, 18)
        val motion = estimator.estimate(
            ransacResult = ransac,
            foe = makeFoe(320f, 180f, conf = 0.8f, div = true),
            compensatedFlow = makeComp(inliers, 1.0f, false),
            motionState = MotionState.FORWARD_TRANSLATION,
            geometryTrust = GeometryTrustLevel.TRUSTED,
            imageWidth = 640,
            imageHeight = 360,
            dtSec = 0.1f,
            timestampNs = 9000L,
            cameraGeometry = calibratedGeometry,
            isRotationCompensated = true,
        )

        assertTrue(motion.isValid)
        assertEquals(trueStepM, motion.deltaXM, trueStepM * 0.15f)
        assertEquals(0.0f, motion.deltaYM, 0.0001f)
        assertTrue(motion.translationConfidence > 0.5f)
        assertEquals(MonocularScaleState.SCALE_ESTIMATED, motion.scaleState)
        val speed = estimator.lastMeasuredForwardSpeedMps
        assertTrue("Measured speed must be exposed", speed != null)
        assertEquals(0.30f, speed!!, 0.30f * 0.15f)
    }

    @Test
    fun groundPlaneOdometry_directFunction_recoversStepForTallerMount() {
        val geometry = CameraGeometry(
            heightM = 0.25f,
            mountPitchDeg = 25.0f,
            hfovDeg = 68.0f,
            vfovDeg = 52.0f,
            isCalibrated = true,
        )
        val inliers = groundFlow(geometry, 640, 360, stepM = 0.05f)
        val result = GroundPlaneOdometry.estimate(
            vectors = inliers,
            geometry = geometry,
            imuPitchDeg = null,
            imageWidth = 640,
            imageHeight = 360,
            dtSec = 0.1f,
            isRotationCompensated = true,
        )
        assertTrue("Ground-plane odometry must succeed on floor flow", result != null)
        assertEquals(0.05f, result!!.forwardDisplacementM, 0.05f * 0.15f)
        assertTrue(result.inlierCount >= GroundPlaneOdometry.MIN_GROUND_POINTS)
    }

    @Test
    fun noGroundPoints_producesZeroTranslationAndZeroConfidence_noFabricatedCrawl() {
        // All features well above the horizon (ceiling / far wall): no floor points.
        val inliers = (1..12).map {
            FlowVector(40f * it, 20f, 40f * it + 2f, 18f, confidence = 0.9f)
        }
        val ransac = RansacResult(inliers, 0, 2f, -2f, 1.0f, 18)
        val motion = estimator.estimate(
            ransacResult = ransac,
            foe = makeFoe(320f, 180f, conf = 0.8f, div = true),
            compensatedFlow = makeComp(inliers, 1.0f, false),
            motionState = MotionState.FORWARD_TRANSLATION,
            geometryTrust = GeometryTrustLevel.TRUSTED,
            imageWidth = 640,
            imageHeight = 360,
            dtSec = 0.1f,
            timestampNs = 10_000L,
            cameraGeometry = calibratedGeometry,
            isRotationCompensated = true,
        )

        assertTrue("Rotation is still usable, so the motion stays valid", motion.isValid)
        assertEquals(0.0f, motion.deltaXM, 0.0f)
        assertEquals(0.0f, motion.deltaYM, 0.0f)
        assertEquals(0.0f, motion.translationConfidence, 0.0f)
        assertEquals(MonocularScaleState.SCALE_UNKNOWN, motion.scaleState)
        assertEquals(null, estimator.lastMeasuredForwardSpeedMps)
    }

    @Test
    fun noCameraGeometry_forwardState_producesNoTranslation() {
        // Same floor flow, but the geometry is unknown → no metric scale → nothing invented.
        val inliers = groundFlow(calibratedGeometry, 640, 360, stepM = 0.03f)
        val ransac = RansacResult(inliers, 0, 0f, 2f, 1.0f, 18)
        val motion = estimator.estimate(
            ransacResult = ransac,
            foe = makeFoe(320f, 180f, conf = 0.9f, div = true),
            compensatedFlow = makeComp(inliers, 1.0f, false),
            motionState = MotionState.FORWARD_TRANSLATION,
            geometryTrust = GeometryTrustLevel.TRUSTED,
            imageWidth = 640,
            imageHeight = 360,
            dtSec = 0.1f,
            timestampNs = 11_000L,
        )
        assertEquals(0.0f, motion.deltaXM, 0.0f)
        assertEquals(0.0f, motion.translationConfidence, 0.0f)
        assertEquals(MonocularScaleState.SCALE_UNKNOWN, motion.scaleState)
    }

    @Test
    fun turningWithoutGroundMeasurement_hasNoFabricatedForwardStep() {
        val inliers = (1..8).map { FlowVector(60f * it, 60f, 60f * it + 20f, 60f, confidence = 0.9f) }
        val ransac = RansacResult(inliers, 0, consensusDx = 20f, consensusDy = 0f, inlierRatio = 1.0f, iterationsRun = 18)
        val motion = estimator.estimate(
            ransacResult = ransac,
            foe = makeFoe(320f, 180f, conf = 0.1f, div = false),
            compensatedFlow = makeComp(inliers, 0.5f, false),
            motionState = MotionState.TURNING_RIGHT,
            geometryTrust = GeometryTrustLevel.TRUSTED,
            imageWidth = 640,
            imageHeight = 360,
            dtSec = 0.1f,
            timestampNs = 12_000L,
        )
        assertTrue(motion.isValid)
        assertEquals(0.0f, motion.deltaXM, 0.0f)
        assertTrue(motion.deltaYawRad != 0.0f)
    }

    @Test
    fun uncalibratedGeometry_stillMeasuresButWithClearlyLowerConfidence() {
        val uncalibrated = calibratedGeometry.copy(isCalibrated = false)
        val inliers = groundFlow(uncalibrated, 640, 360, stepM = 0.03f)
        val ransac = RansacResult(inliers, 0, 0f, 2f, 1.0f, 18)
        fun estimateWith(geometry: CameraGeometry) = estimator.estimate(
            ransacResult = ransac,
            foe = makeFoe(320f, 180f, conf = 0.9f, div = true),
            compensatedFlow = makeComp(inliers, 1.0f, false),
            motionState = MotionState.FORWARD_TRANSLATION,
            geometryTrust = GeometryTrustLevel.TRUSTED,
            imageWidth = 640,
            imageHeight = 360,
            dtSec = 0.1f,
            timestampNs = 13_000L,
            cameraGeometry = geometry,
            isRotationCompensated = true,
        )
        val calibratedMotion = estimateWith(calibratedGeometry)
        val uncalibratedMotion = estimateWith(uncalibrated)

        assertEquals(calibratedMotion.deltaXM, uncalibratedMotion.deltaXM, 0.0001f)
        assertTrue(uncalibratedMotion.translationConfidence < calibratedMotion.translationConfidence * 0.5f)
        assertEquals(MonocularScaleState.SCALE_UNRELIABLE, uncalibratedMotion.scaleState)
    }

    /** Points on the front of a box [distanceM] ahead, below the camera but above the floor. */
    private fun boxFlow(g: CameraGeometry, distanceM: Double, stepM: Double, count: Int) = (0 until count).map { i ->
        val below = g.heightM * (0.45 + 0.02 * i) // metres below the camera
        val fy = g.focalPxY(480)
        val y0 = 240 + fy * (below / distanceM).toFloat()
        val y1 = 240 + fy * (below / (distanceM - stepM)).toFloat()
        FlowVector(prevX = 200f + 10 * i, prevY = y0, currX = 200f + 10 * i, currY = y1, confidence = 0.9f)
    }

    private fun step(vectors: List<FlowVector>, g: CameraGeometry) = GroundPlaneOdometry.estimate(
        vectors = vectors, geometry = g, imuPitchDeg = null, imageWidth = 640, imageHeight = 480, dtSec = 0.06f, isRotationCompensated = true,
    )

    @Test
    fun aBoxInFrontDoesNotDoubleTheMeasuredStep() {
        val g = CameraGeometry(heightM = 0.2f, mountPitchDeg = 0f, hfovDeg = 68f, vfovDeg = 53.69f, isCalibrated = true)
        val box = boxFlow(g, distanceM = 0.6, stepM = 0.013, count = 16)
        val seen = step(box + groundFlow(g, 640, 480, 0.013f, count = 9), g)!!
        assertEquals("the floor counts, not the box", 0.013f, seen.forwardDisplacementM, 0.001f)
        assertEquals("too little floor to measure", null, step(box + groundFlow(g, 640, 480, 0.013f, count = 4), g))
        val back = step(boxFlow(g, 0.6, -0.013, 16) + groundFlow(g, 640, 480, -0.013f, count = 9), g)!!
        assertEquals(-0.013f, back.forwardDisplacementM, 0.001f)
    }

    /** One floor point [rangeM] ahead that seems to come nearer by [stepM]. */
    private fun floorPoint(g: CameraGeometry, rangeM: Double, stepM: Double, heightM: Double = 0.0): FlowVector {
        fun row(z: Double) = 240 + g.focalPxY(480) * ((g.heightM - heightM) / z).toFloat()
        return FlowVector(prevX = 300f, prevY = row(rangeM), currX = 300f, currY = row(rangeM - stepM), confidence = 0.9f)
    }

    /** Recorded in an empty corridor: 43 points said 8 mm, 5 far ones 4 mm, and the speed was halved for a moment. */
    @Test
    fun aFewBadPointsFarAwayDoNotHalveTheSpeed() {
        val g = CameraGeometry(heightM = 0.2f, mountPitchDeg = 0f, hfovDeg = 68f, vfovDeg = 53.69f, isCalibrated = true)
        val floor = List(40) { floorPoint(g, 0.42 + it * 0.03, 0.008) }
        val bad = listOf(1.05 to 0.0043, 1.25 to 0.0039, 1.43 to 0.0037, 1.6 to 0.0049, 1.13 to 0.0054, 1.7 to 0.0045).map { floorPoint(g, it.first, it.second) }
        for (n in listOf(4, 5, 6)) assertEquals("$n bad points", 0.008f, step(floor + bad.take(n), g)!!.forwardDisplacementM, 0.0004f)
    }

    /** The top of a low flat thing also agrees from near to far, but floor is seen before it. */
    @Test
    fun aFlatThingWithFloorBeforeItIsNotTakenForTheFloor() {
        val g = CameraGeometry(heightM = 0.2f, mountPitchDeg = 0f, hfovDeg = 68f, vfovDeg = 53.69f, isCalibrated = true)
        val top = List(24) { floorPoint(g, 0.45 + it * 0.025, 0.013, heightM = 0.09) }
        val before = List(8) { floorPoint(g, 0.42 + it * 0.01, 0.013) }
        assertEquals(0.013f, step(top + before, g)!!.forwardDisplacementM, 0.001f)
    }

    private val low = CameraGeometry(heightM = 0.2f, mountPitchDeg = 0f, hfovDeg = 68f, vfovDeg = 53.69f, isCalibrated = true)

    @Test
    fun fourFarBadPointsBeforeALowPlatform_doNotHideNearFloor() {
        val top = List(24) { floorPoint(low, 0.45 + it * 0.025, 0.013, heightM = 0.09) }
        val before = List(8) { floorPoint(low, 0.42 + it * 0.01, 0.013) }
        val bad = listOf(1.05 to 0.0043, 1.25 to 0.0039, 1.43 to 0.0037, 1.6 to 0.0049)
            .map { floorPoint(low, it.first, it.second) }
        val seen = step(top + before + bad, low)!!
        assertEquals("near floor must still beat the platform", 0.013f, seen.forwardDisplacementM, 0.001f)
    }

    @Test
    fun boxWithSmallTopNoiseAndNoNearFloor_isNotTakenForFloor() {
        val box = boxFlow(low, distanceM = 0.6, stepM = 0.013, count = 16).mapIndexed { i, v ->
            when (i) {
                0 -> v.copy(currY = v.currY - 0.33f)
                6 -> v.copy(currY = v.currY + 0.02f)
                else -> v
            }
        }
        val floor = List(5) { floorPoint(low, 0.90 + it * 0.15, 0.013) }
        assertNull("five floor points are too few, must give up instead of believing the box", step(box + floor, low))
    }

    @Test
    fun lowPlatformWithFloorOnlyBehind_isNotTakenForFloor() {
        val platform = List(24) { floorPoint(low, 0.24 + it * 0.015, 0.013, heightM = 0.09) }
        val behind = List(10) { floorPoint(low, 0.65 + it * 0.10, 0.013) }
        val seen = step(platform + behind, low)!!
        assertEquals("platform top must not pass as the floor", 0.013f, seen.forwardDisplacementM, 0.001f)
    }

    @Test
    fun aFewBadPointsFarAwayWhileBackingUp_doNotHalveSpeed() {
        val floor = List(40) { floorPoint(low, 0.42 + it * 0.03, -0.008) }
        val bad = listOf(1.05 to -0.0043, 1.25 to -0.0039, 1.43 to -0.0037, 1.6 to -0.0049, 1.13 to -0.0054)
            .map { floorPoint(low, it.first, it.second) }
        assertEquals(-0.008f, step(floor + bad, low)!!.forwardDisplacementM, 0.0004f)
    }
}
