package io.github.invinciblexray.andropi.perception

import io.github.invinciblexray.andropi.core.ImuReading
import io.github.invinciblexray.andropi.core.NormalizedRect
import io.github.invinciblexray.andropi.core.PerceptionObjectType
import io.github.invinciblexray.andropi.core.model.CameraGeometry
import org.junit.Assert.assertEquals
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Test
import kotlin.math.abs
import kotlin.math.atan
import kotlin.math.tan

/**
 * F3: distance estimation from the configured (low) camera geometry instead of the old
 * hardcoded 0.95 m mount height.
 */
class DistanceEstimatorGeometryTest {

    /** Normalised image row where a floor point at [distanceM] appears. */
    private fun bottomRowFor(distanceM: Double, heightM: Double, vfovDeg: Double, pitchDeg: Double = 0.0): Float {
        val totalDecl = atan(heightM / distanceM)
        val opticalDecl = totalDecl - Math.toRadians(pitchDeg)
        val normY = tan(opticalDecl) / tan(Math.toRadians(vfovDeg / 2.0))
        return (0.5 + normY / 2.0).toFloat()
    }

    private fun boxWithBottom(bottom: Float, height: Float = 0.10f) =
        NormalizedRect(left = 0.45f, top = (bottom - height).coerceAtLeast(0f), right = 0.55f, bottom = bottom)

    private fun assertWithinPercent(expected: Float, actual: Float, percent: Float) {
        val err = abs(actual - expected) / expected
        assertTrue("expected $expected ±${percent * 100}% but was $actual (err=${err * 100}%)", err <= percent)
    }

    @Test
    fun lowCamera_15cm_groundPlane_isWithin10PercentOfGeometricTruth() {
        val h = 0.15
        val vfov = 52.0
        for (truth in listOf(0.4, 0.6, 1.0, 1.5)) {
            val bottom = bottomRowFor(truth, h, vfov)
            // PERSON size prior (1.7 m) would say ~17 m for this small box; ground plane must win.
            val est = DistanceEstimator.estimateDistanceM(
                boundingBox = boxWithBottom(bottom),
                type = PerceptionObjectType.PERSON,
                cameraVfovDeg = vfov.toFloat(),
                mountHeightM = h.toFloat(),
                imuPitchDeg = 0f,
            )
            assertWithinPercent(truth.toFloat(), est, 0.10f)
        }
    }

    @Test
    fun geometryOverload_addsMountPitch_andMatchesTruth() {
        val geometry = CameraGeometry(
            heightM = 0.15f,
            mountPitchDeg = 10f,
            hfovDeg = 68f,
            vfovDeg = 52f,
            isCalibrated = true,
        )
        val truth = 0.5
        val bottom = bottomRowFor(truth, 0.15, 52.0, pitchDeg = 10.0)
        val est = DistanceEstimator.estimateDistanceM(
            boundingBox = boxWithBottom(bottom),
            type = PerceptionObjectType.OBSTACLE,
            geometry = geometry,
            imuPitchDeg = 0f,
        )
        assertWithinPercent(truth.toFloat(), est, 0.10f)
    }

    @Test
    fun oldHardcodedHeight_wouldOverestimate_lowCameraDistanceSeveralTimes() {
        // Documents the F3 bug: same pixel row, 0.95 m assumed instead of real 0.15 m.
        val bottom = bottomRowFor(1.0, 0.15, 52.0)
        val wrong = DistanceEstimator.estimateDistanceM(boxWithBottom(bottom), PerceptionObjectType.OBSTACLE, 52f, 0.95f, 0f)
        val right = DistanceEstimator.estimateDistanceM(boxWithBottom(bottom), PerceptionObjectType.OBSTACLE, 52f, 0.15f, 0f)
        assertTrue("0.95 m mount must read much farther ($wrong vs $right)", wrong > 4f * right)
    }

    @Test
    fun legacyDefaultSignature_stillCompilesAndReturnsClampedEstimate() {
        val box = NormalizedRect(0.2f, 0.2f, 0.4f, 0.5f)
        val est = DistanceEstimator.estimateDistanceM(box, PerceptionObjectType.PERSON)
        assertTrue(est in DistanceEstimator.MIN_DISTANCE_M..DistanceEstimator.MAX_DISTANCE_M)
        // Positional form used by ByteTracker
        val est2 = DistanceEstimator.estimateDistanceM(box, PerceptionObjectType.PERSON, 52f, 0.95f, 0f)
        assertTrue(est2 in DistanceEstimator.MIN_DISTANCE_M..DistanceEstimator.MAX_DISTANCE_M)
    }

    @Test
    fun boxBottomAboveHorizon_fallsBackToSizePrior() {
        assertNull(DistanceEstimator.groundPlaneDistanceM(0.45f, 52f, 0.15f, 0f))
        val box = NormalizedRect(0.4f, 0.25f, 0.6f, 0.45f) // height 0.2, bottom above centre
        val est = DistanceEstimator.estimateDistanceM(box, PerceptionObjectType.OBSTACLE, 52f, 0.15f, 0f)
        val expectedSize = (0.90 / (0.2 * 2.0 * tan(Math.toRadians(26.0)))).toFloat()
        assertEquals(expectedSize, est, 0.02f)
    }

    @Test
    fun truncatedBox_atFrameBottom_takesTheNearerEstimate() {
        // Big person filling the frame bottom: ground row says ~0.31 m, size prior would be farther.
        val box = NormalizedRect(0.3f, 0.1f, 0.7f, 1.0f)
        val est = DistanceEstimator.estimateDistanceM(box, PerceptionObjectType.PERSON, 52f, 0.15f, 0f)
        val groundAtBottom = DistanceEstimator.groundPlaneDistanceM(1.0f, 52f, 0.15f, 0f)!!
        assertTrue(est <= groundAtBottom + 0.01f)
    }

    @Test
    fun nearObjects_areNotClampedTo50cmAnymore() {
        // 10 cm camera height: a floor point 0.25 m ahead is visible at row ~0.91.
        val bottom = bottomRowFor(0.25, 0.10, 52.0)
        assertTrue(bottom < 0.98f)
        val est = DistanceEstimator.estimateDistanceM(boxWithBottom(bottom), PerceptionObjectType.OBSTACLE, 52f, 0.10f, 0f)
        assertTrue("0.25 m object must stay well below 0.5 m (was $est)", est < 0.35f)
    }

    @Test
    fun effectivePitch_usesMountPitchOnlyAfterImuLevelCalibration() {
        // No IMU → mount pitch only
        assertEquals(8f, DistanceEstimator.effectiveCameraPitchDeg(8f, null), 1e-4f)
        // IMU not level-calibrated (offset 0) → absolute IMU pitch, mount pitch NOT added
        val raw = ImuReading(pitchDeg = 7f, pitchOffsetDeg = 0f, isAvailable = true)
        assertEquals(7f, DistanceEstimator.effectiveCameraPitchDeg(8f, raw), 1e-4f)
        // IMU calibrated at the mount pose → mount pitch + dynamic IMU pitch
        val calibrated = ImuReading(pitchDeg = 1.5f, pitchOffsetDeg = 8f, isAvailable = true)
        assertEquals(9.5f, DistanceEstimator.effectiveCameraPitchDeg(8f, calibrated), 1e-4f)
        // IMU unavailable → mount pitch
        val unavailable = ImuReading(pitchDeg = 30f, isAvailable = false)
        assertEquals(8f, DistanceEstimator.effectiveCameraPitchDeg(8f, unavailable), 1e-4f)
    }
}
