package io.github.invinciblexray.andropi.localization

import io.github.invinciblexray.andropi.core.ImuReading
import io.github.invinciblexray.andropi.core.model.CommandedMotion
import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Before
import org.junit.Test
import kotlin.math.abs

class PoseComplementaryFilterTest {

    private lateinit var filter: PoseComplementaryFilter

    @Before
    fun setUp() {
        filter = PoseComplementaryFilter(
            alphaVisualYaw = 0.08f,
            maxStepTranslationM = 0.35f,
            maxStepRotationDeg = 30.0f,
            zuptAccelThresholdMps2 = 0.15f,
            zuptGyroThresholdDps = 2.0f,
        )
    }

    @Test
    fun originInitialization_startsAtZeroWithFullConfidence() {
        val origin = LocalPose.ORIGIN
        assertEquals(0.0f, origin.xM, 0.001f)
        assertEquals(0.0f, origin.yM, 0.001f)
        assertEquals(0.0f, origin.yawDeg, 0.001f)
        assertEquals(1.0f, origin.confidence, 0.001f)
        assertEquals(TrackingQuality.INITIALIZING, origin.trackingState)
    }

    @Test
    fun pureGyroYawIntegration_whenVisionInvalid() {
        val imu = ImuReading(
            isAvailable = true,
            yawRateDps = 20.0f, // 20 deg/sec
            timestampNs = 1_000_000_000L,
        )
        val visualMotion = VisualRelativeMotion.ZERO // invalid vision

        val pose = filter.update(
            prevPose = LocalPose.ORIGIN,
            visualMotion = visualMotion,
            imu = imu,
            isFreshImu = true,
            dtSec = 0.1f, // expected turn = 2.0 deg
            timestampNs = 1_000_000_000L,
        )

        assertEquals(2.0f, pose.yawDeg, 0.1f)
        assertEquals(0.0f, pose.xM, 0.001f)
        assertEquals(0.0f, pose.yM, 0.001f)
        assertEquals(TrackingQuality.DEGRADED, pose.trackingState)
    }

    @Test
    fun pureVisualYawIntegration_whenImuUnavailable() {
        val visualMotion = VisualRelativeMotion(
            timestampNs = 1000L,
            deltaXM = 0.10f,
            deltaYM = 0.0f,
            deltaYawRad = Math.toRadians(5.0).toFloat(), // 5 degrees CCW
            translationConfidence = 0.8f,
            rotationConfidence = 0.8f,
            overallConfidence = 0.8f,
            scaleState = MonocularScaleState.SCALE_ESTIMATED,
            isValid = true,
        )

        val pose = filter.update(
            prevPose = LocalPose.ORIGIN,
            visualMotion = visualMotion,
            imu = null,
            isFreshImu = false,
            dtSec = 0.1f,
            timestampNs = 1000L,
        )

        assertEquals(5.0f, pose.yawDeg, 0.1f)
        assertTrue(pose.xM > 0.0f)
        assertTrue(pose.confidence < 0.90f) // Degraded due to missing IMU
    }

    @Test
    fun fusedYaw_combinesGyroAndVisualYaw() {
        // Gyro reports 10.0 deg (dt=0.1s, rate=100 dps)
        val imu = ImuReading(
            isAvailable = true,
            yawRateDps = 100.0f,
            timestampNs = 1000L,
        )
        // Vision reports 5.0 deg
        val visualMotion = VisualRelativeMotion(
            timestampNs = 1000L,
            deltaXM = 0.05f,
            deltaYM = 0.0f,
            deltaYawRad = Math.toRadians(5.0).toFloat(),
            translationConfidence = 0.9f,
            rotationConfidence = 0.9f,
            overallConfidence = 0.9f,
            scaleState = MonocularScaleState.SCALE_ESTIMATED,
            isValid = true,
        )

        val pose = filter.update(
            prevPose = LocalPose.ORIGIN,
            visualMotion = visualMotion,
            imu = imu,
            isFreshImu = true,
            dtSec = 0.1f,
            timestampNs = 1000L,
        )

        // Expected = (1 - 0.08) * 10.0 + 0.08 * 5.0 = 9.2 + 0.4 = 9.6 deg
        assertEquals(9.6f, pose.yawDeg, 0.2f)
        assertEquals(TrackingQuality.TRACKING, pose.trackingState)
    }

    // F2 safety fix: a quiet IMU alone no longer triggers ZUPT (constant-velocity driving also has
    // a quiet IMU). This test now additionally supplies a settled stop command (sent 1 s ago), which
    // is the new precondition for zeroing translation. The asserted outcome is unchanged.
    @Test
    fun zupt_stationaryDetection_haltsDrift() {
        val quietImu = ImuReading(
            isAvailable = true,
            yawRateDps = 0.2f, // below 2.0 dps
            axG = 0.005f, // below 0.15 m/s2
            ayG = 0.005f,
            timestampNs = 1000L,
        )
        // Visual motion with small noisy drift
        val visualMotion = VisualRelativeMotion(
            timestampNs = 1000L,
            deltaXM = 0.02f,
            deltaYM = 0.01f,
            deltaYawRad = 0.001f,
            translationConfidence = 0.4f,
            rotationConfidence = 0.4f,
            overallConfidence = 0.4f,
            scaleState = MonocularScaleState.SCALE_UNKNOWN,
            isValid = true,
        )

        val nowMs = 10_000L
        val pose = filter.update(
            prevPose = LocalPose.ORIGIN,
            visualMotion = visualMotion,
            imu = quietImu,
            isFreshImu = true,
            dtSec = 0.1f,
            timestampNs = 1000L,
            commandedMotion = stopCommand(sentAtMs = nowMs - 1_000L),
            nowMs = nowMs,
        )

        // ZUPT clamps translation to strictly zero
        assertEquals(0.0f, pose.xM, 0.0001f)
        assertEquals(0.0f, pose.yM, 0.0001f)
    }

    @Test
    fun poseJumpProtection_clampsLinearDisplacement() {
        val wildJump = VisualRelativeMotion(
            timestampNs = 1000L,
            deltaXM = 2.50f, // impossible 2.5m in 0.1s!
            deltaYM = 0.0f,
            deltaYawRad = 0.0f,
            translationConfidence = 0.8f,
            rotationConfidence = 0.8f,
            overallConfidence = 0.8f,
            scaleState = MonocularScaleState.SCALE_ESTIMATED,
            isValid = true,
        )

        val pose = filter.update(
            prevPose = LocalPose.ORIGIN,
            visualMotion = wildJump,
            imu = null,
            isFreshImu = false,
            dtSec = 0.1f,
            timestampNs = 1000L,
        )

        // Clamped to maxStepTranslationM = 0.35m
        assertEquals(0.35f, pose.xM, 0.01f)
        assertEquals(TrackingQuality.DEGRADED, pose.trackingState)
        assertTrue(pose.confidence < 0.60f)
    }

    @Test
    fun poseJumpProtection_clampsAngularDisplacement() {
        val imu = ImuReading(
            isAvailable = true,
            yawRateDps = 720.0f, // 720 dps = 72 deg in 0.1s
            timestampNs = 1000L,
        )
        val motion = VisualRelativeMotion.ZERO

        val pose = filter.update(
            prevPose = LocalPose.ORIGIN,
            visualMotion = motion,
            imu = imu,
            isFreshImu = true,
            dtSec = 0.1f,
            timestampNs = 1000L,
        )

        // Clamped to maxStepRotationDeg = 30.0 deg
        assertEquals(30.0f, abs(pose.yawDeg), 0.1f)
    }

    // ---------------------------------------------------------------------------------------
    // F2: ZUPT only with a settled stop command + agreeing evidence
    // ---------------------------------------------------------------------------------------

    private fun stopCommand(sentAtMs: Long) = CommandedMotion(
        linearMps = 0.0f,
        angularRadS = 0.0f,
        emergencyStop = false,
        sentAtMs = sentAtMs,
    )

    private fun forwardCommand(sentAtMs: Long) = CommandedMotion(
        linearMps = 0.3f,
        angularRadS = 0.0f,
        emergencyStop = false,
        sentAtMs = sentAtMs,
    )

    private fun quietImu() = ImuReading(
        isAvailable = true,
        yawRateDps = 0.0f,
        axG = 0.0f,
        ayG = 0.0f,
        azG = 0.0f,
        timestampNs = 1000L,
    )

    private fun measuredForwardStep(stepM: Float) = VisualRelativeMotion(
        timestampNs = 1000L,
        deltaXM = stepM,
        deltaYM = 0.0f,
        deltaYawRad = 0.0f,
        translationConfidence = 0.8f,
        rotationConfidence = 0.9f,
        overallConfidence = 0.85f,
        scaleState = MonocularScaleState.SCALE_ESTIMATED,
        isValid = true,
    )

    @Test
    fun constantSpeedStraightDriving_quietImu_poseKeepsAdvancing() {
        // Steady 0.3 m/s straight driving: gyro ~0 and linear accel ~0 (constant velocity),
        // vision measures 0.03 m per 0.1 s frame, forward command active.
        var pose = LocalPose.ORIGIN
        var nowMs = 5_000L
        for (i in 1..10) {
            val prevX = pose.xM
            pose = filter.update(
                prevPose = pose,
                visualMotion = measuredForwardStep(0.03f),
                imu = quietImu(),
                isFreshImu = true,
                dtSec = 0.1f,
                timestampNs = i * 100_000_000L,
                commandedMotion = forwardCommand(sentAtMs = nowMs - 50L),
                nowMs = nowMs,
            )
            assertTrue("Pose x must keep increasing at step $i (was $prevX, now ${pose.xM})", pose.xM > prevX)
            nowMs += 100L
        }
        assertEquals(0.30f, pose.xM, 0.01f)
    }

    @Test
    fun stopCommandSettled_noFlow_poseStaysFixed() {
        val start = LocalPose(xM = 1.0f, yM = 0.5f, yawDeg = 0.0f, trackingState = TrackingQuality.TRACKING)
        val nowMs = 20_000L
        // Vision: tiny residual drift (2 mm) = "no significant translational flow"; no IMU at all.
        val pose = filter.update(
            prevPose = start,
            visualMotion = measuredForwardStep(0.002f),
            imu = null,
            isFreshImu = false,
            dtSec = 0.1f,
            timestampNs = 1000L,
            commandedMotion = stopCommand(sentAtMs = nowMs - 800L),
            nowMs = nowMs,
        )
        assertEquals(1.0f, pose.xM, 0.0001f)
        assertEquals(0.5f, pose.yM, 0.0001f)
    }

    @Test
    fun unknownCommand_quietImu_validVisualMotion_poseStillAdvances() {
        val pose = filter.update(
            prevPose = LocalPose.ORIGIN,
            visualMotion = measuredForwardStep(0.03f),
            imu = quietImu(),
            isFreshImu = true,
            dtSec = 0.1f,
            timestampNs = 1000L,
            commandedMotion = null,
            nowMs = 1_000L,
        )
        assertEquals(0.03f, pose.xM, 0.001f)
    }

    @Test
    fun stopJustSent_rolloutStillIntegrated() {
        // Stop sent only 100 ms ago: the rover may still be rolling, so a measured step is kept.
        val nowMs = 30_000L
        val pose = filter.update(
            prevPose = LocalPose.ORIGIN,
            visualMotion = measuredForwardStep(0.02f),
            imu = quietImu(),
            isFreshImu = true,
            dtSec = 0.1f,
            timestampNs = 1000L,
            commandedMotion = stopCommand(sentAtMs = nowMs - 100L),
            nowMs = nowMs,
        )
        assertEquals(0.02f, pose.xM, 0.001f)
    }

    private fun turn(gyroTurnDeg: Float?, rateDps: Float, forwardM: Float = 0f) = filter.update(
        prevPose = LocalPose.ORIGIN,
        visualMotion = VisualRelativeMotion.ZERO.copy(deltaXM = forwardM, deltaYawRad = 0.3f, translationConfidence = 0.9f, rotationConfidence = 1f, overallConfidence = 0.9f, isValid = true),
        imu = ImuReading(isAvailable = true, yawRateDps = rateDps, timestampNs = 1_000_000_000L),
        isFreshImu = true,
        dtSec = 0.2f,
        timestampNs = 1_000_000_000L,
        gyroTurnRad = gyroTurnDeg?.let { Math.toRadians(it.toDouble()).toFloat() },
    )

    @Test
    fun addedUpGyroTurn_isUsedAsItIs_alsoWhenTheTurnIsOverOrFast() {
        assertEquals("turn already over: rate reads zero", 12f, turn(12f, 0f).yawDeg, 0.01f)
        assertEquals("a fast pivot is not cut at 30 deg", 42f, turn(42f, 210f).yawDeg, 0.01f)
        assertEquals("impossible rate", 100f, turn(170f, 0f).yawDeg, 0.01f)
    }

    @Test
    fun drivingAnArc_movesAlongTheMiddleHeading() {
        val pose = turn(40f, 200f, forwardM = 0.1f)
        assertEquals(20.0, Math.toDegrees(kotlin.math.atan2(pose.yM, pose.xM).toDouble()), 0.1)
    }
}
