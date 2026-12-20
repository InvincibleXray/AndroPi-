package io.github.invinciblexray.andropi.nav

import io.github.invinciblexray.andropi.localization.LocalPose
import io.github.invinciblexray.andropi.localization.TrackingQuality
import io.github.invinciblexray.andropi.nav.control.DifferentialDriveController
import io.github.invinciblexray.andropi.nav.control.MotionDirection
import io.github.invinciblexray.andropi.nav.model.LocalGoal
import io.github.invinciblexray.andropi.nav.planner.PlannedPath
import io.github.invinciblexray.andropi.nav.planner.Waypoint
import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Before
import org.junit.Test

/**
 * Deterministic unit tests covering:
 * I. Heading error calculation & angle normalization
 * J. Cross-track error
 * K. Motion intent generation & differential drive kinematic wheel speeds
 * L. Speed limiting under turn curvature and caution
 */
class MotionControlAndKinematicsTest {

    private lateinit var controller: DifferentialDriveController

    @Before
    fun setUp() {
        controller = DifferentialDriveController(
            trackWidthM = 0.35f,
            maxLinearVelocityMps = 0.35f,
            maxAngularVelocityRadS = 1.20f,
            lookaheadDistanceM = 0.30f,
            headingGainKp = 1.80f,
        )
    }

    // --- I. HEADING ERROR TESTS ---
    @Test
    fun testHeadingError_NormalizesAnglesCorrectly() {
        // Angle normalization wraps into [-PI, PI]
        assertEquals(0.0f, controller.normalizeAngleRad(0.0f), 0.001f)
        assertEquals(Math.PI.toFloat(), Math.abs(controller.normalizeAngleRad(Math.PI.toFloat())), 0.001f)

        // 3PI/2 (-90 deg) should normalize to -PI/2
        val overPi = (1.5 * Math.PI).toFloat()
        assertEquals((-0.5 * Math.PI).toFloat(), controller.normalizeAngleRad(overPi), 0.001f)

        // -3PI/2 (+90 deg) should normalize to +PI/2
        val underMinusPi = (-1.5 * Math.PI).toFloat()
        assertEquals((0.5 * Math.PI).toFloat(), controller.normalizeAngleRad(underMinusPi), 0.001f)
    }

    // --- J. CROSS-TRACK ERROR TESTS ---
    @Test
    fun testCrossTrackError_CalculatesZeroOnStraightSegment() {
        val path = listOf(
            Waypoint(0.0f, 0.0f),
            Waypoint(1.0f, 0.0f),
            Waypoint(2.0f, 0.0f),
        )
        // Rover directly on path centerline at (0.5m, 0.0m)
        val poseOnCenterline = LocalPose(xM = 0.5f, yM = 0.0f, yawDeg = 0.0f)
        val error = controller.computeCrossTrackError(poseOnCenterline, path)
        assertEquals(0.0f, error, 0.001f)

        // Rover displaced laterally to the left by +0.15m at (0.5m, 0.15m)
        val poseDisplaced = LocalPose(xM = 0.5f, yM = 0.15f, yawDeg = 0.0f)
        val errorDisplaced = controller.computeCrossTrackError(poseDisplaced, path)
        assertEquals(0.15f, errorDisplaced, 0.005f)
    }

    // --- K. MOTION INTENT & DIFFERENTIAL KINEMATICS TESTS ---
    @Test
    fun testDifferentialDrive_ComputesCorrectWheelVelocities() {
        // Path straight ahead (+X)
        val path = PlannedPath(
            waypoints = listOf(
                Waypoint(0.0f, 0.0f),
                Waypoint(0.5f, 0.0f),
                Waypoint(1.5f, 0.0f),
            ),
            totalLengthM = 1.5f,
        )
        val pose = LocalPose(xM = 0.0f, yM = 0.0f, yawDeg = 0.0f, confidence = 0.95f, trackingState = TrackingQuality.TRACKING)
        val goal = LocalGoal(targetX = 1.5f, targetY = 0.0f)

        val intent = controller.computeMotion(path, pose, goal)

        assertEquals(MotionDirection.FORWARD, intent.direction)
        assertTrue("Linear velocity should be positive", intent.linearVelocityMps > 0f)
        assertEquals("Angular velocity should be ~0 on straight path", 0.0f, intent.angularVelocityRadS, 0.05f)

        // Differential wheel kinematics: V_L = V - W*B/2, V_R = V + W*B/2
        // On straight forward motion, V_L == V_R == V
        assertEquals(intent.linearVelocityMps, intent.leftWheelMps, 0.01f)
        assertEquals(intent.linearVelocityMps, intent.rightWheelMps, 0.01f)
    }

    @Test
    fun testDifferentialDrive_TurnsInPlaceOnLargeHeadingError() {
        // Path is 90 degrees to the left (+Y), but rover is pointing forward (Yaw = 0 deg)
        val path = PlannedPath(
            waypoints = listOf(
                Waypoint(0.0f, 0.0f),
                Waypoint(0.0f, 1.0f),
            ),
            totalLengthM = 1.0f,
        )
        val pose = LocalPose(xM = 0.0f, yM = 0.0f, yawDeg = 0.0f)
        val goal = LocalGoal(targetX = 0.0f, targetY = 1.0f)

        val intent = controller.computeMotion(path, pose, goal)

        // High heading error (> 35 deg): Must command turn-in-place with zero forward translation
        assertEquals(MotionDirection.TURN_LEFT, intent.direction)
        assertEquals(0.0f, intent.linearVelocityMps, 0.001f)
        assertTrue("Turn rate should be positive (CCW)", intent.angularVelocityRadS > 0f)

        // In place CCW turn: Left wheel goes backward, right wheel goes forward
        assertTrue("Left wheel should be negative in CCW turn", intent.leftWheelMps < 0f)
        assertTrue("Right wheel should be positive in CCW turn", intent.rightWheelMps > 0f)
    }

    // --- L. SPEED LIMITING & DECELERATION TESTS ---
    @Test
    fun testSpeedLimiting_ClampsVelocityUnderCautionConstraint() {
        val path = PlannedPath(
            waypoints = listOf(
                Waypoint(0.0f, 0.0f),
                Waypoint(1.0f, 0.0f),
            ),
            totalLengthM = 1.0f,
        )
        val pose = LocalPose(xM = 0.0f, yM = 0.0f, yawDeg = 0.0f)
        val goal = LocalGoal(targetX = 1.0f, targetY = 0.0f)

        val cautionSpeedLimit = 0.15f
        val intent = controller.computeMotion(path, pose, goal, speedLimitMps = cautionSpeedLimit)

        assertTrue(
            "Velocity should not exceed clamped speed limit (${intent.linearVelocityMps} <= $cautionSpeedLimit)",
            intent.linearVelocityMps <= cautionSpeedLimit + 0.001f,
        )
    }

    @Test
    fun testGoalArrival_HaltsRoverInsideTolerance() {
        val path = PlannedPath(
            waypoints = listOf(
                Waypoint(0.0f, 0.0f),
                Waypoint(1.0f, 0.0f),
            ),
            totalLengthM = 1.0f,
        )
        // Rover is within 0.10m of goal (tolerance is 0.20m)
        val poseAtGoal = LocalPose(xM = 0.95f, yM = 0.0f, yawDeg = 0.0f)
        val goal = LocalGoal(targetX = 1.0f, targetY = 0.0f, positionToleranceM = 0.20f)

        val intent = controller.computeMotion(path, poseAtGoal, goal)

        assertEquals(MotionDirection.STOP, intent.direction)
        assertEquals(0.0f, intent.linearVelocityMps, 0.001f)
        assertEquals(0.0f, intent.angularVelocityRadS, 0.001f)
        assertEquals("GOAL_REACHED", intent.source)
    }

    // --- F4. TRACK WIDTH SINGLE SOURCE ---
    @Test
    fun testDefaultTrackWidth_MatchesFirmwareDefault() {
        // Firmware ROVER_TRACK_WIDTH_M = 0.20 m does the DRIVE wheel split (overridable via CONFIG);
        // the app default must not silently disagree with it (was 0.35 m). Physical value still unmeasured.
        assertEquals(0.20f, DifferentialDriveController().trackWidthM, 1e-6f)
    }

    // --- Regression: pure pursuit must never chase a waypoint already passed ---
    @Test
    fun testLookahead_ignoresWaypointsBehindRoverOnStalePath() {
        // Path planned from the origin; rover has since driven 0.9 m along it without a re-plan.
        val path = PlannedPath(
            waypoints = (0..8).map { Waypoint(it * 0.25f, 0.0f) },
            totalLengthM = 2.0f,
        )
        val pose = LocalPose(xM = 0.9f, yM = 0.0f, yawDeg = 0.0f, trackingState = TrackingQuality.TRACKING)
        val intent = controller.computeMotion(path, pose, LocalGoal(targetX = 2.0f, targetY = 0.0f))
        // Before the fix the start waypoint (0,0) — 0.9 m BEHIND — was selected → turn in place.
        assertTrue("Must keep driving forward, got $intent", intent.linearVelocityMps > 0.05f)
        assertEquals(0.0f, intent.angularVelocityRadS, 0.05f)
    }

    @Test
    fun testLookahead_sparseTwoWaypointPath_keepsDrivingForward() {
        // Planner output simplified to start/end only; rover already 0.33 m past the start.
        val path = PlannedPath(waypoints = listOf(Waypoint(0.0f, 0.0f), Waypoint(2.0f, 0.0f)), totalLengthM = 2.0f)
        val pose = LocalPose(xM = 0.33f, yM = 0.0f, yawDeg = 0.0f, trackingState = TrackingQuality.TRACKING)
        val intent = controller.computeMotion(path, pose, LocalGoal(targetX = 2.0f, targetY = 0.0f))
        assertTrue("Must keep driving forward, got $intent", intent.linearVelocityMps > 0.05f)
        assertEquals(0.0f, intent.angularVelocityRadS, 0.05f)
    }

    @Test
    fun testCreepingWithASmallTurn_StaysAboveTheFirmwaresPivotSpeed() {
        val path = PlannedPath(waypoints = listOf(Waypoint(0.0f, 0.0f), Waypoint(1.0f, 0.0f)), totalLengthM = 1.0f)
        val goal = LocalGoal(targetX = 1.0f, targetY = 0.0f, positionToleranceM = 0.10f)
        for (yaw in listOf(5f, 34f)) {
            val intent = controller.computeMotion(path, LocalPose(xM = 0.85f, yawDeg = yaw), goal, speedLimitMps = 0.12f)
            assertTrue("v=${intent.linearVelocityMps}", intent.linearVelocityMps in 0.051f..0.12f)
        }
        val stopped = controller.computeMotion(path, LocalPose(xM = 0.85f, yawDeg = 5f), goal, speedLimitMps = 0f)
        assertEquals("a limit of zero stays zero", 0f, stopped.linearVelocityMps, 0f)
    }

    @Test
    fun wayClosedByACorner_turnsToTheNearestOpenDirection() {
        // As measured on the phone: facing along the path, a box corner 0.2 m to the right sticks into the rover's width.
        val pose = LocalPose(xM = 0.34f, yM = 0.35f, trackingState = TrackingQuality.TRACKING)
        val path = PlannedPath(listOf(Waypoint(0.25f, 0.25f), Waypoint(0.5f, 0.5f), Waypoint(1.0f, 0.5f)), 1f)
        val corner = listOf(0.65f to 0.15f, 0.75f to 0.15f)
        val controller = DifferentialDriveController()
        assertEquals("nothing in the way: already faces the path", null, controller.turnTowards(path, pose.copy(yawDeg = 13f), 0L))
        val turn = controller.turnTowards(path, pose, 0L, corner)!!
        assertTrue("away from the corner", turn.angularVelocityRadS > 0f)
        assertEquals(0f, turn.linearVelocityMps, 0f)
        val wall = (-20..20).map { 0.7f to 0.35f + it * 0.1f }
        assertEquals("closed all over: stand still", null, controller.turnTowards(path, pose, 0L, wall))
    }
}
