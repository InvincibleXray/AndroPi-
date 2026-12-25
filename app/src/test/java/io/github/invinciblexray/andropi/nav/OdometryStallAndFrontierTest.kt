package io.github.invinciblexray.andropi.nav

import io.github.invinciblexray.andropi.core.model.MotionCommand
import io.github.invinciblexray.andropi.core.model.SafetyLevel
import io.github.invinciblexray.andropi.core.model.SafetyState
import io.github.invinciblexray.andropi.esp32.transport.MockTransport
import io.github.invinciblexray.andropi.localization.LocalPose
import io.github.invinciblexray.andropi.localization.TrackingQuality
import io.github.invinciblexray.andropi.mapping.LocalSpatialMap
import io.github.invinciblexray.andropi.mapping.MapCellState
import io.github.invinciblexray.andropi.nav.arbiter.ArbitratedCommand
import io.github.invinciblexray.andropi.nav.model.GoalValidator
import io.github.invinciblexray.andropi.nav.model.LocalGoal
import io.github.invinciblexray.andropi.nav.model.NavigationWorldModel
import io.github.invinciblexray.andropi.nav.state.NavigationState
import io.github.invinciblexray.andropi.nav.transport.RoverCommandSender
import io.github.invinciblexray.andropi.vision.GeometryTrustLevel
import kotlinx.coroutines.runBlocking
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Before
import org.junit.Test

/**
 * N1 — odometry stall guard (autonomous forward with a frozen pose must stop; manual unaffected).
 * N2 — known-free subgoal creep (frontier pursuit) in the navigator.
 */
class OdometryStallAndFrontierTest {

    private lateinit var mockTransport: MockTransport
    private lateinit var sender: RoverCommandSender
    private lateinit var map: LocalSpatialMap

    @Before
    fun setUp() = runBlocking {
        mockTransport = MockTransport()
        mockTransport.open()
        sender = RoverCommandSender(mockTransport)
        map = LocalSpatialMap(gridWidth = 24, gridHeight = 24, resolutionM = 0.25f)
    }

    private fun markFree(xs: IntRange, ys: IntRange) {
        for (x in xs) for (y in ys) {
            map.cells[x][y].state = MapCellState.FREE
            map.cells[x][y].confidence = 0.95f
        }
    }

    private fun world(nowMs: Long, xM: Float = 0.0f) = NavigationWorldModel(
        pose = LocalPose(xM = xM, yM = 0.0f, yawDeg = 0.0f, trackingState = TrackingQuality.TRACKING),
        spatialMap = map,
        geometryTrust = GeometryTrustLevel.TRUSTED,
        timestampMs = nowMs,
    )

    private fun safety(nowMs: Long) = SafetyState.NOMINAL.copy(evaluatedAtMs = nowMs, telemetryTimestampMs = nowMs)

    private suspend fun AutonomousNavigator.tickAt(nowMs: Long, xM: Float = 0.0f): ArbitratedCommand =
        tick(worldModel = world(nowMs, xM), safetyState = safety(nowMs), isTransportConnected = true, nowMs = nowMs)

    @Test
    fun unclearPicture_holdsStillAndKeepsTheGoal() = runBlocking {
        markFree(10..22, 10..14)
        val navigator = AutonomousNavigator(commandSender = sender)
        val base = System.currentTimeMillis()
        val hold = { now: Long -> safety(now).copy(level = SafetyLevel.CAUTION, speedLimitMps = 0f, holdStill = true, reasons = listOf("Picture not clear")) }
        assertTrue(navigator.setGoal(LocalGoal(targetX = 2.0f, targetY = 0.0f), world(base)).isValid)
        navigator.tickAt(base)
        assertTrue(navigator.lastSafetyVerdict.value!!.safeCommand.linearVelocityMps > 0f)

        navigator.tick(world(base + 100), hold(base + 100), true, base + 100)
        val held = navigator.lastSafetyVerdict.value!!
        assertEquals(0f, held.safeCommand.linearVelocityMps, 0f)
        assertEquals(0f, held.safeCommand.angularVelocityRadS, 0f)
        assertFalse(held.safeCommand.emergencyStop)
        assertNotNull("goal stays", navigator.activeGoal.value)
        assertEquals("Picture not clear", navigator.stateMachine.snapshot.value.reason)

        navigator.tickAt(base + 200)
        assertEquals("one clear picture is not enough", 0f, navigator.lastSafetyVerdict.value!!.safeCommand.linearVelocityMps, 0f)
        for (ms in listOf(230L, 260L, 280L, 290L, 299L)) navigator.tickAt(base + ms)
        for (ms in listOf(400L, 500L)) navigator.tickAt(base + ms)
        assertTrue("drives on by itself", navigator.lastSafetyVerdict.value!!.safeCommand.linearVelocityMps > 0f)

        // A held button does not drive either, and Clear does not release an E-stop without a clear picture.
        navigator.setManualCommand(MotionCommand(linearVelocityMps = -0.3f, source = "OPERATOR_MANUAL"))
        navigator.tick(world(base + 600), hold(base + 600), true, base + 600)
        assertEquals(0f, navigator.lastSafetyVerdict.value!!.safeCommand.linearVelocityMps, 0f)
        navigator.triggerEmergencyStop()
        navigator.clearEmergencyStop()
        navigator.tick(world(base + 700), hold(base + 700), true, base + 700)
        assertEquals(NavigationState.ESTOP, navigator.stateMachine.currentState)
        navigator.tickAt(base + 800)
        assertEquals(NavigationState.IDLE, navigator.stateMachine.currentState)
    }

    @Test
    fun holdingStill_startsTheMotorPowerAfresh_likeTheStallGuard() = runBlocking {
        markFree(10..22, 10..14)
        val navigator = AutonomousNavigator(commandSender = sender, motorStart = io.github.invinciblexray.andropi.nav.control.MotorStartLearner(45, 110))
        val base = System.currentTimeMillis()
        assertTrue(navigator.setGoal(LocalGoal(targetX = 2.0f, targetY = 0.0f), world(base)).isValid)
        for (t in 0L..1_700L step 100) navigator.tickAt(base + t)
        assertTrue("went up: ${sender.driveMinPwm}", sender.driveMinPwm > 45)
        val now = base + 1_800
        navigator.tick(world(now), safety(now).copy(level = SafetyLevel.CAUTION, speedLimitMps = 0f, holdStill = true, reasons = listOf("Picture not clear")), true, now)
        assertEquals("something may hold the rover", 45, sender.driveMinPwm)
    }

    // ------------------------------------------------------------------ N1

    @Test
    fun autonomousForwardWithFrozenPose_stopsWithOdometryStalled() = runBlocking {
        markFree(10..22, 10..14)
        val navigator = AutonomousNavigator(commandSender = sender)
        val base = System.currentTimeMillis()
        assertTrue(navigator.setGoal(LocalGoal(targetX = 2.0f, targetY = 0.0f), world(base)).isValid)

        var last: ArbitratedCommand? = null
        var stalledAtMs: Long? = null
        for (k in 0..30) { // 3 s at 10 Hz, pose frozen at the origin
            val now = base + k * 100L
            last = navigator.tickAt(now)
            if (k == 0) assertTrue("Precondition: autonomous forward command", last.command.linearVelocityMps > 0.05f)
            if (stalledAtMs == null && navigator.stateMachine.snapshot.value.reason.contains(AutonomousNavigator.ODOMETRY_STALLED)) {
                stalledAtMs = now - base
            }
        }

        assertNotNull("Stall guard must trip within 3 s of frozen pose", stalledAtMs)
        assertTrue("Must not trip before ~2.5 s (tripped at $stalledAtMs ms)", stalledAtMs!! > 2_400L)
        assertEquals(NavigationState.LOCALIZATION_LOST, navigator.stateMachine.currentState)
        assertNull("Goal must be cleared on stall", navigator.activeGoal.value)
        assertEquals(0.0f, last!!.command.linearVelocityMps, 0.0f)
        assertEquals(0.0f, last.command.angularVelocityRadS, 0.0f)
        assertTrue("Last wire command must be a stop", sender.lastSentMotion?.isStopCommand == true)
    }

    @Test
    fun drivingInShortStepsWithFrozenPose_isDrivingBlindToo() = runBlocking {
        markFree(10..22, 10..14)
        val navigator = AutonomousNavigator(commandSender = sender)
        val base = System.currentTimeMillis()
        assertTrue(navigator.setGoal(LocalGoal(targetX = 2.0f, targetY = 0.0f), world(base)).isValid)
        var forwardTicks = 0
        for (k in 0..99) { // 0.5 s forward, 0.5 s held by the safety layer, and so on
            val now = base + k * 100L
            val hold = k % 10 >= 5
            val out = navigator.tick(
                worldModel = world(now),
                safetyState = if (hold) safety(now).copy(level = SafetyLevel.CAUTION, speedLimitMps = 0f) else safety(now),
                isTransportConnected = true, nowMs = now,
            )
            if (navigator.activeGoal.value == null) break
            if (out.command.linearVelocityMps > 0.05f) forwardTicks++
        }
        assertEquals(NavigationState.LOCALIZATION_LOST, navigator.stateMachine.currentState)
        assertTrue("Tripped after $forwardTicks forward ticks", forwardTicks in 24..28)
    }

    @Test
    fun autonomousForwardWithAdvancingPose_doesNotTripStallGuard() = runBlocking {
        markFree(10..22, 10..14)
        val navigator = AutonomousNavigator(commandSender = sender)
        val base = System.currentTimeMillis()
        assertTrue(navigator.setGoal(LocalGoal(targetX = 2.0f, targetY = 0.0f), world(base)).isValid)

        for (k in 0..30) { // pose advances ~0.03 m per tick (measured progress)
            navigator.tickAt(base + k * 100L, xM = k * 0.03f)
        }
        assertFalse(navigator.stateMachine.snapshot.value.reason.contains(AutonomousNavigator.ODOMETRY_STALLED))
        assertNotNull("Goal must still be active", navigator.activeGoal.value)
        val lastCmd = navigator.lastArbitratedCommand.value!!
        assertTrue(
            "Still driving forward: cmd=${lastCmd.command} state=${navigator.stateMachine.snapshot.value}",
            lastCmd.command.linearVelocityMps > 0.05f,
        )
    }

    /** Simulator, pillars: 7 cm to and fro beside a pillar, all of it measured, was called a stall. */
    @Test
    fun toAndFro_measuredByTheCamera_isNoStall_aFewMillimetresAre() = runBlocking {
        markFree(10..22, 10..14)
        for ((halfM, isStall) in listOf(0.035f to false, 0.004f to true)) {
            val navigator = AutonomousNavigator(commandSender = sender)
            val base = System.currentTimeMillis()
            assertTrue(navigator.setGoal(LocalGoal(targetX = 2.0f, targetY = 0.0f), world(base)).isValid)
            // Begins in the middle, so that it is never far from where it was at first.
            for (i in 0..60) navigator.tickAt(base + i * 100L, halfM * kotlin.math.sin(i / 3f))
            assertEquals("$halfM m", isStall, navigator.stateMachine.snapshot.value.reason.contains(AutonomousNavigator.ODOMETRY_STALLED))
        }
    }

    @Test
    fun manualTeleopWithFrozenPose_isNotAffectedByStallGuard() = runBlocking {
        markFree(10..22, 10..14)
        val navigator = AutonomousNavigator(commandSender = sender)
        val base = System.currentTimeMillis()
        // Even with an autonomous goal present, the arbiter selects manual teleop.
        assertTrue(navigator.setGoal(LocalGoal(targetX = 2.0f, targetY = 0.0f), world(base)).isValid)
        navigator.setManualCommand(MotionCommand(linearVelocityMps = 0.25f, source = "OPERATOR_MANUAL"))

        var last: ArbitratedCommand? = null
        for (k in 0..40) { // 4 s, pose frozen
            last = navigator.tickAt(base + k * 100L)
        }
        assertFalse(navigator.stateMachine.snapshot.value.reason.contains(AutonomousNavigator.ODOMETRY_STALLED))
        assertEquals(0.25f, last!!.command.linearVelocityMps, 1e-6f)
        assertEquals(0.25f, sender.lastSentMotion!!.linearMps, 1e-6f)
        assertNotNull(navigator.activeGoal.value)
    }

    // ------------------------------------------------------------------ N2

    /** FREE pocket gx 12..15, UNCERTAIN band gx 16..17, FREE island gx 18..20 with the goal (gx 19). */
    private fun buildGoalBehindUnknownBand() {
        markFree(12..15, 10..14)
        markFree(18..20, 10..14)
    }

    @Test
    fun goalBehindUncertainBand_creepsToNearestKnownFreeCell() = runBlocking {
        buildGoalBehindUnknownBand()
        val navigator = AutonomousNavigator(commandSender = sender)
        val base = System.currentTimeMillis()
        val goal = LocalGoal(targetX = 1.75f, targetY = 0.0f) // cell (19, 12): FREE

        assertTrue(navigator.setGoal(goal, world(base)).isValid)
        val path = navigator.activePath.value
        assertNotNull(path)
        assertTrue("Path must be partial (frontier)", path!!.isPartial)
        assertEquals("Path must end at nearest reachable FREE cell", 15, path.waypoints.last().gridX)
        assertEquals(12, path.waypoints.last().gridY)
        path.waypoints.forEach { wp ->
            assertEquals("Waypoint (${wp.gridX},${wp.gridY}) must be known FREE", MapCellState.FREE, map.cells[wp.gridX][wp.gridY].state)
        }

        val cmd = navigator.tickAt(base).command
        assertTrue("Creep must move forward", cmd.linearVelocityMps > 0.0f)
        assertTrue(
            "Creep speed ${cmd.linearVelocityMps} must be <= ${AutonomousNavigator.FRONTIER_CREEP_SPEED_MPS}",
            cmd.linearVelocityMps <= AutonomousNavigator.FRONTIER_CREEP_SPEED_MPS + 1e-6f,
        )

        // Map grows: the band becomes known FREE -> next tick re-plans a full (non-partial) path.
        markFree(16..17, 10..14)
        navigator.tickAt(base + 100L)
        assertFalse("Full path expected once the gap is known free", navigator.activePath.value!!.isPartial)
    }

    /** Simulator, big house: 18 m round the whole house for a goal 1.8 m ahead. */
    @Test
    fun aLongWayRoundToANearGoal_triesTheShortWayFirst_andGoesRoundWhenThatLeadsNowhere() = runBlocking {
        markFree(10..15, 10..14)
        markFree(18..21, 10..14)
        // Round on one side: down, along and up again.
        markFree(8..11, 1..14)
        markFree(8..22, 1..4)
        markFree(19..22, 1..14)
        val navigator = AutonomousNavigator(commandSender = sender)
        val base = System.currentTimeMillis()
        assertTrue(navigator.setGoal(LocalGoal(targetX = 1.75f, targetY = 0.0f), world(base)).isValid)
        val first = navigator.activePath.value!!
        assertTrue("the short way first: ${first.waypoints}", first.isPartial && first.waypoints.last().xM > 0.5f && first.waypoints.all { kotlin.math.abs(it.yM) < 0.6f })
        // It shows no way on: after a while round, on the way it knows from end to end.
        var t = base
        while (t < base + 16_000) { t += 100; navigator.tickAt(t, minOf((t - base) * 0.0001f, first.waypoints.last().xM)) }
        val then = navigator.activePath.value
        assertTrue("round: ${then?.waypoints}", then != null && !then.isPartial && then.totalLengthM > 5f)
    }

    @Test
    fun noKnownFreeProgressPossible_holdsStopWithWaitingForPerception() = runBlocking {
        // Only the rover cell and the goal cell are known FREE; everything between is UNCERTAIN.
        markFree(12..12, 12..12)
        markFree(18..18, 12..12)
        val navigator = AutonomousNavigator(commandSender = sender)
        val base = System.currentTimeMillis()

        assertTrue(navigator.setGoal(LocalGoal(targetX = 1.5f, targetY = 0.0f), world(base)).isValid)
        assertNull(navigator.activePath.value)

        val cmd = navigator.tickAt(base).command
        assertEquals(0.0f, cmd.linearVelocityMps, 0.0f)
        assertEquals(0.0f, cmd.angularVelocityRadS, 0.0f)
        assertEquals(NavigationState.STOPPING, navigator.stateMachine.currentState)
        assertTrue(navigator.stateMachine.snapshot.value.reason.contains(AutonomousNavigator.WAITING_FOR_PERCEPTION))
        assertNotNull("Goal stays active so it can be re-planned as perception grows", navigator.activeGoal.value)
    }

    @Test
    fun occupiedGoal_isStillRejected() {
        buildGoalBehindUnknownBand()
        map.cells[19][12].state = MapCellState.OCCUPIED
        val wm = world(System.currentTimeMillis())
        val goal = LocalGoal(targetX = 1.75f, targetY = 0.0f)
        assertFalse(GoalValidator.validate(goal, wm).isValid)
        assertFalse(AutonomousNavigator(commandSender = sender).setGoal(goal, wm).isValid)
    }

    @Test
    fun obstacleOnTheGoalOrAroundIt_isSaidClearly() = runBlocking {
        markFree(0..23, 0..23)
        val base = System.currentTimeMillis()
        val navigator = AutonomousNavigator(commandSender = sender)
        navigator.setGoal(LocalGoal(targetX = 1.75f, targetY = 0.0f), world(base))
        map.cells[19][12].state = MapCellState.OCCUPIED
        var last = navigator.tickAt(base)
        for (k in 1..5) last = navigator.tickAt(base + k * 100L)
        assertEquals(0f, last.command.linearVelocityMps, 0f)
        assertTrue(navigator.stateMachine.snapshot.value.reason, navigator.stateMachine.snapshot.value.reason.contains(AutonomousNavigator.GOAL_BLOCKED))

        map.cells[19][12].state = MapCellState.FREE
        for (y in 0..23) map.cells[16][y].state = MapCellState.OCCUPIED // a wall across the whole map
        for (k in 6..10) last = navigator.tickAt(base + k * 100L)
        assertEquals(0f, last.command.linearVelocityMps, 0f)
        assertTrue(navigator.stateMachine.snapshot.value.reason, navigator.stateMachine.snapshot.value.reason.contains(AutonomousNavigator.WAY_BLOCKED))
    }

    /** Recorded: 8 mm outside the tolerance the rover stood for a minute before "Goal blocked". */
    @Test
    fun almostAtABlockedGoal_isThere_furtherOffIsNot() = runBlocking {
        val goal = LocalGoal(targetX = 1.75f, targetY = 0.0f)
        for ((offM, isThere) in listOf(0.04f to true, 0.12f to true, 0.18f to false)) {
            markFree(0..23, 0..23)
            map.cells[19][12].state = MapCellState.FREE
            val base = System.currentTimeMillis()
            val navigator = AutonomousNavigator(commandSender = sender)
            val x = goal.targetX - goal.positionToleranceM - offM
            navigator.setGoal(goal, world(base, x), nowMs = base)
            map.cells[19][12].state = MapCellState.OCCUPIED
            for (k in 0..5) navigator.tickAt(base + k * 100L, x)
            assertFalse("one wrong picture is no arrival", navigator.stateMachine.currentState == NavigationState.GOAL_REACHED)
            for (k in 6..15) navigator.tickAt(base + k * 100L, x)
            assertEquals("$offM m outside", isThere, navigator.stateMachine.currentState == NavigationState.GOAL_REACHED)
        }
    }

    /** Recorded: "obstacles close every way" for 27 s, and it never looked again. */
    @Test
    fun everyWayClosedInTheMap_looksAroundForItself_andNeverDrives() = runBlocking {
        markFree(0..23, 0..23)
        val base = System.currentTimeMillis()
        val navigator = AutonomousNavigator(commandSender = sender)
        for (y in 0..23) map.cells[16][y].state = MapCellState.OCCUPIED
        navigator.setGoal(LocalGoal(targetX = 1.75f, targetY = 0.0f), world(base))
        var turnedAtMs: Long? = null
        for (k in 0..100) {
            val c = navigator.tickAt(base + k * 100L).command
            assertEquals(0f, c.linearVelocityMps, 0f)
            if (c.angularVelocityRadS != 0f && turnedAtMs == null) turnedAtMs = k * 100L
        }
        assertTrue("turned after $turnedAtMs ms", turnedAtMs != null && turnedAtMs!! >= AutonomousNavigator.SHUT_IN_MS)
    }

    /** Recorded: 5 cm outside the tolerance the rover turned about for 40 s. */
    @Test
    fun justOutsideTheGoal_forLong_isAsNearAsItGets_andSaysHowFar() = runBlocking {
        markFree(0..23, 0..23)
        val goal = LocalGoal(targetX = 1.75f, targetY = 0.0f)
        for ((offM, isThere) in listOf(0.06f to true, 0.13f to false)) {
            val base = System.currentTimeMillis()
            val navigator = AutonomousNavigator(commandSender = sender)
            val x = goal.targetX - goal.positionToleranceM - offM
            navigator.setGoal(goal, world(base, x), nowMs = base)
            // Shaken to and fro by a centimetre, so that it does not count as motors that do not turn.
            fun at(k: Int) = x + if (k / 10 % 2 == 0) 0f else 0.055f * if (offM > 0.1f) 0f else 1f
            for (k in 0..110) navigator.tickAt(base + k * 100L, at(k))
            assertFalse(navigator.stateMachine.currentState == NavigationState.GOAL_REACHED)
            for (k in 111..125) navigator.tickAt(base + k * 100L, at(k))
            assertEquals("$offM m outside", isThere, navigator.stateMachine.currentState == NavigationState.GOAL_REACHED)
            if (isThere) assertTrue(navigator.stateMachine.snapshot.value.reason, navigator.stateMachine.snapshot.value.reason.contains("as near to the goal as it gets"))
        }
    }

    @Test
    fun anOldManualStop_doesNotHoldANewGoal_butAHeldButtonDoes() = runBlocking {
        markFree(10..22, 10..14)
        val base = System.currentTimeMillis()
        val navigator = AutonomousNavigator(commandSender = sender)
        val goal = LocalGoal(targetX = 2.0f, targetY = 0.0f)
        navigator.setManualCommand(MotionCommand.STOP.copy(source = AutonomousNavigator.REMOTE_MANUAL))
        navigator.setGoal(goal, world(base), nowMs = base)
        assertTrue(navigator.tickAt(base).command.linearVelocityMps > 0.05f)

        navigator.setManualCommand(MotionCommand(linearVelocityMps = -0.1f, source = "OPERATOR_MANUAL"), holdMs = 500L, nowMs = base)
        navigator.setGoal(goal, world(base), nowMs = base)
        assertEquals(-0.1f, navigator.tickAt(base).command.linearVelocityMps, 1e-3f)
    }

    // ------------------------------------------------------------------ looking around

    @Test
    fun nothingKnownFreeLeadsOn_turnsOnTheSpotToLook_andNeverDrivesForward() = runBlocking {
        markFree(12..12, 12..12) // only the place it stands on; the goal is to the left
        val navigator = AutonomousNavigator(commandSender = sender)
        val base = System.currentTimeMillis()
        var yaw = 0f
        fun wm(now: Long) = world(now).copy(pose = LocalPose(timestampNs = now * 1_000_000L, yawDeg = yaw, trackingState = TrackingQuality.TRACKING))
        navigator.setGoal(LocalGoal(targetX = 0.0f, targetY = 1.0f), wm(base))
        val faced = mutableListOf<Float>()
        var turned = 0
        for (k in 0..250) {
            val now = base + k * 100L
            val cmd = navigator.tick(wm(now), safety(now), isTransportConnected = true, nowMs = now).command
            assertEquals("never forward into the unknown", 0f, cmd.linearVelocityMps, 0f)
            if (k < 10) assertEquals("first waits for the camera", 0f, cmd.angularVelocityRadS, 0f)
            if (k == 10) assertTrue("turns left, towards the goal", cmd.angularVelocityRadS > 0f)
            turned = if (cmd.angularVelocityRadS != 0f) turned + 1 else 0
            assertTrue("turns in short steps and looks in between", turned <= 1)
            if (cmd.angularVelocityRadS == 0f) faced += yaw
            yaw += Math.toDegrees(cmd.angularVelocityRadS.toDouble()).toFloat() * 0.1f * 6f // the rover turns faster than asked
        }
        for (direction in listOf(0f, 90f, 150f, 30f, -20f, 200f)) {
            assertTrue("looked towards $direction", faced.any { kotlin.math.abs(Math.IEEEremainder((it - direction).toDouble(), 360.0)) <= 25.0 })
        }
        assertTrue("looked right at the goal", faced.any { kotlin.math.abs(it - 90f) <= 14f })
        assertEquals("then it waits", 0f, navigator.lastArbitratedCommand.value!!.command.angularVelocityRadS, 0f)
        assertTrue(navigator.stateMachine.snapshot.value.reason.startsWith(AutonomousNavigator.WAITING_FOR_PERCEPTION))
        assertNotNull(navigator.activeGoal.value)
    }

    @Test
    fun turnSteps_growOnWeakMotorsOnly_andStayShort() = runBlocking {
        /** Turns 40 times and returns the longest step in ticks. */
        suspend fun longestStep(degOfTick: (Int) -> Float): Int {
            val navigator = AutonomousNavigator(commandSender = sender)
            val base = System.currentTimeMillis()
            var yaw = 0f
            var ticks = 0
            var longest = 0
            fun wm(now: Long) = world(now).copy(pose = LocalPose(timestampNs = now * 1_000_000L, yawDeg = yaw, trackingState = TrackingQuality.TRACKING))
            navigator.setGoal(LocalGoal(targetX = -1.0f, targetY = 0.05f), wm(base))
            for (k in 0..120) {
                val now = base + k * 100L
                val w = navigator.tick(wm(now), safety(now), isTransportConnected = true, nowMs = now).command.angularVelocityRadS
                ticks = if (w != 0f) ticks + 1 else 0
                longest = maxOf(longest, ticks)
                if (w != 0f) yaw += degOfTick(ticks) * kotlin.math.sign(w)
            }
            return longest
        }
        markFree(12..12, 12..12)
        assertEquals("strong motors: one tick is enough", 1, longestStep { 18f })
        assertEquals("slow to spin up: two", 2, longestStep { tick -> if (tick == 1) 5f else 10f })
        assertEquals("no turn is measured at all: still short", 3, longestStep { 0f })
    }

    // ------------------------------------------------------------------ way ahead closed

    @Test
    fun noFreeCorridor_stopsEvenWhenTheObstacleIsStillSomeSecondsAway_andMayTurnToThePath() = runBlocking {
        markFree(10..20, 10..20)
        val base = System.currentTimeMillis()
        val ttc = io.github.invinciblexray.andropi.vision.SectorTtc("CENTER", 2f, 2f, io.github.invinciblexray.andropi.vision.SectorRisk.WARNING, 9)
        val clear = io.github.invinciblexray.andropi.vision.SectorTtc("LEFT", null, null, io.github.invinciblexray.andropi.vision.SectorRisk.SAFE, 0)
        fun closed(now: Long) = world(now).copy(
            recommendedCorridor = io.github.invinciblexray.andropi.vision.RecommendedCorridor.NONE_AVAILABLE,
            ttcResult = io.github.invinciblexray.andropi.vision.RegionalTtcResult(left = clear, center = ttc, right = clear, minTtcSec = 2f),
        )
        for ((goal, turns) in listOf(LocalGoal(targetX = 1.5f, targetY = 0f) to false, LocalGoal(targetX = 0f, targetY = 1.5f) to true)) {
            val navigator = AutonomousNavigator(commandSender = sender)
            assertTrue(navigator.setGoal(goal, closed(base)).isValid)
            val cmd = navigator.tick(closed(base), safety(base), isTransportConnected = true, nowMs = base).command
            assertEquals("never ahead", 0f, cmd.linearVelocityMps, 0f)
            assertEquals("turns only when the path leads elsewhere", turns, cmd.angularVelocityRadS > 0f)
        }
    }

    @Test
    fun wayAheadClosedAndNothingInTheMap_looksToTheSidesInsteadOfStandingForEver() = runBlocking {
        markFree(10..20, 10..20)
        val navigator = AutonomousNavigator(commandSender = sender)
        val base = System.currentTimeMillis()
        var yaw = 0f
        fun closed(now: Long) = world(now).copy(
            pose = LocalPose(yawDeg = yaw, trackingState = TrackingQuality.TRACKING),
            recommendedCorridor = io.github.invinciblexray.andropi.vision.RecommendedCorridor.NONE_AVAILABLE,
        )
        assertTrue(navigator.setGoal(LocalGoal(targetX = 1.5f, targetY = 0f), closed(base)).isValid)
        val faced = mutableListOf<Float>()
        var turns = 0
        for (k in 0..300) {
            val now = base + k * 100L
            val cmd = navigator.tick(closed(now), safety(now), isTransportConnected = true, nowMs = now).command
            assertEquals("never forward while it is closed", 0f, cmd.linearVelocityMps, 0f)
            if (k < 10) assertEquals("first gives the camera time", 0f, cmd.angularVelocityRadS, 0f)
            if (cmd.angularVelocityRadS != 0f) turns++ else faced += yaw
            yaw += Math.toDegrees(cmd.angularVelocityRadS.toDouble()).toFloat() * 0.1f * 6f
        }
        for (direction in listOf(60f, -60f, -110f, 110f)) {
            assertTrue("looked towards $direction", faced.any { kotlin.math.abs(Math.IEEEremainder((it - direction).toDouble(), 360.0)) <= 25.0 })
        }
        assertTrue("looks each way once, not again and again ($turns turns)", turns <= 30)
        assertEquals(AutonomousNavigator.SEEN_NO_WAY, navigator.stateMachine.snapshot.value.reason)
        assertNotNull("the goal stays", navigator.activeGoal.value)
    }

    @Test
    fun somethingRightInFront_isNotLookedAt_becauseItFillsThePicture() = runBlocking {
        markFree(12..12, 12..12)
        /** Tick of the first turn, facing the goal from the start. */
        suspend fun firstTurn(obstacles: List<Pair<Float, Float>>): Int {
            val navigator = AutonomousNavigator(commandSender = sender)
            val base = System.currentTimeMillis()
            fun wm(now: Long) = world(now).also { it.spatialMap.obstaclePoints = obstacles }
            navigator.setGoal(LocalGoal(targetX = 1.0f, targetY = 0.0f), wm(base))
            return (0..60).first { k ->
                val now = base + k * 100L
                navigator.tick(wm(now), safety(now), isTransportConnected = true, nowMs = now).command.angularVelocityRadS != 0f
            }
        }
        val free = firstTurn(emptyList())
        val blocked = firstTurn(listOf(0.32f to 0f)) // nearer than that a corner would touch it in the turn
        assertTrue("goes on to the sides at once: $blocked, else $free", blocked <= free)
        val controller = io.github.invinciblexray.andropi.nav.control.DifferentialDriveController()
        val box = listOf(0.25f to 0f)
        assertEquals(false, controller.isOpen(LocalPose(), 0f, box, 0.35f))
        assertEquals("beside it", true, controller.isOpen(LocalPose(), Math.toRadians(-60.0).toFloat(), box, 0.35f))
        assertEquals("far enough", true, controller.isOpen(LocalPose(xM = -0.2f), 0f, box, 0.35f))
    }
}
