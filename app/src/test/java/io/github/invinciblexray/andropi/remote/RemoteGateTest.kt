package io.github.invinciblexray.andropi.remote

import io.github.invinciblexray.andropi.core.model.ManualSpeedSetting
import io.github.invinciblexray.andropi.core.model.MotionCommand
import io.github.invinciblexray.andropi.core.model.SafetyState
import io.github.invinciblexray.andropi.esp32.transport.MockTransport
import io.github.invinciblexray.andropi.link.ControlMode
import io.github.invinciblexray.andropi.link.LinkLossPolicy
import io.github.invinciblexray.andropi.link.RemoteControl
import io.github.invinciblexray.andropi.link.RemoteMessage
import io.github.invinciblexray.andropi.link.RoverMessage
import io.github.invinciblexray.andropi.localization.LocalPose
import io.github.invinciblexray.andropi.localization.TrackingQuality
import io.github.invinciblexray.andropi.mapping.LocalSpatialMapper
import io.github.invinciblexray.andropi.nav.AutonomousNavigator
import io.github.invinciblexray.andropi.nav.model.NavigationWorldModel
import io.github.invinciblexray.andropi.nav.transport.RoverCommandSender
import io.github.invinciblexray.andropi.vision.GeometryTrustLevel
import kotlinx.coroutines.runBlocking
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Test
import java.util.concurrent.atomic.AtomicReference

class RemoteGateTest {

    private class FakeRover : RemoteRoverPort {
        @Volatile var stopped = false
        @Volatile var hasGoal = false
        @Volatile var canDriveAlone = true
        @Volatile var battery: Int? = 85
        @Volatile var speed = 0.0
        @Volatile var reason = "Path clear"
        @Volatile var isAutonomous = false
        @Volatile var appliedClears = 0L
        @Volatile var failState = false

        var stopCalls = 0
        var lastStopReason: String? = null
        var clearCalls = 0
        var cancelClearCalls = 0
        var nextClearResult = ClearResult(true)
        var clearSynchronously = true
        var lastManualLinear: Float? = null
        var lastManualAngular: Float? = null
        var lastManualHoldMs: Long? = null
        var clearManualCalls = 0
        var keepGoalCalls = 0
        var goHomeCalls = 0
        var enterManualCalls = 0
        var nextGoHomeError: String? = null

        override fun state(): RoverAppState {
            if (failState) throw IllegalStateException("boom")
            return RoverAppState(
                isStopped = stopped,
                hasGoal = hasGoal,
                canDriveAlone = canDriveAlone,
                batteryPercent = battery,
                speedMps = speed,
                reasonText = reason,
                isAutonomous = isAutonomous,
                appliedClears = appliedClears,
            )
        }

        override fun triggerEmergencyStop(reason: String) {
            stopCalls++
            stopped = true
            this.reason = reason
            lastStopReason = reason
        }

        override fun requestClearEmergencyStop(): ClearResult {
            clearCalls++
            if (nextClearResult.accepted && clearSynchronously) {
                stopped = false
                reason = "Cleared"
            }
            return nextClearResult
        }

        override fun cancelPendingClear() {
            cancelClearCalls++
        }

        override fun setRemoteManualCommand(linearMps: Float, angularRadS: Float, holdMs: Long) {
            lastManualLinear = linearMps
            lastManualAngular = angularRadS
            lastManualHoldMs = holdMs
        }

        override fun clearRemoteManualCommand() {
            clearManualCalls++
            lastManualLinear = null
            lastManualAngular = null
            lastManualHoldMs = null
        }

        override fun enterAutonomousKeepGoal(): String? {
            keepGoalCalls++
            isAutonomous = true
            return null
        }

        override fun enterAutonomousGoHome(): String? {
            goHomeCalls++
            val err = nextGoHomeError
            if (err == null) isAutonomous = true
            return err
        }

        override fun enterManual() {
            enterManualCalls++
            isAutonomous = false
        }
    }

    private fun openSession(gate: RemoteGate, remoteId: String, nowMs: Long): Boolean {
        gate.open()
        val result = AtomicReference<Boolean>()
        val t = Thread { result.set(gate.onControlAuthenticated(remoteId)) }
        t.start()
        val deadline = System.currentTimeMillis() + 1_000L
        while (t.isAlive && System.currentTimeMillis() < deadline) {
            gate.stepOnce(nowMs)
            t.join(10L)
        }
        assertFalse("onControlAuthenticated did not finish", t.isAlive)
        return result.get()
    }

    @Test
    fun driveScalesByManualLimitsAndUsesExistingHoldTimeout() {
        var now = 1_000L
        val rover = FakeRover()
        val statuses = mutableListOf<RoverMessage.Status>()
        val gate = RemoteGate(rover = rover, clockMs = { now }, onStatus = statuses::add)
        gate.stepOnce(now)
        assertTrue(openSession(gate, "remote-1", now))

        gate.onControlMessage("remote-1", RemoteMessage.Drive(0.0, 0.0))
        gate.onControlMessage("remote-1", RemoteMessage.Drive(1.0, -1.0))
        gate.stepOnce(now)

        assertEquals(ManualSpeedSetting.MAX_LINEAR_VELOCITY, rover.lastManualLinear!!, 1e-6f)
        assertEquals(-RemoteGate.MAX_MANUAL_ANGULAR_RAD_S, rover.lastManualAngular!!, 1e-6f)
        assertEquals(RemoteGate.MANUAL_HOLD_MS, rover.lastManualHoldMs)

        now += RemoteControl.DRIVE_TIMEOUT_MS
        gate.stepOnce(now)
        assertNull(rover.lastManualLinear)
    }

    @Test
    fun emergencyStopActsImmediatelyWithoutWaitingForTick() {
        val rover = FakeRover()
        val statuses = mutableListOf<RoverMessage.Status>()
        val gate = RemoteGate(rover = rover, clockMs = { 1_000L }, onStatus = statuses::add)
        gate.stepOnce(1_000L)
        assertTrue(openSession(gate, "remote-1", 1_000L))

        gate.onControlMessage("remote-1", RemoteMessage.EmergencyStop)
        gate.onEmergencyStop("remote-1")

        assertTrue(rover.stopped)
        assertEquals(1, rover.stopCalls)

        gate.stepOnce(1_000L)
        val latest = statuses.last()
        assertTrue(latest.isStopped)
        assertEquals(1L, latest.stopId)
    }

    @Test
    fun roverRaisedStopIsReportedOnceOnEdge() {
        var now = 0L
        val rover = FakeRover()
        val statuses = mutableListOf<RoverMessage.Status>()
        val gate = RemoteGate(rover = rover, clockMs = { now }, onStatus = statuses::add)
        gate.stepOnce(now)
        assertTrue(openSession(gate, "remote-1", now))
        statuses.clear()

        rover.stopped = true
        rover.reason = "Tilt too high"
        gate.stepOnce(50L)
        assertEquals(1, statuses.size)
        assertTrue(statuses.last().isStopped)
        assertEquals(1L, statuses.last().stopId)
        assertEquals("Tilt too high", statuses.last().text)

        now = 100L
        gate.stepOnce(now)
        now = 150L
        gate.stepOnce(now)
        assertEquals(1, statuses.size)
        assertEquals(1L, gate.currentStatus().stopId)
    }

    @Test
    fun refusedClearKeepsBothStoppedAndReportsWhy() {
        var now = 0L
        val rover = FakeRover()
        val statuses = mutableListOf<RoverMessage.Status>()
        val gate = RemoteGate(rover = rover, clockMs = { now }, onStatus = statuses::add)
        gate.stepOnce(now)
        assertTrue(openSession(gate, "remote-1", now))

        gate.onControlMessage("remote-1", RemoteMessage.EmergencyStop)
        gate.onEmergencyStop("remote-1")
        gate.stepOnce(now)
        val stopId = gate.currentStatus().stopId

        rover.nextClearResult = ClearResult(false, "Rover telemetry is stale")
        statuses.clear()
        now = 50L
        gate.onControlMessage("remote-1", RemoteMessage.ClearEmergencyStop(stopId))
        gate.stepOnce(now)

        assertEquals(1, rover.clearCalls)
        assertTrue(rover.stopped)
        assertTrue(gate.currentStatus().isStopped)
        assertEquals(stopId, gate.currentStatus().stopId)
        assertEquals("Rover telemetry is stale", statuses.last().text)
    }

    @Test
    fun asyncClearWaitsForRoverAndCancelsOnTimeout() {
        var now = 0L
        val rover = FakeRover().apply { clearSynchronously = false }
        val gate = RemoteGate(rover = rover, clockMs = { now })
        gate.stepOnce(now)
        assertTrue(openSession(gate, "remote-1", now))

        gate.onControlMessage("remote-1", RemoteMessage.EmergencyStop)
        gate.onEmergencyStop("remote-1")
        gate.stepOnce(now)
        val stopId = gate.currentStatus().stopId

        now = 50L
        gate.onControlMessage("remote-1", RemoteMessage.ClearEmergencyStop(stopId))
        gate.stepOnce(now)
        assertTrue("RemoteControl must stay stopped until app clears", gate.currentStatus().isStopped)

        now = 50L + RemoteGate.CLEAR_SETTLE_WAIT_MS
        gate.stepOnce(now)
        assertTrue(gate.currentStatus().isStopped)
        assertEquals(1, rover.cancelClearCalls)

        // Now test successful async clear.
        now += 50L
        gate.onControlMessage("remote-1", RemoteMessage.ClearEmergencyStop(stopId))
        gate.stepOnce(now)
        assertTrue(gate.currentStatus().isStopped)

        rover.stopped = false
        now += 100L
        gate.stepOnce(now)
        assertFalse(gate.currentStatus().isStopped)
    }

    @Test
    fun disagreementStopsBothDirections() {
        var now = 0L
        val rover = FakeRover()
        val gate = RemoteGate(rover = rover, clockMs = { now })
        gate.stepOnce(now)
        assertTrue(openSession(gate, "remote-1", now))

        // Direction 1: RemoteControl is stopped, app mysteriously clears without going through gate.
        gate.onControlMessage("remote-1", RemoteMessage.EmergencyStop)
        gate.onEmergencyStop("remote-1")
        gate.stepOnce(now)
        val stopsBefore = rover.stopCalls

        rover.stopped = false
        now = 50L
        gate.stepOnce(now)
        assertTrue("Disagreement must re-stop the rover", rover.stopped)
        assertEquals(stopsBefore + 1, rover.stopCalls)
        assertTrue(gate.currentStatus().isStopped)

        // Direction 2: RemoteControl is running, app is stopped.
        val rover2 = FakeRover()
        val gate2 = RemoteGate(rover = rover2, clockMs = { now })
        gate2.stepOnce(now)
        assertTrue(openSession(gate2, "remote-1", now))
        rover2.stopped = true
        gate2.stepOnce(now + 50L)
        assertTrue(gate2.currentStatus().isStopped)
        assertTrue(rover2.stopped)
    }

    @Test
    fun handOverUsesGoHomeOrKeepGoalAndStopWhileHandingOverStaysStopped() {
        var now = 0L
        val rover = FakeRover().apply { canDriveAlone = true; hasGoal = false }
        val gate = RemoteGate(rover = rover, policy = LinkLossPolicy.GO_ON_ALONE, clockMs = { now })
        gate.stepOnce(now)
        assertTrue(openSession(gate, "remote-1", now))

        // Link loss at 1000 ms, hand-over at 4000 ms with no goal -> GO_HOME once.
        now = RemoteControl.LINK_LOSS_MS + RemoteControl.HANDOVER_DELAY_MS
        gate.stepOnce(now)
        assertEquals(1, rover.goHomeCalls)
        assertEquals(0, rover.keepGoalCalls)
        assertEquals(ControlMode.AUTONOMOUS, gate.currentStatus().mode)

        now += 50L
        gate.stepOnce(now)
        assertEquals(1, rover.goHomeCalls)

        // Emergency stop arriving while handed over overrides autonomous immediately.
        gate.onControlMessage("remote-1", RemoteMessage.EmergencyStop)
        gate.onEmergencyStop("remote-1")
        gate.stepOnce(now)
        assertTrue(rover.stopped)
        assertTrue(gate.currentStatus().isStopped)
        assertEquals(ControlMode.MANUAL, gate.currentStatus().mode)
        assertEquals(1, rover.goHomeCalls)

        // Separate check with active goal -> KEEP_GOAL once.
        var now2 = 0L
        val rover2 = FakeRover().apply { canDriveAlone = true; hasGoal = true }
        val gate2 = RemoteGate(rover = rover2, policy = LinkLossPolicy.GO_ON_ALONE, clockMs = { now2 })
        gate2.stepOnce(now2)
        assertTrue(openSession(gate2, "remote-1", now2))
        now2 = RemoteControl.LINK_LOSS_MS + RemoteControl.HANDOVER_DELAY_MS
        gate2.stepOnce(now2)
        assertEquals(1, rover2.keepGoalCalls)
        assertEquals(0, rover2.goHomeCalls)
    }

    @Test
    fun setModeAutonomousKeepsGoalAndIdleStandDoesNotOverrideScreenAutonomous() {
        var now = 0L
        val rover = FakeRover().apply { isAutonomous = true }
        val gate = RemoteGate(rover = rover, clockMs = { now })
        gate.stepOnce(now)
        assertTrue(openSession(gate, "remote-1", now))
        assertEquals(ControlMode.AUTONOMOUS, gate.currentStatus().mode)

        // Idle remote on Stand must not pull a screen-autonomous rover into Manual.
        gate.stepOnce(50L)
        assertEquals(0, rover.enterManualCalls)

        // In AUTONOMOUS no remote Drive passes.
        gate.onControlMessage("remote-1", RemoteMessage.Drive(0.0, 0.0))
        gate.onControlMessage("remote-1", RemoteMessage.Drive(0.8, 0.0))
        gate.stepOnce(75L)
        assertNull(rover.lastManualLinear)

        // Rover is already AUTONOMOUS, so SetMode(AUTONOMOUS) has no reason to enter it again.
        gate.onControlMessage("remote-1", RemoteMessage.SetMode(ControlMode.AUTONOMOUS))
        gate.stepOnce(100L)
        assertEquals(0, rover.keepGoalCalls)
        assertEquals(0, rover.goHomeCalls)

        // Explicit SetMode(MANUAL) from driver switches to Manual.
        gate.onControlMessage("remote-1", RemoteMessage.SetMode(ControlMode.MANUAL))
        gate.stepOnce(150L)
        assertEquals(1, rover.enterManualCalls)

        // Starting from MANUAL, SetMode(AUTONOMOUS) keeps goal (never sends home).
        val rover2 = FakeRover().apply { isAutonomous = false }
        val gate2 = RemoteGate(rover = rover2, clockMs = { now })
        gate2.stepOnce(now)
        assertTrue(openSession(gate2, "remote-1", now))
        gate2.onControlMessage("remote-1", RemoteMessage.SetMode(ControlMode.AUTONOMOUS))
        gate2.stepOnce(now + 50L)
        assertEquals(1, rover2.keepGoalCalls)
        assertEquals(0, rover2.goHomeCalls)
    }

    @Test
    fun statusPublishesAtFiveHzAndImmediatelyOnModeOrStopChange() {
        var now = 0L
        val rover = FakeRover()
        val sentAt = mutableListOf<Long>()
        val gate = RemoteGate(rover = rover, clockMs = { now }, onStatus = { sentAt.add(now) })

        for (t in 0L..500L step 50L) {
            now = t
            gate.stepOnce(now)
        }
        assertEquals(listOf(0L, 200L, 400L), sentAt)

        // Stop change at 450 ms pushes immediately without waiting for 600 ms.
        now = 450L
        rover.stopped = true
        gate.stepOnce(now)
        assertEquals(450L, sentAt.last())
    }

    @Test
    fun remoteAndScreenManualCombineByStricterValueAndEitherStopStops() = runBlocking {
        val transport = MockTransport().apply { open() }
        val sender = RoverCommandSender(transport = transport, minCommandIntervalMs = 0L)
        val navigator = AutonomousNavigator(commandSender = sender)
        val map = LocalSpatialMapper.forHouse().spatialMap
        val now = 10_000L
        val wm = NavigationWorldModel(
            pose = LocalPose(timestampNs = now * 1_000_000L, trackingState = TrackingQuality.TRACKING),
            spatialMap = map,
            geometryTrust = GeometryTrustLevel.TRUSTED,
            timestampMs = now,
        )
        val safety = SafetyState.NOMINAL.copy(evaluatedAtMs = now, telemetryTimestampMs = now)

        // Screen fast + remote slow -> slow wins.
        navigator.setManualCommand(MotionCommand(1.0f, 0f, source = "OPERATOR_MANUAL"), holdMs = 600L, nowMs = now)
        navigator.setRemoteManualCommand(MotionCommand(0.25f, 0f), holdMs = 600L, nowMs = now)
        val slower = navigator.tick(wm, safety, isTransportConnected = true, nowMs = now)
        assertEquals(0.25f, slower.command.linearVelocityMps, 1e-5f)

        // Opposite directions -> stop (0).
        navigator.setRemoteManualCommand(MotionCommand(-0.25f, 0f), holdMs = 600L, nowMs = now + 50L)
        val opposed = navigator.tick(wm, safety, isTransportConnected = true, nowMs = now + 50L)
        assertEquals(0f, opposed.command.linearVelocityMps, 1e-5f)

        // Screen stop while remote commands motion -> stop wins.
        navigator.setManualCommand(MotionCommand.STOP.copy(source = "OPERATOR_MANUAL_STOP"), nowMs = now + 100L)
        navigator.setRemoteManualCommand(MotionCommand(0.5f, 0f), holdMs = 600L, nowMs = now + 100L)
        val screenStopped = navigator.tick(wm, safety, isTransportConnected = true, nowMs = now + 100L)
        assertEquals(0f, screenStopped.command.linearVelocityMps, 1e-5f)

        // Remote off (cleared) -> screen drives exactly as before.
        navigator.clearRemoteManualCommand()
        navigator.setManualCommand(MotionCommand(0.5f, 0f, source = "OPERATOR_MANUAL"), holdMs = 600L, nowMs = now + 150L)
        val screenOnly = navigator.tick(wm, safety, isTransportConnected = true, nowMs = now + 150L)
        assertNotNull(screenOnly)
        assertEquals(0.5f, screenOnly.command.linearVelocityMps, 1e-5f)
        assertEquals("OPERATOR_MANUAL", screenOnly.command.source)
    }

    @Test
    fun roverCanOpenStopWithServerOnAndNoRemote() {
        var now = 0L
        val rover = FakeRover()
        val gate = RemoteGate(rover = rover, clockMs = { now })
        gate.stepOnce(now)

        rover.stopped = true
        now = 50L
        gate.stepOnce(now)
        assertTrue(gate.currentStatus().isStopped)

        rover.stopped = false
        rover.appliedClears = 1L
        now = 100L
        gate.stepOnce(now)
        assertFalse(gate.currentStatus().isStopped)
        assertEquals(ControlMode.MANUAL, gate.currentStatus().mode)

        now = 500L
        gate.stepOnce(now)
        assertFalse(rover.stopped)
        assertEquals(0, rover.stopCalls)
        assertFalse(gate.currentStatus().isStopped)
    }

    @Test
    fun stopFromRemoteOpenedAtRoverOpensInManualStandAndNeedsZeroBeforeDrive() {
        var now = 0L
        val rover = FakeRover()
        val gate = RemoteGate(rover = rover, clockMs = { now })
        gate.stepOnce(now)
        assertTrue(openSession(gate, "remote-1", now))

        gate.onControlMessage("remote-1", RemoteMessage.Drive(0.0, 0.0))
        gate.onControlMessage("remote-1", RemoteMessage.Drive(0.5, 0.0))
        gate.stepOnce(now)
        assertNotNull(rover.lastManualLinear)

        gate.onControlMessage("remote-1", RemoteMessage.EmergencyStop)
        gate.onEmergencyStop("remote-1")
        now = 50L
        gate.stepOnce(now)
        assertTrue(gate.currentStatus().isStopped)

        rover.stopped = false
        rover.appliedClears = 1L
        now = 100L
        gate.stepOnce(now)
        assertFalse(gate.currentStatus().isStopped)
        assertEquals(ControlMode.MANUAL, gate.currentStatus().mode)
        assertNull(rover.lastManualLinear)
        assertEquals(1, rover.stopCalls)

        gate.onControlMessage("remote-1", RemoteMessage.Drive(0.5, 0.0))
        now = 150L
        gate.stepOnce(now)
        assertNull(rover.lastManualLinear)

        gate.onControlMessage("remote-1", RemoteMessage.Drive(0.0, 0.0))
        gate.onControlMessage("remote-1", RemoteMessage.Drive(0.5, 0.0))
        now = 200L
        gate.stepOnce(now)
        assertEquals(0.5f * ManualSpeedSetting.MAX_LINEAR_VELOCITY, rover.lastManualLinear!!, 1e-5f)
    }

    @Test
    fun lossStopOpenedAtRoverWithRemoteStillAwayStaysOpenAndNextSessionStartsAfresh() {
        var now = 0L
        val rover = FakeRover()
        val gate = RemoteGate(rover = rover, policy = LinkLossPolicy.STOP, clockMs = { now })
        gate.stepOnce(now)
        assertTrue(openSession(gate, "remote-1", now))

        gate.onControlClosed("remote-1")
        now = RemoteControl.LINK_LOSS_MS
        gate.stepOnce(now)
        assertTrue(rover.stopped)
        assertEquals(1, rover.stopCalls)

        rover.stopped = false
        rover.appliedClears = 1L
        now += 100L
        gate.stepOnce(now)
        assertFalse(gate.currentStatus().isStopped)
        assertEquals(ControlMode.MANUAL, gate.currentStatus().mode)

        now += 2_000L
        gate.stepOnce(now)
        now += 15_000L
        gate.stepOnce(now)
        assertFalse(rover.stopped)
        assertEquals(1, rover.stopCalls)
        assertFalse(gate.currentStatus().isStopped)

        assertTrue(openSession(gate, "remote-2", now))
        gate.onControlMessage("remote-2", RemoteMessage.Drive(0.4, 0.0))
        now += 50L
        gate.stepOnce(now)
        assertNull(rover.lastManualLinear)

        gate.onControlMessage("remote-2", RemoteMessage.Drive(0.0, 0.0))
        gate.onControlMessage("remote-2", RemoteMessage.Drive(0.4, 0.0))
        now += 50L
        gate.stepOnce(now)
        assertEquals(0.4f * ManualSpeedSetting.MAX_LINEAR_VELOCITY, rover.lastManualLinear!!, 1e-5f)
    }

    @Test
    fun clearAndNewStopInOneStepKeepsBothStopped() {
        // Subcase A: rover cleared and EmergencyStop queued before stepOnce (rover.isStopped not flipped yet).
        var now = 0L
        val roverA = FakeRover()
        val gateA = RemoteGate(rover = roverA, clockMs = { now })
        gateA.stepOnce(now)
        assertTrue(openSession(gateA, "remote-1", now))
        roverA.stopped = true
        now = 50L
        gateA.stepOnce(now)
        assertTrue(gateA.currentStatus().isStopped)

        roverA.stopped = false
        roverA.appliedClears = 1L
        gateA.onControlMessage("remote-1", RemoteMessage.EmergencyStop)
        now = 100L
        gateA.stepOnce(now)
        assertTrue(roverA.stopped)
        assertTrue(gateA.currentStatus().isStopped)

        // Subcase B: rover cleared and EmergencyStop arrived on reader thread too.
        var nowB = 0L
        val roverB = FakeRover()
        val gateB = RemoteGate(rover = roverB, clockMs = { nowB })
        gateB.stepOnce(nowB)
        assertTrue(openSession(gateB, "remote-1", nowB))
        roverB.stopped = true
        nowB = 50L
        gateB.stepOnce(nowB)

        roverB.appliedClears = 1L
        gateB.onControlMessage("remote-1", RemoteMessage.EmergencyStop)
        gateB.onEmergencyStop("remote-1")
        nowB = 100L
        gateB.stepOnce(nowB)
        assertTrue(roverB.stopped)
        assertTrue(gateB.currentStatus().isStopped)
    }

    @Test
    fun navigatorCountsOnlyAppliedClears() = runBlocking {
        val transport = MockTransport().apply { open() }
        var allowClear = true
        val gatedTransport = object : io.github.invinciblexray.andropi.robot.transport.RobotTransport by transport {
            override suspend fun sendRaw(line: String): Boolean {
                if ("CLEAR_ESTOP" in line && !allowClear) {
                    navigatorTriggerStop?.invoke()
                }
                return transport.sendRaw(line)
            }
        }
        val navigator = AutonomousNavigator(commandSender = RoverCommandSender(gatedTransport, minCommandIntervalMs = 0L))
        var now = 10_000L
        val map = LocalSpatialMapper.forHouse().spatialMap
        suspend fun tick(latched: Boolean = false, fault: Boolean = false) {
            now += 100L
            navigator.tick(
                worldModel = NavigationWorldModel(
                    pose = LocalPose(timestampNs = now * 1_000_000L, trackingState = TrackingQuality.TRACKING),
                    spatialMap = map,
                    geometryTrust = GeometryTrustLevel.TRUSTED,
                    timestampMs = now,
                ),
                safetyState = SafetyState.NOMINAL.copy(
                    level = if (fault) io.github.invinciblexray.andropi.core.model.SafetyLevel.EMERGENCY_STOP else io.github.invinciblexray.andropi.core.model.SafetyLevel.NOMINAL,
                    isEmergencyStop = fault,
                    evaluatedAtMs = now,
                    telemetryTimestampMs = now,
                    firmwareEstopLatched = latched,
                ),
                isTransportConnected = true,
                nowMs = now,
            )
        }

        // Requesting clear without applying does not increment.
        navigator.triggerEmergencyStop("test")
        tick(latched = true)
        assertEquals(0L, navigator.appliedClearCount)
        navigator.clearEmergencyStop()
        assertEquals(0L, navigator.appliedClearCount)

        // New stop arriving while CLEAR_ESTOP is sent does not increment.
        allowClear = false
        navigatorTriggerStop = { navigator.triggerEmergencyStop("again") }
        tick(latched = true)
        assertEquals(0L, navigator.appliedClearCount)

        // Applied operator clear increments once.
        allowClear = true
        navigatorTriggerStop = null
        navigator.clearEmergencyStop()
        tick(latched = true)
        assertEquals(1L, navigator.appliedClearCount)

        // Automatic fault recovery without pendingClearEstop does not increment.
        tick(fault = true)
        tick(latched = true, fault = false)
        assertEquals(1L, navigator.appliedClearCount)
    }

    private var navigatorTriggerStop: (() -> Unit)? = null

    @Test
    fun screenModeChangesSyncToRemoteControlWithoutReenteringAndBlockDriveInAutonomous() {
        var now = 0L
        val rover = FakeRover().apply { isAutonomous = false }
        val gate = RemoteGate(rover = rover, clockMs = { now })
        gate.stepOnce(now)
        assertTrue(openSession(gate, "remote-1", now))

        gate.onControlMessage("remote-1", RemoteMessage.Drive(0.0, 0.0))
        gate.onControlMessage("remote-1", RemoteMessage.Drive(0.5, 0.0))
        now = 50L
        gate.stepOnce(now)
        assertNotNull(rover.lastManualLinear)

        // Screen switches to AUTONOMOUS: status updates, active drive clears, no re-enter, Drive blocked.
        rover.isAutonomous = true
        now = 100L
        gate.stepOnce(now)
        assertEquals(ControlMode.AUTONOMOUS, gate.currentStatus().mode)
        assertNull(rover.lastManualLinear)
        assertEquals(0, rover.keepGoalCalls)

        gate.onControlMessage("remote-1", RemoteMessage.Drive(0.8, 0.0))
        now = 150L
        gate.stepOnce(now)
        assertNull(rover.lastManualLinear)

        // Screen switches back to MANUAL: status updates, no re-enter, zero needed before Drive.
        rover.isAutonomous = false
        now = 200L
        gate.stepOnce(now)
        assertEquals(ControlMode.MANUAL, gate.currentStatus().mode)
        assertEquals(0, rover.enterManualCalls)

        gate.onControlMessage("remote-1", RemoteMessage.Drive(0.4, 0.0))
        now = 250L
        gate.stepOnce(now)
        assertNull(rover.lastManualLinear)

        gate.onControlMessage("remote-1", RemoteMessage.Drive(0.0, 0.0))
        gate.onControlMessage("remote-1", RemoteMessage.Drive(0.4, 0.0))
        now = 300L
        gate.stepOnce(now)
        assertEquals(0.4f * ManualSpeedSetting.MAX_LINEAR_VELOCITY, rover.lastManualLinear!!, 1e-5f)
    }

    @Test
    fun restingScreenStopOlderThanOneSecondDoesNotBlockRemoteButHeldAndFreshStopDo() = runBlocking {
        val transport = MockTransport().apply { open() }
        val sender = RoverCommandSender(transport = transport, minCommandIntervalMs = 0L)
        val navigator = AutonomousNavigator(commandSender = sender)
        val map = LocalSpatialMapper.forHouse().spatialMap
        val base = 10_000L
        fun wmAt(t: Long) = NavigationWorldModel(
            pose = LocalPose(timestampNs = t * 1_000_000L, trackingState = TrackingQuality.TRACKING),
            spatialMap = map,
            geometryTrust = GeometryTrustLevel.TRUSTED,
            timestampMs = t,
        )
        fun safetyAt(t: Long) = SafetyState.NOMINAL.copy(evaluatedAtMs = t, telemetryTimestampMs = t)

        // Fresh resting screen STOP blocks remote; pendingManualCommand and arbiter agree.
        navigator.setManualCommand(MotionCommand.STOP.copy(source = "OPERATOR_MANUAL_STOP"), nowMs = base)
        navigator.setRemoteManualCommand(MotionCommand(0.4f, 0f), holdMs = 250L, nowMs = base + 500L)
        assertEquals(0f, navigator.pendingManualCommand!!.linearVelocityMps, 1e-5f)
        assertEquals(0f, navigator.tick(wmAt(base + 500L), safetyAt(base + 500L), true, base + 500L).command.linearVelocityMps, 1e-5f)

        // Exactly 1 s still counts as fresh.
        navigator.setRemoteManualCommand(MotionCommand(0.4f, 0f), holdMs = 250L, nowMs = base + 1_000L)
        assertEquals(0f, navigator.pendingManualCommand!!.linearVelocityMps, 1e-5f)
        assertEquals(0f, navigator.tick(wmAt(base + 1_000L), safetyAt(base + 1_000L), true, base + 1_000L).command.linearVelocityMps, 1e-5f)

        // Older than 1 s does not block remote; pendingManualCommand and arbiter agree.
        navigator.setRemoteManualCommand(MotionCommand(0.4f, 0f), holdMs = 250L, nowMs = base + 1_001L)
        assertEquals(0.4f, navigator.pendingManualCommand!!.linearVelocityMps, 1e-5f)
        assertEquals(0.4f, navigator.tick(wmAt(base + 1_001L), safetyAt(base + 1_001L), true, base + 1_001L).command.linearVelocityMps, 1e-5f)

        // Held screen button still counts against remote.
        navigator.setManualCommand(MotionCommand(0.2f, 0f, source = "OPERATOR_MANUAL"), holdMs = 600L, nowMs = base + 1_100L)
        navigator.setRemoteManualCommand(MotionCommand(0.5f, 0f), holdMs = 250L, nowMs = base + 1_150L)
        assertEquals(0.2f, navigator.pendingManualCommand!!.linearVelocityMps, 1e-5f)
        assertEquals(0.2f, navigator.tick(wmAt(base + 1_150L), safetyAt(base + 1_150L), true, base + 1_150L).command.linearVelocityMps, 1e-5f)

        // Screen alone with resting STOP older than 1 s behaves as today.
        navigator.clearRemoteManualCommand()
        navigator.setManualCommand(MotionCommand.STOP.copy(source = "OPERATOR_MANUAL_STOP"), nowMs = base + 2_000L)
        assertNotNull(navigator.pendingManualCommand)
        assertEquals(0f, navigator.tick(wmAt(base + 5_000L), safetyAt(base + 5_000L), true, base + 5_000L).command.linearVelocityMps, 1e-5f)
        assertNotNull(navigator.pendingManualCommand)

        // Legacy backend STOP (REMOTE_MANUAL, no hold) older than 1 s still blocks remote.
        navigator.setManualCommand(MotionCommand.STOP.copy(source = AutonomousNavigator.REMOTE_MANUAL), nowMs = base + 6_000L)
        navigator.setRemoteManualCommand(MotionCommand(0.4f, 0f), holdMs = 250L, nowMs = base + 8_000L)
        assertEquals(0f, navigator.pendingManualCommand!!.linearVelocityMps, 1e-5f)
        assertEquals(0f, navigator.tick(wmAt(base + 8_000L), safetyAt(base + 8_000L), true, base + 8_000L).command.linearVelocityMps, 1e-5f)
    }

    @Test
    fun threeConsecutiveGateFailuresTriggerEmergencyStopOnceWithReason() {
        val rover = FakeRover().apply { failState = true }
        val gate = RemoteGate(rover = rover, clockMs = { 0L })

        gate.runStepSafely(0L)
        gate.runStepSafely(50L)
        assertEquals(0, rover.stopCalls)
        assertEquals(2, rover.clearManualCalls)

        gate.runStepSafely(100L)
        assertEquals(1, rover.stopCalls)
        assertNotNull(rover.lastStopReason)
        assertTrue(rover.lastStopReason!!.contains("boom"))
        assertTrue(rover.lastStopReason!!.contains("3"))

        // Still failing: does not trigger again.
        gate.runStepSafely(150L)
        assertEquals(1, rover.stopCalls)

        // Recover once, then two failures stay below the threshold.
        rover.failState = false
        gate.runStepSafely(200L)
        rover.failState = true
        gate.runStepSafely(250L)
        gate.runStepSafely(300L)
        assertEquals(1, rover.stopCalls)
    }
}
