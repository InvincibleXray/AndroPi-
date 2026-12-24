package io.github.invinciblexray.andropi.nav

import io.github.invinciblexray.andropi.core.model.MotionCommand
import io.github.invinciblexray.andropi.core.model.SafetyLevel
import io.github.invinciblexray.andropi.core.model.SafetyState
import io.github.invinciblexray.andropi.esp32.transport.MockTransport
import io.github.invinciblexray.andropi.localization.LocalPose
import io.github.invinciblexray.andropi.localization.TrackingQuality
import io.github.invinciblexray.andropi.mapping.LocalSpatialMap
import io.github.invinciblexray.andropi.nav.model.NavigationWorldModel
import io.github.invinciblexray.andropi.nav.state.NavigationState
import io.github.invinciblexray.andropi.nav.transport.RoverCommandSender
import io.github.invinciblexray.andropi.vision.GeometryTrustLevel
import kotlinx.coroutines.runBlocking
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Before
import org.junit.Test

/**
 * Leaving an E-stop: nothing may move on its own afterwards, and only the operator may release a
 * stop the app did not cause itself. Found on a real phone on 2026-12-20.
 */
class EstopRecoveryTest {

    private lateinit var transport: MockTransport
    private lateinit var navigator: AutonomousNavigator
    private var now = 1_000_000L

    @Before
    fun setUp() = runBlocking {
        transport = MockTransport()
        transport.open()
        navigator = AutonomousNavigator(commandSender = RoverCommandSender(transport))
        transport.sentRawLines.clear()
    }

    /** One 10 Hz tick. [latched] = what the rover's telemetry says, null = no telemetry yet. */
    private suspend fun tick(
        latched: Boolean? = false,
        fault: Boolean = false,
        connected: Boolean = true,
        stale: Boolean = false,
        seesNothing: Boolean = false,
    ) {
        now += 100
        navigator.tick(
            worldModel = NavigationWorldModel(
                pose = LocalPose(trackingState = TrackingQuality.TRACKING),
                spatialMap = LocalSpatialMap(),
                geometryTrust = if (seesNothing) GeometryTrustLevel.UNTRUSTED else GeometryTrustLevel.TRUSTED,
                timestampMs = now,
            ),
            safetyState = SafetyState(
                level = if (fault || stale || !connected) SafetyLevel.EMERGENCY_STOP else SafetyLevel.NOMINAL,
                isEmergencyStop = fault || stale || !connected,
                onlyTelemetryStale = stale && !fault,
                reasons = if (fault) listOf("Excessive vehicle tilt") else emptyList(),
                evaluatedAtMs = now,
                telemetryTimestampMs = now.takeIf { latched != null },
                firmwareEstopLatched = latched,
            ),
            isTransportConnected = connected,
            nowMs = now,
        )
    }

    private fun sent(command: String) = transport.sentRawLines.count { it.contains("\"$command\"") }
    private val state get() = navigator.stateMachine.currentState
    private val forward = MotionCommand(linearVelocityMps = 0.25f, source = "OPERATOR_MANUAL")

    // --- the old drive command must not come back -------------------------------------------

    @Test
    fun clearAfterEstop_doesNotResumeTheOldDriveCommand() = runBlocking {
        navigator.setManualCommand(forward)
        tick()
        assertEquals(1, sent("DRIVE"))

        navigator.triggerEmergencyStop()
        repeat(3) { tick(latched = true) }
        navigator.clearEmergencyStop()
        tick(latched = true)
        assertEquals(1, sent("CLEAR_ESTOP"))
        repeat(20) { tick() }

        assertEquals("rover must stay still until a button is pressed again", 1, sent("DRIVE"))
    }

    @Test
    fun faultStop_doesNotResumeTheOldDriveCommand() = runBlocking {
        navigator.setManualCommand(forward)
        tick()
        tick(fault = true)
        tick(latched = true)
        repeat(20) { tick() }
        assertEquals(1, sent("DRIVE"))
    }

    @Test
    fun driveCommandGivenDuringEstop_isDropped() = runBlocking {
        navigator.triggerEmergencyStop()
        tick()
        navigator.setManualCommand(forward)
        navigator.clearEmergencyStop()
        repeat(20) { tick() }
        assertEquals(0, sent("DRIVE"))
    }

    @Test
    fun buttonHeldThroughEstop_mustBeReleasedFirst() = runBlocking {
        suspend fun hold(ticks: Int, latched: Boolean = false) = repeat(ticks) {
            navigator.setManualCommand(forward, holdMs = 500L, nowMs = now)
            tick(latched)
        }
        hold(2)
        val before = sent("DRIVE")
        navigator.triggerEmergencyStop()
        hold(3, latched = true)
        navigator.clearEmergencyStop()
        hold(20)
        assertEquals(before, sent("DRIVE"))

        navigator.setManualCommand(null) // finger lifted
        tick()
        hold(2)
        assertTrue("a new press drives again", sent("DRIVE") > before)
    }

    // --- only the operator releases a stop --------------------------------------------------

    @Test
    fun appRestart_keepsTheRoverLatched_untilOperatorClears() = runBlocking {
        tick(latched = null, connected = false) // app just opened, no link yet
        tick(latched = null) // connected, first telemetry not here yet
        repeat(30) { tick(latched = true) } // rover was E-stopped before the app closed
        assertEquals("app must never release it by itself", 0, sent("CLEAR_ESTOP"))
        assertEquals(NavigationState.ESTOP, state)

        navigator.clearEmergencyStop()
        tick(latched = true)
        assertEquals(1, sent("CLEAR_ESTOP"))
        repeat(20) { tick() }
        assertEquals(NavigationState.IDLE, state)
    }

    @Test
    fun appStart_withHealthyRover_needsNoClear_andDoesNotLatchIt() = runBlocking {
        tick(latched = null, connected = false)
        repeat(3) { tick(latched = null) }
        assertEquals("a latch set now would hide who set it", 0, sent("EMERGENCY_STOP"))
        repeat(3) { tick() }
        assertEquals(NavigationState.IDLE, state)
        assertEquals(0, sent("CLEAR_ESTOP"))
    }

    @Test
    fun reconnectWithOldTelemetry_doesNotHideAnOperatorStop() = runBlocking {
        tick()
        tick(latched = null, connected = false)
        repeat(3) { tick(latched = null, stale = true) } // only the previous link's telemetry so far
        assertEquals(0, sent("EMERGENCY_STOP"))
        repeat(30) { tick(latched = true) }
        assertEquals(0, sent("CLEAR_ESTOP"))
        assertEquals(NavigationState.ESTOP, state)
    }

    @Test
    fun telemetryThatGoesStaleOnALiveLink_stopsTheRover_withoutLatchingIt() = runBlocking {
        // Until 2026-12-23 it latched the rover. A plain STOP holds it as well, and a latch set by the app was
        // taken for an operator's after the next reconnect: the phone asked for Clear at nearly every start.
        tick()
        repeat(3) { tick(latched = null, stale = true) }
        assertEquals(0, sent("EMERGENCY_STOP"))
        assertTrue(sent("STOP") > 0)
        assertEquals(NavigationState.ESTOP, state)
        repeat(3) { tick() }
        assertEquals(NavigationState.IDLE, state)
    }

    @Test
    fun aLatchSetBySomebodyElse_whileTheRoverWasSilent_isNeverReleasedByTheApp() = runBlocking {
        tick()
        tick(latched = null, fault = true) // a real fault, and no word from the rover whether it is latched
        repeat(30) { tick(latched = true) }
        assertEquals(NavigationState.ESTOP, state)
        assertEquals(0, sent("CLEAR_ESTOP"))
    }

    @Test
    fun aLatchFoundAfterAReconnectBetweenTwoTicks_needsTheOperator() = runBlocking {
        tick()
        tick(fault = true) // the app latches it ...
        navigator.onTransportDisconnected() // ... and loses the link before the next tick
        repeat(30) { tick(latched = true) }
        assertEquals(0, sent("CLEAR_ESTOP"))
        assertEquals(NavigationState.ESTOP, state)
    }

    @Test
    fun waitingForTheCameraAfterConnecting_neverLatchesTheRover_andNeedsNoClear() = runBlocking {
        tick(latched = null, connected = false)
        repeat(100) { tick(seesNothing = true) }
        assertEquals(0, sent("EMERGENCY_STOP"))
        navigator.onTransportDisconnected() // the switch to another mode
        repeat(10) { tick(seesNothing = true) }
        repeat(3) { tick() }
        assertEquals(NavigationState.IDLE, state)
        assertEquals(0, sent("CLEAR_ESTOP"))
    }

    @Test
    fun realFaultBeforeFirstTelemetry_latchesTheRover_andThenNeedsTheOperator() = runBlocking {
        tick(latched = null, connected = false)
        tick(latched = null, fault = true)
        assertEquals(1, sent("EMERGENCY_STOP"))
        repeat(30) { tick(latched = true) }
        assertEquals(0, sent("CLEAR_ESTOP"))
    }

    @Test
    fun latchSeenWhileIdle_stopsTheApp_andWaitsForOperator() = runBlocking {
        tick()
        repeat(30) { tick(latched = true) }
        assertEquals(NavigationState.ESTOP, state)
        assertEquals(0, sent("CLEAR_ESTOP"))
    }

    @Test
    fun faultThatPasses_isReleasedByTheAppThatCausedIt() = runBlocking {
        tick()
        tick(fault = true)
        assertEquals(1, sent("EMERGENCY_STOP"))
        tick(latched = true, fault = true)
        tick(latched = true)
        assertEquals(1, sent("CLEAR_ESTOP"))
        tick(latched = true) // frame that was already on its way
        repeat(20) { tick() }
        assertEquals(NavigationState.IDLE, state)
    }

    @Test
    fun operatorStopDuringAFault_stillNeedsTheOperator() = runBlocking {
        tick()
        tick(fault = true)
        navigator.triggerEmergencyStop()
        repeat(30) { tick(latched = true) }
        assertEquals(0, sent("CLEAR_ESTOP"))
        assertEquals(NavigationState.ESTOP, state)
    }

    @Test
    fun clearThatDidNotReachTheRover_isShownAsStillStopped() = runBlocking {
        navigator.triggerEmergencyStop()
        tick(latched = true)
        navigator.clearEmergencyStop()
        repeat(30) { tick(latched = true) }
        assertEquals(NavigationState.ESTOP, state)
        assertEquals("no silent retry", 1, sent("CLEAR_ESTOP"))
    }

    @Test
    fun clearPressedWithoutAnEstop_doesNotReleaseTheNextOne() = runBlocking {
        tick()
        navigator.clearEmergencyStop()
        tick()
        navigator.triggerEmergencyStop()
        repeat(5) { tick(latched = true) }
        assertEquals(NavigationState.ESTOP, state)
        assertEquals(0, sent("CLEAR_ESTOP"))
    }

    // --- commands from the backend -----------------------------------------------------------

    private fun remote() = navigator.setManualCommand(
        forward.copy(source = AutonomousNavigator.REMOTE_MANUAL), holdMs = AutonomousNavigator.REMOTE_HOLD_MS, nowMs = now,
    )

    @Test
    fun remoteCommand_stopsByItself_whenTheBackendGoesSilent() = runBlocking {
        remote()
        repeat(9) { tick() }
        assertTrue(navigator.lastArbitratedCommand.value!!.command.linearVelocityMps > 0f)
        repeat(3) { tick() }
        assertEquals(0f, navigator.lastArbitratedCommand.value!!.command.linearVelocityMps, 0f)
        assertFalse(transport.sentRawLines.last().contains("\"DRIVE\""))
    }

    @Test
    fun remoteCommandsRunningThroughAnEstop_doNotDrive_butANewOneAfterAPauseDoes() = runBlocking {
        remote(); tick()
        val before = sent("DRIVE")
        navigator.triggerEmergencyStop()
        repeat(3) { remote(); tick(latched = true) }
        navigator.clearEmergencyStop()
        repeat(20) { remote(); tick() }
        assertEquals("still the same stream of commands", before, sent("DRIVE"))
        repeat(12) { tick() }
        remote(); tick()
        assertTrue("a new command drives again", sent("DRIVE") > before)
    }

    // --- dead-man: a held button drives only while it is held --------------------------------

    @Test
    fun heldCommand_expiresWhenItIsNoLongerRefreshed() = runBlocking {
        navigator.setManualCommand(forward, holdMs = 500L, nowMs = now)
        repeat(4) { tick() }
        assertTrue(navigator.lastArbitratedCommand.value!!.command.linearVelocityMps > 0f)
        repeat(3) { tick() }
        assertEquals(0f, navigator.lastArbitratedCommand.value!!.command.linearVelocityMps, 0f)
        assertTrue(sent("STOP") > 0)
        assertFalse(transport.sentRawLines.last().contains("\"DRIVE\""))
    }

    /** The clear is written to a slow link, and in that moment the operator presses STOP again. */
    @Test
    fun stopPressedWhileTheClearIsBeingSent_stays() = runBlocking {
        val slow = object : io.github.invinciblexray.andropi.robot.transport.RobotTransport by transport {
            override suspend fun sendRaw(line: String): Boolean {
                if ("CLEAR_ESTOP" in line) navigator.triggerEmergencyStop()
                return transport.sendRaw(line)
            }
        }
        navigator = AutonomousNavigator(commandSender = RoverCommandSender(slow))
        navigator.triggerEmergencyStop()
        tick(latched = true)
        navigator.clearEmergencyStop()
        tick(latched = true)
        assertEquals(1, sent("CLEAR_ESTOP"))
        assertEquals(NavigationState.ESTOP, state)
        navigator.setManualCommand(forward)
        repeat(20) { tick() }
        assertEquals("nothing drives until it is cleared once more", 0, sent("DRIVE"))
        assertEquals(NavigationState.ESTOP, state)
    }
}
