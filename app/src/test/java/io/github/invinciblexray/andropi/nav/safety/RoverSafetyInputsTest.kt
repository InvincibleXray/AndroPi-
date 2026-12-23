package io.github.invinciblexray.andropi.nav.safety

import io.github.invinciblexray.andropi.control.safety.SafetyController
import io.github.invinciblexray.andropi.core.ImuReading
import io.github.invinciblexray.andropi.core.PerceptionObjectType
import io.github.invinciblexray.andropi.core.model.Esp32SensorState
import io.github.invinciblexray.andropi.core.model.MotionCommand
import io.github.invinciblexray.andropi.core.model.PhoneSensorState
import io.github.invinciblexray.andropi.esp32.transport.MockTransport
import io.github.invinciblexray.andropi.localization.LocalPose
import io.github.invinciblexray.andropi.localization.TrackingQuality
import io.github.invinciblexray.andropi.mapping.LocalSpatialMap
import io.github.invinciblexray.andropi.nav.model.NavigationWorldModel
import io.github.invinciblexray.andropi.vision.GeometryTrustLevel
import org.junit.Assert.assertEquals
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertNull
import org.junit.Assert.assertSame
import org.junit.Assert.assertTrue
import org.junit.Test

class RoverSafetyInputsTest {
    private val now = 1_000_000L

    /** Phone held in a hand, camera covered: everything the phone reports says "unsafe". */
    private val badWorld = NavigationWorldModel(
        pose = LocalPose.ORIGIN.copy(trackingState = TrackingQuality.LOST),
        spatialMap = LocalSpatialMap(),
        geometryTrust = GeometryTrustLevel.UNTRUSTED,
        timestampMs = 0L,
    )
    private val tiltedPhone = PhoneSensorState(imu = ImuReading(pitchDeg = 80f, rollDeg = 0f), timestampMs = now)
    private val rover = Esp32SensorState(timestampMs = now - 100)

    private fun drive(
        simulator: Boolean,
        v: Float = 0.5f,
        rover: Esp32SensorState? = this.rover,
        connected: Boolean = true,
        hasGoal: Boolean = false,
    ): SafetyGateVerdict {
        val i = RoverSafetyInputs.select(simulator, hasGoal, badWorld, tiltedPhone, 0.02f, rover)
        val state = SafetyController(MockTransport()).evaluate(rover, i.phone, i.visibilityScore, connected, now)
        return NavigationSafetyGate().vetCommand(MotionCommand(linearVelocityMps = v, source = if (hasGoal) "AUTONOMOUS_NAV" else "OPERATOR_MANUAL"), i.worldModel, state, connected, now)
    }

    @Test
    fun real_rover_inputs_are_passed_through_untouched() {
        val i = RoverSafetyInputs.select(false, false, badWorld, tiltedPhone, 0.02f, rover)
        assertSame(badWorld, i.worldModel)
        assertSame(tiltedPhone, i.phone)
        assertEquals(0.02f, i.visibilityScore)
        assertEquals(SafetyGateAction.ESTOP, drive(simulator = false).action)
    }

    @Test
    fun simulator_ignores_the_phone_camera_and_tilt() {
        val verdict = drive(simulator = true)
        assertEquals(SafetyGateAction.ALLOW, verdict.action)
        assertEquals(0.5f, verdict.safeCommand.linearVelocityMps)
    }

    @Test
    fun simulator_with_an_autonomous_goal_keeps_the_phone_checks() {
        assertEquals(SafetyGateAction.ESTOP, drive(simulator = true, hasGoal = true).action)
    }

    @Test
    fun simulator_still_stops_for_the_simulated_rover() {
        assertEquals(SafetyGateAction.ESTOP, drive(true, connected = false).action)
        assertEquals(SafetyGateAction.STOP, drive(true, rover = rover.copy(timestampMs = now - 1_500)).action)
        assertEquals(SafetyGateAction.ESTOP, drive(true, rover = rover.copy(timestampMs = now - 3_500)).action)
        assertEquals(SafetyGateAction.STOP, drive(true, rover = null).action)
        assertEquals(SafetyGateAction.ESTOP, drive(true, rover = rover.copy(hardwareEStop = true)).action)
        assertEquals(
            SafetyGateAction.ESTOP,
            drive(true, rover = rover.copy(chassisImuPitchDeg = 45f, chassisImuRollDeg = 0f)).action,
        )
    }

    @Test
    fun simulator_wall_blocks_forward_but_not_reverse() {
        val nearWall = rover.copy(ultrasonicFrontM = 0.3f)
        assertEquals(0f, drive(true, v = 0.5f, rover = nearWall).safeCommand.linearVelocityMps)
        assertTrue(drive(true, v = -0.3f, rover = nearWall).safeCommand.linearVelocityMps < 0f)
    }

    @Test
    fun held_reason_is_shown_only_while_held() {
        assertNull(drive(simulator = true).heldReason(true))
        assertTrue(drive(simulator = false).heldReason(false)!!.contains("tilt", ignoreCase = true))
        val estop = SafetyGateVerdict(MotionCommand.EMERGENCY_STOP, SafetyGateAction.ESTOP, listOf(SafetyGateVerdict.ESTOP_COMMANDED))
        assertNotNull(estop.heldReason(false))
        assertTrue(estop.heldReason(true)!!.contains("Clear E-STOP"))
    }
}
