package io.github.invinciblexray.andropi.nav

import io.github.invinciblexray.andropi.control.safety.SafetyController
import io.github.invinciblexray.andropi.core.config.RoverBrainConfig
import io.github.invinciblexray.andropi.core.model.Esp32SensorState
import io.github.invinciblexray.andropi.core.model.ManualSpeedSetting
import io.github.invinciblexray.andropi.core.model.MotionCommand
import io.github.invinciblexray.andropi.core.model.SafetyLevel
import io.github.invinciblexray.andropi.core.model.SafetyState
import io.github.invinciblexray.andropi.esp32.transport.MockTransport
import io.github.invinciblexray.andropi.localization.TrackingQuality
import io.github.invinciblexray.andropi.nav.arbiter.CommandArbiter
import io.github.invinciblexray.andropi.nav.arbiter.CommandPriority
import io.github.invinciblexray.andropi.nav.transport.RoverCommandSender
import kotlinx.coroutines.runBlocking
import kotlinx.serialization.json.Json
import kotlinx.serialization.json.jsonObject
import kotlinx.serialization.json.jsonPrimitive
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertTrue
import org.junit.Before
import org.junit.Test

/**
 * End-to-end unit tests verifying:
 * 1. Manual speed settings (Slow, Normal, Fast) map deterministically to target PWM duty cycles (64, 128, 255).
 * 2. Speed propagation across RoverCommandSender into the continuous DRIVE{v,w} payload
 *    (F5; replaced the legacy SET_SPEED + MOVE_FORWARD / MOVE_BACKWARD pair, same v on the wire).
 * 3. Symmetric forward/reverse direction preservation without secondary scaling factors.
 * 4. SafetyController and CommandArbiter regression checks (STOP, CAUTION speed clamping, fault override).
 */
class ManualSpeedMappingTest {

    private lateinit var mockTransport: MockTransport
    private lateinit var sender: RoverCommandSender

    @Before
    fun setUp() = runBlocking {
        mockTransport = MockTransport()
        mockTransport.open()
        sender = RoverCommandSender(
            transport = mockTransport,
            minCommandIntervalMs = 0L,
            heartbeatIntervalMs = 1_000L,
        )
    }

    // ========================================================================
    // 1. MANUAL SPEED ENUM & PWM TARGET MAPPING
    // ========================================================================

    @Test
    fun manualSpeedSettings_map_to_exact_target_pwm_and_percentages() {
        // Slow: 64/255 duty (25% relative target)
        val slow = ManualSpeedSetting.SLOW
        assertEquals(0, slow.tier)
        assertEquals("SLOW", slow.label)
        assertEquals(64, slow.targetPwm)
        assertEquals(25, slow.relativeTargetPercent)
        assertEquals(64f / 255f, slow.linearVelocityMps, 1e-6f)

        // Normal: 128/255 duty (50% relative target)
        val normal = ManualSpeedSetting.NORMAL
        assertEquals(1, normal.tier)
        assertEquals("NORM", normal.label)
        assertEquals(128, normal.targetPwm)
        assertEquals(50, normal.relativeTargetPercent)
        assertEquals(128f / 255f, normal.linearVelocityMps, 1e-6f)

        // Fast: 255/255 duty (100% relative target)
        val fast = ManualSpeedSetting.FAST
        assertEquals(2, fast.tier)
        assertEquals("FAST", fast.label)
        assertEquals(255, fast.targetPwm)
        assertEquals(100, fast.relativeTargetPercent)
        assertEquals(1.0f, fast.linearVelocityMps, 1e-6f)
    }

    @Test
    fun manualSpeedSettings_fromTier_resolves_correctly_with_fallback() {
        assertEquals(ManualSpeedSetting.SLOW, ManualSpeedSetting.fromTier(0))
        assertEquals(ManualSpeedSetting.FAST, ManualSpeedSetting.fromTier(2))
        assertEquals(ManualSpeedSetting.NORMAL, ManualSpeedSetting.fromTier(1))
        assertEquals(ManualSpeedSetting.NORMAL, ManualSpeedSetting.fromTier(-1)) // default fallback
        assertEquals(ManualSpeedSetting.NORMAL, ManualSpeedSetting.fromTier(99)) // default fallback
    }

    @Test
    fun manualSpeedSettings_computePwm_matches_hardware_targets_and_exceeds_deadband() {
        // ESP32 Deadband threshold is 45 duty
        val deadbandThreshold = ManualSpeedSetting.PWM_MIN_THRESHOLD
        assertEquals(45, deadbandThreshold)

        val slowPwm = ManualSpeedSetting.computePwm(ManualSpeedSetting.SLOW.linearVelocityMps)
        val normalPwm = ManualSpeedSetting.computePwm(ManualSpeedSetting.NORMAL.linearVelocityMps)
        val fastPwm = ManualSpeedSetting.computePwm(ManualSpeedSetting.FAST.linearVelocityMps)

        assertEquals(64, slowPwm)
        assertEquals(128, normalPwm)
        assertEquals(255, fastPwm)

        assertTrue("Slow PWM ($slowPwm) must overcome static friction threshold ($deadbandThreshold)", slowPwm > deadbandThreshold)
        assertTrue("Normal PWM ($normalPwm) must overcome static friction threshold ($deadbandThreshold)", normalPwm > deadbandThreshold)
        assertTrue("Fast PWM ($fastPwm) must equal max resolution (255)", fastPwm == 255)
    }

    // ========================================================================
    // 2. PROTOCOL PAYLOAD SERIALIZATION FOR MANUAL SPEEDS
    // ========================================================================

    @Test
    fun commandSender_transmits_exact_slow_speed_and_forward_frames() = runBlocking {
        val slowCmd = MotionCommand(
            linearVelocityMps = ManualSpeedSetting.SLOW.linearVelocityMps,
            angularVelocityRadS = 0.0f,
            source = "OPERATOR_MANUAL",
        )
        val success = sender.sendCommand(slowCmd, nowMs = 1726612800000L, force = true)
        assertTrue(success)
        // F5: one continuous DRIVE frame (was SET_SPEED + MOVE_FORWARD). Same v, w = 0, so the
        // firmware's applyMotion(v, 0) -> roundf(|v| / 1.0 * 255) still yields PWM 64.
        assertEquals(1, mockTransport.sentRawLines.size)

        val driveDoc = Json.parseToJsonElement(mockTransport.sentRawLines[0]).jsonObject

        assertEquals("DRIVE", driveDoc["command"]?.jsonPrimitive?.content)
        val driveVal = driveDoc["v"]?.jsonPrimitive?.content?.toFloatOrNull() ?: Float.NaN
        assertEquals(64f / 255f, driveVal, 0.001f)
        val turnVal = driveDoc["w"]?.jsonPrimitive?.content?.toFloatOrNull() ?: Float.NaN
        assertEquals(0.0f, turnVal, 0.0f)
        assertEquals("Wire v must map to the verified PWM", 64, ManualSpeedSetting.computePwm(driveVal))
    }

    @Test
    fun commandSender_transmits_exact_normal_speed_and_forward_frames() = runBlocking {
        val normalCmd = MotionCommand(
            linearVelocityMps = ManualSpeedSetting.NORMAL.linearVelocityMps,
            angularVelocityRadS = 0.0f,
            source = "OPERATOR_MANUAL",
        )
        val success = sender.sendCommand(normalCmd, nowMs = 1726612800000L, force = true)
        assertTrue(success)
        // F5: one continuous DRIVE frame (was SET_SPEED + MOVE_FORWARD). Same v, w = 0, so the
        // firmware's applyMotion(v, 0) -> roundf(|v| / 1.0 * 255) still yields PWM 128.
        assertEquals(1, mockTransport.sentRawLines.size)

        val driveDoc = Json.parseToJsonElement(mockTransport.sentRawLines[0]).jsonObject

        assertEquals("DRIVE", driveDoc["command"]?.jsonPrimitive?.content)
        val driveVal = driveDoc["v"]?.jsonPrimitive?.content?.toFloatOrNull() ?: Float.NaN
        assertEquals(128f / 255f, driveVal, 0.001f)
        val turnVal = driveDoc["w"]?.jsonPrimitive?.content?.toFloatOrNull() ?: Float.NaN
        assertEquals(0.0f, turnVal, 0.0f)
        assertEquals("Wire v must map to the verified PWM", 128, ManualSpeedSetting.computePwm(driveVal))
    }

    @Test
    fun commandSender_transmits_exact_fast_speed_and_forward_frames() = runBlocking {
        val fastCmd = MotionCommand(
            linearVelocityMps = ManualSpeedSetting.FAST.linearVelocityMps,
            angularVelocityRadS = 0.0f,
            source = "OPERATOR_MANUAL",
        )
        val success = sender.sendCommand(fastCmd, nowMs = 1726612800000L, force = true)
        assertTrue(success)
        // F5: one continuous DRIVE frame (was SET_SPEED + MOVE_FORWARD). Same v, w = 0, so the
        // firmware's applyMotion(v, 0) -> roundf(|v| / 1.0 * 255) still yields PWM 255.
        assertEquals(1, mockTransport.sentRawLines.size)

        val driveDoc = Json.parseToJsonElement(mockTransport.sentRawLines[0]).jsonObject

        assertEquals("DRIVE", driveDoc["command"]?.jsonPrimitive?.content)
        val driveVal = driveDoc["v"]?.jsonPrimitive?.content?.toFloatOrNull() ?: Float.NaN
        assertEquals(1.0f, driveVal, 0.001f)
        val turnVal = driveDoc["w"]?.jsonPrimitive?.content?.toFloatOrNull() ?: Float.NaN
        assertEquals(0.0f, turnVal, 0.0f)
        assertEquals("Wire v must map to the verified PWM", 255, ManualSpeedSetting.computePwm(driveVal))
    }

    // ========================================================================
    // 3. DIRECTION PRESERVATION (REVERSE & STOP)
    // ========================================================================

    @Test
    fun commandSender_preserves_symmetric_reverse_direction_for_all_tiers() = runBlocking {
        for (setting in ManualSpeedSetting.values()) {
            mockTransport.sentRawLines.clear()
            val revCmd = MotionCommand(
                linearVelocityMps = -setting.linearVelocityMps,
                angularVelocityRadS = 0.0f,
                source = "OPERATOR_MANUAL",
            )
            val ok = sender.sendCommand(revCmd, nowMs = 1726612800000L, force = true)
            assertTrue("Reverse command for ${setting.label} must be valid", ok)
            // F5: one DRIVE frame with negative v (was SET_SPEED |v| + MOVE_BACKWARD -v).
            assertEquals(1, mockTransport.sentRawLines.size)

            val driveDoc = Json.parseToJsonElement(mockTransport.sentRawLines[0]).jsonObject

            assertEquals("DRIVE", driveDoc["command"]?.jsonPrimitive?.content)
            val driveVal = driveDoc["v"]?.jsonPrimitive?.content?.toFloatOrNull() ?: Float.NaN
            assertEquals("DRIVE v must preserve negative sign", -setting.linearVelocityMps, driveVal, 0.001f)
            assertEquals(
                "Reverse PWM magnitude must equal forward target for ${setting.label}",
                setting.targetPwm,
                ManualSpeedSetting.computePwm(driveVal),
            )
        }
    }

    @Test
    fun commandSender_stop_command_emits_single_clean_stop_frame() = runBlocking {
        val stopCmd = MotionCommand.STOP.copy(source = "OPERATOR_MANUAL_STOP")
        val ok = sender.sendCommand(stopCmd, nowMs = 1726612800000L, force = true)
        assertTrue(ok)
        assertEquals(1, mockTransport.sentRawLines.size)

        val doc = Json.parseToJsonElement(mockTransport.sentRawLines[0]).jsonObject
        assertEquals("STOP", doc["command"]?.jsonPrimitive?.content)
        assertEquals("STOP", doc["type"]?.jsonPrimitive?.content)
        assertEquals(0.0f, doc["value"]?.jsonPrimitive?.content?.toFloatOrNull() ?: Float.NaN, 0.001f)
    }

    // ========================================================================
    // 4. SAFETY CONTROLLER & ARBITER INTEGRATION
    // ========================================================================

    @Test
    fun safetyController_nominal_mode_permits_full_fast_speed() {
        val controller = SafetyController(transport = mockTransport)
        val safetyState = controller.evaluate(
            esp32 = Esp32SensorState(ultrasonicFrontM = 3.0f),
            phone = null,
            visibilityScore = 0.95f,
            isTransportConnected = true,
        )

        assertEquals(SafetyLevel.NOMINAL, safetyState.level)
        assertFalse(safetyState.isEmergencyStop)
        assertEquals(1.0f, safetyState.speedLimitMps, 0.001f)

        val arbiter = CommandArbiter()
        val fastManual = MotionCommand(
            linearVelocityMps = ManualSpeedSetting.FAST.linearVelocityMps,
            source = "OPERATOR_MANUAL",
        )
        val arbitrated = arbiter.arbitrate(
            hardwareEStop = false,
            safetyState = safetyState,
            isTransportConnected = true,
            localizationQuality = TrackingQuality.TRACKING,
            manualEmergencyStop = false,
            manualCommand = fastManual,
        )

        assertEquals(CommandPriority.PRIORITY_7_AUTONOMOUS_MOTION, arbitrated.activePriority)
        assertEquals(1.0f, arbitrated.command.linearVelocityMps, 0.001f)
    }

    @Test
    fun safetyController_caution_mode_clamps_fast_speed_to_safe_limit() {
        val controller = SafetyController(
            transport = mockTransport,
            config = RoverBrainConfig(slowDownDistanceM = 1.5f),
        )
        val now = 1000L
        val cautionTelemetry = Esp32SensorState(
            ultrasonicFrontM = 1.2f,
            timestampMs = now,
        )
        val safetyState = controller.evaluate(
            esp32 = cautionTelemetry,
            phone = null,
            visibilityScore = 0.95f,
            isTransportConnected = true,
            nowMs = now,
        )

        assertEquals(SafetyLevel.CAUTION, safetyState.level)
        assertEquals(0.35f, safetyState.speedLimitMps, 0.01f)

        val arbiter = CommandArbiter()
        val fastManual = MotionCommand(
            linearVelocityMps = ManualSpeedSetting.FAST.linearVelocityMps,
            source = "OPERATOR_MANUAL",
        )
        val arbitrated = arbiter.arbitrate(
            hardwareEStop = false,
            safetyState = safetyState,
            isTransportConnected = true,
            localizationQuality = TrackingQuality.TRACKING,
            manualEmergencyStop = false,
            manualCommand = fastManual,
        )

        assertEquals("Fast speed must be clamped to caution speed limit of 0.35 m/s", 0.35f, arbitrated.command.linearVelocityMps, 0.01f)
    }

    @Test
    fun commandArbiter_emergency_and_fault_states_override_manual_motion() {
        val arbiter = CommandArbiter()
        val fastManual = MotionCommand(
            linearVelocityMps = ManualSpeedSetting.FAST.linearVelocityMps,
            source = "OPERATOR_MANUAL",
        )

        // 1. Hardware E-Stop takes top priority
        val hwEstopResult = arbiter.arbitrate(
            hardwareEStop = true,
            safetyState = SafetyState.NOMINAL,
            isTransportConnected = true,
            localizationQuality = TrackingQuality.TRACKING,
            manualEmergencyStop = false,
            manualCommand = fastManual,
        )
        assertEquals(CommandPriority.PRIORITY_1_HARDWARE_ESTOP, hwEstopResult.activePriority)
        assertTrue(hwEstopResult.command.emergencyStop)

        // 2. Transport disconnected overrides manual motion
        val linkLostResult = arbiter.arbitrate(
            hardwareEStop = false,
            safetyState = SafetyState.NOMINAL,
            isTransportConnected = false,
            localizationQuality = TrackingQuality.TRACKING,
            manualEmergencyStop = false,
            manualCommand = fastManual,
        )
        assertEquals(CommandPriority.PRIORITY_3_COMMUNICATION_FAILURE, linkLostResult.activePriority)
        assertEquals(0.0f, linkLostResult.command.linearVelocityMps, 0.001f)

        // 3. Normal conditions accept manual motion
        val normalResult = arbiter.arbitrate(
            hardwareEStop = false,
            safetyState = SafetyState.NOMINAL,
            isTransportConnected = true,
            localizationQuality = TrackingQuality.TRACKING,
            manualEmergencyStop = false,
            manualCommand = fastManual,
        )
        assertEquals(CommandPriority.PRIORITY_7_AUTONOMOUS_MOTION, normalResult.activePriority)
        assertEquals(1.0f, normalResult.command.linearVelocityMps, 0.001f)
    }
}
