package io.github.invinciblexray.andropi.control

import io.github.invinciblexray.andropi.control.safety.SafetyController
import io.github.invinciblexray.andropi.core.config.RoverBrainConfig
import io.github.invinciblexray.andropi.core.ImuReading
import io.github.invinciblexray.andropi.core.model.Esp32SensorState
import io.github.invinciblexray.andropi.core.model.MotionCommand
import io.github.invinciblexray.andropi.core.model.PhoneSensorState
import io.github.invinciblexray.andropi.core.model.SafetyLevel
import io.github.invinciblexray.andropi.core.model.SensorStatus
import io.github.invinciblexray.andropi.esp32.transport.MockTransport
import kotlinx.coroutines.test.runTest
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Before
import org.junit.Test

class SafetyControllerTest {

    private lateinit var transport: MockTransport
    private lateinit var safetyController: SafetyController

    @Before
    fun setUp() {
        transport = MockTransport()
        safetyController = SafetyController(
            transport = transport,
            config = RoverBrainConfig(
                maxTiltDeg = 25.0f,
                eStopDistanceM = 0.5f,
                slowDownDistanceM = 1.5f,
                minVisibilityScore = 0.10f,
            )
        )
    }

    @Test
    fun disconnectedTransport_forcesEmergencyStop() {
        val verdict = safetyController.evaluate(
            esp32 = Esp32SensorState(ultrasonicFrontM = 2.0f),
            phone = null,
            visibilityScore = 0.8f,
            isTransportConnected = false,
        )

        assertEquals(SafetyLevel.EMERGENCY_STOP, verdict.level)
        assertTrue(verdict.isEmergencyStop)
        assertEquals(0.0f, verdict.speedLimitMps, 0.001f)
        assertTrue(verdict.reasons.any { it.contains("disconnected", ignoreCase = true) })
    }

    @Test
    fun roverLatch_isReportedOnlyFromFreshTelemetry() {
        val now = 50_000L
        fun check(ageMs: Long, pitch: Float? = null) = safetyController.evaluate(
            esp32 = Esp32SensorState(firmwareEstopLatched = true, timestampMs = now - ageMs, chassisImuPitchDeg = pitch, chassisImuRollDeg = pitch),
            phone = null,
            visibilityScore = null,
            isTransportConnected = true,
            nowMs = now,
        )
        assertEquals(true, check(100).firmwareEstopLatched)
        assertEquals(false, check(100).onlyTelemetryStale)
        assertEquals("too old to be believed", null, check(1_500).firmwareEstopLatched)
        assertTrue(check(1_500).holdStill)
        assertEquals(null, check(3_500).firmwareEstopLatched)
        assertEquals(true, check(3_500).onlyTelemetryStale)
        val dark = safetyController.evaluate(
            esp32 = Esp32SensorState(timestampMs = now - 3_500), phone = null, visibilityScore = 0f, isTransportConnected = true, nowMs = now,
        )
        assertEquals("darkness is a fault of its own", false, dark.onlyTelemetryStale)
    }

    // C6 (engine core review 2026-12-16): a close FRONT obstacle used to escalate to
    // EMERGENCY_STOP, which also blocked reversing / turning away -> deadlock in front of a wall.
    // It now blocks forward motion only; reverse and turning stay allowed.
    @Test
    fun criticalFrontObstacle_blocksForwardOnly_notEmergencyStop() {
        val verdict = safetyController.evaluate(
            esp32 = Esp32SensorState(ultrasonicFrontM = 0.35f), // < 0.5m
            phone = null,
            visibilityScore = 0.8f,
            isTransportConnected = true,
        )

        assertEquals(SafetyLevel.CAUTION, verdict.level)
        assertFalse(verdict.isEmergencyStop)
        assertTrue(verdict.forwardBlocked)
        assertEquals(0.0f, verdict.limitForward(0.3f), 0.0001f)
        assertEquals(-0.2f, verdict.limitForward(-0.2f), 0.0001f)
        assertTrue(verdict.reasons.any { it.contains("critical proximity", ignoreCase = true) })
    }

    @Test
    fun criticalSideObstacle_limitsForwardSpeedButDoesNotBlock() {
        val verdict = safetyController.evaluate(
            esp32 = Esp32SensorState(ultrasonicFrontM = 3.0f, ultrasonicLeftM = 0.3f),
            phone = null,
            visibilityScore = 0.8f,
            isTransportConnected = true,
        )

        assertEquals(SafetyLevel.CAUTION, verdict.level)
        assertFalse(verdict.isEmergencyStop)
        assertFalse(verdict.forwardBlocked)
        val limited = verdict.limitForward(0.5f)
        assertTrue("side-close forward speed must be limited, was $limited", limited in 0.01f..0.15f)
    }

    @Test
    fun tofFrontRange_alsoBlocksForward() {
        val verdict = safetyController.evaluate(
            esp32 = Esp32SensorState(tofFrontM = 0.2f),
            phone = null,
            visibilityScore = 0.8f,
            isTransportConnected = true,
        )

        assertTrue(verdict.forwardBlocked)
        assertFalse(verdict.isEmergencyStop)
    }

    @Test
    fun cautionObstacleProximity_reducesSpeedLimit() {
        val verdict = safetyController.evaluate(
            esp32 = Esp32SensorState(ultrasonicFrontM = 1.1f), // 0.5m < dist < 1.5m
            phone = null,
            visibilityScore = 0.8f,
            isTransportConnected = true,
        )

        assertEquals(SafetyLevel.CAUTION, verdict.level)
        assertFalse(verdict.isEmergencyStop)
        assertTrue(verdict.speedLimitMps <= 0.35f)
    }

    @Test
    fun excessiveVehicleTilt_triggersRolloverEmergencyStop() {
        fun reading(atMs: Long) = safetyController.evaluate(
            esp32 = null,
            phone = PhoneSensorState(
                imuStatus = SensorStatus.ACTIVE,
                imu = ImuReading(axG = 0f, ayG = 0.5f, azG = 0.8f, pitchDeg = 28.0f, rollDeg = 5.0f, timestamp = atMs) // > 25°
            ),
            visibilityScore = 0.9f,
            isTransportConnected = true,
            nowMs = atMs,
        )
        assertTrue("stands at once", reading(10_000L).holdStill)
        reading(10_100L)
        val verdict = reading(10_200L)

        assertEquals(SafetyLevel.EMERGENCY_STOP, verdict.level)
        assertTrue(verdict.reasons.any { it.contains("rollover", ignoreCase = true) })
    }

    private fun see(score: Float?, nowMs: Long) = safetyController.evaluate(
        esp32 = Esp32SensorState(ultrasonicFrontM = 3.0f, timestampMs = nowMs),
        phone = null,
        visibilityScore = score,
        isTransportConnected = true,
        nowMs = nowMs,
    )

    @Test
    fun zeroAtmosphericVisibility_triggersEmergencyStop() {
        // Holds still at once, E-stop when it lasts 3 s (1 s until 2026-12-23, changed at the operator's wish).
        assertTrue(see(0.05f, 10_000L).holdStill)
        assertTrue(see(0.05f, 12_900L).holdStill)
        val verdict = see(0.05f, 13_000L)

        assertEquals(SafetyLevel.EMERGENCY_STOP, verdict.level)
        assertTrue(verdict.reasons.any { it.contains("visibility", ignoreCase = true) })
        assertEquals("stays on while nothing is seen", SafetyLevel.EMERGENCY_STOP, see(0.05f, 15_000L).level)
        assertEquals(SafetyLevel.NOMINAL, see(0.8f, 15_100L).level)
    }

    @Test
    fun oneUnclearPicture_holdsStillWithoutEmergencyStop() = runTest {
        val blurred = see(0.05f, 10_000L)
        assertEquals(SafetyLevel.CAUTION, blurred.level)
        assertTrue(blurred.holdStill)
        assertEquals(0f, blurred.speedLimitMps, 0f)
        val clear = see(0.5f, 10_900L)
        assertFalse(clear.holdStill)
        assertEquals(SafetyLevel.NOMINAL, clear.level)
        assertFalse("counted afresh after a clear picture", see(0.05f, 11_100L).isEmergencyStop)

        transport.open()
        safetyController.dispatchCommand(MotionCommand(linearVelocityMps = -0.3f, angularVelocityRadS = 0.6f), visibilityScore = 0.05f)
        val sent = transport.sentCommands.last()
        assertEquals(0f, sent.linearVelocityMps, 0f)
        assertEquals("no turning either", 0f, sent.angularVelocityRadS, 0f)
    }

    @Test
    fun nominalClearConditions_permitFullSpeedMotion() = runTest {
        transport.open()
        val proposed = MotionCommand(linearVelocityMps = 0.8f, angularVelocityRadS = 0.0f)

        val success = safetyController.dispatchCommand(
            proposed = proposed,
            esp32 = Esp32SensorState(ultrasonicFrontM = 3.5f),
            phone = PhoneSensorState(
                imuStatus = SensorStatus.ACTIVE,
                imu = ImuReading(axG = 0f, ayG = 0f, azG = 1f, pitchDeg = 2.0f, rollDeg = 1.0f)
            ),
            visibilityScore = 0.85f,
        )

        assertTrue(success)
        assertEquals(1, transport.sentCommands.size)
        val sent = transport.sentCommands.first()
        assertEquals(0.8f, sent.linearVelocityMps, 0.001f)
        assertFalse(sent.emergencyStop)
    }

    @Test
    fun cautionCondition_clampsForwardVelocity() = runTest {
        transport.open()
        val highSpeedProposed = MotionCommand(linearVelocityMps = 1.0f, angularVelocityRadS = 0.0f)

        val success = safetyController.dispatchCommand(
            proposed = highSpeedProposed,
            esp32 = Esp32SensorState(ultrasonicFrontM = 1.0f), // Caution zone
            visibilityScore = 0.7f,
        )

        assertTrue(success)
        val sent = transport.sentCommands.first()
        assertTrue(sent.linearVelocityMps <= 0.35f)
        assertFalse(sent.emergencyStop)
    }

    // C6: front obstacle -> forward is zeroed (not an E-stop latch), so the operator /
    // navigator can still back away.
    @Test
    fun criticalFrontObstacle_dispatchZeroesForward_notEStop() = runTest {
        transport.open()
        val highSpeedProposed = MotionCommand(linearVelocityMps = 1.0f, angularVelocityRadS = 0.0f)

        val success = safetyController.dispatchCommand(
            proposed = highSpeedProposed,
            esp32 = Esp32SensorState(ultrasonicFrontM = 0.2f), // < 0.5m critical
            visibilityScore = 0.7f,
        )

        assertTrue(success)
        val sent = transport.sentCommands.first()
        assertFalse(sent.emergencyStop)
        assertEquals(0.0f, sent.linearVelocityMps, 0.0001f)
    }

    @Test
    fun criticalFrontObstacle_dispatchStillAllowsReverse() = runTest {
        transport.open()
        val reverse = MotionCommand(linearVelocityMps = -0.2f, angularVelocityRadS = 0.0f)

        val success = safetyController.dispatchCommand(
            proposed = reverse,
            esp32 = Esp32SensorState(ultrasonicFrontM = 0.2f),
            visibilityScore = 0.7f,
        )

        assertTrue(success)
        val sent = transport.sentCommands.first()
        assertFalse(sent.emergencyStop)
        assertTrue("reverse must pass, was ${sent.linearVelocityMps}", sent.linearVelocityMps < 0f)
    }

    @Test
    fun staleTelemetry_escalatesToEmergencyStopWhenTransportConnected() {
        val now = System.currentTimeMillis()
        val staleEsp32 = Esp32SensorState(
            ultrasonicFrontM = 3.0f,
            timestampMs = now - 3_100L, // older than a gap in the Wi-Fi
        )

        val verdict = safetyController.evaluate(
            esp32 = staleEsp32,
            phone = null,
            visibilityScore = 0.85f,
            isTransportConnected = true,
            nowMs = now,
        )

        assertEquals(SafetyLevel.EMERGENCY_STOP, verdict.level)
        assertTrue(verdict.isEmergencyStop)
        assertTrue(verdict.reasons.any { it.contains("stale", ignoreCase = true) })
    }

    @Test
    fun staleTelemetry_rejectsOutdatedObstacleReadings() {
        val now = System.currentTimeMillis()
        val staleEsp32 = Esp32SensorState(
            ultrasonicFrontM = 0.30f, // Would normally trigger obstacle critical proximity
            timestampMs = now - 2_000L,
        )

        val verdict = safetyController.evaluate(
            esp32 = staleEsp32,
            phone = null,
            visibilityScore = 0.85f,
            isTransportConnected = true,
            nowMs = now,
        )

        assertTrue(verdict.holdStill)
        assertEquals(0f, verdict.speedLimitMps, 0f)
        // Reason must be stale telemetry, NOT obstacle proximity (since stale sensor data is rejected)
        assertTrue(verdict.reasons.any { it.contains("stale", ignoreCase = true) })
        assertFalse(verdict.reasons.any { it.contains("proximity", ignoreCase = true) })
    }
}


