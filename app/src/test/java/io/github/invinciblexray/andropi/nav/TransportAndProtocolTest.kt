package io.github.invinciblexray.andropi.nav

import io.github.invinciblexray.andropi.core.model.MotionCommand
import io.github.invinciblexray.andropi.core.model.SafetyState
import io.github.invinciblexray.andropi.esp32.transport.MockTransport
import io.github.invinciblexray.andropi.localization.LocalPose
import io.github.invinciblexray.andropi.localization.TrackingQuality
import io.github.invinciblexray.andropi.mapping.LocalSpatialMap
import io.github.invinciblexray.andropi.mapping.MapCellState
import io.github.invinciblexray.andropi.nav.model.LocalGoal
import io.github.invinciblexray.andropi.nav.model.NavigationWorldModel
import io.github.invinciblexray.andropi.nav.state.NavigationState
import io.github.invinciblexray.andropi.nav.transport.RoverCommandSender
import io.github.invinciblexray.andropi.vision.GeometryTrustLevel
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
 * Deterministic unit tests covering:
 * T. Command timeout & keepalive
 * U. Invalid command parameter rejection
 * V. Monotonic command sequence numbers
 * W. Heartbeat transmission
 * Y. Mock transport simulation (end-to-end navigator execution)
 * Z. ESP32 protocol compatibility & JSON frame validation
 */
class TransportAndProtocolTest {

    private lateinit var mockTransport: MockTransport
    private lateinit var sender: RoverCommandSender

    @Before
    fun setUp() = runBlocking {
        mockTransport = MockTransport()
        mockTransport.open()
        sender = RoverCommandSender(mockTransport, minCommandIntervalMs = 50L, heartbeatIntervalMs = 1000L)
    }

    // --- U. INVALID COMMAND REJECTION TESTS ---
    @Test
    fun testCommandSender_RejectsNanAndInfiniteVelocities() = runBlocking {
        val nanCmd = MotionCommand(linearVelocityMps = Float.NaN)
        val success = sender.sendCommand(nanCmd)

        assertFalse("Command sender must reject NaN velocities", success)
        // Should transmit emergency/failsafe stop
        assertTrue("Sender must transmit safe stop upon rejecting invalid command", mockTransport.sentRawLines.isNotEmpty())
        val lastLine = mockTransport.sentRawLines.last()
        assertTrue(lastLine.contains("\"STOP\""))
    }

    @Test
    fun testCommandSender_RejectsOutOfRangeSpeeds() = runBlocking {
        val excessiveCmd = MotionCommand(linearVelocityMps = 5.0f) // > 1.0 m/s limit
        val success = sender.sendCommand(excessiveCmd)

        assertFalse("Command sender must reject out-of-range speed", success)
    }

    // --- V. MONOTONIC SEQUENCE NUMBER TESTS ---
    @Test
    fun testCommandSender_MonotonicallyIncrementsSequenceNumbers() = runBlocking {
        sender.sendCommand(MotionCommand(linearVelocityMps = 0.20f), force = true)
        sender.sendCommand(MotionCommand(linearVelocityMps = 0.25f), force = true)

        assertTrue(mockTransport.sentRawLines.size >= 2)

        val json1 = Json.parseToJsonElement(mockTransport.sentRawLines[0]).jsonObject
        val json2 = Json.parseToJsonElement(mockTransport.sentRawLines[1]).jsonObject

        val seq1 = json1["seq"]?.jsonPrimitive?.content?.toLongOrNull() ?: 0L
        val seq2 = json2["seq"]?.jsonPrimitive?.content?.toLongOrNull() ?: 0L

        assertTrue("Sequence numbers must be monotonically increasing ($seq2 > $seq1)", seq2 > seq1)
    }

    // --- T & W. HEARTBEAT / KEEPALIVE TESTS ---
    @Test
    fun testHeartbeat_TransmitsWhenIdleExceedsInterval() = runBlocking {
        val t0 = 1000L
        sender.sendCommand(MotionCommand.STOP, nowMs = t0, force = true)
        mockTransport.sentRawLines.clear()

        // 500ms later: within 1000ms heartbeat interval -> no ping sent
        val sentEarly = sender.maybeSendHeartbeat(nowMs = t0 + 500L)
        assertFalse(sentEarly)
        assertTrue(mockTransport.sentRawLines.isEmpty())

        // 1100ms later: exceeds 1000ms heartbeat interval -> ping must be sent to satisfy ESP32 watchdog
        val sentLate = sender.maybeSendHeartbeat(nowMs = t0 + 1100L)
        assertTrue("Heartbeat must be sent after interval elapsed", sentLate)
        assertEquals(1, mockTransport.sentRawLines.size)
        assertTrue(mockTransport.sentRawLines[0].contains("\"ping\""))
    }

    @Test
    fun testCommandSender_SuppressesIdenticalCommandsWithinHeartbeatInterval() = runBlocking {
        val t0 = 1000L
        val cmd = MotionCommand.STOP
        assertTrue(sender.sendCommand(cmd, nowMs = t0))
        assertEquals(1, mockTransport.sentRawLines.size)
        mockTransport.sentRawLines.clear()

        // 100ms later (normal 10Hz tick), same command
        assertTrue(sender.sendCommand(cmd, nowMs = t0 + 100L))
        assertTrue("Identical command within heartbeat interval must be suppressed", mockTransport.sentRawLines.isEmpty())

        // 500ms later, same command
        assertTrue(sender.sendCommand(cmd, nowMs = t0 + 500L))
        assertTrue("Identical command within heartbeat interval must be suppressed", mockTransport.sentRawLines.isEmpty())

        // Different command arrives 550ms later -> must transmit immediately!
        val fwdCmd = MotionCommand(linearVelocityMps = 0.20f)
        assertTrue(sender.sendCommand(fwdCmd, nowMs = t0 + 550L))
        // F5: motion is now ONE continuous DRIVE frame (was SET_SPEED + MOVE_FORWARD = 2 frames).
        assertEquals("Changed command must transmit immediately", 1, mockTransport.sentRawLines.size)
        assertTrue(mockTransport.sentRawLines[0].contains("\"DRIVE\""))
    }

    // --- Z. ESP32 PROTOCOL COMPATIBILITY TESTS ---
    @Test
    fun testProtocolCompatibility_JsonMatchesFirmwareSchema() = runBlocking {
        sender.sendCommand(MotionCommand.EMERGENCY_STOP, nowMs = 1726612800000L, force = true)

        val lastLine = mockTransport.sentRawLines.last()
        val doc = Json.parseToJsonElement(lastLine).jsonObject

        // Firmware expects command/type, value, and optionally seq, timestamp_ms
        assertEquals("EMERGENCY_STOP", doc["command"]?.jsonPrimitive?.content)
        assertEquals("EMERGENCY_STOP", doc["type"]?.jsonPrimitive?.content)
        val valueFloat: Float = doc["value"]?.jsonPrimitive?.content?.toFloatOrNull() ?: 0f
        assertEquals(1.0f, valueFloat, 0.01f)
        assertNotNull(doc["seq"])
        assertNotNull(doc["timestamp_ms"])
    }

    @Test
    // Firmware processCommand() in esp32_controller/firmware/rover_esp32_firmware.ino
    // reads the command name from "command" (then "type"/"cmd") and, for DRIVE, the "v", "w",
    // "ttl_ms" and "seq" keys; each newline-delimited frame is parsed separately.
    // F5: manual forward used to be SET_SPEED + MOVE_FORWARD; it is now a single DRIVE frame
    // carrying the same v (0.15) and w = 0.
    fun manualForwardCommand_ProducesFirmwareCompatibleSpeedAndDirectionFrames() = runBlocking {
        val diagnostics = mutableListOf<String>()
        val diagnosticSender = RoverCommandSender(
            transport = mockTransport,
            minCommandIntervalMs = 0L,
            onDiagnostic = diagnostics::add,
        )
        diagnosticSender.sendCommand(
            MotionCommand(linearVelocityMps = 0.15f, source = "OPERATOR_MANUAL"),
            nowMs = 1726612800000L,
            force = true,
        )

        assertEquals(1, mockTransport.sentRawLines.size)
        assertEquals(
            """{"command":"DRIVE","type":"DRIVE","v":0.1500,"w":0.0000,"ttl_ms":500,"seq":1,"timestamp_ms":1726612800000}""",
            mockTransport.sentRawLines[0],
        )
        val drive = Json.parseToJsonElement(mockTransport.sentRawLines[0]).jsonObject

        assertEquals("DRIVE", drive["command"]?.jsonPrimitive?.content)
        assertEquals("DRIVE", drive["type"]?.jsonPrimitive?.content)
        assertEquals(0.15f, drive["v"]?.jsonPrimitive?.content?.toFloatOrNull() ?: Float.NaN, 0.0001f)
        assertEquals(0.0f, drive["w"]?.jsonPrimitive?.content?.toFloatOrNull() ?: Float.NaN, 0.0001f)
        assertNotNull(drive["seq"])
        assertNotNull(drive["ttl_ms"])
        assertNotNull(drive["timestamp_ms"])
        assertTrue(diagnostics.any { it.contains("TX stage=drive") && it.contains(mockTransport.sentRawLines[0]) })
        assertTrue(diagnostics.contains("TX_RESULT stage=drive write_success=true"))
    }

    // --- Y. MOCK TRANSPORT END-TO-END SIMULATION TEST ---
    @Test
    fun testMockSimulation_AutonomousNavigatorExecutesRoute() = runBlocking {
        val map = LocalSpatialMap()
        // Clear 2m path ahead
        for (column in map.cells) {
            for (cell in column.filter { it.mapXM in -0.5f..2.5f && it.mapYM in -0.5f..0.5f }) {
                cell.state = MapCellState.FREE
                cell.confidence = 0.95f
            }
        }

        val navigator = AutonomousNavigator(commandSender = sender)
        val initialPose = LocalPose(xM = 0.0f, yM = 0.0f, yawDeg = 0.0f, trackingState = TrackingQuality.TRACKING)
        val worldModel = NavigationWorldModel(
            pose = initialPose,
            spatialMap = map,
            geometryTrust = GeometryTrustLevel.TRUSTED,
            timestampMs = System.currentTimeMillis(),
        )

        // Set local goal at 1.0m ahead
        val goal = LocalGoal(targetX = 1.0f, targetY = 0.0f)
        val goalResult = navigator.setGoal(goal, worldModel)
        assertTrue("Goal should be accepted", goalResult.isValid)
        assertEquals(NavigationState.READY, navigator.stateMachine.currentState)

        // Run navigation tick
        val arbitrated = navigator.tick(
            worldModel = worldModel,
            safetyState = SafetyState.NOMINAL,
            isTransportConnected = true,
        )

        // Verify navigator transitions to active NAVIGATING and generates forward motion
        assertEquals(NavigationState.NAVIGATING, navigator.stateMachine.currentState)
        assertTrue("Linear speed should be positive", arbitrated.command.linearVelocityMps > 0f)
        assertTrue("Raw lines sent across mock link should contain motor command", mockTransport.sentRawLines.isNotEmpty())
    }

    @Test
    fun testCommandSender_SendsClearEstopFrame() = runBlocking {
        val ok = sender.sendClearEstop(nowMs = 1726612800000L)
        assertTrue("sendClearEstop must succeed", ok)
        assertEquals(1, mockTransport.sentRawLines.size)
        val doc = Json.parseToJsonElement(mockTransport.sentRawLines[0]).jsonObject
        assertEquals("CLEAR_ESTOP", doc["command"]?.jsonPrimitive?.content)
        assertEquals("CLEAR_ESTOP", doc["type"]?.jsonPrimitive?.content)
    }

    @Test
    fun testAutonomousNavigator_ClearEstopTransmitsClearEstopFrame() = runBlocking {
        val navigator = AutonomousNavigator(commandSender = sender)
        navigator.triggerEmergencyStop("Test e-stop")
        assertEquals(NavigationState.ESTOP, navigator.stateMachine.currentState)

        mockTransport.sentRawLines.clear()
        navigator.clearEmergencyStop()

        val nowMs = 1726612800000L
        val worldModel = NavigationWorldModel(
            pose = LocalPose(xM = 0.0f, yM = 0.0f, yawDeg = 0.0f, trackingState = TrackingQuality.TRACKING),
            spatialMap = LocalSpatialMap(),
            geometryTrust = GeometryTrustLevel.TRUSTED,
            timestampMs = nowMs,
        )
        val safetyWithoutTelemetry = SafetyState.NOMINAL.copy(evaluatedAtMs = nowMs)
        navigator.tick(
            worldModel = worldModel,
            safetyState = safetyWithoutTelemetry,
            isTransportConnected = true,
            nowMs = nowMs,
        )
        assertEquals(NavigationState.ESTOP, navigator.stateMachine.currentState)
        assertFalse(mockTransport.sentRawLines.any { it.contains("CLEAR_ESTOP") })
        mockTransport.sentRawLines.clear()

        navigator.tick(
            worldModel = worldModel,
            safetyState = safetyWithoutTelemetry.copy(telemetryTimestampMs = nowMs),
            isTransportConnected = true,
            nowMs = nowMs,
        )

        assertTrue("Navigator tick must send CLEAR_ESTOP after clearEmergencyStop", mockTransport.sentRawLines.isNotEmpty())
        val clearLine = mockTransport.sentRawLines.first()
        val doc = Json.parseToJsonElement(clearLine).jsonObject
        assertEquals("CLEAR_ESTOP", doc["command"]?.jsonPrimitive?.content)
    }
}

