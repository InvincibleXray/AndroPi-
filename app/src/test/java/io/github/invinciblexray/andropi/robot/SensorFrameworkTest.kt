package io.github.invinciblexray.andropi.robot

import io.github.invinciblexray.andropi.bridge.BridgeCodec
import io.github.invinciblexray.andropi.bridge.BridgeParse
import io.github.invinciblexray.andropi.bridge.toSensorState
import io.github.invinciblexray.andropi.core.model.Esp32SensorState
import io.github.invinciblexray.andropi.esp32.transport.MockTransport
import io.github.invinciblexray.andropi.nav.transport.RoverCommandSender
import io.github.invinciblexray.andropi.robot.sensors.SensorHealth
import io.github.invinciblexray.andropi.robot.sensors.SensorRegistry
import kotlinx.coroutines.runBlocking
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Test

/**
 * P1 sensor framework (protocol 1.2): CAPS parsing, honest telemetry (no fake values),
 * SensorRegistry health / ON-OFF mirroring, and the GET_CAPS / SENSOR_ENABLE commands.
 * Lines below mirror what sensors/sensor_hub.cpp formats (firmware NOT compiled/run here).
 */
class SensorFrameworkTest {

    private val capsLine =
        "{\"type\":\"CAPS\",\"fw\":\"1.2.0\",\"proto\":\"1.2\",\"reflex_stop_m\":0.15,\"sensors\":[" +
            "{\"id\":\"us_front\",\"kind\":\"ULTRASONIC\",\"status\":\"ONLINE\",\"enabled\":true}," +
            "{\"id\":\"tof_front\",\"kind\":\"TOF\",\"status\":\"NO_DRIVER\",\"enabled\":false}," +
            "{\"id\":\"enc\",\"kind\":\"WHEEL_ENCODER\",\"status\":\"UNVERIFIED\",\"enabled\":false}," +
            "{\"id\":\"imu_ext\",\"kind\":\"IMU\",\"status\":\"ABSENT\",\"enabled\":false}]}"

    // ---- BridgeCodec ---------------------------------------------------------------------

    @Test
    fun parseCaps_readsFirmwareSensorReport() {
        val caps = BridgeCodec.parseCaps(capsLine)
        assertNotNull(caps)
        assertEquals("1.2.0", caps!!.firmwareVersion)
        assertEquals("1.2", caps.protocolVersion)
        assertEquals(0.15f, caps.reflexStopM!!, 0.0001f)
        assertEquals(4, caps.sensors.size)
        val us = caps.sensors.first { it.id == "us_front" }
        assertEquals("ULTRASONIC", us.kind)
        assertEquals("ONLINE", us.status)
        assertTrue(us.enabled)
    }

    @Test
    fun capsLine_isANoticeForTheTelemetryParser() {
        assertTrue(BridgeCodec.parse(capsLine, 0L) is BridgeParse.Notice)
    }

    @Test
    fun parseCaps_ignoresTelemetryAndGarbage() {
        assertNull(BridgeCodec.parseCaps("{\"uptime_ms\":10,\"estop\":false}"))
        assertNull(BridgeCodec.parseCaps("[BOOT] CAPS soon"))
        assertNull(BridgeCodec.parseCaps("{\"type\":\"CAPS\",\"sensors\":"))
    }

    @Test
    fun heartbeatOnlyTelemetry_isAccepted_withNoFakeSensorValues() {
        // Firmware 1.2 with no optional sensors ON: no ranges, no IMU. Must still count as a live
        // link (otherwise telemetry goes stale and the safety layer E-stops a healthy rover).
        val parse = BridgeCodec.parse(
            "{\"uptime_ms\":1234,\"estop\":false,\"estop_latched\":false,\"seq\":3,\"pwm_l\":0,\"pwm_r\":0}",
            5L,
        )
        assertTrue(parse is BridgeParse.Ok)
        val state = (parse as BridgeParse.Ok).telemetry.toSensorState(5L)
        assertNull(state.ultrasonicFrontM)
        assertNull(state.chassisImuPitchDeg)
        assertNull("absent IMU must not look like a level chassis", state.chassisImuRollDeg)
        assertEquals(1234L, state.uptimeMs)
    }

    @Test
    fun sensorHubFields_areParsedAndMapped() {
        val parse = BridgeCodec.parse(
            "{\"uptime_ms\":1,\"estop\":false,\"tof_front\":0.412,\"enc_l\":120,\"enc_r\":-7,\"enc_ok\":true}",
            9L,
        )
        val t = (parse as BridgeParse.Ok).telemetry
        assertEquals(0.412f, t.tofFront!!, 0.0001f)
        assertEquals(120L, t.encLeftTicks)
        assertEquals(-7L, t.encRightTicks)
        assertEquals(true, t.encVerified)
        val s = t.toSensorState(9L)
        assertEquals(0.412f, s.tofFrontM!!, 0.0001f)
        assertEquals(0.412f, s.minObstacleM!!, 0.0001f)
        assertEquals(120L, s.wheelTicksLeft)
    }

    @Test
    fun encodeSensorCommands_areValidFrames() {
        assertEquals("{\"command\":\"GET_CAPS\",\"type\":\"GET_CAPS\"}", BridgeCodec.encodeGetCaps())
        val on = BridgeCodec.encodeSensorEnable("us_front", true)
        assertTrue(on.contains("\"command\":\"SENSOR_ENABLE\""))
        assertTrue(on.contains("\"id\":\"us_front\""))
        assertTrue(on.contains("\"on\":true"))
        assertTrue(BridgeCodec.encodeSensorEnable("enc", false).contains("\"on\":false"))
    }

    // ---- SensorRegistry --------------------------------------------------------------------

    @Test
    fun registry_withoutRover_showsOnlyPhoneImu() {
        val reg = SensorRegistry()
        val panel = reg.state.value
        assertFalse(panel.roverConnected)
        assertEquals(listOf(SensorRegistry.ID_PHONE_IMU), panel.sensors.map { it.id })
        assertFalse(panel.sensors.single().switchable)
    }

    @Test
    fun registry_mapsCapsToHealth() {
        val reg = SensorRegistry()
        reg.onConnected(true, 0L)
        reg.onCaps(BridgeCodec.parseCaps(capsLine)!!, 0L)
        reg.onTelemetry(Esp32SensorState(ultrasonicFrontM = 0.8f), 10L)

        val byId = reg.state.value.sensors.associateBy { it.id }
        assertEquals(SensorHealth.ONLINE, byId.getValue("us_front").health)
        assertEquals("0.80 m", byId.getValue("us_front").valueText)
        assertEquals(SensorHealth.NO_DRIVER, byId.getValue("tof_front").health)
        assertEquals(SensorHealth.DISABLED, byId.getValue("enc").health)
        assertEquals(SensorHealth.ABSENT, byId.getValue("imu_ext").health)
        assertEquals("1.2.0", reg.state.value.firmwareVersion)
    }

    @Test
    fun registry_rangeSensorWithoutEcho_isOnlineButShowsNoValue() {
        val reg = SensorRegistry(staleAfterMs = 1_000L)
        reg.onConnected(true, 0L)
        reg.onCaps(BridgeCodec.parseCaps(capsLine)!!, 0L)
        reg.onTelemetry(Esp32SensorState(ultrasonicFrontM = 0.8f), 0L)
        reg.refresh(5_000L)
        val us = reg.state.value.sensors.first { it.id == "us_front" }
        assertEquals(SensorHealth.ONLINE, us.health)
        assertEquals("no echo in range", us.valueText)
    }

    @Test
    fun registry_enabledImuWithoutReadings_isStale() {
        val caps = BridgeCodec.parseCaps(capsLine.replace(
            "{\"id\":\"imu_ext\",\"kind\":\"IMU\",\"status\":\"ABSENT\",\"enabled\":false}",
            "{\"id\":\"imu_ext\",\"kind\":\"IMU\",\"status\":\"ONLINE\",\"enabled\":true}",
        ))!!
        val reg = SensorRegistry()
        reg.onConnected(true, 0L)
        reg.onCaps(caps, 0L)
        assertEquals(SensorHealth.STALE, reg.state.value.sensors.first { it.id == "imu_ext" }.health)
        reg.onTelemetry(Esp32SensorState(chassisImuPitchDeg = 1f, chassisImuRollDeg = 2f), 100L)
        assertEquals(SensorHealth.ONLINE, reg.state.value.sensors.first { it.id == "imu_ext" }.health)
    }

    @Test
    fun registry_enableRequest_isPendingUntilCapsConfirms() {
        val reg = SensorRegistry()
        reg.onConnected(true, 0L)
        reg.onCaps(BridgeCodec.parseCaps(capsLine)!!, 0L)
        reg.onEnableRequested("enc", true, 1L)
        assertTrue(reg.state.value.sensors.first { it.id == "enc" }.pending)

        val confirmed = BridgeCodec.parseCaps(capsLine.replace(
            "\"status\":\"UNVERIFIED\",\"enabled\":false",
            "\"status\":\"UNVERIFIED\",\"enabled\":true",
        ))!!
        reg.onCaps(confirmed, 2L)
        val enc = reg.state.value.sensors.first { it.id == "enc" }
        assertFalse(enc.pending)
        assertTrue(enc.enabled)
        assertEquals(SensorHealth.UNVERIFIED, enc.health)
    }

    @Test
    fun registry_disconnect_clearsRoverSensors() {
        val reg = SensorRegistry()
        reg.onConnected(true, 0L)
        reg.onCaps(BridgeCodec.parseCaps(capsLine)!!, 0L)
        reg.onConnected(false, 1L)
        assertEquals(listOf(SensorRegistry.ID_PHONE_IMU), reg.state.value.sensors.map { it.id })
    }

    @Test
    fun registry_connectedWithoutCaps_flagsOldFirmware() {
        val reg = SensorRegistry()
        reg.onConnected(true, 0L)
        assertTrue(reg.state.value.firmwareWithoutAutoDetect)
    }

    // ---- RoverCommandSender ----------------------------------------------------------------

    @Test
    fun sender_sendsGetCapsAndSensorEnable_andRejectsBadIds() = runBlocking {
        val transport = MockTransport()
        transport.open()
        val sender = RoverCommandSender(transport, minCommandIntervalMs = 0L)

        assertTrue(sender.requestCapabilities())
        assertTrue(sender.sendSensorEnable("us_front", true))
        assertFalse(sender.sendSensorEnable("bad id\",\"command\":\"DRIVE", true))

        assertTrue(transport.sentRawLines.any { it.contains("GET_CAPS") })
        assertTrue(transport.sentRawLines.any { it.contains("SENSOR_ENABLE") && it.contains("us_front") })
        assertFalse(transport.sentRawLines.any { it.contains("bad id") })
        assertNull("sensor commands are not motion", sender.lastSentMotion)
    }
}
