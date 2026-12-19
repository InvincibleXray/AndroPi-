package io.github.invinciblexray.andropi.transport

import io.github.invinciblexray.andropi.bridge.BridgeCodec
import io.github.invinciblexray.andropi.core.model.Esp32SensorState
import io.github.invinciblexray.andropi.core.model.MotionCommand
import io.github.invinciblexray.andropi.esp32.transport.WifiTransport
import io.github.invinciblexray.andropi.nav.transport.RoverCommandSender
import io.github.invinciblexray.andropi.robot.transport.RoverTransportManager
import io.github.invinciblexray.andropi.robot.transport.TransportType
import kotlinx.coroutines.CoroutineScope
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.SupervisorJob
import kotlinx.coroutines.cancel
import kotlinx.coroutines.delay
import kotlinx.coroutines.runBlocking
import kotlinx.coroutines.withTimeout
import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Assume.assumeTrue
import org.junit.Test

/**
 * The app's real transport and command sender against the running PC simulator.
 * Skipped unless `ANDROPI_SIM_HOST` is set (e.g. 127.0.0.1 with `npm start` running).
 */
class SimulatorLiveTest {

    @Test
    fun drives_stops_and_latches_estop_in_the_live_simulator(): Unit = runBlocking {
        val host = System.getenv("ANDROPI_SIM_HOST").orEmpty()
        assumeTrue("ANDROPI_SIM_HOST not set", host.isNotEmpty())
        val scope = CoroutineScope(SupervisorJob() + Dispatchers.IO)
        val usb = FakeMediumTransport("ESP32 USB", TransportType.USB)
        val wifi = WifiTransport(scope = scope)
        val manager = RoverTransportManager(usbTransport = usb, wifiTransport = wifi, scope = scope)
        val sender = RoverCommandSender(manager, minCommandIntervalMs = 0L)
        suspend fun await(what: String, check: (Esp32SensorState) -> Boolean) = try {
            withTimeout(4000) { while (manager.latestTelemetry?.let(check) != true) delay(20) }
        } catch (e: Exception) {
            throw AssertionError("$what, last=${manager.latestTelemetry}", e)
        }
        try {
            manager.setSimulatorMode(true) { wifi.configureSimulator(true, host) }
            assertTrue(manager.open())
            assertEquals(TransportType.MOCK, manager.type)
            manager.sendRaw(BridgeCodec.encodeCommand("CLEAR_ESTOP", 1f))
            manager.sendRaw("{\"command\":\"SENSOR_ENABLE\",\"id\":\"enc\",\"on\":true}")
            await("encoders on") { it.wheelTicksLeft != null && !it.firmwareEstopLatched }

            val before = manager.latestTelemetry!!.wheelTicksLeft!!
            repeat(10) {
                assertTrue(sender.sendCommand(MotionCommand(linearVelocityMps = -0.5f), force = true))
                delay(100)
            }
            await("wheels turned") { (it.wheelTicksLeft ?: before) < before - 200 }

            assertTrue(sender.sendCommand(MotionCommand.EMERGENCY_STOP, force = true))
            await("E-stop latched") { it.firmwareEstopLatched }
            delay(700)
            val stopped = manager.latestTelemetry!!.wheelTicksLeft
            manager.sendRaw("{\"command\":\"DRIVE\",\"v\":0.5,\"w\":0,\"ttl_ms\":500}")
            delay(500)
            assertEquals("must not move while latched", stopped, manager.latestTelemetry!!.wheelTicksLeft)
            manager.sendRaw(BridgeCodec.encodeCommand("CLEAR_ESTOP", 1f))
            await("E-stop cleared") { !it.firmwareEstopLatched }
            assertTrue(usb.sentRawLines.isEmpty())
        } finally {
            manager.close()
            scope.cancel()
        }
    }
}
