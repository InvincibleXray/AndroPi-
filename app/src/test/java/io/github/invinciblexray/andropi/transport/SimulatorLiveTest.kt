package io.github.invinciblexray.andropi.transport

import io.github.invinciblexray.andropi.bridge.BridgeCodec
import io.github.invinciblexray.andropi.control.safety.SafetyController
import io.github.invinciblexray.andropi.core.ImuReading
import io.github.invinciblexray.andropi.core.model.Esp32SensorState
import io.github.invinciblexray.andropi.core.model.MotionCommand
import io.github.invinciblexray.andropi.core.model.PhoneSensorState
import io.github.invinciblexray.andropi.esp32.transport.WifiTransport
import io.github.invinciblexray.andropi.mapping.LocalSpatialMap
import io.github.invinciblexray.andropi.nav.AutonomousNavigator
import io.github.invinciblexray.andropi.nav.model.NavigationWorldModel
import io.github.invinciblexray.andropi.nav.safety.RoverSafetyInputs
import io.github.invinciblexray.andropi.nav.state.NavigationState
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

    /** Same chain as the app's navigation loop, with the phone in a hand and its camera covered. */
    @Test
    fun manual_drive_works_with_the_phone_off_the_rover(): Unit = runBlocking {
        val host = System.getenv("ANDROPI_SIM_HOST").orEmpty()
        assumeTrue("ANDROPI_SIM_HOST not set", host.isNotEmpty())
        val scope = CoroutineScope(SupervisorJob() + Dispatchers.IO)
        val wifi = WifiTransport(scope = scope)
        val manager = RoverTransportManager(FakeMediumTransport("ESP32 USB", TransportType.USB), wifi, scope = scope)
        val navigator = AutonomousNavigator(commandSender = RoverCommandSender(manager))
        val safety = SafetyController(manager)
        suspend fun run(ticks: Int) = repeat(ticks) {
            val now = System.currentTimeMillis()
            val up = manager.status.value.isConnected
            val rover = if (up) manager.latestTelemetry else null
            val inputs = RoverSafetyInputs.select(
                simulatorMode = manager.simulatorMode,
                hasGoal = navigator.activeGoal.value != null,
                worldModel = NavigationWorldModel(spatialMap = LocalSpatialMap(), timestampMs = 0L),
                phone = PhoneSensorState(imu = ImuReading(pitchDeg = 80f), timestampMs = now),
                visibilityScore = 0.02f,
                rover = rover,
            )
            navigator.tick(inputs.worldModel, safety.evaluate(rover, inputs.phone, inputs.visibilityScore, up, now), up, now)
            delay(100)
        }
        fun ticks() = manager.latestTelemetry!!.wheelTicksLeft ?: 0L
        fun manual(v: Float) = navigator.setManualCommand(MotionCommand(linearVelocityMps = v, source = "OPERATOR_MANUAL"))
        try {
            run(3) // app is open before the simulator is linked: held in E-STOP
            assertEquals(NavigationState.ESTOP, navigator.stateMachine.currentState)
            manager.setSimulatorMode(true) { wifi.configureSimulator(true, host) }
            assertTrue(manager.open())
            manager.sendRaw("{\"command\":\"SENSOR_ENABLE\",\"id\":\"enc\",\"on\":true}")
            run(8)
            var before = ticks()
            manual(-0.5f)
            run(10)
            assertTrue("reverse must move: ${navigator.lastSafetyVerdict.value}", ticks() < before - 200)
            before = ticks()
            manual(0.5f)
            run(10)
            assertTrue("forward must move: ${navigator.lastSafetyVerdict.value}", ticks() > before + 200)

            navigator.triggerEmergencyStop()
            run(8)
            assertTrue(manager.latestTelemetry!!.firmwareEstopLatched)
            before = ticks()
            manual(0.5f)
            run(6)
            assertEquals("E-STOP must hold until cleared", before, ticks())
            navigator.setManualCommand(null)
            navigator.clearEmergencyStop()
            run(5)
            before = ticks()
            manual(-0.5f)
            run(10)
            assertTrue("must move again after clear", ticks() < before - 200)
        } finally {
            manager.close()
            scope.cancel()
        }
    }
}
