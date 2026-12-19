package io.github.invinciblexray.andropi.transport

import io.github.invinciblexray.andropi.core.NodeSettings
import io.github.invinciblexray.andropi.core.model.MotionCommand
import io.github.invinciblexray.andropi.esp32.transport.WifiTransport
import io.github.invinciblexray.andropi.robot.transport.RoverTransportManager
import io.github.invinciblexray.andropi.robot.transport.TransportStatus
import io.github.invinciblexray.andropi.robot.transport.TransportType
import java.net.ServerSocket
import java.net.Socket
import java.util.concurrent.CopyOnWriteArrayList
import kotlinx.coroutines.CoroutineScope
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.SupervisorJob
import kotlinx.coroutines.async
import kotlinx.coroutines.cancel
import kotlinx.coroutines.delay
import kotlinx.coroutines.runBlocking
import kotlinx.coroutines.withTimeout
import org.junit.After
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Before
import org.junit.Test

/** The app must never drive a real rover while the operator believes it is a simulation, or vice versa. */
class SimulatorModeTest {

    private val scope = CoroutineScope(SupervisorJob() + Dispatchers.IO)
    private val peers = mutableListOf<Peer>()

    /** Fake rover / simulator: streams telemetry at 20 Hz and records every received line. */
    private inner class Peer(
        simulated: Boolean,
        private val firstLine: String? = null,
        private val telemetryDelayMs: Long = 0,
    ) {
        val server = ServerSocket(0)
        val port: Int get() = server.localPort
        val received = CopyOnWriteArrayList<String>()
        val sockets = CopyOnWriteArrayList<Socket>()
        @Volatile var simFlag = simulated

        init {
            peers += this
            thread {
                while (true) {
                    val s = server.accept()
                    sockets += s
                    thread { s.getInputStream().bufferedReader().forEachLine { received += it } }
                    thread {
                        val w = s.getOutputStream().bufferedWriter()
                        firstLine?.let { w.write(it + "\n"); w.flush() }
                        Thread.sleep(telemetryDelayMs)
                        var t = 0
                        while (true) {
                            t += 50
                            val sim = if (simFlag) ",\"sim\":true" else ""
                            w.write("{\"uptime_ms\":$t,\"estop\":false$sim}\n")
                            w.flush()
                            Thread.sleep(50)
                        }
                    }
                }
            }
        }

        private fun thread(body: () -> Unit) = Thread { runCatching(body) }.apply { isDaemon = true }.start()
    }

    @Before
    fun setUp() {
        WifiTransport.cachedHost = null
    }

    @After
    fun tearDown() {
        WifiTransport.cachedHost = null
        peers.forEach { p -> p.sockets.forEach { runCatching { it.close() } }; runCatching { p.server.close() } }
        scope.cancel()
    }

    private fun wifi(port: Int) = WifiTransport(host = "127.0.0.1", port = port, scope = scope, connectTimeoutMs = 500)

    @Test
    fun simulatorMode_accepts_simulator_and_does_not_cache_its_address(): Unit = runBlocking {
        val peer = Peer(simulated = true)
        val t = wifi(peer.port)
        t.configureSimulator(true, "127.0.0.1")
        assertTrue(t.open())
        assertTrue(t.status.value.isConnected)
        assertNull(WifiTransport.cachedHost)
        assertNull(t.lastSuccessfulHost)
        t.close()
    }

    @Test
    fun simulatorMode_refuses_a_real_rover_without_sending_anything(): Unit = runBlocking {
        val peer = Peer(simulated = false)
        val t = wifi(peer.port)
        t.configureSimulator(true, "127.0.0.1")
        assertFalse(t.open())
        assertFalse(t.status.value.isConnected)
        assertFalse(t.sendRaw("{\"command\":\"DRIVE\",\"v\":0.5}"))
        delay(100)
        assertTrue("real rover received ${peer.received}", peer.received.isEmpty())
    }

    @Test
    fun realMode_refuses_a_simulator(): Unit = runBlocking {
        val peer = Peer(simulated = true, firstLine = "{\"type\":\"CAPS\",\"sim\":true,\"sensors\":[]}")
        val t = wifi(peer.port)
        assertFalse(t.open())
        assertFalse(t.status.value.isConnected)
        assertNull(WifiTransport.cachedHost)
    }

    @Test
    fun realMode_still_accepts_a_real_rover(): Unit = runBlocking {
        val t = wifi(Peer(simulated = false).port)
        assertTrue(t.open())
        t.close()
    }

    @Test
    fun simulatorMode_without_address_never_connects(): Unit = runBlocking {
        val peer = Peer(simulated = true)
        val t = wifi(peer.port)
        t.configureSimulator(true, "  ")
        assertFalse(t.open())
        assertTrue(t.status.value is TransportStatus.Error)
        assertTrue(peer.sockets.isEmpty())
    }

    @Test
    fun simulatorMode_never_falls_back_to_other_hosts(): Unit = runBlocking {
        val peer = Peer(simulated = true)
        val logs = CopyOnWriteArrayList<String>()
        WifiTransport.cachedHost = "127.0.0.1"
        val t = WifiTransport(
            host = "127.0.0.1", port = peer.port, connectTimeoutMs = 300,
            enableSubnetDiscovery = true, onLog = { logs += it }, scope = scope,
        )
        t.configureSimulator(true, "127.0.0.9")
        // 127.0.0.9 is loopback too, so the peer may answer; only the configured host may be tried.
        t.open()
        val tried = logs.filter { "Connecting to" in it }
        assertTrue("$tried", tried.isNotEmpty() && tried.all { "127.0.0.9" in it })
        t.close()
    }

    @Test
    fun link_drops_when_the_peer_stops_being_a_simulator(): Unit = runBlocking {
        val peer = Peer(simulated = true)
        val t = wifi(peer.port)
        t.configureSimulator(true, "127.0.0.1")
        assertTrue(t.open())
        peer.simFlag = false
        withTimeout(2000) { while (t.status.value.isConnected) delay(10) }
    }

    @Test
    fun mode_change_during_open_discards_the_connection(): Unit = runBlocking {
        val peer = Peer(simulated = false, telemetryDelayMs = 500)
        val t = wifi(peer.port)
        val opening = async(Dispatchers.IO) { t.open() }
        // open() first tries one .178 candidate per local network of this PC, so allow for that.
        withTimeout(15_000) { while (peer.sockets.isEmpty()) delay(10) }
        t.configureSimulator(true, "")
        assertFalse(opening.await())
        assertFalse(t.status.value.isConnected)
    }

    @Test
    fun simulatorMode_never_writes_to_usb_after_the_stop(): Unit = runBlocking {
        val peer = Peer(simulated = true)
        val usb = FakeMediumTransport("ESP32 USB", TransportType.USB).apply { setConnected() }
        val w = wifi(peer.port)
        val m = RoverTransportManager(usbTransport = usb, wifiTransport = w, scope = scope)
        assertEquals(TransportType.USB, m.type)

        m.setSimulatorMode(true) { w.configureSimulator(true, "127.0.0.1") }
        assertTrue("USB rover must get a STOP first", usb.sentRawLines.any { "\"STOP\"" in it })
        assertFalse(usb.status.value.isConnected)
        assertEquals(TransportType.MOCK, m.type)
        delay(100)
        usb.sentRawLines.clear()
        usb.sentCommands.clear()

        // Cable is plugged in again while simulating: still ignored.
        usb.setConnected()
        assertTrue(m.open())
        assertEquals(TransportType.MOCK, m.type)
        assertTrue(m.sendRaw("{\"command\":\"DRIVE\",\"v\":0.5}"))
        assertTrue(m.sendCommand(MotionCommand(linearVelocityMps = 0.4f, angularVelocityRadS = 0f)))
        withTimeout(2000) { while (peer.received.none { "DRIVE" in it }) delay(10) }
        // Simulator dies: commands must fail, not move over to USB.
        w.close()
        assertFalse(m.sendRaw("{\"command\":\"DRIVE\",\"v\":0.5}"))
        delay(100)
        assertTrue("USB got ${usb.sentRawLines}", usb.sentRawLines.isEmpty() && usb.sentCommands.isEmpty())
        m.close()
    }

    @Test
    fun leaving_simulatorMode_restores_the_real_rover(): Unit = runBlocking {
        val peer = Peer(simulated = true)
        val usb = FakeMediumTransport("ESP32 USB", TransportType.USB)
        val w = wifi(peer.port)
        val m = RoverTransportManager(usbTransport = usb, wifiTransport = w, scope = scope)
        m.setSimulatorMode(true) { w.configureSimulator(true, "127.0.0.1") }
        assertTrue(m.open())
        m.setSimulatorMode(false) { w.configureSimulator(false, "") }
        assertFalse(w.status.value.isConnected)
        assertFalse(w.open())
        assertTrue(m.open())
        assertEquals(TransportType.USB, m.type)
        m.close()
    }

    @Test
    fun simulator_is_off_by_default_and_address_is_validated() {
        assertFalse(NodeSettings().simulatorMode)
        for (ok in listOf("192.168.1.5", " 10.0.0.12 ", "172.16.255.1")) assertTrue(ok, NodeSettings.isValidSimulatorHost(ok))
        for (bad in listOf("", "192.168.1", "300.1.1.1", "192.168.1.5:8080", "my-pc", "1.2.3.4.5")) {
            assertFalse(bad, NodeSettings.isValidSimulatorHost(bad))
        }
    }
}
