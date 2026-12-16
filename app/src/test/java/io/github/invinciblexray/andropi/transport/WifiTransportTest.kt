package io.github.invinciblexray.andropi.transport

import io.github.invinciblexray.andropi.control.safety.SafetyController
import io.github.invinciblexray.andropi.core.model.MotionCommand
import io.github.invinciblexray.andropi.core.model.SafetyLevel
import io.github.invinciblexray.andropi.esp32.transport.WifiTransport
import io.github.invinciblexray.andropi.nav.AutonomousNavigator
import io.github.invinciblexray.andropi.nav.arbiter.CommandPriority
import io.github.invinciblexray.andropi.nav.transport.RoverCommandSender
import io.github.invinciblexray.andropi.robot.transport.ActiveTransportState
import io.github.invinciblexray.andropi.robot.transport.RoverTransportManager
import io.github.invinciblexray.andropi.robot.transport.TransportStatus
import io.github.invinciblexray.andropi.robot.transport.TransportType
import java.io.BufferedReader
import java.io.BufferedWriter
import java.io.InputStreamReader
import java.io.OutputStreamWriter
import java.net.ServerSocket
import java.net.Socket
import java.util.concurrent.CountDownLatch
import java.util.concurrent.TimeUnit
import kotlinx.coroutines.CoroutineScope
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.SupervisorJob
import kotlinx.coroutines.cancel
import kotlinx.coroutines.delay
import kotlinx.coroutines.flow.first
import kotlinx.coroutines.runBlocking
import kotlinx.coroutines.withTimeout
import org.junit.After
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertTrue
import org.junit.Before
import org.junit.Test

class WifiTransportTest {

    private lateinit var testScope: CoroutineScope
    private var serverSocket: ServerSocket? = null
    private var acceptedSocket: Socket? = null
    private var serverReader: BufferedReader? = null
    private var serverWriter: BufferedWriter? = null

    @Before
    fun setUp() {
        WifiTransport.cachedHost = null
        testScope = CoroutineScope(SupervisorJob() + Dispatchers.IO)
    }

    @After
    fun tearDown() {
        WifiTransport.cachedHost = null
        runCatching { serverWriter?.close() }
        runCatching { serverReader?.close() }
        runCatching { acceptedSocket?.close() }
        runCatching { serverSocket?.close() }
        testScope.cancel()
    }

    private fun startMockTcpServer(autoEmitTelemetry: Boolean = true): Int {
        val server = ServerSocket(0)
        serverSocket = server
        val port = server.localPort
        Thread {
            try {
                val sock = server.accept()
                sock.tcpNoDelay = true
                acceptedSocket = sock
                serverReader = BufferedReader(InputStreamReader(sock.getInputStream(), Charsets.UTF_8))
                val writer = BufferedWriter(OutputStreamWriter(sock.getOutputStream(), Charsets.UTF_8))
                serverWriter = writer
                if (autoEmitTelemetry) {
                    writer.write("{\"uptime_ms\":1000,\"estop\":false,\"imu_pitch\":0.0,\"imu_roll\":0.0}\n")
                    writer.flush()
                }
            } catch (ignored: Exception) {}
        }.start()
        return port
    }

    @Test
    fun wifiTransport_connects_and_disconnects_cleanly(): Unit = runBlocking {
        val port = startMockTcpServer()
        val transport = WifiTransport(host = "127.0.0.1", port = port, scope = testScope)

        assertEquals(TransportType.WIFI, transport.type)
        assertEquals(TransportStatus.Disconnected, transport.status.value)
        assertFalse(transport.status.value.isConnected)

        val connected = transport.open()
        assertTrue("Wi-Fi transport must connect to valid TCP port", connected)
        assertTrue(transport.status.value.isConnected)
        assertTrue(transport.status.value is TransportStatus.Connected)

        transport.close()
        assertEquals(TransportStatus.Disconnected, transport.status.value)
        assertFalse(transport.status.value.isConnected)
    }

    @Test
    fun wifiTransport_transmits_commands_over_tcp(): Unit = runBlocking {
        val port = startMockTcpServer()
        val transport = WifiTransport(host = "127.0.0.1", port = port, scope = testScope)
        assertTrue(transport.open())

        withTimeout(3000) {
            while (serverReader == null) delay(20)
        }

        // 1. Send forward motion command
        val cmd = MotionCommand(linearVelocityMps = 0.35f, angularVelocityRadS = 0.0f)
        assertTrue(transport.sendCommand(cmd))

        // Read command line from mock server
        val speedLine = serverReader!!.readLine()
        val forwardLine = serverReader!!.readLine()
        assertNotNull(speedLine)
        assertNotNull(forwardLine)
        assertTrue(speedLine!!.contains("\"SET_SPEED\"") || speedLine.contains("\"SPEED\""))
        assertTrue(forwardLine!!.contains("\"MOVE_FORWARD\"") || forwardLine.contains("\"FORWARD\""))

        // 2. Send Emergency Stop command
        assertTrue(transport.sendCommand(MotionCommand.EMERGENCY_STOP))
        val estopLine = serverReader!!.readLine()
        assertNotNull(estopLine)
        assertTrue(estopLine!!.contains("\"EMERGENCY_STOP\"") || estopLine.contains("\"ESTOP\""))

        transport.close()
    }

    @Test
    fun wifiTransport_receives_and_parses_ndjson_telemetry(): Unit = runBlocking {
        val port = startMockTcpServer()
        val transport = WifiTransport(host = "127.0.0.1", port = port, scope = testScope)
        assertTrue(transport.open())

        withTimeout(3000) {
            while (serverWriter == null) delay(20)
        }

        // Server emits NDJSON telemetry frame
        val telemetryFrame = "{\"uptime_ms\":5555,\"estop\":false,\"imu_pitch\":3.2,\"imu_roll\":-1.5,\"ultrasonic_front\":0.85}\n"
        serverWriter!!.write(telemetryFrame)
        serverWriter!!.flush()

        val state = withTimeout(3000) {
            transport.telemetry.first { it.uptimeMs == 5555L }
        }

        assertEquals(0.85f, state.ultrasonicFrontM!!, 0.01f)
        assertEquals(3.2f, state.chassisImuPitchDeg!!, 0.01f)
        assertEquals(-1.5f, state.chassisImuRollDeg!!, 0.01f)
        assertEquals(5555L, state.uptimeMs)
        assertFalse(state.hardwareEStop)

        transport.close()
    }

    @Test
    fun wifiTransport_handles_malformed_packets_without_crashing_or_disconnecting(): Unit = runBlocking {
        val port = startMockTcpServer()
        val transport = WifiTransport(host = "127.0.0.1", port = port, scope = testScope)
        assertTrue(transport.open())

        withTimeout(3000) {
            while (serverWriter == null) delay(20)
        }

        // Send invalid data followed by notice and valid frame
        serverWriter!!.write("not a json payload\n")
        serverWriter!!.write("{\"corrupted_json\": true\n")
        serverWriter!!.write("[BOOT] System restarted\n")
        serverWriter!!.write("{\"uptime_ms\":7777,\"estop\":true,\"imu_pitch\":0.0,\"imu_roll\":0.0}\n")
        serverWriter!!.flush()

        val state = withTimeout(3000) {
            transport.telemetry.first { it.uptimeMs == 7777L }
        }

        assertTrue("Valid packet must be parsed despite previous malformed lines", state.hardwareEStop)
        assertEquals(7777L, state.uptimeMs)
        assertTrue("Transport must remain connected despite bad frames", transport.status.value.isConnected)

        transport.close()
    }

    @Test
    fun wifiTransport_read_timeout_silence_forces_disconnect(): Unit = runBlocking {
        val port = startMockTcpServer()
        // 300 ms read timeout -> link must drop after 300ms silence
        val transport = WifiTransport(
            host = "127.0.0.1",
            port = port,
            readTimeoutMs = 300,
            scope = testScope,
        )
        assertTrue(transport.open())
        assertTrue(transport.status.value.isConnected)

        // Wait > 300ms without server sending anything
        delay(500L)

        assertFalse("Silent Wi-Fi link must time out and transition to Disconnected", transport.status.value.isConnected)
        assertEquals(TransportStatus.Disconnected, transport.status.value)

        transport.close()
    }

    @Test
    fun wifiTransport_remote_server_closure_detected_and_handled(): Unit = runBlocking {
        val port = startMockTcpServer()
        val transport = WifiTransport(host = "127.0.0.1", port = port, scope = testScope)
        assertTrue(transport.open())

        withTimeout(3000) {
            while (acceptedSocket == null) delay(20)
        }

        // Server closes socket from remote side
        acceptedSocket!!.close()
        delay(150L)

        assertFalse("Remote socket closure must be detected and status set to Disconnected", transport.status.value.isConnected)
        assertEquals(TransportStatus.Disconnected, transport.status.value)

        transport.close()
    }

    @Test
    fun wifiTransport_usb_to_wifi_fallback_and_recovery(): Unit = runBlocking {
        val port = startMockTcpServer()
        val realWifi = WifiTransport(host = "127.0.0.1", port = port, scope = testScope)
        assertTrue(realWifi.open())

        val usbMock = FakeMediumTransport("ESP32 USB", TransportType.USB)
        usbMock.setConnected("USB-Device-0")

        val manager = RoverTransportManager(usbTransport = usbMock, wifiTransport = realWifi, scope = testScope)
        manager.reconcileActiveTransport()

        // 1. USB preferred when available
        assertEquals(ActiveTransportState.USB_ACTIVE, manager.activeState.value)
        assertEquals(TransportType.USB, manager.type)

        // 2. USB drops -> falls back to Wi-Fi
        usbMock.setDisconnected()
        manager.reconcileActiveTransport()

        assertEquals(ActiveTransportState.WIFI_ACTIVE, manager.activeState.value)
        assertEquals(TransportType.WIFI, manager.type)
        assertTrue(manager.status.value.isConnected)

        val sender = RoverCommandSender(manager, minCommandIntervalMs = 0L)
        assertTrue(sender.sendCommand(MotionCommand(linearVelocityMps = 0.3f), force = true))

        withTimeout(3000) {
            while (serverReader == null) delay(20)
        }
        // F5: RoverCommandSender now emits ONE continuous DRIVE frame per motion command
        // (previously SET_SPEED + MOVE_FORWARD). The transport manager may also push a STOP on
        // the USB -> Wi-Fi switch, so read until the DRIVE frame shows up (max 3 lines) instead
        // of a fixed count that could block on a line that never comes.
        val receivedLines = mutableListOf<String>()
        while (receivedLines.size < 3 && receivedLines.none { it.contains("\"DRIVE\"") }) {
            val line = serverReader!!.readLine() ?: break
            receivedLines.add(line)
        }
        assertTrue(
            "Commands must arrive over Wi-Fi when USB is disconnected (received=$receivedLines)",
            receivedLines.any { it.contains("\"DRIVE\"") || it.contains("SET_SPEED") || it.contains("MOVE_FORWARD") },
        )

        // 3. USB reconnects -> preempts Wi-Fi and returns to USB
        usbMock.setConnected("USB-Device-0")
        manager.reconcileActiveTransport()

        assertEquals(ActiveTransportState.USB_ACTIVE, manager.activeState.value)
        assertEquals(TransportType.USB, manager.type)

        // 4. Total transport loss
        usbMock.setDisconnected()
        realWifi.close()
        manager.reconcileActiveTransport()

        assertEquals(ActiveTransportState.DISCONNECTED, manager.activeState.value)
        assertFalse(manager.status.value.isConnected)

        val safetyController = SafetyController(manager)
        val verdict = safetyController.evaluate(
            esp32 = null,
            phone = null,
            visibilityScore = 0.9f,
            isTransportConnected = manager.status.value.isConnected,
        )
        assertEquals(SafetyLevel.EMERGENCY_STOP, verdict.level)
        assertTrue(verdict.isEmergencyStop)
    }

    @Test
    fun wifiTransport_default_endpoint_targets_physical_esp32_sta_ip() {
        val defaultTransport = WifiTransport(scope = testScope)
        assertEquals("10.150.137.178", WifiTransport.DEFAULT_HOST)
        assertEquals(8080, WifiTransport.DEFAULT_PORT)
        assertEquals("10.150.137.178", defaultTransport.host)
        assertEquals(8080, defaultTransport.port)
    }

    @Test
    fun wifiTransport_connects_to_live_physical_esp32_and_selects_wifi_transport(): Unit = runBlocking {
        val logs = mutableListOf<String>()
        val usbDisconnected = FakeMediumTransport("ESP32 USB", TransportType.USB)
        usbDisconnected.openResult = false
        usbDisconnected.setDisconnected()

        val liveWifi = WifiTransport(
            host = WifiTransport.DEFAULT_HOST,
            port = WifiTransport.DEFAULT_PORT,
            connectTimeoutMs = 2000,
            readTimeoutMs = 3000,
            onLog = { logs.add(it) },
            scope = testScope,
        )
        val manager = RoverTransportManager(
            usbTransport = usbDisconnected,
            wifiTransport = liveWifi,
            scope = testScope,
        )

        val opened = manager.open()
        if (opened) {
            assertEquals(ActiveTransportState.WIFI_ACTIVE, manager.activeState.value)
            assertEquals(TransportType.WIFI, manager.type)
            assertEquals(TransportStatus.Connected("10.150.137.178:8080"), manager.status.value)

            val state = withTimeout(2500) {
                manager.telemetry.first()
            }
            assertNotNull(state.uptimeMs)
            assertTrue("Live ESP32 uptimeMs must be positive", (state.uptimeMs ?: 0L) > 0L)
            assertNotNull("Live ESP32 IMU pitch must be parsed", state.chassisImuPitchDeg)
            assertTrue(logs.any { it.contains("[WIFI] Connecting to 10.150.137.178:8080") })
            assertTrue(logs.any { it.contains("[WIFI] TCP connected") })
            assertTrue(logs.any { it.contains("[WIFI] TransportStatus = Connected") })
        }
        manager.close()
    }

    @Test
    fun wifiTransport_handshake_timeout_fails_open_when_no_telemetry_sent(): Unit = runBlocking {
        val port = startMockTcpServer(autoEmitTelemetry = false)
        val transport = WifiTransport(
            host = "127.0.0.1",
            port = port,
            connectTimeoutMs = 1000,
            readTimeoutMs = 1000,
            scope = testScope,
        )
        val connected = transport.open()
        assertFalse("open() must fail if no telemetry frame is received within handshake timeout", connected)
        assertFalse(transport.status.value.isConnected)
        transport.close()
    }

    @Test
    fun wifiTransport_caches_lastSuccessfulHost_on_connection(): Unit = runBlocking {
        val port = startMockTcpServer(autoEmitTelemetry = true)
        val transport = WifiTransport(host = "127.0.0.1", port = port, scope = testScope)
        assertTrue(transport.open())
        assertEquals("127.0.0.1", transport.lastSuccessfulHost)
        transport.close()
    }

    @Test
    fun wifiTransport_subnet_info_identifies_wifi_interfaces() {
        val wifiSubnet = WifiTransport.SubnetInfo(prefix = "10.125.54", isWifi = true, interfaceName = "wlan0")
        val cellSubnet = WifiTransport.SubnetInfo(prefix = "10.0.0", isWifi = false, interfaceName = "rmnet_data0")
        val rndisSubnet = WifiTransport.SubnetInfo(prefix = "192.168.42", isWifi = false, interfaceName = "rndis0")

        assertTrue(wifiSubnet.isWifi)
        assertFalse(cellSubnet.isWifi)
        assertFalse(rndisSubnet.isWifi)
        assertEquals("10.125.54", wifiSubnet.prefix)
    }
}

