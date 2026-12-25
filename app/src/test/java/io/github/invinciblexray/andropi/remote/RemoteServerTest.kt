package io.github.invinciblexray.andropi.remote

import io.github.invinciblexray.andropi.link.ClientReceiveResult
import io.github.invinciblexray.andropi.link.ControlMode
import io.github.invinciblexray.andropi.link.LinkLimits
import io.github.invinciblexray.andropi.link.Pairing
import io.github.invinciblexray.andropi.link.PairingCode
import io.github.invinciblexray.andropi.link.PairingKey
import io.github.invinciblexray.andropi.link.RemoteMessage
import io.github.invinciblexray.andropi.link.RemoteSession
import io.github.invinciblexray.andropi.link.RoverMessage
import org.junit.Assert.assertArrayEquals
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Assert.fail
import org.junit.Test
import java.io.BufferedInputStream
import java.io.BufferedOutputStream
import java.io.IOException
import java.net.InetAddress
import java.net.Socket
import java.util.concurrent.CountDownLatch
import java.util.concurrent.TimeUnit
import java.util.concurrent.atomic.AtomicBoolean
import java.util.concurrent.atomic.AtomicInteger
import java.util.concurrent.atomic.AtomicLong

class RemoteServerTest {

    private val testCode = "MFRGGZDFMZTWQ2LK"
    private fun key(code: String = testCode): PairingKey = Pairing.deriveKey(PairingCode.parse(code))

    private class ClientConn(val socket: Socket, val session: RemoteSession) : AutoCloseable {
        val input = BufferedInputStream(socket.getInputStream())
        val output = BufferedOutputStream(socket.getOutputStream())

        fun sendRaw(bytes: ByteArray, maxBytes: Int = LinkLimits.MAX_FRAME_BYTES) {
            FrameCodec.writeFrame(output, bytes, maxBytes)
            output.flush()
        }

        fun send(message: RemoteMessage) {
            sendRaw(session.encode(message).toByteArray(Charsets.UTF_8))
        }

        fun readFrame(maxBytes: Int = LinkLimits.MAX_FRAME_BYTES): ByteArray =
            FrameCodec.readFrame(input, maxBytes)

        fun readMessage(): RoverMessage {
            val raw = readFrame()
            val result = session.receive(raw)
            if (result !is ClientReceiveResult.Message) {
                throw AssertionError("Expected message, got $result")
            }
            return result.message
        }

        override fun close() {
            session.close()
            runCatching { socket.close() }
        }
    }

    private fun connectAndAuth(port: Int, remoteId: String, pairingKey: PairingKey): ClientConn =
        connectAndAuthWithWelcome(port, remoteId, pairingKey).first

    private fun connectAndAuthWithWelcome(
        port: Int,
        remoteId: String,
        pairingKey: PairingKey,
    ): Pair<ClientConn, RoverMessage.Welcome> {
        val socket = Socket(InetAddress.getLoopbackAddress(), port).apply {
            tcpNoDelay = true
            soTimeout = 2_000
        }
        val session = RemoteSession(remoteId, pairingKey)
        val conn = ClientConn(socket, session)
        val hello = session.startHandshake()
        conn.sendRaw(hello.toByteArray(Charsets.UTF_8))

        val challengeBytes = conn.readFrame()
        val auth = session.receive(challengeBytes) as? ClientReceiveResult.HandshakeResponse
            ?: throw IOException("The remote refused the rover's proof")
        conn.sendRaw(auth.frame.toByteArray(Charsets.UTF_8))

        val welcome = conn.readMessage()
        assertTrue("Expected Welcome, got $welcome", welcome is RoverMessage.Welcome)
        return conn to (welcome as RoverMessage.Welcome)
    }

    private fun status() = RoverMessage.Status(
        mode = ControlMode.MANUAL,
        isStopped = false,
        stopId = 0L,
        battery = 80,
        speed = 0.0,
        text = "Idle",
        hasGoal = false,
    )

    @Test
    fun forgedFramesAndBadLengthAreRejectedWithoutActing() {
        val received = AtomicInteger(0)
        val droveLatch = CountDownLatch(1)
        val server = RemoteServer(
            listener = object : RemoteServerListener {
                override fun onControlAuthenticated(remoteId: String): Boolean = true
                override fun onControlMessage(remoteId: String, message: RemoteMessage) {
                    if (message is RemoteMessage.Drive) {
                        received.incrementAndGet()
                        droveLatch.countDown()
                    }
                }
                override fun onEmergencyStop(remoteId: String) = Unit
                override fun onControlClosed(remoteId: String) = Unit
                override fun currentStatus(): RoverMessage.Status = status()
            },
            controlPort = 0,
            videoPort = 0,
            bindAddress = InetAddress.getLoopbackAddress(),
            handshakeTimeoutMs = 1_000L,
        )
        assertTrue(server.start(key()))
        try {
            // Oversized length prefix must be dropped immediately without affecting the server.
            Socket(InetAddress.getLoopbackAddress(), server.boundControlPort).use { raw ->
                raw.soTimeout = 1_000
                raw.getOutputStream().write(byteArrayOf(0x7F, 0xFF.toByte(), 0xFF.toByte(), 0xFF.toByte()))
                raw.getOutputStream().flush()
                assertEquals(-1, raw.getInputStream().read())
            }

            // Forged MAC on an established session must be rejected and never trigger Drive.
            connectAndAuth(server.boundControlPort, "remote-1", key()).use { conn ->
                val forged = conn.session.encode(RemoteMessage.Drive(0.8, 0.0))
                    .replace(Regex("\"mac\":\"[0-9a-f]{64}\""), "\"mac\":\"${"0".repeat(64)}\"")
                conn.sendRaw(forged.toByteArray(Charsets.UTF_8))
                // Drain initial status if queued, then confirm connection closes.
                var closed = false
                for (i in 0 until 5) {
                    try {
                        conn.readFrame()
                    } catch (_: IOException) {
                        closed = true
                        break
                    }
                }
                assertTrue("Server should close session after forged HMAC", closed)
            }
            assertEquals(0, received.get())

            // Valid client can still connect and drive after forged traffic.
            connectAndAuth(server.boundControlPort, "remote-2", key()).use { conn ->
                conn.send(RemoteMessage.Drive(0.3, 0.0))
                assertTrue("Valid drive frame was not delivered", droveLatch.await(1_000L, TimeUnit.MILLISECONDS))
                assertEquals(1, received.get())
            }
        } finally {
            server.stop()
        }
    }

    @Test
    fun silentUnprovenClientTimesOutAndCapIsThree() {
        val server = RemoteServer(
            listener = object : RemoteServerListener {
                override fun onControlAuthenticated(remoteId: String): Boolean = true
                override fun onControlMessage(remoteId: String, message: RemoteMessage) = Unit
                override fun onEmergencyStop(remoteId: String) = Unit
                override fun onControlClosed(remoteId: String) = Unit
                override fun currentStatus(): RoverMessage.Status = status()
            },
            controlPort = 0,
            videoPort = 0,
            bindAddress = InetAddress.getLoopbackAddress(),
            handshakeTimeoutMs = 300L,
            maxUnprovenConnections = 3,
        )
        assertTrue(server.start(key()))
        try {
            val held = List(3) {
                Socket(InetAddress.getLoopbackAddress(), server.boundControlPort).apply { soTimeout = 1_500 }
            }
            try {
                // Allow acceptLoop to admit the first 3 unproven sockets before probing the 4th.
                Thread.sleep(50L)
                Socket(InetAddress.getLoopbackAddress(), server.boundControlPort).use { fourth ->
                    fourth.soTimeout = 500
                    assertEquals(-1, fourth.getInputStream().read())
                }
                // Silent unproven connections must time out around handshakeTimeoutMs.
                assertEquals(-1, held.first().getInputStream().read())
            } finally {
                held.forEach { runCatching { it.close() } }
            }
        } finally {
            server.stop()
        }
    }

    @Test
    fun fiveAuthFailuresPauseAddressForSixtySeconds() {
        val now = AtomicLong(1_000L)
        val server = RemoteServer(
            listener = object : RemoteServerListener {
                override fun onControlAuthenticated(remoteId: String): Boolean = true
                override fun onControlMessage(remoteId: String, message: RemoteMessage) = Unit
                override fun onEmergencyStop(remoteId: String) = Unit
                override fun onControlClosed(remoteId: String) = Unit
                override fun currentStatus(): RoverMessage.Status = status()
            },
            controlPort = 0,
            videoPort = 0,
            bindAddress = InetAddress.getLoopbackAddress(),
            clockMs = { now.get() },
            handshakeTimeoutMs = 500L,
            maxAuthFailures = 5,
            authPauseMs = 60_000L,
        )
        assertTrue(server.start(key()))
        try {
            repeat(5) {
                Socket(InetAddress.getLoopbackAddress(), server.boundControlPort).use { s ->
                    s.soTimeout = 500
                    FrameCodec.writeFrame(s.getOutputStream(), "not-json".toByteArray(), LinkLimits.MAX_FRAME_BYTES)
                    s.getOutputStream().flush()
                    runCatching { FrameCodec.readFrame(s.getInputStream(), LinkLimits.MAX_FRAME_BYTES) }
                }
                Thread.sleep(20L)
            }

            // 6th connection during pause must be closed without even answering a valid handshake.
            try {
                connectAndAuth(server.boundControlPort, "remote-1", key()).use {
                    fail("Paused address should not authenticate")
                }
            } catch (_: IOException) {
            }

            // After 60 s pause expires, valid client succeeds.
            now.addAndGet(60_000L)
            connectAndAuth(server.boundControlPort, "remote-1", key()).close()
        } finally {
            server.stop()
        }
    }

    @Test
    fun slowVideoClientNeverDelaysEmergencyStopPast100Ms() {
        val stopLatch = CountDownLatch(1)
        val stopped = AtomicBoolean(false)
        val gate = RemoteGate(
            rover = object : RemoteRoverPort {
                override fun state() = RoverAppState(
                    isStopped = stopped.get(),
                    hasGoal = false,
                    canDriveAlone = false,
                    batteryPercent = 90,
                    speedMps = 0.0,
                    reasonText = "Ready",
                    isAutonomous = false,
                )
                override fun triggerEmergencyStop(reason: String) {
                    stopped.set(true)
                    stopLatch.countDown()
                }
                override fun requestClearEmergencyStop() = ClearResult(false, "Busy")
                override fun setRemoteManualCommand(linearMps: Float, angularRadS: Float, holdMs: Long) = Unit
                override fun clearRemoteManualCommand() = Unit
                override fun enterAutonomousKeepGoal(): String? = null
                override fun enterAutonomousGoHome(): String? = null
                override fun enterManual() = Unit
            },
        )
        val server = RemoteServer(
            listener = gate,
            controlPort = 0,
            videoPort = 0,
            bindAddress = InetAddress.getLoopbackAddress(),
            handshakeTimeoutMs = 1_000L,
        )
        gate.start()
        assertTrue(server.start(key()))
        try {
            connectAndAuth(server.boundControlPort, "remote-1", key()).use { ctrl ->
                connectAndAuth(server.boundVideoPort, "remote-1", key()).use { video ->
                    video.socket.receiveBufferSize = 4096
                    video.send(RemoteMessage.WatchVideo(true))
                    Thread.sleep(50L)

                    // Flood large frames without reading from the video socket to stall the video writer.
                    val payload = ByteArray(1024 * 1024) { (it and 0x7F).toByte() }
                    val deadline = System.currentTimeMillis() + 500L
                    while (!server.hasVideoWatchers() && System.currentTimeMillis() < deadline) {
                        Thread.sleep(10L)
                    }
                    assertTrue("Video watcher did not register", server.hasVideoWatchers())
                    repeat(40) {
                        server.offerFrame(payload, System.currentTimeMillis(), 640, 480)
                    }

                    val sentNs = System.nanoTime()
                    ctrl.send(RemoteMessage.EmergencyStop)
                    assertTrue("Emergency stop did not arrive in time", stopLatch.await(100L, TimeUnit.MILLISECONDS))
                    val elapsedMs = (System.nanoTime() - sentNs) / 1_000_000L
                    assertTrue("Emergency stop took ${elapsedMs} ms (> 100 ms)", elapsedMs <= 100L)
                }
            }
        } finally {
            server.stop()
            gate.stop()
        }
    }

    @Test
    fun videoFrameIsSignedAndBoundBySha256() {
        val watchingLatch = CountDownLatch(1)
        val server = RemoteServer(
            listener = object : RemoteServerListener {
                override fun onControlAuthenticated(remoteId: String): Boolean = true
                override fun onControlMessage(remoteId: String, message: RemoteMessage) = Unit
                override fun onEmergencyStop(remoteId: String) = Unit
                override fun onControlClosed(remoteId: String) = Unit
                override fun currentStatus(): RoverMessage.Status = status()
                override fun onVideoWatchersChanged(watching: Boolean) {
                    if (watching) watchingLatch.countDown()
                }
            },
            controlPort = 0,
            videoPort = 0,
            bindAddress = InetAddress.getLoopbackAddress(),
            handshakeTimeoutMs = 1_000L,
        )
        assertTrue(server.start(key()))
        try {
            connectAndAuth(server.boundVideoPort, "remote-v", key()).use { video ->
                video.send(RemoteMessage.WatchVideo(true))
                assertTrue("Video watcher did not register", watchingLatch.await(1_000L, TimeUnit.MILLISECONDS))
                val jpeg = byteArrayOf(0xFF.toByte(), 0xD8.toByte(), 1, 2, 3, 4, 0xFF.toByte(), 0xD9.toByte())
                assertTrue(server.offerFrame(jpeg, 1234L, 320, 240))

                val header = video.readMessage() as RoverMessage.VideoFrame
                val receivedBytes = video.readFrame(LinkLimits.MAX_VIDEO_FRAME_BYTES)
                assertEquals(320, header.width)
                assertEquals(240, header.height)
                assertEquals(jpeg.size, header.sizeBytes)
                assertArrayEquals(jpeg, receivedBytes)
                assertEquals(FrameCodec.sha256Hex(jpeg), header.sha256)

                val tampered = receivedBytes.copyOf().also { it[2] = 99 }
                assertFalse(FrameCodec.sha256Hex(tampered) == header.sha256)
            }
        } finally {
            server.stop()
        }
    }

    @Test
    fun rotateKeyClosesExistingSessionsAndRejectsOldKey() {
        val server = RemoteServer(
            listener = object : RemoteServerListener {
                override fun onControlAuthenticated(remoteId: String): Boolean = true
                override fun onControlMessage(remoteId: String, message: RemoteMessage) = Unit
                override fun onEmergencyStop(remoteId: String) = Unit
                override fun onControlClosed(remoteId: String) = Unit
                override fun currentStatus(): RoverMessage.Status = status()
            },
            controlPort = 0,
            videoPort = 0,
            bindAddress = InetAddress.getLoopbackAddress(),
            handshakeTimeoutMs = 1_000L,
        )
        assertTrue(server.start(key("MFRGGZDFMZTWQ2LK")))
        try {
            connectAndAuth(server.boundControlPort, "remote-1", key("MFRGGZDFMZTWQ2LK")).use { oldClient ->
                server.rotateKey(key("MFRGGZDFMZTWQ2LL"))
                var closed = false
                for (i in 0 until 5) {
                    try {
                        oldClient.readFrame()
                    } catch (_: IOException) {
                        closed = true
                        break
                    }
                }
                assertTrue("Old session should close after key rotation", closed)
            }

            val refused = try {
                connectAndAuth(server.boundControlPort, "remote-old", key("MFRGGZDFMZTWQ2LK")).close()
                false
            } catch (_: IOException) {
                true
            }
            assertTrue("Old pairing key should be refused after rotation", refused)

            connectAndAuth(server.boundControlPort, "remote-new", key("MFRGGZDFMZTWQ2LL")).close()
        } finally {
            server.stop()
        }
    }

    @Test
    fun serverOffHasNoPortsAndDoesNotCopyVideo() {
        val server = RemoteServer(
            listener = object : RemoteServerListener {
                override fun onControlAuthenticated(remoteId: String): Boolean = true
                override fun onControlMessage(remoteId: String, message: RemoteMessage) = Unit
                override fun onEmergencyStop(remoteId: String) = Unit
                override fun onControlClosed(remoteId: String) = Unit
                override fun currentStatus(): RoverMessage.Status = status()
            },
            controlPort = 0,
            videoPort = 0,
            bindAddress = InetAddress.getLoopbackAddress(),
        )
        assertFalse(server.isRunning)
        assertEquals(-1, server.boundControlPort)
        assertEquals(-1, server.boundVideoPort)
        assertFalse(server.hasVideoWatchers())

        var copied = false
        assertFalse(server.offerLazyFrame(100L, 320, 240) { copied = true; byteArrayOf(1, 2, 3) })
        assertFalse(copied)

        assertTrue(server.start(key()))
        val ctrlPort = server.boundControlPort
        val vidPort = server.boundVideoPort
        server.stop()
        assertFalse(server.isRunning)

        try {
            Socket(InetAddress.getLoopbackAddress(), ctrlPort).close()
            fail("Control port should be closed after stop()")
        } catch (_: IOException) {
        }
        try {
            Socket(InetAddress.getLoopbackAddress(), vidPort).close()
            fail("Video port should be closed after stop()")
        } catch (_: IOException) {
        }
    }

    @Test
    fun keyChangeAfterAuthReleasesDriverSlot() {
        val driver = java.util.concurrent.atomic.AtomicReference<String?>(null)
        val rotated = AtomicBoolean(false)
        val closedLatch = CountDownLatch(1)
        lateinit var server: RemoteServer
        server = RemoteServer(
            listener = object : RemoteServerListener {
                override fun onControlAuthenticated(remoteId: String): Boolean {
                    val granted = driver.compareAndSet(null, remoteId) || driver.get() == remoteId
                    if (remoteId == "r1" && rotated.compareAndSet(false, true)) {
                        server.rotateKey(key("MFRGGZDFMZTWQ2LL"))
                    }
                    return granted
                }
                override fun onControlMessage(remoteId: String, message: RemoteMessage) = Unit
                override fun onEmergencyStop(remoteId: String) = Unit
                override fun onControlClosed(remoteId: String) {
                    driver.compareAndSet(remoteId, null)
                    if (remoteId == "r1") closedLatch.countDown()
                }
                override fun currentStatus(): RoverMessage.Status = status()
            },
            controlPort = 0,
            videoPort = 0,
            bindAddress = InetAddress.getLoopbackAddress(),
            handshakeTimeoutMs = 1_000L,
        )
        assertTrue(server.start(key("MFRGGZDFMZTWQ2LK")))
        try {
            try {
                connectAndAuth(server.boundControlPort, "r1", key("MFRGGZDFMZTWQ2LK")).close()
                fail("Rotated connection should not stay registered")
            } catch (_: IOException) {
            }
            assertTrue("onControlClosed was not called after key rotation race", closedLatch.await(1_000L, TimeUnit.MILLISECONDS))
            assertEquals(null, driver.get())

            val (conn2, welcome2) = connectAndAuthWithWelcome(server.boundControlPort, "r2", key("MFRGGZDFMZTWQ2LL"))
            conn2.use { assertTrue("Next remote should be allowed to drive", welcome2.canDrive) }
        } finally {
            server.stop()
        }
    }

    @Test
    fun tooManyControlConnectionsReleasesSlotAfterAuth() {
        val authedFifth = CountDownLatch(1)
        val closedFifth = CountDownLatch(1)
        val server = RemoteServer(
            listener = object : RemoteServerListener {
                override fun onControlAuthenticated(remoteId: String): Boolean {
                    if (remoteId == "r5") authedFifth.countDown()
                    return true
                }
                override fun onControlMessage(remoteId: String, message: RemoteMessage) = Unit
                override fun onEmergencyStop(remoteId: String) = Unit
                override fun onControlClosed(remoteId: String) {
                    if (remoteId == "r5") closedFifth.countDown()
                }
                override fun currentStatus(): RoverMessage.Status = status()
            },
            controlPort = 0,
            videoPort = 0,
            bindAddress = InetAddress.getLoopbackAddress(),
            handshakeTimeoutMs = 1_000L,
        )
        assertTrue(server.start(key()))
        try {
            val held = (1..RemoteServer.MAX_ESTABLISHED_CONTROL).map { i ->
                connectAndAuth(server.boundControlPort, "r$i", key())
            }
            try {
                try {
                    connectAndAuth(server.boundControlPort, "r5", key()).close()
                    fail("5th control connection should be rejected")
                } catch (_: IOException) {
                }
                assertTrue("onControlAuthenticated was not called for r5", authedFifth.await(1_000L, TimeUnit.MILLISECONDS))
                assertTrue("onControlClosed was not called for rejected r5", closedFifth.await(1_000L, TimeUnit.MILLISECONDS))
            } finally {
                held.forEach { it.close() }
            }
        } finally {
            server.stop()
        }
    }

    @Test
    fun idleControlConnectionClosesAfterTenSecondsSoAnotherRemoteCanDrive() {
        val now = AtomicLong(1_000L)
        val driver = java.util.concurrent.atomic.AtomicReference<String?>(null)
        val aliveCount = AtomicInteger(0)
        val aliveLatch = CountDownLatch(1)
        val closedLatch = CountDownLatch(1)
        val server = RemoteServer(
            listener = object : RemoteServerListener {
                override fun onControlAuthenticated(remoteId: String): Boolean =
                    driver.compareAndSet(null, remoteId) || driver.get() == remoteId
                override fun onControlMessage(remoteId: String, message: RemoteMessage) {
                    if (remoteId == "r1" && message is RemoteMessage.Alive) {
                        aliveCount.incrementAndGet()
                        aliveLatch.countDown()
                    }
                }
                override fun onEmergencyStop(remoteId: String) = Unit
                override fun onControlClosed(remoteId: String) {
                    driver.compareAndSet(remoteId, null)
                    if (remoteId == "r1") closedLatch.countDown()
                }
                override fun currentStatus(): RoverMessage.Status = status()
            },
            controlPort = 0,
            videoPort = 0,
            bindAddress = InetAddress.getLoopbackAddress(),
            clockMs = { now.get() },
            handshakeTimeoutMs = 1_000L,
            establishedReadTimeoutMs = 40,
        )
        assertTrue(server.start(key()))
        try {
            val (conn1, welcome1) = connectAndAuthWithWelcome(server.boundControlPort, "r1", key())
            conn1.use {
                assertTrue(welcome1.canDrive)
                now.set(5_000L)
                val aliveBytes = conn1.session.encode(RemoteMessage.Alive).toByteArray(Charsets.UTF_8)
                conn1.sendRaw(aliveBytes)
                assertTrue("Alive frame was not processed", aliveLatch.await(1_000L, TimeUnit.MILLISECONDS))

                // Replayed frame at 14_000 ms must not refresh the idle timer; 9_999 ms stays open.
                now.set(14_000L)
                conn1.sendRaw(aliveBytes)
                Thread.sleep(100L)
                assertEquals(1, aliveCount.get())
                assertEquals(1L, closedLatch.count)

                now.set(14_999L)
                Thread.sleep(100L)
                assertEquals(1L, closedLatch.count)

                // Reaching 10 s without a valid message closes r1 and frees the driver slot.
                now.set(15_000L)
                assertTrue("Idle control connection did not close after 10 s", closedLatch.await(1_000L, TimeUnit.MILLISECONDS))
            }

            val (conn2, welcome2) = connectAndAuthWithWelcome(server.boundControlPort, "r2", key())
            conn2.use { assertTrue("Another remote should be able to drive after idle close", welcome2.canDrive) }
        } finally {
            server.stop()
        }
    }

    @Test
    fun midFrameReadTimeoutClosesControlConnection() {
        val closedLatch = CountDownLatch(1)
        val server = RemoteServer(
            listener = object : RemoteServerListener {
                override fun onControlAuthenticated(remoteId: String): Boolean = true
                override fun onControlMessage(remoteId: String, message: RemoteMessage) = Unit
                override fun onEmergencyStop(remoteId: String) = Unit
                override fun onControlClosed(remoteId: String) {
                    if (remoteId == "r1") closedLatch.countDown()
                }
                override fun currentStatus(): RoverMessage.Status = status()
            },
            controlPort = 0,
            videoPort = 0,
            bindAddress = InetAddress.getLoopbackAddress(),
            handshakeTimeoutMs = 1_000L,
            establishedReadTimeoutMs = 120,
            establishedIdleTimeoutMs = 10_000L,
        )
        assertTrue(server.start(key()))
        try {
            connectAndAuth(server.boundControlPort, "r1", key()).use { conn ->
                val full = conn.session.encode(RemoteMessage.Alive).toByteArray(Charsets.UTF_8)
                val len = full.size
                val header = byteArrayOf(
                    (len ushr 24).toByte(),
                    (len ushr 16).toByte(),
                    (len ushr 8).toByte(),
                    len.toByte(),
                )
                // Send header + half body, pause past establishedReadTimeoutMs, then send rest.
                val split = full.size / 2
                conn.output.write(header)
                conn.output.write(full, 0, split)
                conn.output.flush()
                Thread.sleep(300L)
                runCatching {
                    conn.output.write(full, split, full.size - split)
                    conn.output.flush()
                }
                assertTrue("Server should close connection after mid-frame timeout", closedLatch.await(1_000L, TimeUnit.MILLISECONDS))
            }
        } finally {
            server.stop()
        }
    }
}
