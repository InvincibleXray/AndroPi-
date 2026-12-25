package io.github.invinciblexray.andropi.remoteapp.client

import io.github.invinciblexray.andropi.link.ControlMode
import io.github.invinciblexray.andropi.link.LinkLimits
import io.github.invinciblexray.andropi.link.PairingKey
import io.github.invinciblexray.andropi.link.RemoteControl
import io.github.invinciblexray.andropi.link.RemoteMessage
import io.github.invinciblexray.andropi.link.RoverMessage
import io.github.invinciblexray.andropi.link.RoverSession
import io.github.invinciblexray.andropi.link.ServerReceiveResult
import java.io.BufferedInputStream
import java.io.BufferedOutputStream
import java.io.Closeable
import java.io.IOException
import java.net.InetAddress
import java.net.InetSocketAddress
import java.net.ServerSocket
import java.net.Socket
import java.net.SocketTimeoutException
import java.util.concurrent.CopyOnWriteArrayList
import java.util.concurrent.atomic.AtomicBoolean
import java.util.concurrent.atomic.AtomicInteger

/**
 * Real loopback TCP fake rover built strictly from `:link` for pure-JVM client tests.
 */
class FakeRover(
    private val pairingKey: PairingKey,
    canDrive: Boolean = true,
    autoConfirmStop: Boolean = true,
    autoConfirmMode: Boolean = true,
    autoConfirmClear: Boolean = true,
    private val clockMs: () -> Long = { System.nanoTime() / 1_000_000L },
) : AutoCloseable {
    data class RecordedMessage(
        val connId: Int,
        val remoteId: String,
        val message: RemoteMessage,
        val receivedAtMs: Long,
    )

    private class ClientConn(
        val remoteId: String,
        val socket: Socket,
        val output: BufferedOutputStream,
        val session: RoverSession,
    ) {
        val sessionLock = Any()
        val closed = AtomicBoolean(false)

        fun close() {
            if (!closed.compareAndSet(false, true)) return
            closeQuietly(socket)
            synchronized(sessionLock) { session.close() }
        }
    }

    private val running = AtomicBoolean(true)
    private val controlLock = Any()
    private val remoteControl = RemoteControl()
    private val controlConns = CopyOnWriteArrayList<ClientConn>()
    private val videoConns = CopyOnWriteArrayList<ClientConn>()
    private val recorded = CopyOnWriteArrayList<RecordedMessage>()
    private val threads = CopyOnWriteArrayList<Thread>()

    private val controlConnCount = AtomicInteger(0)
    private val videoConnCount = AtomicInteger(0)

    @Volatile private var allowDrive = canDrive
    @Volatile private var hangVideo = false
    @Volatile private var autoStopConfirm = autoConfirmStop
    @Volatile private var autoModeConfirm = autoConfirmMode
    @Volatile private var autoClearConfirm = autoConfirmClear
    @Volatile private var autoPushOnConnect = true

    @Volatile var corruptNextVideoHash = false
    @Volatile var emptyNextVideoHash = false
    @Volatile var mismatchNextVideoSize = false
    @Volatile var wrongFormatNextVideo = false

    private val controlServer = ServerSocket().apply {
        reuseAddress = true
        bind(InetSocketAddress(InetAddress.getLoopbackAddress(), 0))
    }
    private val videoServer = ServerSocket().apply {
        reuseAddress = true
        bind(InetSocketAddress(InetAddress.getLoopbackAddress(), 0))
    }

    val controlPort: Int get() = controlServer.localPort
    val videoPort: Int get() = videoServer.localPort

    init {
        startThread("FakeRoverCtrlAccept") { acceptLoop(controlServer, isControl = true) }
        startThread("FakeRoverVidAccept") { acceptLoop(videoServer, isControl = false) }
    }

    fun setCanDrive(value: Boolean) {
        allowDrive = value
    }

    fun setHangVideo(value: Boolean) {
        hangVideo = value
    }

    fun setAutoConfirmStop(value: Boolean) {
        autoStopConfirm = value
    }

    fun setAutoConfirmMode(value: Boolean) {
        autoModeConfirm = value
    }

    fun setAutoConfirmClear(value: Boolean) {
        autoClearConfirm = value
    }

    fun setAutoPushStatusOnConnect(value: Boolean) {
        autoPushOnConnect = value
    }

    fun recordedMessages(): List<RecordedMessage> = recorded.toList()

    fun clearRecordedMessages() {
        recorded.clear()
    }

    fun controlConnectionCount(): Int = controlConnCount.get()

    fun videoConnectionCount(): Int = videoConnCount.get()

    fun currentStatus(
        battery: Int? = 85,
        speed: Double = 0.0,
        text: String = "OK",
        hasGoal: Boolean = false,
    ): RoverMessage.Status = synchronized(controlLock) {
        remoteControl.status(
            nowMs = clockMs(),
            battery = battery,
            speed = speed,
            text = text,
            hasGoal = hasGoal,
        )
    }

    fun pushCurrentStatus(
        battery: Int? = 85,
        speed: Double = 0.0,
        text: String = "OK",
        hasGoal: Boolean = false,
    ) {
        pushStatus(currentStatus(battery, speed, text, hasGoal))
    }

    fun pushStatus(status: RoverMessage.Status) {
        val frame = status
        for (conn in controlConns) {
            if (conn.closed.get()) continue
            try {
                synchronized(conn.sessionLock) {
                    if (conn.closed.get()) return@synchronized
                    val encoded = conn.session.encode(frame)
                    FrameCodec.writeFrame(
                        conn.output,
                        encoded.toByteArray(Charsets.UTF_8),
                        LinkLimits.MAX_FRAME_BYTES,
                    )
                    conn.output.flush()
                }
            } catch (_: IOException) {
                conn.close()
            }
        }
    }

    fun setModeOnRover(mode: ControlMode, push: Boolean = true) {
        val status = synchronized(controlLock) {
            remoteControl.onRoverMode(mode, clockMs())
            remoteControl.status(clockMs(), battery = 85, speed = 0.0, text = "Mode ${mode.name}")
        }
        if (push) pushStatus(status)
    }

    /** Whether the rover would really be driving now. */
    fun isDriving(): Boolean = synchronized(controlLock) {
        remoteControl.snapshot(clockMs()).intent is io.github.invinciblexray.andropi.link.ControlIntent.Drive
    }

    fun stopOnRover(push: Boolean = true): Long {
        val status = synchronized(controlLock) {
            remoteControl.onRoverEmergencyStop(clockMs())
            remoteControl.status(clockMs(), battery = 85, speed = 0.0, text = "Stopped")
        }
        if (push) pushStatus(status)
        return status.stopId
    }

    fun clearOnRover(push: Boolean = true) {
        val status = synchronized(controlLock) {
            remoteControl.onRoverCleared(clockMs())
            remoteControl.status(clockMs(), battery = 85, speed = 0.0, text = "Cleared")
        }
        if (push) pushStatus(status)
    }

    fun sendVideoFrame(
        frameId: Long,
        jpeg: ByteArray,
        timestampMs: Long = clockMs(),
        width: Int = 320,
        height: Int = 240,
    ) {
        if (hangVideo) return
        val realHash = FrameCodec.sha256Hex(jpeg)
        val hash = when {
            emptyNextVideoHash -> {
                emptyNextVideoHash = false
                ""
            }
            corruptNextVideoHash -> {
                corruptNextVideoHash = false
                val flipped = if (realHash.last() == '0') '1' else '0'
                realHash.dropLast(1) + flipped
            }
            else -> realHash
        }
        val sizeBytes = if (mismatchNextVideoSize) {
            mismatchNextVideoSize = false
            if (jpeg.size == 1) 2 else jpeg.size + 1
        } else {
            jpeg.size
        }
        val format = if (wrongFormatNextVideo) {
            wrongFormatNextVideo = false
            "png"
        } else {
            "jpeg"
        }
        val header = RoverMessage.VideoFrame(
            frameId = frameId,
            timestampMs = timestampMs,
            width = width,
            height = height,
            sizeBytes = sizeBytes,
            format = format,
            sha256 = hash,
        )
        sendVideoFrameRaw(header, jpeg)
    }

    fun sendVideoFrameRaw(header: RoverMessage.VideoFrame, payload: ByteArray) {
        if (hangVideo) return
        for (conn in videoConns) {
            if (conn.closed.get()) continue
            try {
                synchronized(conn.sessionLock) {
                    if (conn.closed.get()) return@synchronized
                    val encodedHeader = conn.session.encode(header)
                    FrameCodec.writeFrame(
                        conn.output,
                        encodedHeader.toByteArray(Charsets.UTF_8),
                        LinkLimits.MAX_FRAME_BYTES,
                    )
                    FrameCodec.writeFrame(
                        conn.output,
                        payload,
                        LinkLimits.MAX_VIDEO_FRAME_BYTES,
                    )
                    conn.output.flush()
                }
            } catch (_: IOException) {
                conn.close()
            }
        }
    }

    fun sendRawControlBytes(bytes: ByteArray) {
        for (conn in controlConns) {
            if (conn.closed.get()) continue
            try {
                synchronized(conn.sessionLock) {
                    if (conn.closed.get()) return@synchronized
                    conn.output.write(bytes)
                    conn.output.flush()
                }
            } catch (_: IOException) {
                conn.close()
            }
        }
    }

    fun dropControlNow() {
        val snapshot = controlConns.toList()
        controlConns.clear()
        snapshot.forEach { it.close() }
    }

    fun dropVideoNow() {
        val snapshot = videoConns.toList()
        videoConns.clear()
        snapshot.forEach { it.close() }
    }

    fun stop() {
        if (!running.compareAndSet(true, false)) return
        closeQuietly(controlServer)
        closeQuietly(videoServer)
        dropControlNow()
        dropVideoNow()
        val deadlineMs = System.nanoTime() / 1_000_000L + 1_000L
        for (t in threads) {
            if (t === Thread.currentThread()) continue
            t.interrupt()
        }
        for (t in threads) {
            if (t === Thread.currentThread()) continue
            val remaining = deadlineMs - System.nanoTime() / 1_000_000L
            if (remaining <= 0L) break
            runCatching { t.join(remaining) }
        }
    }

    override fun close() {
        stop()
    }

    private fun acceptLoop(serverSocket: ServerSocket, isControl: Boolean) {
        while (running.get()) {
            val socket = try {
                serverSocket.accept()
            } catch (_: IOException) {
                if (!running.get()) break
                continue
            }
            val role = if (isControl) "Ctrl" else "Vid"
            startThread("FakeRover$role") {
                if (isControl) handleControl(socket) else handleVideo(socket)
            }
        }
    }

    private fun authenticate(
        socket: Socket,
        input: BufferedInputStream,
        output: BufferedOutputStream,
    ): RoverSession? {
        val session = RoverSession(pairingKey)
        val deadlineMs = clockMs() + 5_000L
        return try {
            socket.tcpNoDelay = true
            val hello = FrameCodec.readFrame(input, LinkLimits.MAX_FRAME_BYTES, socket, deadlineMs, clockMs)
            val challenge = session.receive(hello)
            if (challenge !is ServerReceiveResult.ChallengeIssued) {
                session.close()
                closeQuietly(socket)
                return null
            }
            FrameCodec.writeFrame(output, challenge.frame.toByteArray(Charsets.UTF_8), LinkLimits.MAX_FRAME_BYTES)
            output.flush()

            val auth = FrameCodec.readFrame(input, LinkLimits.MAX_FRAME_BYTES, socket, deadlineMs, clockMs)
            val authed = session.receive(auth)
            if (authed !is ServerReceiveResult.Authenticated) {
                session.close()
                closeQuietly(socket)
                return null
            }
            session
        } catch (_: Exception) {
            session.close()
            closeQuietly(socket)
            null
        }
    }

    private fun handleControl(socket: Socket) {
        val input = runCatching { BufferedInputStream(socket.getInputStream()) }.getOrNull()
        val output = runCatching { BufferedOutputStream(socket.getOutputStream()) }.getOrNull()
        if (input == null || output == null) {
            closeQuietly(socket)
            return
        }
        val session = authenticate(socket, input, output) ?: return
        val remoteId = session.remoteId ?: run {
            session.close()
            closeQuietly(socket)
            return
        }
        val conn = ClientConn(remoteId, socket, output, session)
        val connId = controlConnCount.incrementAndGet()
        controlConns.add(conn)
        try {
            val driverGranted = synchronized(controlLock) {
                val assigned = remoteControl.onSessionEstablished(remoteId, clockMs())
                assigned && allowDrive
            }
            val initialStatus = synchronized(controlLock) {
                remoteControl.status(clockMs(), battery = 85, speed = 0.0, text = "Ready")
            }
            synchronized(conn.sessionLock) {
                val welcome = session.encodeWelcome(canDrive = driverGranted)
                FrameCodec.writeFrame(output, welcome.toByteArray(Charsets.UTF_8), LinkLimits.MAX_FRAME_BYTES)
                if (autoPushOnConnect) {
                    val statusFrame = session.encode(initialStatus)
                    FrameCodec.writeFrame(output, statusFrame.toByteArray(Charsets.UTF_8), LinkLimits.MAX_FRAME_BYTES)
                }
                output.flush()
            }

            socket.soTimeout = 500
            while (running.get() && !conn.closed.get()) {
                val frame = try {
                    FrameCodec.readFrame(input, LinkLimits.MAX_FRAME_BYTES)
                } catch (_: SocketTimeoutException) {
                    continue
                } catch (_: IOException) {
                    break
                }
                val result = synchronized(conn.sessionLock) { session.receive(frame) }
                if (result !is ServerReceiveResult.Message) continue
                val msg = result.message
                val now = clockMs()
                recorded.add(RecordedMessage(connId, result.remoteId, msg, now))

                val statusToPush: RoverMessage.Status? = synchronized(controlLock) {
                    remoteControl.onMessage(result.remoteId, msg, now)
                    when (msg) {
                        is RemoteMessage.EmergencyStop ->
                            if (autoStopConfirm) remoteControl.status(now, battery = 85, speed = 0.0, text = "Stopped")
                            else null
                        is RemoteMessage.SetMode ->
                            if (autoModeConfirm) remoteControl.status(now, battery = 85, speed = 0.0, text = "Mode ${msg.mode}")
                            else null
                        is RemoteMessage.ClearEmergencyStop ->
                            if (autoClearConfirm) remoteControl.status(now, battery = 85, speed = 0.0, text = "Cleared")
                            else null
                        else -> null
                    }
                }
                if (statusToPush != null) {
                    pushStatus(statusToPush)
                }
            }
        } catch (_: Exception) {
            // Connection dropped.
        } finally {
            conn.close()
            controlConns.remove(conn)
            synchronized(controlLock) {
                if (controlConns.none { it.remoteId == remoteId && !it.closed.get() }) {
                    remoteControl.onSessionClosed(remoteId, clockMs())
                }
            }
        }
    }

    private fun handleVideo(socket: Socket) {
        val input = runCatching { BufferedInputStream(socket.getInputStream()) }.getOrNull()
        val output = runCatching { BufferedOutputStream(socket.getOutputStream()) }.getOrNull()
        if (input == null || output == null) {
            closeQuietly(socket)
            return
        }
        val session = authenticate(socket, input, output) ?: return
        val remoteId = session.remoteId ?: run {
            session.close()
            closeQuietly(socket)
            return
        }
        val conn = ClientConn(remoteId, socket, output, session)
        videoConns.add(conn)
        videoConnCount.incrementAndGet()
        try {
            synchronized(conn.sessionLock) {
                val welcome = session.encodeWelcome(canDrive = false)
                FrameCodec.writeFrame(output, welcome.toByteArray(Charsets.UTF_8), LinkLimits.MAX_FRAME_BYTES)
                output.flush()
            }
            socket.soTimeout = 500
            while (running.get() && !conn.closed.get()) {
                val frame = try {
                    FrameCodec.readFrame(input, LinkLimits.MAX_FRAME_BYTES)
                } catch (_: SocketTimeoutException) {
                    continue
                } catch (_: IOException) {
                    break
                }
                synchronized(conn.sessionLock) { session.receive(frame) }
                if (hangVideo) {
                    continue
                }
            }
        } catch (_: Exception) {
            // Connection dropped.
        } finally {
            conn.close()
            videoConns.remove(conn)
        }
    }

    private fun startThread(name: String, block: () -> Unit): Thread {
        val thread = Thread(block, name).apply { isDaemon = true }
        threads.add(thread)
        thread.start()
        return thread
    }

    companion object {
        private fun closeQuietly(closeable: Closeable?) {
            try {
                closeable?.close()
            } catch (_: IOException) {
            }
        }
    }
}
