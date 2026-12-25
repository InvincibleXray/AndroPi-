package io.github.invinciblexray.andropi.remote

import io.github.invinciblexray.andropi.link.LinkLimits
import io.github.invinciblexray.andropi.link.PairingKey
import io.github.invinciblexray.andropi.link.RemoteMessage
import io.github.invinciblexray.andropi.link.RoverMessage
import io.github.invinciblexray.andropi.link.RoverSession
import io.github.invinciblexray.andropi.link.ServerReceiveResult
import java.io.BufferedInputStream
import java.io.BufferedOutputStream
import java.io.IOException
import java.net.InetAddress
import java.net.ServerSocket
import java.net.Socket
import java.net.SocketTimeoutException
import java.util.concurrent.ConcurrentHashMap
import java.util.concurrent.ExecutorService
import java.util.concurrent.Executors
import java.util.concurrent.atomic.AtomicBoolean
import java.util.concurrent.atomic.AtomicInteger
import java.util.concurrent.atomic.AtomicLong
import java.util.concurrent.atomic.AtomicReference

interface RemoteServerListener {
    fun onControlAuthenticated(remoteId: String): Boolean
    fun onControlMessage(remoteId: String, message: RemoteMessage)
    fun onEmergencyStop(remoteId: String)
    fun onControlClosed(remoteId: String)
    fun currentStatus(): RoverMessage.Status
    fun onVideoWatchersChanged(watching: Boolean) {}
    fun onLog(message: String) {}
}

/**
 * Dual-port TCP server for the rover's remote phone: control on port 8095, video on port 8096.
 *
 * Each connection authenticates with its own [RoverSession]. Takes ownership of any [PairingKey]
 * passed to [start] or [rotateKey] and clears it once no connection uses it.
 */
class RemoteServer(
    private val listener: RemoteServerListener,
    private val controlPort: Int = DEFAULT_CONTROL_PORT,
    private val videoPort: Int = DEFAULT_VIDEO_PORT,
    private val bindAddress: InetAddress? = null,
    private val clockMs: () -> Long = { System.nanoTime() / 1_000_000L },
    private val jpegResizer: JpegResizer = AndroidJpegResizer,
    private val handshakeTimeoutMs: Long = HANDSHAKE_TIMEOUT_MS,
    private val maxUnprovenConnections: Int = MAX_UNPROVEN_CONNECTIONS,
    private val maxAuthFailures: Int = MAX_AUTH_FAILURES,
    private val authPauseMs: Long = AUTH_PAUSE_MS,
    private val establishedReadTimeoutMs: Int = ESTABLISHED_READ_TIMEOUT_MS,
    private val establishedIdleTimeoutMs: Long = ESTABLISHED_IDLE_TIMEOUT_MS,
) {
    private class KeyHolder(private val key: PairingKey) {
        private val refs = AtomicInteger(1)

        fun acquire(): PairingKey? {
            while (true) {
                val cur = refs.get()
                if (cur <= 0) return null
                if (refs.compareAndSet(cur, cur + 1)) return key
            }
        }

        fun release() {
            if (refs.decrementAndGet() == 0) {
                key.clear()
            }
        }
    }

    private class AuthEntry(var failures: Int = 0, var pausedAtMs: Long? = null)

    private class AuthLimiter(
        private val maxFailures: Int,
        private val pauseMs: Long,
        private val maxEntries: Int = 256,
    ) {
        private val entries = LinkedHashMap<String, AuthEntry>()

        @Synchronized
        fun isPaused(address: InetAddress, nowMs: Long): Boolean {
            val key = address.hostAddress ?: return false
            val entry = entries[key] ?: return false
            val pausedAt = entry.pausedAtMs ?: return false
            if (nowMs - pausedAt in 0 until pauseMs) return true
            entries.remove(key)
            return false
        }

        @Synchronized
        fun recordFailure(address: InetAddress, nowMs: Long) {
            val key = address.hostAddress ?: return
            if (entries.size >= maxEntries && !entries.containsKey(key)) {
                val it = entries.entries.iterator()
                while (it.hasNext()) {
                    val pausedAt = it.next().value.pausedAtMs
                    if (pausedAt != null && nowMs - pausedAt !in 0 until pauseMs) it.remove()
                }
                if (entries.size >= maxEntries) {
                    val first = entries.entries.iterator()
                    if (first.hasNext()) {
                        first.next()
                        first.remove()
                    }
                }
            }
            val entry = entries.getOrPut(key) { AuthEntry() }
            entry.failures++
            if (entry.failures >= maxFailures) {
                entry.failures = 0
                entry.pausedAtMs = nowMs
            }
        }

        @Synchronized
        fun recordSuccess(address: InetAddress) {
            val key = address.hostAddress ?: return
            entries.remove(key)
        }
    }

    private class ControlClient(
        val id: Long,
        val remoteId: String,
        val socket: Socket,
        val session: RoverSession,
    ) {
        val sessionLock = Any()
        val writeLock = Object()
        val closed = AtomicBoolean(false)
        val pendingStatus = AtomicReference<RoverMessage.Status?>(null)
        @Volatile var welcomeFrame: String? = null
        @Volatile var watchingVideo: Boolean = false
        @Volatile var writerThread: Thread? = null

        fun enqueueStatus(status: RoverMessage.Status) {
            if (closed.get()) return
            pendingStatus.set(status)
            synchronized(writeLock) { writeLock.notifyAll() }
        }

        fun close() {
            if (!closed.compareAndSet(false, true)) return
            closeQuietly(socket)
            synchronized(writeLock) { writeLock.notifyAll() }
            synchronized(sessionLock) { session.close() }
        }
    }

    private class VideoClient(
        val id: Long,
        val remoteId: String,
        val socket: Socket,
        val session: RoverSession,
    ) {
        val sessionLock = Any()
        val writeLock = Object()
        val closed = AtomicBoolean(false)
        val busy = AtomicBoolean(false)
        val pendingPacket = AtomicReference<RemoteVideoPacket?>(null)
        @Volatile var welcomeFrame: String? = null
        @Volatile var watchingOnVideo: Boolean = false
        @Volatile var writerThread: Thread? = null

        fun submit(packet: RemoteVideoPacket) {
            if (closed.get()) {
                busy.set(false)
                return
            }
            pendingPacket.set(packet)
            synchronized(writeLock) { writeLock.notifyAll() }
        }

        fun close() {
            if (!closed.compareAndSet(false, true)) return
            busy.set(false)
            closeQuietly(socket)
            synchronized(writeLock) { writeLock.notifyAll() }
            synchronized(sessionLock) { session.close() }
        }
    }

    private val lifecycleLock = Any()
    private val running = AtomicBoolean(false)
    @Volatile private var activeKey: KeyHolder? = null
    @Volatile private var controlServerSocket: ServerSocket? = null
    @Volatile private var videoServerSocket: ServerSocket? = null
    private var videoWorker: ExecutorService? = null

    private val nextConnId = AtomicLong(1L)
    private val nextVideoFrameId = AtomicLong(1L)
    private val videoGate = RemoteVideoGate()
    private val authLimiter = AuthLimiter(maxAuthFailures, authPauseMs)

    private val unprovenLock = Any()
    private val unprovenSockets = mutableSetOf<Socket>()
    private val controlClients = ConcurrentHashMap<Long, ControlClient>()
    private val videoClients = ConcurrentHashMap<Long, VideoClient>()
    private val threads = mutableSetOf<Thread>()
    @Volatile private var lastWatchingState = false

    val isRunning: Boolean get() = running.get()
    val boundControlPort: Int get() = controlServerSocket?.localPort ?: -1
    val boundVideoPort: Int get() = videoServerSocket?.localPort ?: -1

    fun start(key: PairingKey): Boolean = synchronized(lifecycleLock) {
        if (running.get()) {
            key.clear()
            return false
        }
        val ctrlSock = ServerSocket()
        val vidSock = ServerSocket()
        try {
            ctrlSock.reuseAddress = true
            vidSock.reuseAddress = true
            ctrlSock.bind(java.net.InetSocketAddress(bindAddress, controlPort))
            vidSock.bind(java.net.InetSocketAddress(bindAddress, videoPort))
        } catch (e: IOException) {
            closeQuietly(ctrlSock)
            closeQuietly(vidSock)
            key.clear()
            log("Could not start remote server: ${e.message ?: e::class.java.simpleName}")
            return false
        }

        activeKey = KeyHolder(key)
        controlServerSocket = ctrlSock
        videoServerSocket = vidSock
        videoGate.reset()
        lastWatchingState = false
        videoWorker = Executors.newSingleThreadExecutor { r ->
            Thread(r, "AndroPiRemoteVideoEnc").apply { isDaemon = true }
        }
        running.set(true)

        startTrackedThread("AndroPiRemoteCtrlAccept") { acceptLoop(ctrlSock, isControl = true) }
        startTrackedThread("AndroPiRemoteVidAccept") { acceptLoop(vidSock, isControl = false) }
        log("Remote server listening on control=${ctrlSock.localPort} video=${vidSock.localPort}")
        true
    }

    fun rotateKey(newKey: PairingKey) {
        val oldKey: KeyHolder?
        val toCloseSockets: List<Socket>
        val toCloseControl: List<ControlClient>
        val toCloseVideo: List<VideoClient>
        synchronized(lifecycleLock) {
            if (!running.get()) {
                newKey.clear()
                return
            }
            oldKey = activeKey
            activeKey = KeyHolder(newKey)
            toCloseSockets = synchronized(unprovenLock) { unprovenSockets.toList().also { unprovenSockets.clear() } }
            toCloseControl = controlClients.values.toList().also { controlClients.clear() }
            toCloseVideo = videoClients.values.toList().also { videoClients.clear() }
        }
        toCloseSockets.forEach(::closeQuietly)
        toCloseControl.forEach { it.close() }
        toCloseVideo.forEach { it.close() }
        oldKey?.release()
        notifyVideoWatchersChanged()
        log("Remote pairing key rotated; existing sessions closed")
    }

    fun stop() {
        val oldKey: KeyHolder?
        val ctrlSock: ServerSocket?
        val vidSock: ServerSocket?
        val worker: ExecutorService?
        val toCloseSockets: List<Socket>
        val toCloseControl: List<ControlClient>
        val toCloseVideo: List<VideoClient>
        val activeThreads: List<Thread>
        synchronized(lifecycleLock) {
            if (!running.compareAndSet(true, false)) return
            oldKey = activeKey
            activeKey = null
            ctrlSock = controlServerSocket
            controlServerSocket = null
            vidSock = videoServerSocket
            videoServerSocket = null
            worker = videoWorker
            videoWorker = null
            toCloseSockets = synchronized(unprovenLock) { unprovenSockets.toList().also { unprovenSockets.clear() } }
            toCloseControl = controlClients.values.toList().also { controlClients.clear() }
            toCloseVideo = videoClients.values.toList().also { videoClients.clear() }
            activeThreads = synchronized(threads) { threads.toList() }
        }

        closeQuietly(ctrlSock)
        closeQuietly(vidSock)
        toCloseSockets.forEach(::closeQuietly)
        toCloseControl.forEach { it.close() }
        toCloseVideo.forEach { it.close() }
        worker?.shutdownNow()
        videoGate.reset()
        oldKey?.release()

        val deadlineMs = clockMs() + STOP_JOIN_MS
        for (thread in activeThreads) {
            if (thread === Thread.currentThread()) continue
            thread.interrupt()
        }
        for (thread in activeThreads) {
            if (thread === Thread.currentThread()) continue
            val remaining = deadlineMs - clockMs()
            if (remaining <= 0L) break
            runCatching { thread.join(remaining) }
        }
        notifyVideoWatchersChanged()
        log("Remote server stopped")
    }

    fun pushStatus(status: RoverMessage.Status) {
        if (!running.get()) return
        for (client in controlClients.values) {
            client.enqueueStatus(status)
        }
    }

    fun hasVideoWatchers(): Boolean {
        if (!running.get() || videoClients.isEmpty()) return false
        for (client in videoClients.values) {
            if (isWatching(client)) return true
        }
        return false
    }

    fun offerFrame(
        jpeg: ByteArray,
        timestampMs: Long,
        width: Int,
        height: Int,
    ): Boolean = offerLazyFrame(timestampMs, width, height) { jpeg.copyOf() }

    /** Calls [encodeCopy] only after a watcher exists and the frame slot is accepted. */
    fun offerLazyFrame(
        timestampMs: Long,
        width: Int,
        height: Int,
        encodeCopy: () -> ByteArray?,
    ): Boolean {
        if (!hasVideoWatchers()) return false
        val worker = videoWorker ?: return false
        if (!videoGate.tryAccept(clockMs(), hasWatchers = true)) return false
        val targets = videoClients.values.filter { isWatching(it) && it.busy.compareAndSet(false, true) }
        if (targets.isEmpty()) {
            videoGate.release()
            return false
        }
        val bytes = runCatching { encodeCopy() }.getOrNull()
        if (bytes == null || bytes.isEmpty()) {
            targets.forEach { it.busy.set(false) }
            videoGate.release()
            return false
        }
        val frameId = nextVideoFrameId.getAndIncrement()
        return try {
            worker.execute {
                var handedOff = false
                try {
                    val packet = videoGate.buildPacket(frameId, timestampMs, width, height, bytes, jpegResizer)
                    if (packet != null) {
                        for (target in targets) {
                            if (!target.closed.get() && isWatching(target)) {
                                target.submit(packet)
                            } else {
                                target.busy.set(false)
                            }
                        }
                        handedOff = true
                    }
                } catch (_: Exception) {
                    // Drop malformed/failed frame without affecting control.
                } finally {
                    if (!handedOff) {
                        targets.forEach { it.busy.set(false) }
                    }
                    videoGate.release()
                }
            }
            true
        } catch (_: Exception) {
            targets.forEach { it.busy.set(false) }
            videoGate.release()
            false
        }
    }

    private fun isWatching(client: VideoClient): Boolean {
        if (client.closed.get()) return false
        if (client.watchingOnVideo) return true
        return controlClients.values.any { !it.closed.get() && it.watchingVideo && it.remoteId == client.remoteId }
    }

    private fun notifyVideoWatchersChanged() {
        val watching = hasVideoWatchers()
        if (watching != lastWatchingState) {
            lastWatchingState = watching
            listener.onVideoWatchersChanged(watching)
        }
    }

    private fun acceptLoop(serverSocket: ServerSocket, isControl: Boolean) {
        while (running.get()) {
            val socket = try {
                serverSocket.accept()
            } catch (_: IOException) {
                if (!running.get()) break
                continue
            }
            if (!running.get()) {
                closeQuietly(socket)
                break
            }
            val addr = socket.inetAddress
            if (addr != null && authLimiter.isPaused(addr, clockMs())) {
                closeQuietly(socket)
                continue
            }
            val reserved = synchronized(unprovenLock) {
                if (unprovenSockets.size >= maxUnprovenConnections) {
                    false
                } else {
                    unprovenSockets.add(socket)
                    true
                }
            }
            if (!reserved) {
                closeQuietly(socket)
                continue
            }
            val role = if (isControl) "Ctrl" else "Vid"
            val connId = nextConnId.getAndIncrement()
            startTrackedThread("AndroPiRemote$role-$connId") {
                if (isControl) handleControlConnection(connId, socket)
                else handleVideoConnection(connId, socket)
            }
        }
    }

    private fun releaseUnproven(socket: Socket) {
        synchronized(unprovenLock) { unprovenSockets.remove(socket) }
    }

    private fun authenticate(
        socket: Socket,
        input: BufferedInputStream,
        output: BufferedOutputStream,
    ): Pair<RoverSession, KeyHolder>? {
        val addr = socket.inetAddress
        val holder = activeKey ?: run {
            closeQuietly(socket)
            return null
        }
        val key = holder.acquire() ?: run {
            closeQuietly(socket)
            return null
        }
        val session = RoverSession(key)
        val deadlineMs = clockMs() + handshakeTimeoutMs
        var ok = false
        try {
            socket.tcpNoDelay = true
            val helloBytes = FrameCodec.readFrame(input, LinkLimits.MAX_FRAME_BYTES, socket, deadlineMs, clockMs)
            val challenge = session.receive(helloBytes)
            if (challenge !is ServerReceiveResult.ChallengeIssued) {
                (challenge as? ServerReceiveResult.Rejected)?.refusedFrame?.let {
                    runCatching {
                        FrameCodec.writeFrame(output, it.toByteArray(Charsets.UTF_8), LinkLimits.MAX_FRAME_BYTES)
                        output.flush()
                    }
                }
                if (addr != null) authLimiter.recordFailure(addr, clockMs())
                return null
            }
            FrameCodec.writeFrame(output, challenge.frame.toByteArray(Charsets.UTF_8), LinkLimits.MAX_FRAME_BYTES)
            output.flush()

            val authBytes = FrameCodec.readFrame(input, LinkLimits.MAX_FRAME_BYTES, socket, deadlineMs, clockMs)
            val authed = session.receive(authBytes)
            if (authed !is ServerReceiveResult.Authenticated) {
                (authed as? ServerReceiveResult.Rejected)?.refusedFrame?.let {
                    runCatching {
                        FrameCodec.writeFrame(output, it.toByteArray(Charsets.UTF_8), LinkLimits.MAX_FRAME_BYTES)
                        output.flush()
                    }
                }
                if (addr != null) authLimiter.recordFailure(addr, clockMs())
                return null
            }
            if (!running.get() || activeKey !== holder) {
                return null
            }
            if (addr != null) authLimiter.recordSuccess(addr)
            ok = true
            return session to holder
        } catch (_: IOException) {
            if (addr != null && running.get()) authLimiter.recordFailure(addr, clockMs())
            return null
        } catch (_: Exception) {
            if (addr != null && running.get()) authLimiter.recordFailure(addr, clockMs())
            return null
        } finally {
            if (!ok) {
                session.close()
                holder.release()
                closeQuietly(socket)
            }
        }
    }

    private fun handleControlConnection(connId: Long, socket: Socket) {
        val input = runCatching { BufferedInputStream(socket.getInputStream()) }.getOrNull()
        val output = runCatching { BufferedOutputStream(socket.getOutputStream()) }.getOrNull()
        if (input == null || output == null) {
            releaseUnproven(socket)
            closeQuietly(socket)
            return
        }

        val auth = try {
            authenticate(socket, input, output)
        } finally {
            releaseUnproven(socket)
        } ?: return

        val (session, holder) = auth
        val remoteId = session.remoteId ?: run {
            session.close()
            holder.release()
            closeQuietly(socket)
            return
        }
        val client = ControlClient(connId, remoteId, socket, session)
        var authNotified = false
        var registered = false
        try {
            val canDrive = listener.onControlAuthenticated(remoteId)
            authNotified = true
            val replaced: List<ControlClient>
            synchronized(lifecycleLock) {
                if (!running.get() || activeKey !== holder) {
                    client.close()
                    return
                }
                replaced = controlClients.values.filter { it.remoteId == remoteId }
                if (replaced.isEmpty() && controlClients.size >= MAX_ESTABLISHED_CONTROL) {
                    client.close()
                    return
                }
                client.welcomeFrame = synchronized(client.sessionLock) { session.encodeWelcome(canDrive) }
                controlClients[connId] = client
                registered = true
                replaced.forEach { old -> controlClients.remove(old.id) }
            }
            replaced.forEach { it.close() }
            client.enqueueStatus(listener.currentStatus())
            client.writerThread = startTrackedThread("AndroPiRemoteCtrlTx-$connId") {
                runControlWriter(client, output)
            }
            var lastValidMessageMs = clockMs()
            socket.soTimeout = establishedReadTimeoutMs

            while (running.get() && !client.closed.get()) {
                val now = clockMs()
                if (now < lastValidMessageMs) {
                    lastValidMessageMs = now
                } else if (now - lastValidMessageMs >= establishedIdleTimeoutMs) {
                    log("Closing idle control connection from $remoteId")
                    break
                }
                val frame = try {
                    FrameCodec.readFrame(input, LinkLimits.MAX_FRAME_BYTES)
                } catch (_: SocketTimeoutException) {
                    continue
                } catch (_: IOException) {
                    break
                }
                val result = synchronized(client.sessionLock) { client.session.receive(frame) }
                when (result) {
                    is ServerReceiveResult.Message -> {
                        if (result.message.isValid) {
                            lastValidMessageMs = clockMs()
                        }
                        val asked = result.message
                        if (asked is RemoteMessage.WatchVideo) {
                            client.watchingVideo = asked.on
                            notifyVideoWatchersChanged()
                        }
                        if (result.message is RemoteMessage.EmergencyStop) {
                            // Enqueue before calling rover stop so the gate never treats this as a separate rover-originated stop edge.
                            listener.onControlMessage(result.remoteId, result.message)
                            listener.onEmergencyStop(result.remoteId)
                        } else {
                            listener.onControlMessage(result.remoteId, result.message)
                        }
                    }
                    is ServerReceiveResult.Rejected -> {
                        log("Rejected control frame from $remoteId: ${result.reason}")
                        if (result.reason != io.github.invinciblexray.andropi.link.SessionRejectReason.REPLAY_OR_OLD) {
                            break
                        }
                    }
                    is ServerReceiveResult.ChallengeIssued,
                    is ServerReceiveResult.Authenticated,
                    -> break
                }
            }
        } catch (_: Exception) {
            // Connection dropped or server shutting down.
        } finally {
            client.close()
            if (registered) {
                controlClients.remove(connId, client)
                notifyVideoWatchersChanged()
            }
            if (authNotified && controlClients.values.none { it.remoteId == remoteId && !it.closed.get() }) {
                listener.onControlClosed(remoteId)
            }
            holder.release()
        }
    }

    private fun handleVideoConnection(connId: Long, socket: Socket) {
        val input = runCatching { BufferedInputStream(socket.getInputStream()) }.getOrNull()
        val output = runCatching { BufferedOutputStream(socket.getOutputStream()) }.getOrNull()
        if (input == null || output == null) {
            releaseUnproven(socket)
            closeQuietly(socket)
            return
        }

        val auth = try {
            authenticate(socket, input, output)
        } finally {
            releaseUnproven(socket)
        } ?: return

        val (session, holder) = auth
        val remoteId = session.remoteId ?: run {
            session.close()
            holder.release()
            closeQuietly(socket)
            return
        }
        val client = VideoClient(connId, remoteId, socket, session)
        var registered = false
        try {
            synchronized(lifecycleLock) {
                if (!running.get() || activeKey !== holder || videoClients.size >= MAX_ESTABLISHED_VIDEO) {
                    client.close()
                    return
                }
                client.welcomeFrame = synchronized(client.sessionLock) { session.encodeWelcome(canDrive = false) }
                videoClients[connId] = client
                registered = true
            }
            notifyVideoWatchersChanged()
            client.writerThread = startTrackedThread("AndroPiRemoteVidTx-$connId") {
                runVideoWriter(client, output)
            }
            socket.soTimeout = establishedReadTimeoutMs

            while (running.get() && !client.closed.get()) {
                val frame = try {
                    FrameCodec.readFrame(input, LinkLimits.MAX_FRAME_BYTES)
                } catch (_: SocketTimeoutException) {
                    continue
                } catch (_: IOException) {
                    break
                }
                val result = synchronized(client.sessionLock) { client.session.receive(frame) }
                when (result) {
                    is ServerReceiveResult.Message -> when (val msg = result.message) {
                        is RemoteMessage.WatchVideo -> {
                            client.watchingOnVideo = msg.on
                            notifyVideoWatchersChanged()
                        }
                        is RemoteMessage.EmergencyStop -> {
                            listener.onControlMessage(result.remoteId, msg)
                            listener.onEmergencyStop(result.remoteId)
                        }
                        is RemoteMessage.Alive -> Unit
                        else -> Unit
                    }
                    is ServerReceiveResult.Rejected -> {
                        if (result.reason != io.github.invinciblexray.andropi.link.SessionRejectReason.REPLAY_OR_OLD) {
                            break
                        }
                    }
                    is ServerReceiveResult.ChallengeIssued,
                    is ServerReceiveResult.Authenticated,
                    -> break
                }
            }
        } catch (_: Exception) {
            // Connection dropped or server shutting down.
        } finally {
            client.close()
            if (registered) {
                videoClients.remove(connId, client)
                notifyVideoWatchersChanged()
            }
            holder.release()
        }
    }

    private fun runControlWriter(client: ControlClient, output: BufferedOutputStream) {
        try {
            while (running.get() && !client.closed.get()) {
                val welcome = client.welcomeFrame
                if (welcome != null) {
                    client.welcomeFrame = null
                    FrameCodec.writeFrame(output, welcome.toByteArray(Charsets.UTF_8), LinkLimits.MAX_FRAME_BYTES)
                    output.flush()
                    continue
                }
                val status = client.pendingStatus.getAndSet(null)
                if (status != null) {
                    val encoded = synchronized(client.sessionLock) { client.session.encode(status) }
                    FrameCodec.writeFrame(output, encoded.toByteArray(Charsets.UTF_8), LinkLimits.MAX_FRAME_BYTES)
                    output.flush()
                    continue
                }
                synchronized(client.writeLock) {
                    if (running.get() && !client.closed.get() && client.welcomeFrame == null && client.pendingStatus.get() == null) {
                        client.writeLock.wait(WRITER_WAIT_MS)
                    }
                }
            }
        } catch (_: InterruptedException) {
            // Exiting on stop.
        } catch (_: IOException) {
            client.close()
        } catch (_: Exception) {
            client.close()
        } finally {
            client.close()
        }
    }

    private fun runVideoWriter(client: VideoClient, output: BufferedOutputStream) {
        try {
            while (running.get() && !client.closed.get()) {
                val welcome = client.welcomeFrame
                if (welcome != null) {
                    client.welcomeFrame = null
                    FrameCodec.writeFrame(output, welcome.toByteArray(Charsets.UTF_8), LinkLimits.MAX_FRAME_BYTES)
                    output.flush()
                    continue
                }
                val packet = client.pendingPacket.getAndSet(null)
                if (packet != null) {
                    try {
                        val headerJson = synchronized(client.sessionLock) { client.session.encode(packet.header) }
                        FrameCodec.writeFrame(output, headerJson.toByteArray(Charsets.UTF_8), LinkLimits.MAX_FRAME_BYTES)
                        FrameCodec.writeFrame(output, packet.jpeg, LinkLimits.MAX_VIDEO_FRAME_BYTES)
                        output.flush()
                    } finally {
                        client.busy.set(false)
                    }
                    continue
                }
                synchronized(client.writeLock) {
                    if (running.get() && !client.closed.get() && client.welcomeFrame == null && client.pendingPacket.get() == null) {
                        client.writeLock.wait(WRITER_WAIT_MS)
                    }
                }
            }
        } catch (_: InterruptedException) {
            // Exiting on stop.
        } catch (_: IOException) {
            client.close()
        } catch (_: Exception) {
            client.close()
        } finally {
            client.busy.set(false)
            client.close()
        }
    }

    private fun startTrackedThread(name: String, block: () -> Unit): Thread {
        lateinit var thread: Thread
        thread = Thread({
            try {
                block()
            } finally {
                synchronized(threads) { threads.remove(thread) }
            }
        }, name).apply { isDaemon = true }
        synchronized(threads) { threads.add(thread) }
        thread.start()
        return thread
    }

    private fun log(message: String) {
        runCatching { listener.onLog(message) }
    }

    companion object {
        const val DEFAULT_CONTROL_PORT = 8095
        const val DEFAULT_VIDEO_PORT = 8096
        const val MAX_UNPROVEN_CONNECTIONS = 3
        const val MAX_ESTABLISHED_CONTROL = 4
        const val MAX_ESTABLISHED_VIDEO = 4
        const val HANDSHAKE_TIMEOUT_MS = 5_000L
        const val MAX_AUTH_FAILURES = 5
        const val AUTH_PAUSE_MS = 60_000L
        const val ESTABLISHED_READ_TIMEOUT_MS = 1_500
        const val ESTABLISHED_IDLE_TIMEOUT_MS = 10_000L
        private const val WRITER_WAIT_MS = 500L
        private const val STOP_JOIN_MS = 1_000L

        private fun closeQuietly(closeable: java.io.Closeable?) {
            try {
                closeable?.close()
            } catch (_: IOException) {
            }
        }
    }
}
