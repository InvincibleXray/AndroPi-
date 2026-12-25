package io.github.invinciblexray.andropi.remoteapp.client

import io.github.invinciblexray.andropi.link.ClientReceiveResult
import io.github.invinciblexray.andropi.link.ControlMode
import io.github.invinciblexray.andropi.link.LinkLimits
import io.github.invinciblexray.andropi.link.PairingKey
import io.github.invinciblexray.andropi.link.RemoteMessage
import io.github.invinciblexray.andropi.link.RemoteSession
import io.github.invinciblexray.andropi.link.RoverMessage
import io.github.invinciblexray.andropi.link.SessionRejectReason
import java.io.BufferedInputStream
import java.io.BufferedOutputStream
import java.io.Closeable
import java.io.IOException
import java.net.InetSocketAddress
import java.net.Socket
import java.net.SocketTimeoutException
import java.util.concurrent.TimeUnit
import java.util.concurrent.atomic.AtomicBoolean
import java.util.concurrent.atomic.AtomicInteger
import java.util.concurrent.locks.ReentrantLock

/**
 * Pure JVM client for the rover's dual-port TCP protocol (control 8095, video 8096).
 *
 * Zero Android dependencies. Never logs pairing codes or [PairingKey].
 * Takes ownership of any [PairingKey] passed to [connect] and clears it once
 * no worker thread holds a reference.
 */
class RemoteClient(
    private val remoteId: String,
    private val clockMs: () -> Long = { System.nanoTime() / 1_000_000L },
    private val connectTimeoutMs: Int = 2_500,
    private val readTimeoutMs: Int = 1_500,
    private val aliveIntervalMs: Long = ALIVE_INTERVAL_MS,
    private val driveIntervalMs: Long = DRIVE_INTERVAL_MS,
    private val estopRepeatMs: Long = ESTOP_REPEAT_MS,
    private val estopNoAnswerMs: Long = ESTOP_NO_ANSWER_MS,
    private val statusLinkTimeoutMs: Long = STATUS_LINK_TIMEOUT_MS,
    private val pendingTimeoutMs: Long = PENDING_TIMEOUT_MS,
    private val backoffInitialMs: Long = 500L,
    private val backoffMaxMs: Long = 5_000L,
    private val controlSocketFactory: () -> Socket = { Socket() },
    private val onSnapshot: (RemoteClientSnapshot) -> Unit = {},
) : AutoCloseable {
    init {
        require(isValidRemoteIdStrict(remoteId)) { "Invalid remoteId" }
        require(connectTimeoutMs > 0) { "connectTimeoutMs must be positive" }
        require(readTimeoutMs > 0) { "readTimeoutMs must be positive" }
        require(aliveIntervalMs > 0L) { "aliveIntervalMs must be positive" }
        require(driveIntervalMs > 0L) { "driveIntervalMs must be positive" }
        require(estopRepeatMs > 0L) { "estopRepeatMs must be positive" }
        require(estopNoAnswerMs > 0L) { "estopNoAnswerMs must be positive" }
        require(statusLinkTimeoutMs > 0L) { "statusLinkTimeoutMs must be positive" }
        require(pendingTimeoutMs > 0L) { "pendingTimeoutMs must be positive" }
        require(backoffInitialMs > 0L) { "backoffInitialMs must be positive" }
        require(backoffMaxMs >= backoffInitialMs) { "backoffMaxMs must be >= backoffInitialMs" }
    }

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

    private data class ConnectionConfig(
        val host: String,
        val controlPort: Int,
        val videoPort: Int,
    )

    private class ControlConnection(
        val socket: Socket,
        val session: RemoteSession,
    ) {
        val sessionLock = Any()
        val closed = AtomicBoolean(false)
    }

    private class OutgoingCommand(
        val message: RemoteMessage,
        val sendUnlockZeroFirst: Boolean = false,
        val estopPressSeq: Long? = null,
    )

    private class StopHandles(
        val controlSocket: Socket?,
        val videoSocket: Socket?,
        val controlThread: Thread?,
        val videoThread: Thread?,
        val keyHolder: KeyHolder?,
    )

    // Strict lock ordering: never call onSnapshot() or join()/socket I/O while holding lifecycleLock or stateLock.
    private val lifecycleLock = Any()
    private val controlWakeLock = Object()
    private val videoWakeLock = Object()
    private val stateLock = ReentrantLock()
    private val txSignal = stateLock.newCondition()
    private val emitLock = Any()

    @Volatile private var running = false
    @Volatile private var closed = false
    @Volatile private var generation = 0L
    @Volatile private var videoWanted = true

    private var activeKeyHolder: KeyHolder? = null
    private var connConfig: ConnectionConfig? = null
    private var controlThread: Thread? = null
    private var videoThread: Thread? = null
    private var activeControlSocket: Socket? = null
    private var activeVideoSocket: Socket? = null

    // Guarded by stateLock.
    private var snapshotSeq = 0L
    private var statusSeq = 0L
    private var activeControlConn: ControlConnection? = null
    private var linkPhase = LinkPhase.DISCONNECTED
    private var linkDetail = "Disconnected"
    private var videoPhase = LinkPhase.DISCONNECTED
    private var videoDetail = "No video"
    private var canDrive = false
    private var sessionId: String? = null
    private var latestStatus: RoverStatusRecord? = null
    private var latestVideo: VideoFrameData? = null
    private var droppedVideoFrames = 0L

    private var estopDelivery = EstopDelivery.NONE
    private var estopMessage: String? = null
    private var estopPending = false
    private var estopNeedsImmediateSend = false
    private var estopPressSeq = 0L
    private var estopAskedAtMs: Long? = null
    private var estopSentConn: ControlConnection? = null
    private var estopSentPressSeq = 0L
    private var estopSentAtStatusSeq = 0L
    private var nextEstopSendAtMs = 0L
    private var nextLocalVideoSeq = 0L

    private var pendingMode: PendingModeRequest? = null
    private var pendingClear: PendingClearRequest? = null
    private var queuedMode: ControlMode? = null
    private var queuedClearStopId: Long? = null

    private var driveHeld = false
    private var heldLinear = 0.0
    private var heldAngular = 0.0
    private var fingerDown = false
    private var mustLiftBeforeDrive = false
    private var lastReleaseReason: HoldReleaseReason? = null
    private var roverNeedsZero = true
    private var pendingZero = false
    private var nextDriveSendAtMs = 0L
    private var nextAliveSendAtMs = 0L
    private var lastSentAtMs: Long? = null

    // Guarded by emitLock.
    private var lastEmittedSeq = 0L

    fun connect(
        host: String,
        pairingKey: PairingKey,
        controlPort: Int = DEFAULT_CONTROL_PORT,
        videoPort: Int = DEFAULT_VIDEO_PORT,
        wantVideo: Boolean = true,
    ) {
        val cleanHost = host.trim()
        if (cleanHost.isEmpty() || controlPort !in 1..65535 || videoPort !in 1..65535) {
            pairingKey.clear()
            throw IllegalArgumentException("Invalid host or port")
        }

        val previous = detachRunning(markClosed = false)
        joinAndRelease(previous)

        val myGen: Long
        val holder: KeyHolder
        val cfg = ConnectionConfig(cleanHost, controlPort, videoPort)
        val ctrlThread: Thread
        val vidThread: Thread
        var rejectedClosed = false

        synchronized(lifecycleLock) {
            if (closed) {
                rejectedClosed = true
                pairingKey.clear()
                myGen = 0L
                holder = KeyHolder(pairingKey)
                ctrlThread = Thread()
                vidThread = Thread()
            } else {
                generation += 1L
                myGen = generation
                running = true
                videoWanted = wantVideo
                holder = KeyHolder(pairingKey)
                activeKeyHolder = holder
                connConfig = cfg
                ctrlThread = Thread({ runControlLoop(myGen, cfg, holder) }, "AndroPiRemoteClientCtrl")
                    .apply { isDaemon = true }
                vidThread = Thread({ runVideoLoop(myGen, cfg, holder) }, "AndroPiRemoteClientVid")
                    .apply { isDaemon = true }
                controlThread = ctrlThread
                videoThread = vidThread
            }
        }
        if (rejectedClosed) {
            throw IllegalStateException("RemoteClient is closed")
        }

        val emit = updateState {
            resetStateForDisconnectLocked(
                newLinkPhase = LinkPhase.CONNECTING,
                newLinkDetail = "Connecting",
                newVideoPhase = if (wantVideo) LinkPhase.CONNECTING else LinkPhase.DISCONNECTED,
                newVideoDetail = if (wantVideo) "Connecting video" else "Video off",
            )
            true
        }
        emitIfPresent(emit)

        ctrlThread.start()
        vidThread.start()
    }

    fun disconnect() {
        val previous = detachRunning(markClosed = false)
        joinAndRelease(previous)
        val emit = updateState {
            resetStateForDisconnectLocked(
                newLinkPhase = LinkPhase.DISCONNECTED,
                newLinkDetail = "Disconnected",
                newVideoPhase = LinkPhase.DISCONNECTED,
                newVideoDetail = "No video",
            )
            true
        }
        emitIfPresent(emit)
    }

    fun setVideoWanted(want: Boolean) {
        val socketToClose: Socket?
        val emitNow: Pair<Long, RemoteClientSnapshot>?
        synchronized(lifecycleLock) {
            videoWanted = want
            socketToClose = if (!want) activeVideoSocket else null
        }
        closeQuietly(socketToClose)
        synchronized(videoWakeLock) { videoWakeLock.notifyAll() }

        emitNow = if (!want) {
            updateState {
                if (videoPhase != LinkPhase.DISCONNECTED || videoDetail != "Video off") {
                    videoPhase = LinkPhase.DISCONNECTED
                    videoDetail = "Video off"
                    true
                } else {
                    false
                }
            }
        } else {
            null
        }
        emitIfPresent(emitNow)
    }

    fun snapshot(): RemoteClientSnapshot {
        stateLock.lock()
        try {
            return snapshotLocked()
        } finally {
            stateLock.unlock()
        }
    }

    /**
     * Called directly from the UI thread on first touch down.
     * Non-blocking, never throws, cancels held drive, and hands E-STOP directly
     * to the control sender thread at highest priority.
     *
     * Returns `true` only if a live control link exists to send it on (never means "stopped").
     * Without a live link, immediately sets [EstopDelivery.NOT_SENT_NO_LINK] and `"NOT SENT: no link"`.
     */
    fun sendEmergencyStop(): Boolean {
        var sentToLink = false
        val emit = updateState {
            val now = clockMs()
            if (!estopPending || estopAskedAtMs == null) {
                estopAskedAtMs = now
            }
            estopPressSeq += 1L
            estopPending = true
            estopNeedsImmediateSend = true
            estopSentConn = null
            estopSentPressSeq = 0L
            estopSentAtStatusSeq = statusSeq
            nextEstopSendAtMs = now
            pendingMode = null
            pendingClear = null
            queuedMode = null
            queuedClearStopId = null

            val connected = activeControlConn != null && linkPhase == LinkPhase.CONNECTED
            if (connected) {
                estopDelivery = EstopDelivery.ASKED
                val askedAt = estopAskedAtMs ?: now
                estopMessage = if (clampAgeMs(now, askedAt) >= estopNoAnswerMs) {
                    ESTOP_NO_ANSWER_MESSAGE
                } else {
                    ESTOP_ASKED_MESSAGE
                }
                sentToLink = true
            } else {
                estopDelivery = EstopDelivery.NOT_SENT_NO_LINK
                estopMessage = ESTOP_NOT_SENT_MESSAGE
                sentToLink = false
            }

            if (driveHeld || fingerDown || heldLinear != 0.0 || heldAngular != 0.0) {
                releaseDriveLocked(HoldReleaseReason.STOPPED, fingerLifted = false, nowMs = now)
            } else if (connected && canDrive) {
                pendingZero = true
            }
            txSignal.signalAll()
            true
        }
        emitIfPresent(emit)
        return sentToLink
    }

    fun beginDrive(linear: Double, angular: Double): Boolean {
        val lin = sanitizeAxis(linear)
        val ang = sanitizeAxis(angular)
        var accepted = false
        val emit = updateState {
            val now = clockMs()
            checkStaleStatusLocked(now)
            fingerDown = true
            if (lin == null || ang == null) {
                mustLiftBeforeDrive = true
                driveHeld = false
                heldLinear = 0.0
                heldAngular = 0.0
                lastReleaseReason = HoldReleaseReason.TOUCH_CANCELLED
                if (activeControlConn != null && linkPhase == LinkPhase.CONNECTED && canDrive) {
                    pendingZero = true
                }
                txSignal.signalAll()
                accepted = false
                return@updateState true
            }
            val block = snapshotLocked().driveBlockReason(now)
            if (block != null) {
                mustLiftBeforeDrive = true
                driveHeld = false
                heldLinear = 0.0
                heldAngular = 0.0
                accepted = false
                return@updateState true
            }
            driveHeld = true
            heldLinear = lin
            heldAngular = ang
            nextDriveSendAtMs = now
            txSignal.signalAll()
            accepted = true
            true
        }
        emitIfPresent(emit)
        return accepted
    }

    fun updateDrive(linear: Double, angular: Double): Boolean {
        val lin = sanitizeAxis(linear)
        val ang = sanitizeAxis(angular)
        if (lin == null || ang == null) {
            releaseDrive(HoldReleaseReason.TOUCH_CANCELLED, fingerLifted = false)
            return false
        }
        var accepted = false
        val emit = updateState {
            val now = clockMs()
            val staleChanged = checkStaleStatusLocked(now)
            if (!driveHeld || mustLiftBeforeDrive) {
                accepted = false
                return@updateState staleChanged
            }
            val block = snapshotLocked().driveBlockReason(now)
            if (block != null) {
                val reason = blockReasonToRelease(block)
                releaseDriveLocked(reason, fingerLifted = false, nowMs = now)
                txSignal.signalAll()
                accepted = false
                return@updateState true
            }
            val changed = heldLinear != lin || heldAngular != ang
            heldLinear = lin
            heldAngular = ang
            accepted = true
            changed || staleChanged
        }
        emitIfPresent(emit)
        return accepted
    }

    fun releaseDrive(reason: HoldReleaseReason, fingerLifted: Boolean) {
        val emit = updateState {
            val now = clockMs()
            releaseDriveLocked(reason, fingerLifted, now)
            txSignal.signalAll()
            true
        }
        emitIfPresent(emit)
    }

    fun requestMode(mode: ControlMode): Boolean {
        var accepted = false
        val emit = updateState {
            val now = clockMs()
            val connected = activeControlConn != null && linkPhase == LinkPhase.CONNECTED
            if (!connected || !canDrive) {
                accepted = false
                return@updateState false
            }
            pendingMode = PendingModeRequest(mode = mode, requestedAtMs = now, timedOut = false)
            queuedMode = mode
            if (driveHeld || heldLinear != 0.0 || heldAngular != 0.0) {
                releaseDriveLocked(HoldReleaseReason.MODE_CHANGED, fingerLifted = false, nowMs = now)
            }
            txSignal.signalAll()
            accepted = true
            true
        }
        emitIfPresent(emit)
        return accepted
    }

    fun requestClearEmergencyStop(stopId: Long): Boolean {
        var accepted = false
        val emit = updateState {
            val now = clockMs()
            val connected = activeControlConn != null && linkPhase == LinkPhase.CONNECTED
            if (!connected || !canDrive || stopId < 1L || estopPending) {
                accepted = false
                return@updateState false
            }
            val record = latestStatus ?: return@updateState false
            if (clampAgeMs(now, record.arrivedAtMs) > STATUS_STALE_MS) {
                accepted = false
                return@updateState false
            }
            if (!record.status.isStopped || record.status.stopId != stopId) {
                accepted = false
                return@updateState false
            }
            pendingClear = PendingClearRequest(stopId = stopId, requestedAtMs = now, timedOut = false)
            queuedClearStopId = stopId
            txSignal.signalAll()
            accepted = true
            true
        }
        emitIfPresent(emit)
        return accepted
    }

    fun refreshTimers() {
        val emit = updateState {
            val now = clockMs()
            val staleChanged = checkStaleStatusLocked(now)
            val pendingChanged = checkPendingTimeoutsLocked(now)
            val estopNoAnswerChanged = checkEstopNoAnswerLocked(now)
            if (staleChanged || pendingChanged || estopNoAnswerChanged) {
                txSignal.signalAll()
                true
            } else {
                false
            }
        }
        emitIfPresent(emit)
    }

    override fun close() {
        val previous = detachRunning(markClosed = true)
        joinAndRelease(previous)
        val emit = updateState {
            resetStateForDisconnectLocked(
                newLinkPhase = LinkPhase.DISCONNECTED,
                newLinkDetail = "Disconnected",
                newVideoPhase = LinkPhase.DISCONNECTED,
                newVideoDetail = "No video",
            )
            true
        }
        emitIfPresent(emit)
    }

    private fun detachRunning(markClosed: Boolean): StopHandles {
        val handles: StopHandles
        synchronized(lifecycleLock) {
            if (markClosed) {
                closed = true
            }
            running = false
            generation += 1L
            handles = StopHandles(
                controlSocket = activeControlSocket,
                videoSocket = activeVideoSocket,
                controlThread = controlThread,
                videoThread = videoThread,
                keyHolder = activeKeyHolder,
            )
            activeControlSocket = null
            activeVideoSocket = null
            controlThread = null
            videoThread = null
            activeKeyHolder = null
            connConfig = null
        }

        closeQuietly(handles.controlSocket)
        closeQuietly(handles.videoSocket)
        stateLock.lock()
        try {
            activeControlConn?.closed?.set(true)
            txSignal.signalAll()
        } finally {
            stateLock.unlock()
        }
        synchronized(controlWakeLock) { controlWakeLock.notifyAll() }
        synchronized(videoWakeLock) { videoWakeLock.notifyAll() }
        handles.controlThread?.let { if (it !== Thread.currentThread()) it.interrupt() }
        handles.videoThread?.let { if (it !== Thread.currentThread()) it.interrupt() }
        return handles
    }

    private fun joinAndRelease(handles: StopHandles) {
        val self = Thread.currentThread()
        val deadlineMs = wallNowMs() + STOP_JOIN_MS
        for (thread in listOf(handles.controlThread, handles.videoThread)) {
            if (thread == null || thread === self) continue
            val remaining = deadlineMs - wallNowMs()
            if (remaining <= 0L) break
            try {
                thread.join(remaining)
            } catch (_: InterruptedException) {
                Thread.currentThread().interrupt()
                break
            }
        }
        handles.keyHolder?.release()
    }

    private fun runControlLoop(myGen: Long, cfg: ConnectionConfig, holder: KeyHolder) {
        val key = holder.acquire() ?: return
        val backoff = BackoffSchedule(backoffInitialMs, backoffMaxMs)
        try {
            while (isGenActive(myGen)) {
                val connectingEmit = updateState {
                    if (!isGenActive(myGen)) return@updateState false
                    if (linkPhase != LinkPhase.REFUSED) {
                        linkPhase = LinkPhase.CONNECTING
                        linkDetail = "Connecting"
                    }
                    true
                }
                emitIfPresent(connectingEmit)

                val outcome = runSingleControlConnection(myGen, cfg, key, backoff)
                if (!isGenActive(myGen)) break

                val delayMs = backoff.nextDelayMs()
                if (outcome != null) {
                    val waitEmit = updateState {
                        if (!isGenActive(myGen)) return@updateState false
                        linkPhase = outcome.first
                        linkDetail = outcome.second
                        if (estopPending) {
                            estopDelivery = EstopDelivery.NOT_SENT_NO_LINK
                            estopMessage = ESTOP_NOT_SENT_MESSAGE
                        }
                        true
                    }
                    emitIfPresent(waitEmit)
                }
                waitInterruptibly(controlWakeLock, delayMs) { isGenActive(myGen) }
                if (outcome?.first == LinkPhase.REFUSED) break
            }
        } finally {
            holder.release()
        }
    }

    private fun runSingleControlConnection(
        myGen: Long,
        cfg: ConnectionConfig,
        key: PairingKey,
        backoff: BackoffSchedule,
    ): Pair<LinkPhase, String>? {
        val socket = controlSocketFactory()
        var session: RemoteSession? = null
        var conn: ControlConnection? = null
        var txThread: Thread? = null
        var failureState: Pair<LinkPhase, String>? = LinkPhase.DISCONNECTED to "Link lost — reconnecting"

        try {
            synchronized(lifecycleLock) {
                if (!isGenActive(myGen)) {
                    closeQuietly(socket)
                    return null
                }
                activeControlSocket = socket
            }
            socket.tcpNoDelay = true
            socket.connect(InetSocketAddress(cfg.host, cfg.controlPort), connectTimeoutMs)
            val input = BufferedInputStream(socket.getInputStream())
            val output = BufferedOutputStream(socket.getOutputStream())
            val createdSession = RemoteSession(remoteId, key)
            session = createdSession

            val welcome = performHandshake(socket, input, output, createdSession)
            when (welcome) {
                is HandshakeOutcome.Refused -> {
                    failureState = LinkPhase.REFUSED to "Refused: ${welcome.reason}"
                    return failureState
                }
                is HandshakeOutcome.Failed -> {
                    failureState = LinkPhase.DISCONNECTED to welcome.detail
                    return failureState
                }
                is HandshakeOutcome.Connected -> {
                    backoff.reset()
                    val activeConn = ControlConnection(socket, createdSession)
                    conn = activeConn
                    val welcomeMsg = welcome.welcome

                    var connectedAtMs = clockMs()
                    val connectedEmit = updateState {
                        if (!isGenActive(myGen)) return@updateState false
                        val now = clockMs()
                        connectedAtMs = now
                        activeControlConn = activeConn
                        linkPhase = LinkPhase.CONNECTED
                        linkDetail = if (welcomeMsg.canDrive) "Connected" else "Connected (view only)"
                        canDrive = welcomeMsg.canDrive
                        sessionId = welcomeMsg.sessionId
                        roverNeedsZero = true
                        pendingZero = false
                        queuedMode = null
                        queuedClearStopId = null
                        pendingMode = null
                        pendingClear = null
                        if (fingerDown || driveHeld) {
                            mustLiftBeforeDrive = true
                            driveHeld = false
                            heldLinear = 0.0
                            heldAngular = 0.0
                            lastReleaseReason = HoldReleaseReason.LINK_LOST
                        }
                        if (estopPending) {
                            val askedAt = estopAskedAtMs ?: now
                            estopAskedAtMs = askedAt
                            estopDelivery = EstopDelivery.ASKED
                            estopMessage = if (clampAgeMs(now, askedAt) >= estopNoAnswerMs) {
                                ESTOP_NO_ANSWER_MESSAGE
                            } else {
                                ESTOP_ASKED_MESSAGE
                            }
                            estopNeedsImmediateSend = true
                            estopSentConn = null
                            estopSentPressSeq = 0L
                            estopSentAtStatusSeq = statusSeq
                            nextEstopSendAtMs = now
                        }
                        nextAliveSendAtMs = saturatingAddMs(now, aliveIntervalMs)
                        txSignal.signalAll()
                        true
                    }
                    emitIfPresent(connectedEmit)

                    if (!isGenActive(myGen)) return null

                    txThread = Thread(
                        { runControlSender(myGen, activeConn, output) },
                        "AndroPiRemoteClientCtrlTx",
                    ).apply { isDaemon = true }
                    txThread.start()

                    var lastValidStatusMs = connectedAtMs
                    while (isGenActive(myGen) && !activeConn.closed.get()) {
                        val remainingMs = statusLinkTimeoutMs - clampAgeMs(clockMs(), lastValidStatusMs)
                        if (remainingMs <= 0L) {
                            failureState = LinkPhase.DISCONNECTED to "No status from rover — reconnecting"
                            break
                        }
                        val frame = try {
                            socket.soTimeout = remainingMs.coerceAtMost(readTimeoutMs.toLong()).coerceAtLeast(1L).toInt()
                            FrameCodec.readFrame(input, LinkLimits.MAX_FRAME_BYTES)
                        } catch (_: SocketTimeoutException) {
                            refreshTimers()
                            continue
                        } catch (_: IOException) {
                            break
                        }

                        val result = synchronized(activeConn.sessionLock) {
                            activeConn.session.receive(frame)
                        }
                        when (result) {
                            is ClientReceiveResult.Message -> {
                                val msg = result.message
                                when (msg) {
                                    is RoverMessage.Status -> {
                                        if (handleIncomingStatus(myGen, activeConn, msg)) {
                                            lastValidStatusMs = clockMs()
                                        }
                                    }
                                    is RoverMessage.Refused -> {
                                        failureState = LinkPhase.REFUSED to "Refused: ${msg.reason}"
                                        break
                                    }
                                    else -> Unit
                                }
                            }
                            is ClientReceiveResult.Rejected -> {
                                when (result.reason) {
                                    SessionRejectReason.REPLAY_OR_OLD -> continue
                                    SessionRejectReason.REFUSED -> {
                                        failureState = LinkPhase.REFUSED to "Refused: ${result.detail}"
                                        break
                                    }
                                    else -> {
                                        failureState = LinkPhase.DISCONNECTED to "Protocol error: ${result.reason}"
                                        break
                                    }
                                }
                            }
                            is ClientReceiveResult.HandshakeResponse -> break
                        }
                    }
                }
            }
        } catch (_: IOException) {
            failureState = LinkPhase.DISCONNECTED to "Cannot reach rover"
        } catch (_: Exception) {
            failureState = LinkPhase.DISCONNECTED to "Link error"
        } finally {
            conn?.closed?.set(true)
            stateLock.lock()
            try {
                txSignal.signalAll()
            } finally {
                stateLock.unlock()
            }
            closeQuietly(socket)
            txThread?.let { thread ->
                if (thread !== Thread.currentThread()) {
                    try {
                        thread.join(TX_JOIN_MS)
                    } catch (_: InterruptedException) {
                        Thread.currentThread().interrupt()
                    }
                }
            }
            if (conn != null) {
                synchronized(conn.sessionLock) { conn.session.close() }
            } else {
                session?.close()
            }
            synchronized(lifecycleLock) {
                if (activeControlSocket === socket) {
                    activeControlSocket = null
                }
            }

            val dropEmit = updateState {
                if (conn != null && activeControlConn === conn) {
                    activeControlConn = null
                }
                if (!isGenActive(myGen)) return@updateState false
                canDrive = false
                sessionId = null
                pendingMode = null
                pendingClear = null
                queuedMode = null
                queuedClearStopId = null
                pendingZero = false
                if (driveHeld || fingerDown) {
                    driveHeld = false
                    heldLinear = 0.0
                    heldAngular = 0.0
                    mustLiftBeforeDrive = fingerDown
                    lastReleaseReason = HoldReleaseReason.LINK_LOST
                }
                if (estopPending) {
                    estopSentConn = null
                    estopSentPressSeq = 0L
                    estopDelivery = EstopDelivery.NOT_SENT_NO_LINK
                    estopMessage = ESTOP_NOT_SENT_MESSAGE
                }
                val fail = failureState
                if (fail != null) {
                    linkPhase = fail.first
                    linkDetail = fail.second
                }
                true
            }
            emitIfPresent(dropEmit)
        }
        return failureState
    }

    private fun handleIncomingStatus(
        myGen: Long,
        conn: ControlConnection,
        status: RoverMessage.Status,
    ): Boolean {
        var accepted = false
        val emit = updateState {
            if (!isGenActive(myGen) || activeControlConn !== conn) return@updateState false
            accepted = true
            val now = clockMs()
            val prevStatus = latestStatus?.status
            statusSeq += 1L
            latestStatus = RoverStatusRecord(status = status, arrivedAtMs = now)

            if (estopPending &&
                status.isStopped &&
                estopSentConn === conn &&
                estopSentPressSeq == estopPressSeq &&
                statusSeq > estopSentAtStatusSeq
            ) {
                estopPending = false
                estopNeedsImmediateSend = false
                estopSentConn = null
                estopSentPressSeq = 0L
                estopAskedAtMs = null
                estopDelivery = EstopDelivery.CONFIRMED_STOPPED
                estopMessage = "Stopped (stop #${status.stopId})"
            } else if (estopDelivery == EstopDelivery.CONFIRMED_STOPPED && !status.isStopped) {
                // The stop has been cleared since: never go on saying the rover stands stopped.
                estopDelivery = EstopDelivery.NONE
                estopMessage = null
            }

            val pm = pendingMode
            if (pm != null) {
                if (status.mode == pm.mode) {
                    pendingMode = null
                } else if (status.isStopped && pm.mode == ControlMode.AUTONOMOUS) {
                    pendingMode = null
                }
            }

            val pc = pendingClear
            if (pc != null && (!status.isStopped || status.stopId != pc.stopId)) {
                pendingClear = null
            }

            if (driveHeld) {
                if (status.isStopped) {
                    releaseDriveLocked(HoldReleaseReason.STOPPED, fingerLifted = false, nowMs = now)
                } else if (status.mode != ControlMode.MANUAL) {
                    releaseDriveLocked(HoldReleaseReason.MODE_CHANGED, fingerLifted = false, nowMs = now)
                }
            }

            // A rover that stands stopped, or drives by itself, does not count a zero sent to it: send a new one before the next drive.
            if (status.isStopped || status.mode != ControlMode.MANUAL || (prevStatus != null && prevStatus.mode != status.mode)) {
                roverNeedsZero = true
            }

            checkPendingTimeoutsLocked(now)
            checkEstopNoAnswerLocked(now)
            txSignal.signalAll()
            true
        }
        emitIfPresent(emit)
        return accepted
    }

    private fun runControlSender(
        myGen: Long,
        conn: ControlConnection,
        output: BufferedOutputStream,
    ) {
        try {
            while (isGenActive(myGen) && !conn.closed.get()) {
                var command: OutgoingCommand? = null
                var emitFromTimer: Pair<Long, RemoteClientSnapshot>? = null

                stateLock.lock()
                try {
                    if (!isGenActive(myGen) || conn.closed.get() || activeControlConn !== conn) {
                        break
                    }
                    val now = clockMs()
                    val staleChanged = checkStaleStatusLocked(now)
                    val pendingChanged = checkPendingTimeoutsLocked(now)
                    val estopNoAnswerChanged = checkEstopNoAnswerLocked(now)
                    if (staleChanged || pendingChanged || estopNoAnswerChanged) {
                        emitFromTimer = nextEmitLocked()
                    }

                    command = pickNextCommandLocked(now)
                    if (command == null) {
                        val waitMs = computeNextWaitMsLocked(now)
                        if (waitMs > 0L) {
                            txSignal.await(waitMs, TimeUnit.MILLISECONDS)
                        }
                    }
                } finally {
                    stateLock.unlock()
                }

                emitIfPresent(emitFromTimer)

                val outgoing = command ?: continue
                // Encode under sessionLock (fast, in-memory) and write outside it so a blocked write never stalls the reader.
                val encodedZero: ByteArray?
                val encodedMain: ByteArray
                synchronized(conn.sessionLock) {
                    if (!isGenActive(myGen) || conn.closed.get()) return
                    encodedZero = if (outgoing.sendUnlockZeroFirst) {
                        conn.session.encode(RemoteMessage.Drive(0.0, 0.0)).toByteArray(Charsets.UTF_8)
                    } else {
                        null
                    }
                    encodedMain = conn.session.encode(outgoing.message).toByteArray(Charsets.UTF_8)
                }
                if (!isGenActive(myGen) || conn.closed.get()) return
                if (encodedZero != null) {
                    FrameCodec.writeFrame(output, encodedZero, LinkLimits.MAX_FRAME_BYTES)
                }
                FrameCodec.writeFrame(output, encodedMain, LinkLimits.MAX_FRAME_BYTES)
                output.flush()
                val sentEstopSeq = outgoing.estopPressSeq
                stateLock.lock()
                try {
                    if (sentEstopSeq != null &&
                        isGenActive(myGen) &&
                        activeControlConn === conn &&
                        !conn.closed.get() &&
                        estopPending &&
                        sentEstopSeq == estopPressSeq &&
                        (estopSentConn !== conn || estopSentPressSeq != sentEstopSeq)
                    ) {
                        estopSentConn = conn
                        estopSentPressSeq = sentEstopSeq
                        estopSentAtStatusSeq = statusSeq
                    }
                    lastSentAtMs = clockMs()
                } finally {
                    stateLock.unlock()
                }
            }
        } catch (_: InterruptedException) {
            Thread.currentThread().interrupt()
        } catch (_: IOException) {
            conn.closed.set(true)
            closeQuietly(conn.socket)
        } catch (_: Exception) {
            conn.closed.set(true)
            closeQuietly(conn.socket)
        } finally {
            conn.closed.set(true)
        }
    }

    private fun pickNextCommandLocked(nowMs: Long): OutgoingCommand? {
        if (estopPending && (estopNeedsImmediateSend || nowMs >= nextEstopSendAtMs)) {
            estopNeedsImmediateSend = false
            nextEstopSendAtMs = saturatingAddMs(nowMs, estopRepeatMs)
            return OutgoingCommand(RemoteMessage.EmergencyStop, estopPressSeq = estopPressSeq)
        }
        if (pendingZero) {
            pendingZero = false
            val rover = latestStatus?.status
            roverNeedsZero = rover == null || rover.isStopped || rover.mode != ControlMode.MANUAL
            return OutgoingCommand(RemoteMessage.Drive(0.0, 0.0))
        }
        val mode = queuedMode
        if (mode != null) {
            queuedMode = null
            return OutgoingCommand(RemoteMessage.SetMode(mode))
        }
        val clearId = queuedClearStopId
        if (clearId != null) {
            queuedClearStopId = null
            return OutgoingCommand(RemoteMessage.ClearEmergencyStop(clearId))
        }
        if (driveHeld && !mustLiftBeforeDrive && snapshotLocked().canDriveNow(nowMs) && nowMs >= nextDriveSendAtMs) {
            val lin = heldLinear
            val ang = heldAngular
            val unlockFirst = roverNeedsZero && (lin != 0.0 || ang != 0.0)
            if (unlockFirst || (lin == 0.0 && ang == 0.0)) {
                roverNeedsZero = false
            }
            nextDriveSendAtMs = saturatingAddMs(nowMs, driveIntervalMs)
            return OutgoingCommand(RemoteMessage.Drive(lin, ang), sendUnlockZeroFirst = unlockFirst)
        }
        if (nowMs >= nextAliveSendAtMs) {
            nextAliveSendAtMs = saturatingAddMs(nowMs, aliveIntervalMs)
            return OutgoingCommand(RemoteMessage.Alive)
        }
        return null
    }

    private fun computeNextWaitMsLocked(nowMs: Long): Long {
        var waitMs = remainingUntil(nextAliveSendAtMs, nowMs)
        if (estopPending) {
            waitMs = minOf(waitMs, if (estopNeedsImmediateSend) 0L else remainingUntil(nextEstopSendAtMs, nowMs))
            val askedAt = estopAskedAtMs
            if (askedAt != null && estopMessage != ESTOP_NO_ANSWER_MESSAGE) {
                waitMs = minOf(waitMs, remainingUntil(saturatingAddMs(askedAt, estopNoAnswerMs), nowMs))
            }
        }
        if (driveHeld) {
            waitMs = minOf(waitMs, remainingUntil(nextDriveSendAtMs, nowMs))
            val status = latestStatus
            if (status != null) {
                val staleAt = saturatingAddMs(status.arrivedAtMs, STATUS_STALE_MS + 1L)
                waitMs = minOf(waitMs, remainingUntil(staleAt, nowMs))
            }
        }
        val pm = pendingMode
        if (pm != null && !pm.timedOut) {
            waitMs = minOf(waitMs, remainingUntil(saturatingAddMs(pm.requestedAtMs, pendingTimeoutMs), nowMs))
        }
        val pc = pendingClear
        if (pc != null && !pc.timedOut) {
            waitMs = minOf(waitMs, remainingUntil(saturatingAddMs(pc.requestedAtMs, pendingTimeoutMs), nowMs))
        }
        return waitMs.coerceIn(0L, MAX_SENDER_WAIT_MS)
    }

    private fun runVideoLoop(myGen: Long, cfg: ConnectionConfig, holder: KeyHolder) {
        val key = holder.acquire() ?: return
        val backoff = BackoffSchedule(backoffInitialMs, backoffMaxMs)
        try {
            while (isGenActive(myGen)) {
                if (!videoWanted) {
                    val offEmit = updateState {
                        if (!isGenActive(myGen)) return@updateState false
                        if (videoPhase != LinkPhase.DISCONNECTED || videoDetail != "Video off") {
                            videoPhase = LinkPhase.DISCONNECTED
                            videoDetail = "Video off"
                            true
                        } else {
                            false
                        }
                    }
                    emitIfPresent(offEmit)
                    waitInterruptibly(videoWakeLock, VIDEO_IDLE_WAIT_MS) {
                        isGenActive(myGen) && !videoWanted
                    }
                    continue
                }

                val connEmit = updateState {
                    if (!isGenActive(myGen)) return@updateState false
                    if (videoPhase != LinkPhase.REFUSED) {
                        videoPhase = LinkPhase.CONNECTING
                        videoDetail = "Connecting video"
                    }
                    true
                }
                emitIfPresent(connEmit)

                val outcome = runSingleVideoConnection(myGen, cfg, key, backoff)
                if (!isGenActive(myGen) || !videoWanted) continue

                val delayMs = backoff.nextDelayMs()
                if (outcome != null) {
                    val waitEmit = updateState {
                        if (!isGenActive(myGen)) return@updateState false
                        videoPhase = outcome.first
                        videoDetail = outcome.second
                        true
                    }
                    emitIfPresent(waitEmit)
                }
                waitInterruptibly(videoWakeLock, delayMs) { isGenActive(myGen) && videoWanted }
                if (outcome?.first == LinkPhase.REFUSED) break
            }
        } finally {
            holder.release()
        }
    }

    private fun runSingleVideoConnection(
        myGen: Long,
        cfg: ConnectionConfig,
        key: PairingKey,
        backoff: BackoffSchedule,
    ): Pair<LinkPhase, String>? {
        val socket = Socket()
        var session: RemoteSession? = null
        var failureState: Pair<LinkPhase, String>? = LinkPhase.DISCONNECTED to "Video lost — reconnecting"

        try {
            synchronized(lifecycleLock) {
                if (!isGenActive(myGen) || !videoWanted) {
                    closeQuietly(socket)
                    return null
                }
                activeVideoSocket = socket
            }
            socket.connect(InetSocketAddress(cfg.host, cfg.videoPort), connectTimeoutMs)
            val input = BufferedInputStream(socket.getInputStream())
            val output = BufferedOutputStream(socket.getOutputStream())
            val createdSession = RemoteSession(remoteId, key)
            session = createdSession

            val welcome = performHandshake(socket, input, output, createdSession)
            when (welcome) {
                is HandshakeOutcome.Refused -> {
                    failureState = LinkPhase.REFUSED to "Video refused: ${welcome.reason}"
                    return failureState
                }
                is HandshakeOutcome.Failed -> {
                    failureState = LinkPhase.DISCONNECTED to "Video: ${welcome.detail}"
                    return failureState
                }
                is HandshakeOutcome.Connected -> {
                    backoff.reset()
                    val watchFrame = createdSession.encode(RemoteMessage.WatchVideo(true))
                    FrameCodec.writeFrame(
                        output,
                        watchFrame.toByteArray(Charsets.UTF_8),
                        LinkLimits.MAX_FRAME_BYTES,
                    )
                    output.flush()

                    var lastAcceptedFrameId = -1L
                    val connectedEmit = updateState {
                        if (!isGenActive(myGen)) return@updateState false
                        videoPhase = LinkPhase.CONNECTED
                        videoDetail = "Waiting for picture"
                        true
                    }
                    emitIfPresent(connectedEmit)

                    socket.soTimeout = readTimeoutMs
                    while (isGenActive(myGen) && videoWanted) {
                        val headerBytes = try {
                            FrameCodec.readFrame(input, LinkLimits.MAX_FRAME_BYTES)
                        } catch (_: SocketTimeoutException) {
                            continue
                        } catch (_: IOException) {
                            break
                        }

                        when (val result = createdSession.receive(headerBytes)) {
                            is ClientReceiveResult.Message -> {
                                val msg = result.message
                                if (msg is RoverMessage.VideoFrame) {
                                    val jpegBytes = try {
                                        FrameCodec.readFrame(input, LinkLimits.MAX_VIDEO_FRAME_BYTES)
                                    } catch (_: IOException) {
                                        break
                                    }
                                    val valid = isVideoPacketValid(msg, jpegBytes, lastAcceptedFrameId)
                                    if (!valid) {
                                        val dropEmit = updateState {
                                            if (!isGenActive(myGen)) return@updateState false
                                            droppedVideoFrames += 1L
                                            true
                                        }
                                        emitIfPresent(dropEmit)
                                        continue
                                    }
                                    lastAcceptedFrameId = msg.frameId
                                    val arrivedAtMs = clockMs()
                                    val frameEmit = updateState {
                                        if (!isGenActive(myGen)) return@updateState false
                                        nextLocalVideoSeq += 1L
                                        latestVideo = VideoFrameData(
                                            frameId = msg.frameId,
                                            width = msg.width,
                                            height = msg.height,
                                            jpeg = jpegBytes,
                                            arrivedAtMs = arrivedAtMs,
                                            localSeq = nextLocalVideoSeq,
                                        )
                                        videoDetail = "Video live"
                                        true
                                    }
                                    emitIfPresent(frameEmit)
                                } else if (msg is RoverMessage.Refused) {
                                    failureState = LinkPhase.REFUSED to "Video refused: ${msg.reason}"
                                    break
                                }
                            }
                            is ClientReceiveResult.Rejected -> {
                                if (result.reason == SessionRejectReason.REPLAY_OR_OLD) {
                                    continue
                                }
                                failureState = LinkPhase.DISCONNECTED to "Video protocol error"
                                break
                            }
                            is ClientReceiveResult.HandshakeResponse -> break
                        }
                    }
                }
            }
        } catch (_: IOException) {
            failureState = LinkPhase.DISCONNECTED to "Video unreachable"
        } catch (_: Exception) {
            failureState = LinkPhase.DISCONNECTED to "Video error"
        } finally {
            session?.close()
            closeQuietly(socket)
            synchronized(lifecycleLock) {
                if (activeVideoSocket === socket) {
                    activeVideoSocket = null
                }
            }
        }
        return failureState
    }

    private fun isVideoPacketValid(
        header: RoverMessage.VideoFrame,
        jpegBytes: ByteArray,
        lastAcceptedFrameId: Long,
    ): Boolean {
        if (header.format != "jpeg") return false
        if (jpegBytes.size != header.sizeBytes) return false
        if (header.sha256.length != SHA256_HEX_LENGTH) return false
        if (header.frameId <= lastAcceptedFrameId) return false
        val actualHash = FrameCodec.sha256Hex(jpegBytes)
        return actualHash == header.sha256
    }

    private sealed class HandshakeOutcome {
        data class Connected(val welcome: RoverMessage.Welcome) : HandshakeOutcome()
        data class Refused(val reason: String) : HandshakeOutcome()
        data class Failed(val detail: String) : HandshakeOutcome()
    }

    private fun performHandshake(
        socket: Socket,
        input: BufferedInputStream,
        output: BufferedOutputStream,
        session: RemoteSession,
    ): HandshakeOutcome {
        val deadlineMs = saturatingAddMs(clockMs(), HANDSHAKE_TIMEOUT_MS)
        val helloFrame = session.startHandshake()
        FrameCodec.writeFrame(output, helloFrame.toByteArray(Charsets.UTF_8), LinkLimits.MAX_FRAME_BYTES)
        output.flush()

        val challengeBytes = FrameCodec.readFrame(input, LinkLimits.MAX_FRAME_BYTES, socket, deadlineMs, clockMs)
        val challengeResult = session.receive(challengeBytes)
        when (challengeResult) {
            is ClientReceiveResult.HandshakeResponse -> {
                FrameCodec.writeFrame(
                    output,
                    challengeResult.frame.toByteArray(Charsets.UTF_8),
                    LinkLimits.MAX_FRAME_BYTES,
                )
                output.flush()
            }
            is ClientReceiveResult.Rejected -> {
                return if (challengeResult.reason == SessionRejectReason.REFUSED) {
                    HandshakeOutcome.Refused(challengeResult.detail)
                } else {
                    HandshakeOutcome.Failed("Handshake rejected: ${challengeResult.reason}")
                }
            }
            is ClientReceiveResult.Message -> {
                return HandshakeOutcome.Failed("Unexpected handshake frame")
            }
        }

        val welcomeBytes = FrameCodec.readFrame(input, LinkLimits.MAX_FRAME_BYTES, socket, deadlineMs, clockMs)
        return when (val welcomeResult = session.receive(welcomeBytes)) {
            is ClientReceiveResult.Message -> {
                val msg = welcomeResult.message
                if (msg is RoverMessage.Welcome) {
                    HandshakeOutcome.Connected(msg)
                } else {
                    HandshakeOutcome.Failed("Expected welcome")
                }
            }
            is ClientReceiveResult.Rejected -> {
                if (welcomeResult.reason == SessionRejectReason.REFUSED) {
                    HandshakeOutcome.Refused(welcomeResult.detail)
                } else {
                    HandshakeOutcome.Failed("Auth rejected: ${welcomeResult.reason}")
                }
            }
            is ClientReceiveResult.HandshakeResponse -> HandshakeOutcome.Failed("Unexpected handshake response")
        }
    }

    private fun releaseDriveLocked(reason: HoldReleaseReason, fingerLifted: Boolean, nowMs: Long) {
        driveHeld = false
        heldLinear = 0.0
        heldAngular = 0.0
        lastReleaseReason = reason
        if (fingerLifted) {
            fingerDown = false
            mustLiftBeforeDrive = false
        } else if (fingerDown) {
            mustLiftBeforeDrive = true
        }
        if (activeControlConn != null && linkPhase == LinkPhase.CONNECTED && canDrive) {
            pendingZero = true
            nextDriveSendAtMs = saturatingAddMs(nowMs, driveIntervalMs)
        }
    }

    private fun checkStaleStatusLocked(nowMs: Long): Boolean {
        if (!driveHeld) return false
        val record = latestStatus
        val stale = record == null || clampAgeMs(nowMs, record.arrivedAtMs) > STATUS_STALE_MS
        if (stale) {
            releaseDriveLocked(HoldReleaseReason.STATUS_STALE, fingerLifted = false, nowMs = nowMs)
            return true
        }
        return false
    }

    private fun checkEstopNoAnswerLocked(nowMs: Long): Boolean {
        if (!estopPending || linkPhase != LinkPhase.CONNECTED) return false
        val askedAt = estopAskedAtMs ?: return false
        if (clampAgeMs(nowMs, askedAt) >= estopNoAnswerMs && estopMessage != ESTOP_NO_ANSWER_MESSAGE) {
            estopDelivery = EstopDelivery.ASKED
            estopMessage = ESTOP_NO_ANSWER_MESSAGE
            return true
        }
        return false
    }

    private fun checkPendingTimeoutsLocked(nowMs: Long): Boolean {
        var changed = false
        val pm = pendingMode
        if (pm != null && !pm.timedOut && clampAgeMs(nowMs, pm.requestedAtMs) >= pendingTimeoutMs) {
            pendingMode = pm.copy(timedOut = true)
            changed = true
        }
        val pc = pendingClear
        if (pc != null && !pc.timedOut && clampAgeMs(nowMs, pc.requestedAtMs) >= pendingTimeoutMs) {
            pendingClear = pc.copy(timedOut = true)
            changed = true
        }
        return changed
    }

    private fun resetStateForDisconnectLocked(
        newLinkPhase: LinkPhase,
        newLinkDetail: String,
        newVideoPhase: LinkPhase,
        newVideoDetail: String,
    ) {
        activeControlConn = null
        linkPhase = newLinkPhase
        linkDetail = newLinkDetail
        videoPhase = newVideoPhase
        videoDetail = newVideoDetail
        canDrive = false
        sessionId = null
        latestStatus = null
        latestVideo = null
        droppedVideoFrames = 0L
        estopDelivery = EstopDelivery.NONE
        estopMessage = null
        estopPending = false
        estopNeedsImmediateSend = false
        estopAskedAtMs = null
        estopSentConn = null
        estopSentPressSeq = 0L
        estopSentAtStatusSeq = statusSeq
        pendingMode = null
        pendingClear = null
        queuedMode = null
        queuedClearStopId = null
        driveHeld = false
        heldLinear = 0.0
        heldAngular = 0.0
        fingerDown = false
        mustLiftBeforeDrive = false
        lastReleaseReason = null
        roverNeedsZero = true
        pendingZero = false
        lastSentAtMs = null
    }

    private fun snapshotLocked(): RemoteClientSnapshot = RemoteClientSnapshot(
        linkPhase = linkPhase,
        linkDetail = linkDetail,
        videoPhase = videoPhase,
        videoDetail = videoDetail,
        canDrive = canDrive,
        sessionId = sessionId,
        latestStatus = latestStatus,
        latestVideo = latestVideo,
        droppedVideoFrames = droppedVideoFrames,
        estopDelivery = estopDelivery,
        estopMessage = estopMessage,
        estopPending = estopPending,
        pendingMode = pendingMode,
        pendingClear = pendingClear,
        driveHeld = driveHeld,
        heldLinear = heldLinear,
        heldAngular = heldAngular,
        mustLiftBeforeDrive = mustLiftBeforeDrive,
        lastReleaseReason = lastReleaseReason,
        lastSentAtMs = lastSentAtMs,
    )

    private fun nextEmitLocked(): Pair<Long, RemoteClientSnapshot> {
        snapshotSeq += 1L
        return snapshotSeq to snapshotLocked()
    }

    private fun updateState(block: () -> Boolean): Pair<Long, RemoteClientSnapshot>? {
        stateLock.lock()
        try {
            return if (block()) nextEmitLocked() else null
        } finally {
            stateLock.unlock()
        }
    }

    private fun emitIfPresent(event: Pair<Long, RemoteClientSnapshot>?) {
        if (event == null) return
        val (seq, snap) = event
        synchronized(emitLock) {
            if (seq <= lastEmittedSeq) return
            lastEmittedSeq = seq
            try {
                onSnapshot(snap)
            } catch (_: Exception) {
                // Keep networking and E-STOP alive even if a UI callback throws a runtime exception.
            }
        }
    }

    private fun isGenActive(myGen: Long): Boolean = running && generation == myGen

    private fun waitInterruptibly(lock: Object, delayMs: Long, keepWaiting: () -> Boolean) {
        if (delayMs <= 0L) return
        val deadlineMs = saturatingAddMs(wallNowMs(), delayMs)
        synchronized(lock) {
            while (keepWaiting()) {
                val remaining = deadlineMs - wallNowMs()
                if (remaining <= 0L) break
                try {
                    lock.wait(remaining.coerceAtMost(500L))
                } catch (_: InterruptedException) {
                    Thread.currentThread().interrupt()
                    break
                }
            }
        }
    }

    private fun wallNowMs(): Long = System.nanoTime() / 1_000_000L

    private fun blockReasonToRelease(reason: String): HoldReleaseReason = when (reason) {
        "No fresh status" -> HoldReleaseReason.STATUS_STALE
        "Stopped", "Stop asked" -> HoldReleaseReason.STOPPED
        "Autonomous mode" -> HoldReleaseReason.MODE_CHANGED
        "View only" -> HoldReleaseReason.LOST_DRIVE_RIGHT
        else -> HoldReleaseReason.LINK_LOST
    }

    private fun sanitizeAxis(value: Double): Double? =
        if (value.isFinite()) value.coerceIn(-1.0, 1.0) else null

    private fun remainingUntil(targetMs: Long, nowMs: Long): Long =
        if (targetMs <= nowMs) 0L else targetMs - nowMs

    companion object {
        private const val HANDSHAKE_TIMEOUT_MS = 5_000L
        private const val STOP_JOIN_MS = 1_000L
        private const val TX_JOIN_MS = 500L
        private const val MAX_SENDER_WAIT_MS = 250L
        private const val VIDEO_IDLE_WAIT_MS = 500L
        private const val SHA256_HEX_LENGTH = 64
        private const val ESTOP_ASKED_MESSAGE = "E-STOP asked — waiting for rover"
        private const val ESTOP_NO_ANSWER_MESSAGE = "NOT CONFIRMED: rover does not answer"
        private const val ESTOP_NOT_SENT_MESSAGE = "NOT SENT: no link"

        private fun closeQuietly(closeable: Closeable?) {
            try {
                closeable?.close()
            } catch (_: IOException) {
            }
        }
    }
}
