package io.github.invinciblexray.andropi.remote

import io.github.invinciblexray.andropi.core.model.ManualSpeedSetting
import io.github.invinciblexray.andropi.link.ControlIntent
import io.github.invinciblexray.andropi.link.ControlMode
import io.github.invinciblexray.andropi.link.HandOverTarget
import io.github.invinciblexray.andropi.link.LinkLimits
import io.github.invinciblexray.andropi.link.LinkLossPolicy
import io.github.invinciblexray.andropi.link.RemoteControl
import io.github.invinciblexray.andropi.link.RemoteMessage
import io.github.invinciblexray.andropi.link.RoverMessage
import java.util.concurrent.ConcurrentLinkedQueue
import java.util.concurrent.CountDownLatch
import java.util.concurrent.TimeUnit
import java.util.concurrent.atomic.AtomicBoolean
import java.util.concurrent.atomic.AtomicReference
import java.util.concurrent.locks.ReentrantLock
import kotlin.concurrent.withLock

data class RoverAppState(
    val isStopped: Boolean,
    val hasGoal: Boolean,
    val canDriveAlone: Boolean,
    val batteryPercent: Int?,
    val speedMps: Double,
    val reasonText: String,
    val isAutonomous: Boolean,
    val appliedClears: Long = 0L,
)

data class ClearResult(
    val accepted: Boolean,
    val reason: String? = null,
)

interface RemoteRoverPort {
    fun state(): RoverAppState
    fun triggerEmergencyStop(reason: String)
    fun requestClearEmergencyStop(): ClearResult
    fun cancelPendingClear() {}
    fun setRemoteManualCommand(linearMps: Float, angularRadS: Float, holdMs: Long)
    fun clearRemoteManualCommand()
    fun enterAutonomousKeepGoal(): String?
    fun enterAutonomousGoHome(): String?
    fun enterManual()
}

/**
 * Joins [RemoteControl] to the rover app on one 50 ms tick thread using a monotonic clock.
 * Emergency stops act straight from the socket reader thread without waiting for the next tick.
 */
class RemoteGate(
    private val rover: RemoteRoverPort,
    private val policy: LinkLossPolicy = LinkLossPolicy.STOP,
    private val clockMs: () -> Long = { System.nanoTime() / 1_000_000L },
    private val maxLinearMps: Float = ManualSpeedSetting.MAX_LINEAR_VELOCITY,
    private val maxAngularRadS: Float = MAX_MANUAL_ANGULAR_RAD_S,
    private val onStatus: (RoverMessage.Status) -> Unit = {},
    private val logger: (String) -> Unit = {},
) : RemoteServerListener {

    private sealed class GateEvent {
        class SessionOpened(val remoteId: String, val latch: CountDownLatch = CountDownLatch(1)) : GateEvent() {
            @Volatile var canDrive: Boolean = false
        }
        class SessionClosed(val remoteId: String) : GateEvent()
        class Message(val remoteId: String, val message: RemoteMessage) : GateEvent()
    }

    private data class PendingClear(
        val remoteId: String,
        val stopId: Long,
        val deadlineMs: Long,
    )

    private val eventQueue = ConcurrentLinkedQueue<GateEvent>()
    private val wakeLock = ReentrantLock()
    private val wakeCondition = wakeLock.newCondition()
    private val running = AtomicBoolean(false)
    private var thread: Thread? = null

    private data class EventOutcome(
        val statusDirty: Boolean,
        val stopped: Boolean = false,
        val setMode: Boolean = false,
    )

    private var control = RemoteControl(policy)
    private var lastRoverStopped = false
    private var lastAppliedClears: Long? = null
    private var lastRoverAutonomous: Boolean? = null
    private var lastAppliedMode = ControlMode.MANUAL
    private var explicitManualRequested = false
    private var lastHandOverTarget: HandOverTarget? = null
    private var pendingClear: PendingClear? = null
    private var refusalReason: String? = null
    private var modeNote: String? = null
    private var lastSentStatus: RoverMessage.Status? = null
    private var lastStatusSentMs: Long? = null
    private var consecutiveFailures = 0
    private var failureStopRaised = false
    private val latestStatus = AtomicReference(
        RoverMessage.Status(
            mode = ControlMode.MANUAL,
            isStopped = false,
            stopId = 0L,
            battery = null,
            speed = 0.0,
            text = "",
            hasGoal = false,
        ),
    )

    fun start() {
        if (!open()) return
        val worker = Thread(::runLoop, "AndroPiRemoteGate").apply { isDaemon = true }
        thread = worker
        worker.start()
    }

    /** Everything [start] does but the thread: tests step the gate themselves. */
    internal fun open(): Boolean {
        if (!running.compareAndSet(false, true)) return false
        control = RemoteControl(policy)
        lastRoverStopped = false
        lastAppliedMode = ControlMode.MANUAL
        explicitManualRequested = false
        lastHandOverTarget = null
        pendingClear = null
        refusalReason = null
        modeNote = null
        lastSentStatus = null
        lastStatusSentMs = null
        eventQueue.clear()

        val now = clockMs()
        val initial = rover.state()
        lastAppliedClears = initial.appliedClears
        lastRoverAutonomous = initial.isAutonomous
        if (initial.isAutonomous && !initial.isStopped) {
            control.onRoverMode(ControlMode.AUTONOMOUS, now)
            lastAppliedMode = ControlMode.AUTONOMOUS
        }
        consecutiveFailures = 0
        failureStopRaised = false
        latestStatus.set(buildStatus(now, initial))
        return true
    }

    fun stop() {
        if (!running.compareAndSet(true, false)) return
        signal()
        val worker = thread
        thread = null
        if (worker != null && worker !== Thread.currentThread()) {
            worker.interrupt()
            runCatching { worker.join(STOP_JOIN_MS) }
        }
        eventQueue.forEach { if (it is GateEvent.SessionOpened) it.latch.countDown() }
        eventQueue.clear()
        pendingClear = null
        rover.cancelPendingClear()
        rover.clearRemoteManualCommand()
    }

    override fun onControlAuthenticated(remoteId: String): Boolean {
        if (!running.get()) return false
        val event = GateEvent.SessionOpened(remoteId)
        eventQueue.add(event)
        signal()
        val completed = runCatching { event.latch.await(AUTH_REPLY_TIMEOUT_MS, TimeUnit.MILLISECONDS) }.getOrDefault(false)
        return completed && event.canDrive
    }

    override fun onControlMessage(remoteId: String, message: RemoteMessage) {
        eventQueue.add(GateEvent.Message(remoteId, message))
        if (message is RemoteMessage.EmergencyStop ||
            message is RemoteMessage.ClearEmergencyStop ||
            message is RemoteMessage.SetMode
        ) {
            signal()
        }
    }

    override fun onEmergencyStop(remoteId: String) {
        rover.triggerEmergencyStop("Remote emergency stop ($remoteId)")
        signal()
    }

    override fun onControlClosed(remoteId: String) {
        eventQueue.add(GateEvent.SessionClosed(remoteId))
        signal()
    }

    override fun currentStatus(): RoverMessage.Status = latestStatus.get()

    override fun onLog(message: String) {
        logger(message)
    }

    private fun signal() {
        wakeLock.withLock { wakeCondition.signalAll() }
    }

    private fun runLoop() {
        var nextTickMs = clockMs()
        while (running.get()) {
            val now = clockMs()
            runStepSafely(now)
            nextTickMs = now + TICK_INTERVAL_MS
            val waitMs = (nextTickMs - clockMs()).coerceIn(1L, TICK_INTERVAL_MS)
            try {
                wakeLock.withLock {
                    if (running.get() && eventQueue.isEmpty()) {
                        wakeCondition.awaitNanos(TimeUnit.MILLISECONDS.toNanos(waitMs))
                    }
                }
            } catch (_: InterruptedException) {
                if (!running.get()) break
            }
        }
    }

    internal fun runStepSafely(nowMs: Long = clockMs()) {
        try {
            stepOnce(nowMs)
            consecutiveFailures = 0
            failureStopRaised = false
        } catch (e: Exception) {
            val detail = e.message ?: e::class.java.simpleName
            runCatching { onLog("Remote gate tick error: $detail") }
            runCatching { rover.clearRemoteManualCommand() }
            consecutiveFailures++
            if (consecutiveFailures >= MAX_CONSECUTIVE_FAILURES && !failureStopRaised) {
                failureStopRaised = true
                val reason = "Remote gate failed $consecutiveFailures times in a row: $detail"
                runCatching { rover.triggerEmergencyStop(reason) }
                runCatching { control.onRoverEmergencyStop(nowMs) }
                lastRoverStopped = true
                val text = reason.take(LinkLimits.MAX_TEXT_LENGTH)
                val status = runCatching { buildStatus(nowMs, rover.state()) }
                    .getOrElse { control.status(nowMs, text = text) }
                    .copy(text = text)
                latestStatus.set(status)
                runCatching { onStatus(status) }
            }
        }
    }

    internal fun stepOnce(nowMs: Long = clockMs()) {
        var statusDirty = false
        var stoppedInThisStep = false
        var setModeInThisStep = false
        while (true) {
            val event = eventQueue.poll() ?: break
            val outcome = handleEvent(event, nowMs)
            if (outcome.statusDirty) statusDirty = true
            if (outcome.stopped) stoppedInThisStep = true
            if (outcome.setMode) setModeInThisStep = true
        }

        var roverState = rover.state()

        var clearedByPending = false
        pendingClear?.let { pc ->
            val snap = control.snapshot(nowMs)
            when {
                !snap.isStopped || snap.stopId != pc.stopId -> pendingClear = null
                !roverState.isStopped -> {
                    control.onMessage(pc.remoteId, RemoteMessage.ClearEmergencyStop(pc.stopId), nowMs)
                    pendingClear = null
                    refusalReason = null
                    modeNote = null
                    lastRoverStopped = false
                    clearedByPending = true
                    statusDirty = true
                }
                nowMs >= pc.deadlineMs -> {
                    rover.cancelPendingClear()
                    pendingClear = null
                    refusalReason = roverState.reasonText.ifBlank { "Rover stayed in emergency stop" }
                    statusDirty = true
                }
            }
        }

        val prevClears = lastAppliedClears
        lastAppliedClears = roverState.appliedClears
        val roverCleared = prevClears != null && roverState.appliedClears > prevClears
        if (roverCleared && !stoppedInThisStep && !clearedByPending && !roverState.isStopped) {
            val snapBeforeClear = control.snapshot(nowMs)
            if (snapBeforeClear.isStopped || snapBeforeClear.linkLost) {
                pendingClear = null
                refusalReason = null
                modeNote = null
                lastHandOverTarget = null
                explicitManualRequested = false
                control.onRoverCleared(nowMs)
                lastRoverStopped = false
                lastAppliedMode = ControlMode.MANUAL
                lastRoverAutonomous = roverState.isAutonomous
                statusDirty = true
            }
        }

        val prevAutonomous = lastRoverAutonomous
        if (prevAutonomous == null) {
            lastRoverAutonomous = roverState.isAutonomous
            if (roverState.isAutonomous && !roverState.isStopped && !setModeInThisStep) {
                control.onRoverMode(ControlMode.AUTONOMOUS, nowMs)
                lastAppliedMode = ControlMode.AUTONOMOUS
                explicitManualRequested = false
                statusDirty = true
            }
        } else if (roverState.isAutonomous != prevAutonomous) {
            lastRoverAutonomous = roverState.isAutonomous
            if (!roverState.isStopped && !setModeInThisStep) {
                val mode = if (roverState.isAutonomous) ControlMode.AUTONOMOUS else ControlMode.MANUAL
                control.onRoverMode(mode, nowMs)
                lastAppliedMode = mode
                lastHandOverTarget = null
                explicitManualRequested = false
                statusDirty = true
            }
        }

        val snapBeforeTick = control.snapshot(nowMs)
        if (roverState.isStopped && !lastRoverStopped && !snapBeforeTick.isStopped) {
            pendingClear = null
            refusalReason = null
            modeNote = null
            control.onRoverEmergencyStop(nowMs)
            statusDirty = true
        }
        if (roverState.isStopped && !lastRoverStopped) {
            lastRoverStopped = true
        }

        val intent = control.tick(nowMs, canDriveAlone = roverState.canDriveAlone, hasGoal = roverState.hasGoal)
        val postTickSnap = control.snapshot(nowMs)

        if (intent is ControlIntent.EmergencyStop) {
            rover.clearRemoteManualCommand()
            lastHandOverTarget = null
            if (!roverState.isStopped) {
                val reason = if (postTickSnap.linkLost) "Remote link lost" else "Remote and rover stop state disagreed"
                rover.triggerEmergencyStop(reason)
                roverState = rover.state()
                statusDirty = true
            }
            lastRoverStopped = true
            lastAppliedMode = postTickSnap.mode
        } else if (roverState.isStopped) {
            // Disagreement: the rover is stopped while RemoteControl thinks it is running -> stop both.
            pendingClear = null
            refusalReason = null
            modeNote = null
            lastHandOverTarget = null
            rover.clearRemoteManualCommand()
            control.onRoverEmergencyStop(nowMs)
            lastRoverStopped = true
            lastAppliedMode = ControlMode.MANUAL
            statusDirty = true
        } else {
            lastRoverStopped = false
            if (applyActiveIntent(intent, postTickSnap.mode, roverState)) {
                statusDirty = true
            }
            lastAppliedMode = postTickSnap.mode
        }

        val status = buildStatus(nowMs, roverState)
        latestStatus.set(status)
        val prev = lastSentStatus
        val prevAt = lastStatusSentMs
        val changed = prev == null ||
            status.mode != prev.mode ||
            status.isStopped != prev.isStopped ||
            status.stopId != prev.stopId ||
            status.hasGoal != prev.hasGoal
        val due = prevAt == null || nowMs < prevAt || nowMs - prevAt >= STATUS_INTERVAL_MS
        if (statusDirty || changed || due) {
            lastSentStatus = status
            lastStatusSentMs = nowMs
            onStatus(status)
        }
    }

    private fun handleEvent(event: GateEvent, nowMs: Long): EventOutcome = when (event) {
        is GateEvent.SessionOpened -> {
            event.canDrive = control.onSessionEstablished(event.remoteId, nowMs)
            event.latch.countDown()
            EventOutcome(statusDirty = true)
        }
        is GateEvent.SessionClosed -> {
            val prevDriver = control.snapshot(nowMs).driverId
            control.onSessionClosed(event.remoteId, nowMs)
            if (event.remoteId == prevDriver) {
                if (pendingClear?.remoteId == event.remoteId) {
                    pendingClear = null
                    rover.cancelPendingClear()
                }
                rover.clearRemoteManualCommand()
            }
            EventOutcome(statusDirty = true)
        }
        is GateEvent.Message -> handleMessage(event.remoteId, event.message, nowMs)
    }

    private fun handleMessage(remoteId: String, message: RemoteMessage, nowMs: Long): EventOutcome {
        if (message is RemoteMessage.EmergencyStop) {
            pendingClear = null
            refusalReason = null
            modeNote = null
            lastHandOverTarget = null
            control.onMessage(remoteId, message, nowMs)
            rover.clearRemoteManualCommand()
            lastRoverStopped = true
            return EventOutcome(statusDirty = true, stopped = true)
        }
        if (message is RemoteMessage.ClearEmergencyStop) {
            val before = control.snapshot(nowMs)
            if (remoteId != before.driverId || !before.isStopped) {
                control.onMessage(remoteId, message, nowMs)
                return EventOutcome(statusDirty = false)
            }
            if (message.stopId != before.stopId) {
                refusalReason = "Stop changed; press Clear again"
                control.onMessage(remoteId, RemoteMessage.Alive, nowMs)
                return EventOutcome(statusDirty = true)
            }
            val result = rover.requestClearEmergencyStop()
            if (!result.accepted) {
                refusalReason = result.reason?.takeIf { it.isNotBlank() } ?: "Clear refused by rover"
                control.onMessage(remoteId, RemoteMessage.Alive, nowMs)
                return EventOutcome(statusDirty = true)
            }
            if (!rover.state().isStopped) {
                control.onMessage(remoteId, message, nowMs)
                pendingClear = null
                refusalReason = null
                modeNote = null
                lastRoverStopped = false
                return EventOutcome(statusDirty = true)
            }
            pendingClear = PendingClear(remoteId, message.stopId, nowMs + CLEAR_SETTLE_WAIT_MS)
            control.onMessage(remoteId, RemoteMessage.Alive, nowMs)
            return EventOutcome(statusDirty = false)
        }
        if (message is RemoteMessage.SetMode) {
            val before = control.snapshot(nowMs)
            modeNote = null
            control.onMessage(remoteId, message, nowMs)
            val accepted = remoteId == before.driverId && !before.isStopped
            if (accepted && message.mode == ControlMode.MANUAL) {
                explicitManualRequested = true
            }
            return EventOutcome(statusDirty = true, setMode = accepted)
        }
        control.onMessage(remoteId, message, nowMs)
        return EventOutcome(statusDirty = false)
    }

    private fun applyActiveIntent(
        intent: ControlIntent,
        currentMode: ControlMode,
        roverState: RoverAppState,
    ): Boolean {
        var statusDirty = false
        when (intent) {
            ControlIntent.Stand -> {
                lastHandOverTarget = null
                rover.clearRemoteManualCommand()
                if (explicitManualRequested || (lastAppliedMode == ControlMode.AUTONOMOUS && currentMode == ControlMode.MANUAL)) {
                    rover.enterManual()
                    lastRoverAutonomous = rover.state().isAutonomous
                }
                explicitManualRequested = false
            }
            is ControlIntent.Drive -> {
                lastHandOverTarget = null
                if (explicitManualRequested || (lastAppliedMode == ControlMode.AUTONOMOUS && currentMode == ControlMode.MANUAL)) {
                    rover.enterManual()
                    lastRoverAutonomous = rover.state().isAutonomous
                }
                explicitManualRequested = false
                val v = (intent.linear * maxLinearMps).toFloat().coerceIn(-maxLinearMps, maxLinearMps)
                val w = (intent.angular * maxAngularRadS).toFloat().coerceIn(-maxAngularRadS, maxAngularRadS)
                if (!v.isFinite() || !w.isFinite() || (v == 0f && w == 0f)) {
                    rover.clearRemoteManualCommand()
                } else {
                    rover.setRemoteManualCommand(v, w, MANUAL_HOLD_MS)
                }
            }
            ControlIntent.Autonomous -> {
                lastHandOverTarget = null
                rover.clearRemoteManualCommand()
                if (lastAppliedMode != ControlMode.AUTONOMOUS) {
                    val err = rover.enterAutonomousKeepGoal()
                    lastRoverAutonomous = rover.state().isAutonomous
                    if (err != null) {
                        modeNote = err
                        statusDirty = true
                    }
                }
            }
            is ControlIntent.HandOverToAutonomous -> {
                rover.clearRemoteManualCommand()
                if (lastHandOverTarget != intent.target) {
                    lastHandOverTarget = intent.target
                    val err = when (intent.target) {
                        HandOverTarget.KEEP_GOAL -> rover.enterAutonomousKeepGoal()
                        HandOverTarget.GO_HOME -> rover.enterAutonomousGoHome()
                    }
                    lastRoverAutonomous = rover.state().isAutonomous
                    if (err != null) {
                        modeNote = err
                        statusDirty = true
                    }
                }
            }
            is ControlIntent.EmergencyStop -> Unit
        }
        if (currentMode == ControlMode.MANUAL && roverState.isAutonomous && lastAppliedMode == ControlMode.AUTONOMOUS) {
            modeNote = null
        }
        return statusDirty
    }

    private fun buildStatus(nowMs: Long, roverState: RoverAppState): RoverMessage.Status {
        val rawSpeed = roverState.speedMps
        val safeSpeed = if (rawSpeed.isFinite()) {
            rawSpeed.coerceIn(-LinkLimits.MAX_SPEED_ABS, LinkLimits.MAX_SPEED_ABS)
        } else {
            0.0
        }
        val text = (refusalReason ?: modeNote ?: roverState.reasonText)
            .take(LinkLimits.MAX_TEXT_LENGTH)
        return control.status(
            nowMs = nowMs,
            battery = roverState.batteryPercent?.coerceIn(0, 100),
            speed = safeSpeed,
            text = text,
            hasGoal = roverState.hasGoal,
        )
    }

    companion object {
        const val TICK_INTERVAL_MS = 50L
        const val STATUS_INTERVAL_MS = 200L
        const val CLEAR_SETTLE_WAIT_MS = 500L
        const val MANUAL_HOLD_MS = 250L
        const val MAX_CONSECUTIVE_FAILURES = 3
        /** Matches the Fast tier angular speed in RoverOperatorCards.kt. */
        const val MAX_MANUAL_ANGULAR_RAD_S = 0.70f
        private const val AUTH_REPLY_TIMEOUT_MS = 1_000L
        private const val STOP_JOIN_MS = 1_000L
    }
}
