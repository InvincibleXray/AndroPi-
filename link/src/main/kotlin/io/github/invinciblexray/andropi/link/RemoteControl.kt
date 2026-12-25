package io.github.invinciblexray.andropi.link

enum class LinkLossPolicy {
    STOP,
    GO_ON_ALONE,
}

enum class HandOverTarget {
    KEEP_GOAL,
    GO_HOME,
}

sealed class ControlIntent {
    data object Stand : ControlIntent()
    data class Drive(val linear: Double, val angular: Double) : ControlIntent()
    data class EmergencyStop(val stopId: Long) : ControlIntent()
    data object Autonomous : ControlIntent()
    data class HandOverToAutonomous(val target: HandOverTarget) : ControlIntent()
}

data class ControlSnapshot(
    val mode: ControlMode,
    val isStopped: Boolean,
    val stopId: Long,
    val driverId: String?,
    val linkLost: Boolean,
    val intent: ControlIntent,
    val watchVideoBy: Set<String>,
)

/**
 * Pure rover-side remote control state machine.
 *
 * Callers must pass a monotonic clock in milliseconds (`nowMs`). If `nowMs` steps backwards,
 * any active drive is dropped (requiring a `Drive(0, 0)` before moving again) and stored timers
 * are shifted back so timeouts keep running from the new base.
 *
 * Not thread-safe: use from a single thread.
 */
class RemoteControl(
    val linkLossPolicy: LinkLossPolicy = LinkLossPolicy.STOP,
) {
    private data class ActiveDrive(
        val linear: Double,
        val angular: Double,
        val expiresAtMs: Long,
    )

    private var mode: ControlMode = ControlMode.MANUAL
    private var isStopped: Boolean = false
    private var currentStopId: Long = 0L
    private var lastStopSource: String? = null

    private var driverId: String? = null
    private val watchers: MutableSet<String> = mutableSetOf()
    private val watchingVideo: MutableSet<String> = mutableSetOf()

    private var everHadSession: Boolean = false
    private var lastValidMs: Long? = null
    private var linkLost: Boolean = false
    private var lossAtMs: Long? = null
    private var handedOver: Boolean = false
    private var handOverTarget: HandOverTarget? = null
    private var autonomousConfirmedAtLoss: Boolean = false

    private var activeDrive: ActiveDrive? = null
    private var driveRequiresZero: Boolean = true
    private var lastNowMs: Long? = null
    private var lastHasGoal: Boolean = false

    fun onSessionEstablished(remoteId: String, nowMs: Long): Boolean {
        require(isValidRemoteId(remoteId)) { "Invalid remoteId" }
        val now = effectiveNow(nowMs)
        advanceTime(now, allowHandOver = false, canDriveAlone = false, hasGoal = false)

        return if (driverId == null || driverId == remoteId) {
            driverId = remoteId
            watchers.remove(remoteId)
            everHadSession = true
            markDriverAlive(now)
            activeDrive = null
            driveRequiresZero = true
            true
        } else {
            watchers.add(remoteId)
            false
        }
    }

    fun onSessionClosed(remoteId: String, nowMs: Long) {
        val now = effectiveNow(nowMs)
        advanceTime(now, allowHandOver = false, canDriveAlone = false, hasGoal = false)
        watchers.remove(remoteId)
        watchingVideo.remove(remoteId)
        if (remoteId == driverId) {
            driverId = null
            activeDrive = null
            driveRequiresZero = true
        }
    }

    /**
     * Records an emergency stop raised by the rover itself.
     *
     * Call once per stop (on the rising edge when the rover enters emergency stop), because every
     * call assigns a new `stopId`.
     */
    fun onRoverEmergencyStop(nowMs: Long): ControlIntent {
        val now = effectiveNow(nowMs)
        advanceTime(now, allowHandOver = false, canDriveAlone = false, hasGoal = false)
        triggerEmergencyStop(STOP_SOURCE_ROVER)
        return computeIntent(now)
    }

    /**
     * Records an emergency stop clear really applied at the rover itself.
     * Opens in MANUAL/Stand requiring a zero before any Drive, and forgets a lost session so that
     * the old loss cannot stop the rover again.
     */
    fun onRoverCleared(nowMs: Long): ControlIntent {
        val now = effectiveNow(nowMs)
        advanceTime(now, allowHandOver = false, canDriveAlone = false, hasGoal = false)
        isStopped = false
        lastStopSource = null
        activeDrive = null
        driveRequiresZero = true
        handedOver = false
        handOverTarget = null
        autonomousConfirmedAtLoss = false
        mode = ControlMode.MANUAL
        if (linkLost) {
            driverId?.let { watchingVideo.remove(it) }
            driverId = null
            everHadSession = false
            lastValidMs = null
            linkLost = false
            lossAtMs = null
        }
        return computeIntent(now)
    }

    /**
     * Records a mode change made at the rover itself (outside the remote).
     * Has the same state effects as [RemoteMessage.SetMode].
     */
    fun onRoverMode(mode: ControlMode, nowMs: Long): ControlIntent {
        val now = effectiveNow(nowMs)
        advanceTime(now, allowHandOver = false, canDriveAlone = false, hasGoal = false)
        applyMode(mode)
        return computeIntent(now)
    }

    fun onMessage(remoteId: String, message: RemoteMessage, nowMs: Long): ControlIntent {
        val now = effectiveNow(nowMs)
        advanceTime(now, allowHandOver = false, canDriveAlone = false, hasGoal = false)

        if (message is RemoteMessage.Hello || !message.isValid) {
            return computeIntent(now)
        }

        val isDriver = remoteId == driverId
        val isWatcher = remoteId in watchers
        if (!isDriver && !isWatcher) {
            return computeIntent(now)
        }

        if (message is RemoteMessage.EmergencyStop) {
            if (isDriver) {
                markDriverAlive(now)
            }
            triggerEmergencyStop(remoteId)
            return computeIntent(now)
        }

        if (message is RemoteMessage.WatchVideo) {
            if (message.on) watchingVideo.add(remoteId) else watchingVideo.remove(remoteId)
            if (isDriver) {
                markDriverAlive(now)
            }
            return computeIntent(now)
        }

        if (!isDriver) {
            return computeIntent(now)
        }

        markDriverAlive(now)
        when (message) {
            is RemoteMessage.Alive -> Unit
            is RemoteMessage.Drive -> {
                if (!isStopped && mode == ControlMode.MANUAL) {
                    if (message.linear == 0.0 && message.angular == 0.0) {
                        activeDrive = null
                        driveRequiresZero = false
                    } else if (!driveRequiresZero) {
                        activeDrive = ActiveDrive(
                            message.linear,
                            message.angular,
                            saturatingAdd(now, DRIVE_TIMEOUT_MS),
                        )
                    }
                }
            }
            is RemoteMessage.ClearEmergencyStop -> {
                if (isStopped && message.stopId == currentStopId) {
                    isStopped = false
                    lastStopSource = null
                    activeDrive = null
                    driveRequiresZero = true
                    handedOver = false
                    handOverTarget = null
                    autonomousConfirmedAtLoss = false
                    mode = ControlMode.MANUAL
                }
            }
            is RemoteMessage.SetMode -> applyMode(message.mode)
            is RemoteMessage.EmergencyStop,
            is RemoteMessage.WatchVideo,
            is RemoteMessage.Hello -> Unit
        }

        return computeIntent(now)
    }

    fun tick(nowMs: Long, canDriveAlone: Boolean = false, hasGoal: Boolean = false): ControlIntent {
        val now = effectiveNow(nowMs)
        lastHasGoal = hasGoal
        advanceTime(now, allowHandOver = true, canDriveAlone = canDriveAlone, hasGoal = hasGoal)
        return computeIntent(now)
    }

    fun snapshot(nowMs: Long): ControlSnapshot {
        val now = effectiveNow(nowMs)
        advanceTime(now, allowHandOver = false, canDriveAlone = false, hasGoal = false)
        return ControlSnapshot(
            mode = mode,
            isStopped = isStopped,
            stopId = currentStopId,
            driverId = driverId,
            linkLost = linkLost,
            intent = computeIntent(now),
            watchVideoBy = watchingVideo.toSet(),
        )
    }

    fun status(
        nowMs: Long,
        battery: Int? = null,
        speed: Double = 0.0,
        text: String = "",
        hasGoal: Boolean = lastHasGoal,
    ): RoverMessage.Status {
        val now = effectiveNow(nowMs)
        advanceTime(now, allowHandOver = false, canDriveAlone = false, hasGoal = false)
        return RoverMessage.Status(
            mode = mode,
            isStopped = isStopped,
            stopId = currentStopId,
            battery = battery,
            speed = speed,
            text = text,
            hasGoal = hasGoal,
        )
    }

    private fun effectiveNow(nowMs: Long): Long {
        val prev = lastNowMs
        if (prev == null || nowMs >= prev) {
            lastNowMs = nowMs
            return nowMs
        }
        // Clock stepped backwards: drop active drive (zero required again) and shift timer base.
        activeDrive = null
        driveRequiresZero = true
        lastValidMs = lastValidMs?.let { shiftTimestampBack(it, prev, nowMs) }
        lossAtMs = lossAtMs?.let { shiftTimestampBack(it, prev, nowMs) }
        lastNowMs = nowMs
        return nowMs
    }

    private fun markDriverAlive(nowMs: Long) {
        lastValidMs = nowMs
        linkLost = false
        lossAtMs = null
        handedOver = false
        autonomousConfirmedAtLoss = false
    }

    private fun applyMode(target: ControlMode) {
        when (target) {
            ControlMode.MANUAL -> {
                mode = ControlMode.MANUAL
                handedOver = false
                handOverTarget = null
                autonomousConfirmedAtLoss = false
                activeDrive = null
                driveRequiresZero = true
            }
            ControlMode.AUTONOMOUS -> {
                if (!isStopped) {
                    mode = ControlMode.AUTONOMOUS
                    handedOver = false
                    handOverTarget = null
                    autonomousConfirmedAtLoss = false
                    activeDrive = null
                    driveRequiresZero = true
                }
            }
        }
    }

    private fun triggerEmergencyStop(source: String) {
        // Keep the same stopId when the same remote retries before receiving Status(stopped).
        val shouldAssignNewId = !isStopped || source == STOP_SOURCE_ROVER || source != lastStopSource
        if (shouldAssignNewId) {
            currentStopId += 1L
        }
        isStopped = true
        lastStopSource = source
        activeDrive = null
        driveRequiresZero = true
        handedOver = false
        handOverTarget = null
        autonomousConfirmedAtLoss = false
        mode = ControlMode.MANUAL
    }

    private fun advanceTime(
        nowMs: Long,
        allowHandOver: Boolean,
        canDriveAlone: Boolean,
        hasGoal: Boolean,
    ) {
        val drive = activeDrive
        if (drive != null && nowMs >= drive.expiresAtMs) {
            activeDrive = null
        }

        if (!everHadSession) return
        val lastValid = lastValidMs ?: return
        if (saturatingSub(nowMs, lastValid) < LINK_LOSS_MS) return

        if (!linkLost) {
            linkLost = true
            lossAtMs = saturatingAdd(lastValid, LINK_LOSS_MS)
            activeDrive = null
            driveRequiresZero = true
        }

        if (isStopped) return

        if (linkLossPolicy == LinkLossPolicy.STOP) {
            triggerEmergencyStop(STOP_SOURCE_LINK_LOSS)
            return
        }

        if (handedOver) {
            if (allowHandOver) {
                autonomousConfirmedAtLoss = canDriveAlone
            }
            return
        }

        val lostSince = saturatingSub(nowMs, lossAtMs ?: saturatingAdd(lastValid, LINK_LOSS_MS))
        // Check max wait before canDriveAlone so a late recovery never triggers a surprise hand-over.
        if (lostSince > HANDOVER_MAX_WAIT_MS) {
            triggerEmergencyStop(STOP_SOURCE_LINK_LOSS)
            return
        }

        // Only tick carries live canDriveAlone; other calls may only stand or stop.
        if (!allowHandOver) return

        if (mode == ControlMode.AUTONOMOUS) {
            if (canDriveAlone) {
                handedOver = true
                autonomousConfirmedAtLoss = true
            }
            return
        }

        if (lostSince >= HANDOVER_DELAY_MS && canDriveAlone) {
            mode = ControlMode.AUTONOMOUS
            handedOver = true
            handOverTarget = if (hasGoal) HandOverTarget.KEEP_GOAL else HandOverTarget.GO_HOME
            autonomousConfirmedAtLoss = true
            activeDrive = null
            driveRequiresZero = true
        }
    }

    private fun computeIntent(nowMs: Long): ControlIntent {
        if (isStopped) return ControlIntent.EmergencyStop(currentStopId)
        if (mode == ControlMode.AUTONOMOUS) {
            if (linkLost && !autonomousConfirmedAtLoss) return ControlIntent.Stand
            val target = handOverTarget
            return if (target != null) {
                ControlIntent.HandOverToAutonomous(target)
            } else {
                ControlIntent.Autonomous
            }
        }
        if (linkLost) return ControlIntent.Stand
        val drive = activeDrive ?: return ControlIntent.Stand
        if (nowMs >= drive.expiresAtMs) {
            activeDrive = null
            return ControlIntent.Stand
        }
        return ControlIntent.Drive(drive.linear, drive.angular)
    }

    companion object {
        const val DRIVE_TIMEOUT_MS = 600L
        const val LINK_LOSS_MS = 1_000L
        const val HANDOVER_DELAY_MS = 3_000L
        const val HANDOVER_MAX_WAIT_MS = 10_000L

        private const val STOP_SOURCE_ROVER = "rover"
        private const val STOP_SOURCE_LINK_LOSS = "link_loss"
    }
}

internal fun shiftTimestampBack(timestamp: Long, prevNowMs: Long, nowMs: Long): Long {
    val age = saturatingSub(prevNowMs, timestamp)
    return saturatingSub(nowMs, age)
}

internal fun saturatingSub(a: Long, b: Long): Long {
    val diff = a - b
    return if (((a xor b) and (a xor diff)) < 0L) {
        if (a < 0L) Long.MIN_VALUE else Long.MAX_VALUE
    } else {
        diff
    }
}

internal fun saturatingAdd(a: Long, b: Long): Long {
    val sum = a + b
    return if (((a xor sum) and (b xor sum)) < 0L) {
        if (a < 0L) Long.MIN_VALUE else Long.MAX_VALUE
    } else {
        sum
    }
}
