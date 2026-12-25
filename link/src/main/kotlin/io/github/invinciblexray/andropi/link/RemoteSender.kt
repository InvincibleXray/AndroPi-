package io.github.invinciblexray.andropi.link

/**
 * Pure remote-side sender state machine for E-STOP repeats, held Drive repeats,
 * release zeros, and Alive keepalives.
 *
 * Callers must pass a monotonic clock in milliseconds (`nowMs`). If `nowMs` steps backwards,
 * any held drive is dropped (requiring [releaseDrive] before [holdDrive] sends again) and
 * stored timers are shifted back so intervals keep running from the new base.
 *
 * Not thread-safe: use from a single thread.
 */
class RemoteSender {
    private data class HeldDrive(val linear: Double, val angular: Double)

    var isEstopPending: Boolean = false
        private set

    private var heldDrive: HeldDrive? = null
    private var requiresRelease: Boolean = false
    private var lastClearedStopId: Long = 0L
    private var lastEstopSentMs: Long? = null
    private var lastDriveSentMs: Long? = null
    private var lastAliveSentMs: Long? = null
    private var lastNowMs: Long? = null

    fun pressEmergencyStop(nowMs: Long): List<RemoteMessage> {
        val now = effectiveNow(nowMs)
        isEstopPending = true
        heldDrive = null
        requiresRelease = true
        lastEstopSentMs = now
        return listOf(RemoteMessage.EmergencyStop)
    }

    fun clearEmergencyStop(stopId: Long, nowMs: Long): List<RemoteMessage> {
        effectiveNow(nowMs)
        val clear = RemoteMessage.ClearEmergencyStop(stopId)
        if (!clear.isValid || isEstopPending) return emptyList()
        if (stopId > lastClearedStopId) {
            lastClearedStopId = stopId
        }
        heldDrive = null
        requiresRelease = true
        return listOf(clear)
    }

    fun onStatus(status: RoverMessage.Status) {
        if (!status.isValid) return
        if (status.isStopped && status.stopId > lastClearedStopId) {
            isEstopPending = false
        }
    }

    fun onDisconnected() {
        heldDrive = null
        requiresRelease = true
        // The clear may never have arrived: the same stop then still counts, and no old Status can come any more.
        lastClearedStopId = 0L
    }

    fun holdDrive(linear: Double, angular: Double, nowMs: Long): List<RemoteMessage> {
        val now = effectiveNow(nowMs)
        val drive = RemoteMessage.Drive(linear, angular)
        if (!drive.isValid || isEstopPending || requiresRelease) return emptyList()
        if (linear == 0.0 && angular == 0.0) {
            return releaseDrive(now)
        }
        val isNewPress = heldDrive == null
        heldDrive = HeldDrive(linear, angular)
        lastDriveSentMs = now
        return if (isNewPress) {
            listOf(RemoteMessage.Drive(0.0, 0.0), drive)
        } else {
            listOf(drive)
        }
    }

    fun releaseDrive(nowMs: Long): List<RemoteMessage> {
        effectiveNow(nowMs)
        heldDrive = null
        requiresRelease = false
        return List(RELEASE_ZERO_COUNT) { RemoteMessage.Drive(0.0, 0.0) }
    }

    fun tick(nowMs: Long): List<RemoteMessage> {
        val now = effectiveNow(nowMs)
        val out = mutableListOf<RemoteMessage>()

        if (isEstopPending) {
            val last = lastEstopSentMs
            if (last == null || saturatingSub(now, last) >= ESTOP_REPEAT_MS) {
                out.add(RemoteMessage.EmergencyStop)
                lastEstopSentMs = now
            }
        } else {
            val drive = heldDrive
            if (drive != null) {
                val last = lastDriveSentMs
                if (last == null || saturatingSub(now, last) >= DRIVE_REPEAT_MS) {
                    out.add(RemoteMessage.Drive(drive.linear, drive.angular))
                    lastDriveSentMs = now
                }
            }
        }

        val lastAlive = lastAliveSentMs
        if (lastAlive == null || saturatingSub(now, lastAlive) >= ALIVE_INTERVAL_MS) {
            out.add(RemoteMessage.Alive)
            lastAliveSentMs = now
        }

        return out
    }

    private fun effectiveNow(nowMs: Long): Long {
        val prev = lastNowMs
        if (prev == null || nowMs >= prev) {
            lastNowMs = nowMs
            return nowMs
        }
        // Clock stepped backwards: drop held drive (must release first) and shift timer base.
        heldDrive = null
        requiresRelease = true
        lastEstopSentMs = lastEstopSentMs?.let { shiftTimestampBack(it, prev, nowMs) }
        lastDriveSentMs = lastDriveSentMs?.let { shiftTimestampBack(it, prev, nowMs) }
        lastAliveSentMs = lastAliveSentMs?.let { shiftTimestampBack(it, prev, nowMs) }
        lastNowMs = nowMs
        return nowMs
    }

    companion object {
        const val ESTOP_REPEAT_MS = 100L
        const val DRIVE_REPEAT_MS = 100L
        const val ALIVE_INTERVAL_MS = 250L
        const val RELEASE_ZERO_COUNT = 3
    }
}
