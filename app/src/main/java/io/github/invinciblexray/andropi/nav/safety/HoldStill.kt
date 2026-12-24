package io.github.invinciblexray.andropi.nav.safety

import io.github.invinciblexray.andropi.core.model.SafetyLevel
import io.github.invinciblexray.andropi.core.model.SafetyState
import io.github.invinciblexray.andropi.rust.NativeDecide
import io.github.invinciblexray.andropi.rust.Sent

/**
 * Between driving and the E-stop: a short trouble (late rover data, a bump, a covered lens) stops every motion at
 * once, but the goal stays. This decides when the rover may go on. Not when the trouble is gone, but when the
 * rover knows again where it is and what is around it: from new pictures and new rover data, for some time.
 * Trouble that keeps coming back makes that time longer, so that the rover does not jerk along.
 */
class HoldStill {
    private var sinceMs: Long? = null
    private var cause = ""
    private var clearSinceMs: Long? = null
    private var lastTelemetryMs: Long? = null
    private var lastPictureMs = 0L
    private var newTelemetry = 0
    private var newPictures = 0
    private val starts = ArrayDeque<Long>()

    /** How long this stop has lasted, or null when there is none. */
    fun lastsMs(nowMs: Long): Long? = sinceMs?.let { (nowMs - it).coerceAtLeast(0L) }

    /** More than one of these stops lately. */
    val isRepeated: Boolean get() = starts.size > 1

    /**
     * What the rest of the chain is to go by: [safety], or while the rover may not go on yet the same with every
     * motion stopped. [isVerified]: fresh rover data, fresh pictures, position not lost.
     */
    fun next(safety: SafetyState, isVerified: Boolean, pictureMs: Long, nowMs: Long): SafetyState {
        if (safety.isEmergencyStop) {
            sinceMs = null
            return safety
        }
        nextInRust(safety, isVerified, pictureMs, nowMs)?.let { return it }
        if (safety.holdStill) {
            if (sinceMs == null) {
                sinceMs = nowMs
                starts.addLast(nowMs)
            }
            while (starts.isNotEmpty() && nowMs - starts.first() !in 0..REPEATED_WITHIN_MS) starts.removeFirst()
            cause = safety.reasons.lastOrNull().orEmpty()
            clearSinceMs = null
            return safety
        }
        if (sinceMs == null) return safety
        if (!isVerified) clearSinceMs = null
        else {
            val since = clearSinceMs
            if (since == null || nowMs < since) { // the phone's clock may be set back
                clearSinceMs = nowMs
                newTelemetry = 0
                newPictures = 0
            } else {
                if (safety.telemetryTimestampMs != lastTelemetryMs) newTelemetry++
                if (pictureMs != lastPictureMs) newPictures++
                if (nowMs - since >= settleMs() && newTelemetry >= MIN_NEW && newPictures >= MIN_NEW) {
                    sinceMs = null
                    return safety
                }
            }
            lastTelemetryMs = safety.telemetryTimestampMs
            lastPictureMs = pictureMs
        }
        return notYet(safety)
    }

    private fun notYet(safety: SafetyState) = safety.copy(
        level = SafetyLevel.CAUTION, holdStill = true, speedLimitMps = 0f,
        reasons = safety.reasons + "Goes on by itself in a moment, after: $cause",
    )

    /** The same in Rust (`decide.rs`), or null and nothing has changed. */
    private fun nextInRust(safety: SafetyState, isVerified: Boolean, pictureMs: Long, nowMs: Long): SafetyState? {
        if (!NativeDecide.isAvailable) return null
        val sent = Sent().put(safety.holdStill).put(isVerified).maybe(safety.telemetryTimestampMs).put(pictureMs).put(nowMs)
            .maybe(sinceMs).maybe(clearSinceMs).maybe(lastTelemetryMs).put(lastPictureMs).put(newTelemetry).put(newPictures)
        for (s in starts) sent.put(s)
        val got = NativeDecide.ask(NativeDecide.HOLD_STILL, sent, fixed = 10, each = 1) ?: return null
        val what = got.int()
        // Trouble right now is never talked away.
        if (what !in 0..2 || safety.holdStill != (what == 1)) return NativeDecide.notUsed()
        // The gate goes by this one, so the rover is let go only when Kotlin finds the same.
        if (what == 0 && sinceMs != null && !mayGoOn(safety, isVerified, pictureMs, nowMs)) return NativeDecide.notUsed()
        sinceMs = got.longOrNull()
        clearSinceMs = got.longOrNull()
        lastTelemetryMs = got.longOrNull()
        lastPictureMs = got.long()
        newTelemetry = got.int()
        newPictures = got.int()
        starts.clear()
        while (got.left > 0) starts.addLast(got.long())
        if (what == 1) cause = safety.reasons.lastOrNull().orEmpty()
        return if (what == 2) notYet(safety) else safety
    }

    private fun mayGoOn(safety: SafetyState, isVerified: Boolean, pictureMs: Long, nowMs: Long): Boolean {
        val since = clearSinceMs ?: return false
        return isVerified && nowMs - since >= settleMs() &&
            newTelemetry + (if (safety.telemetryTimestampMs != lastTelemetryMs) 1 else 0) >= MIN_NEW &&
            newPictures + (if (pictureMs != lastPictureMs) 1 else 0) >= MIN_NEW
    }

    private fun settleMs(): Long = (SETTLE_MS shl (starts.size - 1).coerceIn(0, 3))

    companion object {
        const val SETTLE_MS = 300L
        const val MIN_NEW = 2
        const val REPEATED_WITHIN_MS = 10_000L
    }
}
