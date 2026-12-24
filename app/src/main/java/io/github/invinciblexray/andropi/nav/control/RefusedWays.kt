package io.github.invinciblexray.andropi.nav.control

import io.github.invinciblexray.andropi.localization.LocalPose
import io.github.invinciblexray.andropi.rust.NativeDecide
import io.github.invinciblexray.andropi.rust.Sent
import kotlin.math.abs
import kotlin.math.hypot

/**
 * The safety gate may refuse to drive the way the navigator wants. Asking again and again for the same would
 * leave the rover standing for ever (measured: 55 s in an open corridor, because of one point in the map that was
 * not there). After [PATIENCE_MS] of refusals the way counts as closed in that direction, so that the rover
 * turns to look and to choose another one. The gate itself stays as strict as it is.
 */
class RefusedWays {
    private class Closed(val yawDeg: Float, val untilMs: Long)

    private val closed = ArrayList<Closed>()
    private var placeX = 0f
    private var placeY = 0f
    private var sinceMs: Long? = null
    private var sinceYawDeg = 0f

    @Synchronized
    fun reset() {
        closed.clear()
        sinceMs = null
    }

    @Synchronized
    fun isClosed(pose: LocalPose, nowMs: Long): Boolean {
        inRust(NativeDecide.REFUSED_IS_CLOSED, pose, isRefused = false, nowMs = nowMs)?.let { return it }
        if (hypot(pose.xM - placeX, pose.yM - placeY) > SAME_PLACE_M) {
            reset()
            placeX = pose.xM
            placeY = pose.yM
        }
        // For a while only: a look from the side may have shown that nothing is there.
        closed.removeAll { nowMs !in it.untilMs - CLOSED_MS..it.untilMs }
        return closed.any { differenceDeg(it.yawDeg, pose.yawDeg) <= SAME_HEADING_DEG }
    }

    /** It only goes back to have room for turning: that is no new place, and the way stays closed. */
    @Synchronized
    fun wentBack(pose: LocalPose) {
        placeX = pose.xM
        placeY = pose.yM
    }

    /** What became of this tick's command. */
    @Synchronized
    fun note(pose: LocalPose, isRefused: Boolean, nowMs: Long) {
        if (inRust(NativeDecide.REFUSED_NOTE, pose, isRefused, nowMs) != null) return
        val since = sinceMs
        when {
            !isRefused -> sinceMs = null
            since == null || nowMs < since || differenceDeg(sinceYawDeg, pose.yawDeg) > TURNING_DEG -> {
                sinceMs = nowMs
                sinceYawDeg = pose.yawDeg
            }
            nowMs - since >= PATIENCE_MS -> {
                closed.add(Closed(pose.yawDeg, nowMs + CLOSED_MS))
                sinceMs = null
            }
        }
    }

    /** Either of the two in Rust (`decide.rs`): whether the way is closed. Null and nothing has changed when it was not done. */
    private fun inRust(what: Int, pose: LocalPose, isRefused: Boolean, nowMs: Long): Boolean? {
        if (!NativeDecide.isAvailable) return null
        val sent = Sent().put(pose.xM).put(pose.yM).put(pose.yawDeg).put(nowMs).put(isRefused)
            .put(placeX).put(placeY).maybe(sinceMs).put(sinceYawDeg)
        for (c in closed) sent.put(c.yawDeg).put(c.untilMs)
        val got = NativeDecide.ask(what, sent, fixed = 6, each = 2) ?: return null
        val isClosed = got.flag()
        placeX = got.float()
        placeY = got.float()
        sinceMs = got.longOrNull()
        sinceYawDeg = got.float()
        closed.clear()
        while (got.left > 0) closed.add(Closed(got.float(), got.long()))
        return isClosed
    }

    private fun differenceDeg(a: Float, b: Float) = abs(Math.IEEEremainder((a - b).toDouble(), 360.0))

    companion object {
        const val PATIENCE_MS = 1_000L
        const val CLOSED_MS = 8_000L
        private const val SAME_PLACE_M = 0.08f
        private const val SAME_HEADING_DEG = 15.0
        private const val TURNING_DEG = 5.0
    }
}
