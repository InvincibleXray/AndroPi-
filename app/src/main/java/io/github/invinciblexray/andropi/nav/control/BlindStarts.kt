package io.github.invinciblexray.andropi.nav.control

import io.github.invinciblexray.andropi.localization.LocalPose
import kotlin.math.hypot

/**
 * A standing camera measures no distance, so the first centimetres are driven on an allowance. When that
 * is not followed by a picture that measured the way as free, something may stand right in front of the
 * lens, and the same allowance again and again would push the rover against it. After [MAX_STARTS] such
 * starts in one direction the way counts as closed there until the rover has moved.
 *
 * Motors that start with a jerk use both up without telling anything about the way, and a rover that may not start
 * never moves. So where the map knows the floor right ahead as seen free, it gets [MORE_STARTS] more, one by one
 * after a pause of [PAUSE_MS].
 */
class BlindStarts {
    private class Tried(val yawDeg: Float, var starts: Int, var lastMs: Long = 0L) {
        /** When it last drove in this direction; null once it stopped or left it. */
        var drivingAtMs: Long? = null
    }

    private val tried = ArrayList<Tried>()
    private var placeX = 0f
    private var placeY = 0f
    private var drivingAtMs: Long? = null

    fun reset() {
        tried.clear()
        drivingAtMs = null
    }

    /** True when the allowance is used up in the direction the rover faces. [isFloorSeen]: the floor under its next centimetres is in the map as free. */
    fun isUsedUp(pose: LocalPose, isFloorSeen: Boolean = false, nowMs: Long = 0L): Boolean {
        if (hypot(pose.xM - placeX, pose.yM - placeY) > SAME_PLACE_M) {
            tried.clear()
            placeX = pose.xM
            placeY = pose.yM
        }
        val most = MAX_STARTS + MORE_STARTS
        return tried.any {
            // Once let go it goes on, not only for one tick.
            val isLetGo = isFloorSeen && if (isRecent(it.drivingAtMs, nowMs)) it.starts <= most else it.starts < most && nowMs - it.lastMs !in 0 until PAUSE_MS
            isSame(it, pose) && it.starts >= MAX_STARTS && !isLetGo
        }
    }

    /**
     * Tells what the rover does now.
     * @param isAllowance the picture was taken standing still; @param isMeasuredFree it measured the way as free.
     */
    fun note(pose: LocalPose, drivesForward: Boolean, isAllowance: Boolean, isMeasuredFree: Boolean, nowMs: Long = 0L) {
        if (isMeasuredFree) tried.removeAll { isSame(it, pose) }
        if (drivesForward && isAllowance && !isRecent(drivingAtMs, nowMs) && tried.none { isSame(it, pose) }) tried.add(Tried(pose.yawDeg, 0))
        for (t in tried) {
            if (!drivesForward || !isSame(t, pose)) {
                t.drivingAtMs = null
                continue
            }
            // Coming in a curve from another direction is a start in this one.
            if (isAllowance && !isRecent(t.drivingAtMs, nowMs)) t.starts++
            t.lastMs = nowMs
            t.drivingAtMs = nowMs
        }
        drivingAtMs = if (drivesForward) nowMs else null
    }

    /** Nothing is noted while it is held still, so an old forward command is no driving on. */
    private fun isRecent(drivingAtMs: Long?, nowMs: Long) = drivingAtMs?.let { nowMs - it in 0..DRIVING_GAP_MS } == true

    private fun isSame(t: Tried, pose: LocalPose) =
        kotlin.math.abs(Math.IEEEremainder((t.yawDeg - pose.yawDeg).toDouble(), 360.0)) <= SAME_HEADING_DEG

    companion object {
        const val MAX_STARTS = 2
        const val MORE_STARTS = 3
        const val PAUSE_MS = 3_000L
        private const val DRIVING_GAP_MS = 300L
        private const val SAME_PLACE_M = 0.08f
        private const val SAME_HEADING_DEG = 15.0
    }
}
