package io.github.invinciblexray.andropi.nav.control

import io.github.invinciblexray.andropi.localization.LocalPose
import kotlin.math.hypot

/**
 * A standing camera measures no distance, so the first centimetres are driven on an allowance. When that
 * is not followed by a picture that measured the way as free, something may stand right in front of the
 * lens, and the same allowance again and again would push the rover against it. After [MAX_STARTS] such
 * starts in one direction the way counts as closed there until the rover has moved.
 */
class BlindStarts {
    private class Tried(val yawDeg: Float, var starts: Int)

    private val tried = ArrayList<Tried>()
    private var placeX = 0f
    private var placeY = 0f
    private var wasDriving = false

    fun reset() {
        tried.clear()
        wasDriving = false
    }

    /** True when the allowance is used up in the direction the rover faces. */
    fun isUsedUp(pose: LocalPose): Boolean {
        if (hypot(pose.xM - placeX, pose.yM - placeY) > SAME_PLACE_M) {
            tried.clear()
            placeX = pose.xM
            placeY = pose.yM
        }
        return tried.any { isSame(it, pose) && it.starts >= MAX_STARTS }
    }

    /**
     * Tells what the rover does now.
     * @param isAllowance the picture was taken standing still; @param isMeasuredFree it measured the way as free.
     */
    fun note(pose: LocalPose, drivesForward: Boolean, isAllowance: Boolean, isMeasuredFree: Boolean) {
        if (isMeasuredFree) tried.removeAll { isSame(it, pose) }
        if (drivesForward && !wasDriving && isAllowance) {
            (tried.firstOrNull { isSame(it, pose) } ?: Tried(pose.yawDeg, 0).also(tried::add)).starts++
        }
        wasDriving = drivesForward
    }

    private fun isSame(t: Tried, pose: LocalPose) =
        kotlin.math.abs(Math.IEEEremainder((t.yawDeg - pose.yawDeg).toDouble(), 360.0)) <= SAME_HEADING_DEG

    companion object {
        const val MAX_STARTS = 2
        private const val SAME_PLACE_M = 0.08f
        private const val SAME_HEADING_DEG = 15.0
    }
}
