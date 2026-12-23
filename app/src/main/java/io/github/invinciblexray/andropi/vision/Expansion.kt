package io.github.invinciblexray.andropi.vision

import io.github.invinciblexray.andropi.core.model.CameraFrame
import kotlin.math.max
import kotlin.math.min
import kotlin.math.sqrt

/**
 * How much a followed point moved away from where the rover drives to, for its distance: distance = step / expansion.
 *
 * On a straight edge nobody can see how far it moved along itself, and the steps of a slightly sloping one even run
 * along it faster than anything in the picture. Taken as it is, that made the upper edge of a wall 2.5 m away a thing
 * at 0.5 m, and closed goals with nothing on them. So every direction counts here as much as the picture changes in it:
 * a corner counts whole, an edge only across.
 *
 * Measured over 23 recorded drives in 11 rooms: remembered points more than 12 cm off any thing 2920 -> 1268, false
 * places 47 -> 24, right ones 526 -> 508, and all 55 things that were known before still are.
 */
object Expansion {
    /** So much less sure than across the edge, and it is no measurement: the edge runs the way the point should move. */
    private const val MOST_UNSURE = 4.0
    private const val TRACE = 1e-6

    /**
     * Expansion per picture, or null when it cannot be told. [awayX], [awayY]: from the point the rover drives to;
     * [moveX], [moveY]: how far it moved, without the turn. [radius]: of the patch that was followed.
     */
    fun of(frame: CameraFrame, x: Float, y: Float, awayX: Float, awayY: Float, moveX: Float, moveY: Float, radius: Int): Double? {
        val light = frame.yBuffer ?: return null
        fun at(col: Int, row: Int) = light.get(row * frame.yRowStride + col * frame.yPixelStride).toInt() and 0xFF
        // A trace of change everywhere: across a perfectly straight edge the answer is still known.
        var xx = TRACE
        var xy = 0.0
        var yy = TRACE
        for (row in max(1, y.toInt() - radius)..min(frame.height - 2, y.toInt() + radius)) {
            for (col in max(1, x.toInt() - radius)..min(frame.width - 2, x.toInt() + radius)) {
                val gx = (at(col + 1, row) - at(col - 1, row)) / 2.0
                val gy = (at(col, row + 1) - at(col, row - 1)) / 2.0
                xx += gx * gx
                xy += gx * gy
                yy += gy * gy
            }
        }
        if (xx + yy <= 2 * TRACE) return null
        val known = awayX * awayX * xx + 2 * awayX * awayY * xy + awayY * awayY * yy
        val best = (xx + yy) / 2 + sqrt((xx - yy) * (xx - yy) / 4 + xy * xy)
        if (known * MOST_UNSURE < best * (awayX * awayX + awayY * awayY)) return null
        return ((awayX * xx + awayY * xy) * moveX + (awayX * xy + awayY * yy) * moveY) / known
    }
}
