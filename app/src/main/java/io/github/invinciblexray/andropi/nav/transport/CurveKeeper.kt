package io.github.invinciblexray.andropi.nav.transport

import kotlin.math.abs
import kotlin.math.sign

/**
 * Makes the rover drive the gentle curve that was asked for. No motor turns slowly: the firmware lifts every small
 * duty to the one that starts the motors, so the inner wheel of a slow curve ran as fast as the outer one and the
 * rover went nearly straight on, while the planner and the safety gate had looked at the curve (recorded:
 * 0.83 rad/s asked, 0.08 turned). Here the slower wheel gets what turns it and the other one the difference on
 * top. What the motors still make of it is seen by the gyro: the turn that is owed is added bit by bit.
 *
 * Standing one wheel for a moment gives the right curve as well, but it turns with 50 degrees a second, and the
 * camera sees no way above 25: the rover stopped twice as often (measured).
 */
internal class CurveKeeper {
    private var atMs: Long? = null
    private var headingDeg = 0f
    private var askedRadS = 0f
    private var wentMps = 0f
    /** Turn still owed, left positive. */
    private var owedDeg = 0.0

    fun reset() {
        atMs = null
        owedDeg = 0.0
    }

    /**
     * Speeds of the left and right wheel. [headingDeg] is where the rover points now, or null when nobody knows.
     * [centreMps] is the speed for going straight, [leastMps] what a wheel needs to turn at all.
     */
    fun wheels(centreMps: Float, angularRadS: Float, headingDeg: Float?, nowMs: Long, trackM: Float, leastMps: Float): Pair<Float, Float> {
        note(centreMps, angularRadS, headingDeg, nowMs)
        val difference = (angularRadS + (owedDeg * RAD_S_PER_DEG).toFloat()).coerceIn(-MOST_RAD_S, MOST_RAD_S) * trackM
        if (difference == 0f) return centreMps to centreMps
        val centre = sign(centreMps) * maxOf(abs(centreMps), leastMps + abs(difference) / 2)
        return centre - difference / 2 to centre + difference / 2
    }

    private fun note(linearMps: Float, angularRadS: Float, headingDeg: Float?, nowMs: Long) {
        if (headingDeg == null || !headingDeg.isFinite()) return reset()
        val sinceMs = atMs?.let { nowMs - it }
        val turnedDeg = Math.IEEEremainder((headingDeg - this.headingDeg).toDouble(), 360.0)
        // Nor from a curve to straight on: who steers has seen the heading, and beside a thing straight on is meant.
        val isOtherWay = angularRadS * askedRadS < 0f || linearMps * wentMps < 0f || abs(angularRadS) <= STRAIGHT_RAD_S && abs(askedRadS) > STRAIGHT_RAD_S
        // After a pause, or when a place it knows again has moved the pose, there is nothing to make up for.
        owedDeg = if (sinceMs == null || isOtherWay || sinceMs !in 0..MAX_GAP_MS || abs(turnedDeg) > MAX_TURNED_DEG) 0.0
        else (owedDeg + Math.toDegrees(askedRadS * sinceMs / 1000.0) - turnedDeg).coerceIn(-MAX_OWED_DEG, MAX_OWED_DEG)
        atMs = nowMs
        this.headingDeg = headingDeg
        askedRadS = angularRadS
        wentMps = linearMps
    }

    companion object {
        /** Sharper curves are driven with one wheel standing, see SteerInSteps. */
        const val GENTLE_RAD_S = 0.5f
        /** What a wheel that slips or is held owes is not made up for later in one swing. */
        private const val MAX_OWED_DEG = 6.0
        /** The heading and the motors are each some 0.1 s late: with much more the rover would weave. */
        private const val RAD_S_PER_DEG = 0.05
        private const val MOST_RAD_S = 0.6f
        /** Up to here the safety gate looks at the command as going straight on. */
        private const val STRAIGHT_RAD_S = 0.1f
        private const val MAX_GAP_MS = 400L
        private const val MAX_TURNED_DEG = 40.0
    }
}
