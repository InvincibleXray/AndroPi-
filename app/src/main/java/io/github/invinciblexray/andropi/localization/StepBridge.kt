package io.github.invinciblexray.andropi.localization

import kotlin.math.sign

/**
 * The way driven during short gaps in the measuring.
 *
 * In some pictures the floor gives no step, and at the start of a drive steps too small to be told from noise are not
 * counted. Taken as "did not move" they made every drive come out short. A gap is filled in only afterwards, when the
 * next step is measured, and only with what was measured on both sides of it: a command never counts, and a gap that
 * is too long or in which the direction changed stays unknown.
 */
class StepBridge {
    private var speedBefore: Float? = null
    private var gapSec = 0f
    private val small = ArrayDeque<Pair<Float, Float>>()

    /** The floor gave no step in this picture. */
    fun notMeasured(dtSec: Float) {
        gapSec += dtSec
    }

    /** Seen standing still; [stepM] is what the floor said all the same, too small to count by itself. */
    fun standing(stepM: Float, dtSec: Float) {
        speedBefore = 0f
        gapSec = 0f
        small.addLast(stepM to dtSec)
        var sec = 0f
        for (s in small) sec += s.second
        while (sec > LONGEST_SEC) sec -= small.removeFirst().second
    }

    /** A step was measured. Returns the way that has to be added for the gap before it. */
    fun measured(stepM: Float, dtSec: Float): Float {
        val speed = stepM / dtSec
        val before = speedBefore
        var missed = 0f
        if (before != null && gapSec > 0f && gapSec <= LONGEST_SEC && before * speed >= 0f) missed += (before + speed) / 2f * gapSec
        var setOff = 0f
        for (s in small) setOff += s.first
        if (setOff.sign == stepM.sign) missed += setOff
        speedBefore = speed
        gapSec = 0f
        small.clear()
        return missed
    }

    fun reset() {
        speedBefore = null
        gapSec = 0f
        small.clear()
    }

    private companion object {
        const val LONGEST_SEC = 0.4f
    }
}
