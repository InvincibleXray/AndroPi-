package io.github.invinciblexray.andropi.localization

import kotlin.math.abs

/**
 * Finds out how wrong the gyro always is: how much too far it says a turn went ([Correction.scale]) and how fast it turns
 * while nothing does ([Correction.degPerS]). A place known again tells how far the rover has really turned since it was
 * there before.
 *
 * It learns from what the gyro said, not from the corrected heading, so what is learned never chases itself.
 * Only the heading of the measured position changes by it, a few percent at most.
 */
class GyroLearner {
    /** A gyro that turns by t in s seconds says t * (1 + [scale]) + [degPerS] * s. */
    data class Correction(val scale: Double = 0.0, val degPerS: Double = 0.0) {
        fun trueTurn(saidRad: Double, seconds: Double) = (saidRad - Math.toRadians(degPerS) * seconds) / (1 + scale)
    }

    /** What the gyro had added up at one moment. [run]: only within the same one nothing is missing in between. */
    data class Mark(val turnedRad: Double, val seconds: Double, val run: Int)

    /** Taken out of every turn from now on. */
    @Volatile var inUse = Correction()
        private set

    /** What was known before there was any evidence: only what is left of the error is learned on top. */
    private var before = Correction()

    private var turnedRad = 0.0
    private var seconds = 0.0
    private var run = 0
    private var lastNs = 0L
    /** What was marked before [clear] counts no more, also when it is told late. */
    private var firstRun = 0

    // What the least squares add up to; begins with what gyros of phones are like, so little evidence changes little.
    private var ss = 0.0
    private var st = 0.0
    private var tt = 0.0
    private var se = 0.0
    private var te = 0.0

    /** Use what was learned on this or an earlier drive. */
    @Synchronized
    fun use(correction: Correction) {
        inUse = correction.bounded()
        if (tt == 0.0) before = inUse
    }

    @Synchronized fun mark() = Mark(turnedRad, seconds, run)

    /** Every turn from one picture to the next goes through here, null when the gyro does not know it. Gives the true one. */
    @Synchronized
    fun turn(saidRad: Double?, fromNs: Long, toNs: Long): Double? {
        // A picture left out in between: how far the rover turned meanwhile is missing.
        if (fromNs != lastNs) run++
        lastNs = toNs
        val stepSeconds = (toNs - fromNs) / 1e9
        if (saidRad == null || !saidRad.isFinite() || stepSeconds !in 0.0..MAX_STEP_S) {
            run++
            return saidRad
        }
        turnedRad += saidRad
        seconds += stepSeconds
        return inUse.trueTurn(saidRad, stepSeconds)
    }

    /** From [from] to [to] the rover has really turned by [trueRad], give or take whole turns. */
    @Synchronized
    fun known(from: Mark?, to: Mark?, trueRad: Double) {
        if (from == null || to == null || from.run != to.run || from.run < firstRun) return
        val time = to.seconds - from.seconds
        val said = to.turnedRad - from.turnedRad
        // With the correction in use the whole turns are told apart also after a long time.
        val expected = inUse.trueTurn(said, time)
        val turned = expected + Place.wrap(trueRad - expected)
        val error = said - turned
        if (!error.isFinite() || abs(error) > MOST_RAD + MAX_SCALE * abs(turned) + Math.toRadians(MAX_DEG_PER_S) * time) return
        ss = ss * REMEMBERS + turned * turned
        st = st * REMEMBERS + turned * time
        tt = tt * REMEMBERS + time * time
        se = se * REMEMBERS + turned * error
        te = te * REMEMBERS + time * error
    }

    /**
     * The correction the evidence asks for. Null: with what was known before the evidence would be much the same. On rounds that are all
     * alike the two parts cannot be told apart; then the error is shared out as is usual for gyros, which is right for such rounds.
     */
    @Synchronized
    fun learned(): Correction? {
        val known = before
        val drift0 = Math.toRadians(known.degPerS)
        val se = se - known.scale * ss - drift0 * st
        val te = te - known.scale * st - drift0 * tt
        val w = 1 / (KNOWN_RAD * KNOWN_RAD)
        val a = ss * w + 1 / (USUAL_SCALE * USUAL_SCALE)
        val b = st * w
        val d = tt * w + 1 / (USUAL_RAD_PER_S * USUAL_RAD_PER_S)
        val det = a * d - b * b
        if (det <= 0) return null
        val scale = (d * se * w - b * te * w) / det
        val drift = (a * te * w - b * se * w) / det
        if (scale * se * w + drift * te * w < SURE) return null
        return Correction(known.scale + scale, known.degPerS + Math.toDegrees(drift)).bounded()
    }

    @Synchronized
    fun clear() {
        run++
        firstRun = run
        ss = 0.0; st = 0.0; tt = 0.0; se = 0.0; te = 0.0
        before = inUse
    }

    companion object {
        const val MAX_SCALE = 0.04
        const val MAX_DEG_PER_S = 0.1

        fun Correction.bounded() = Correction(
            if (scale.isFinite()) scale.coerceIn(-MAX_SCALE, MAX_SCALE) else 0.0,
            if (degPerS.isFinite()) degPerS.coerceIn(-MAX_DEG_PER_S, MAX_DEG_PER_S) else 0.0,
        )

        /** Longer between two pictures the gyro track has forgotten part of it. */
        private const val MAX_STEP_S = 2.0
        /** How exactly a known place tells the heading; more than measured (0.7 degrees), as many of them span the same way. */
        private val KNOWN_RAD = Math.toRadians(1.5)
        private const val USUAL_SCALE = 0.02
        private val USUAL_RAD_PER_S = Math.toRadians(0.05)
        /** So much better than no correction (chi squared, two values): by chance once in 20 times. */
        private const val SURE = 6.0
        private val MOST_RAD = Math.toRadians(4.0)
        /** Old evidence fades: a gyro changes with its warmth. */
        private const val REMEMBERS = 0.99
    }
}
