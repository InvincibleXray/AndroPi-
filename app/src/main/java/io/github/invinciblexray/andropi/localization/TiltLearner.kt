package io.github.invinciblexray.andropi.localization

import io.github.invinciblexray.andropi.rust.NativeBrain
import kotlin.math.abs
import kotlin.math.atan
import kotlin.math.sqrt
import kotlin.math.tan

/**
 * Finds out how far off the assumed tilt of the camera is, from the floor alone. All floor points make
 * the same step when the rover drives. With a wrong tilt the far ones seem to make another step than
 * the near ones: a point seen at the assumed angle a below the horizon, really at a + e, seems to move
 * s * (sin(a + e) / sin(a))^2 = s * (cos(e) + sin(e) / tan(a))^2. So the square root of the step is a
 * straight line over 1 / tan(a), and tan(e) is its slope divided by its value at zero.
 *
 * While the phone rocks, one picture pair can hardly tell rocking from a wrong tilt. But rocking goes
 * one way as often as the other, and what a wrong tilt does grows with the step, so many pairs
 * together do tell ([addRocking]).
 *
 * It only measures. Whoever uses the result does so between two drives, never during one: a map
 * drawn with two different tilts would not fit together.
 */
class TiltLearner {
    private val errorsDeg = ArrayDeque<Float>()
    private val rocking = ArrayDeque<RockingPair>()

    private class RockingPair(val stepM: Double, val tiltStepM: Double, val gain: Double)

    /** One floor point: how steeply it was seen from above (rad), and the step it seemed to make (m). */
    class FloorStep(val declinationRad: Double, val stepM: Double)

    /** The floor points of one picture pair that agreed on a forward step. */
    @Synchronized
    fun add(points: List<FloorStep>) {
        if (points.size < MIN_POINTS) return
        val error = errorDeg(points) ?: return
        errorsDeg.addLast(error)
        if (errorsDeg.size > MAX_PICTURES) errorsDeg.removeFirst()
    }

    /** A picture pair of a rocking phone: [tiltStepM] is step times wrong tilt (rad), of which only the share [gain] shows. */
    @Synchronized
    fun addRocking(stepM: Float, tiltStepM: Float, gain: Float) {
        if (abs(stepM) < MIN_STEP_M || !tiltStepM.isFinite() || !gain.isFinite()) return
        rocking.addLast(RockingPair(stepM.toDouble(), tiltStepM.toDouble(), gain.toDouble()))
        if (rocking.size > MAX_PICTURES) rocking.removeFirst()
    }

    /**
     * How many degrees further down the camera really looks than assumed; null while there are too few
     * pictures or they do not agree.
     */
    @get:Synchronized
    val tiltErrorDeg: Float?
        get() = calmErrorDeg() ?: rockingErrorDeg()

    /** Smaller errors than this are not worth a correction, the measurement itself is off by as much. */
    @get:Synchronized
    val noticeableDeg: Float
        get() = if (calmErrorDeg() != null) NOTICEABLE_DEG else NOTICEABLE_ROCKING_DEG

    private fun rockingErrorDeg(): Float? {
        if (rocking.size < MIN_ROCKING_PICTURES) return null
        val known = rocking.sumOf { it.stepM * it.stepM * it.gain }
        if (known <= 0) return null
        val error = rocking.sumOf { it.stepM * it.tiltStepM } / known
        // From how far the single pictures are off, not from how far they ought to be.
        val off = rocking.sumOf { p -> (p.stepM * (p.tiltStepM - p.stepM * p.gain * error)).let { it * it } }
        val uncertain = Math.toDegrees(sqrt(off) / known)
        val deg = Math.toDegrees(error).toFloat()
        return deg.takeIf { uncertain <= MAX_UNCERTAIN_DEG && abs(it) < MAX_ERROR_DEG }
    }

    private fun calmErrorDeg(): Float? {
        if (errorsDeg.size < MIN_PICTURES) return null
        val sorted = errorsDeg.sorted()
        val middle = sorted[sorted.size / 2]
        // Half of the pictures lie between the quarters; the median is far steadier than one picture.
        val spread = (sorted[sorted.size * 3 / 4] - sorted[sorted.size / 4]) / 2f
        val uncertain = 2f * spread / sqrt(sorted.size.toFloat())
        return middle.takeIf { uncertain <= MAX_UNCERTAIN_DEG }
    }

    @Synchronized
    fun clear() {
        errorsDeg.clear()
        rocking.clear()
    }

    companion object {
        const val MIN_POINTS = 8
        const val MIN_PICTURES = 40
        const val MIN_ROCKING_PICTURES = 60
        private const val MAX_PICTURES = 400
        const val MAX_UNCERTAIN_DEG = 0.5f
        const val NOTICEABLE_DEG = 0.4f
        /** Simulated drives with a rocking phone and the right tilt gave up to 0.9 degrees, those 2 degrees off 1.4 to 1.9. */
        const val NOTICEABLE_ROCKING_DEG = 1.1f
        /** Floor seen under much the same angle says nothing about the tilt. */
        private const val MIN_SPAN = 0.8
        private const val MIN_STEP_M = 0.006
        private const val MAX_ERROR_DEG = 10f

        fun errorDeg(points: List<FloorStep>): Float? {
            NativeBrain.tiltError(DoubleArray(points.size * 2) { i -> points[i / 2].let { if (i % 2 == 0) it.declinationRad else it.stepM } })?.let { r ->
                return r.firstOrNull()?.let { rad -> Math.toDegrees(rad).toFloat().takeIf { abs(it) < MAX_ERROR_DEG } }
            }
            val x = points.map { 1.0 / tan(it.declinationRad) }
            val order = x.indices.sortedBy { x[it] }
            val third = points.size / 3
            fun middle(of: List<Double>) = of.sorted().let { it[it.size / 2] }
            // Near third against far third: single wrong points do not pull it as they pull a fitted line.
            val near = order.take(third)
            val far = order.takeLast(third)
            val nearX = middle(near.map { x[it] })
            val farX = middle(far.map { x[it] })
            if (farX - nearX < MIN_SPAN) return null
            val nearStep = middle(near.map { points[it].stepM })
            val farStep = middle(far.map { points[it].stepM })
            if (abs(nearStep) < MIN_STEP_M || farStep * nearStep <= 0) return null
            val nearRoot = sqrt(abs(nearStep))
            val slope = (sqrt(abs(farStep)) - nearRoot) / (farX - nearX)
            val atZero = nearRoot - slope * nearX
            if (atZero <= 0) return null
            return Math.toDegrees(atan(slope / atZero)).toFloat().takeIf { abs(it) < MAX_ERROR_DEG }
        }
    }
}
