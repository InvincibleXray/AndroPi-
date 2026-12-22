package io.github.invinciblexray.andropi.localization

import org.junit.Assert.assertEquals
import org.junit.Assert.assertNull
import org.junit.Test
import kotlin.math.atan
import kotlin.math.tan
import kotlin.random.Random

class TiltLearnerTest {
    private val height = 0.2

    /** Floor points 0.3 to 1.2 m ahead while the rover drives [stepM], measured with a tilt that is [errorDeg] short. */
    private fun floor(errorDeg: Double, stepM: Double = 0.015, noise: Double = 0.0, random: Random = Random(1)) = List(24) { i ->
        val z = 0.3 + 0.9 * i / 23
        val e = Math.toRadians(errorDeg)
        fun assumed(at: Double) = atan(height / at) - e
        val step = height / tan(assumed(z)) - height / tan(assumed(z - stepM)) + random.nextDouble(-noise, noise + 1e-12)
        TiltLearner.FloorStep((assumed(z) + assumed(z - stepM)) / 2, step)
    }

    @Test
    fun `the floor tells how far off the tilt is, in both directions`() {
        for (error in listOf(-3.0, -1.0, 0.0, 2.0, 4.0)) {
            assertEquals(error, TiltLearner.errorDeg(floor(error))!!.toDouble(), 0.15)
            assertEquals("also driving backwards", error, TiltLearner.errorDeg(floor(error, stepM = -0.015))!!.toDouble(), 0.15)
        }
    }

    @Test
    fun `noisy pictures together still tell it, a few do not`() {
        val random = Random(7)
        val learner = TiltLearner()
        repeat(TiltLearner.MIN_PICTURES - 1) { learner.add(floor(2.0, noise = 0.003, random = random)) }
        assertNull(learner.tiltErrorDeg)
        repeat(80) { learner.add(floor(2.0, noise = 0.003, random = random)) }
        assertEquals(2.0f, learner.tiltErrorDeg!!, 0.4f)
        learner.clear()
        assertNull(learner.tiltErrorDeg)
    }

    @Test
    fun `a rocking phone, what is left over tells the tilt`() {
        for (error in listOf(-2.0, 0.0, 3.0)) {
            val random = Random(3)
            val learner = TiltLearner()
            repeat(200) {
                val step = random.nextDouble(0.010, 0.022)
                val rocking = random.nextDouble(-0.001, 0.001)
                learner.addRocking(step.toFloat(), (0.6 * (step * Math.toRadians(error) + rocking)).toFloat(), 0.6f)
            }
            assertEquals(error, learner.tiltErrorDeg!!.toDouble(), 0.5)
        }
    }

    @Test
    fun `a rocking phone, few pictures or mere guesses say nothing`() {
        val learner = TiltLearner()
        repeat(TiltLearner.MIN_ROCKING_PICTURES - 1) { learner.addRocking(0.015f, 0.001f, 0.6f) }
        assertNull(learner.tiltErrorDeg)
        learner.clear()
        repeat(100) { learner.addRocking(0.015f, 0.001f, 0f) }
        assertNull(learner.tiltErrorDeg)
        learner.clear()
        repeat(100) { learner.addRocking(0.004f, if (it % 2 == 0) 0.006f else -0.006f, 1f) }
        assertNull(learner.tiltErrorDeg)
    }

    @Test
    fun `nothing is learned from a rover that hardly moves or floor seen at one distance only`() {
        assertNull(TiltLearner.errorDeg(floor(2.0, stepM = 0.002)))
        assertNull(TiltLearner.errorDeg(floor(2.0).take(4).let { it + it + it }))
    }

    @Test
    fun `pictures that disagree say nothing`() {
        val learner = TiltLearner()
        repeat(60) { learner.add(floor(if (it % 2 == 0) -6.0 else 6.0)) }
        assertNull(learner.tiltErrorDeg)
    }
}
