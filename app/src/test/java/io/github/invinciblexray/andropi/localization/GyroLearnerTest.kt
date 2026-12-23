package io.github.invinciblexray.andropi.localization

import org.junit.Assert.assertEquals
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Test
import java.util.Random
import kotlin.math.abs

class GyroLearnerTest {
    private var ns = 0L

    /** The next picture, a tenth of a second later. */
    private fun GyroLearner.step(saidRad: Double?) = turn(saidRad, ns, ns + 100_000_000).also { ns += 100_000_000 }

    /** Drives rounds with a wrong gyro and knows its places again. Gives the heading error at the end, in degrees. */
    private fun GyroLearner.drive(scale: Double, degPerS: Double, turns: Int, seed: Long = 1, noiseDeg: Double = 0.5, isStanding: Boolean = false): Double {
        val random = Random(seed)
        val places = ArrayList<Pair<GyroLearner.Mark, Double>>()
        var really = 0.0
        var believed = 0.0
        repeat(turns) { i ->
            // A quarter turn, mostly to the left as in a round through the rooms, then some way straight on.
            val quarter = Math.PI / 2 * (if (i % 5 == 4) -1 else 1)
            repeat(80 + if (isStanding) i * 7 % 5 * 100 else 0) { n ->
                val turn = if (n < 10) quarter / 10 else 0.0
                really += turn
                believed += step(turn * (1 + scale) + Math.toRadians(degPerS) * 0.1)!!
            }
            places += Pair(mark(), really)
            if (i >= 4) places[i - 4].let { (mark, was) -> known(mark, mark(), Place.wrap(really - was + Math.toRadians(noiseDeg * random.nextGaussian()))) }
        }
        return Math.toDegrees(believed - really)
    }

    @Test
    fun `learns by how much the gyro turns too far`() {
        for (scale in listOf(0.01, -0.01, 0.02)) {
            val l = GyroLearner()
            l.drive(scale, 0.0, turns = 40)
            assertEquals(scale, l.learned()!!.scale, 0.003)
        }
    }

    @Test
    fun `learns how fast it turns while the rover stands`() {
        val l = GyroLearner()
        l.drive(0.0, 0.03, turns = 40, isStanding = true)
        assertEquals(0.03, l.learned()!!.degPerS, 0.01)
    }

    @Test
    fun `helps also when all rounds are alike and scale and drift cannot be told apart`() {
        val l = GyroLearner()
        val before = l.drive(0.0, 0.03, turns = 40)
        l.use(l.learned()!!)
        val after = l.drive(0.0, 0.03, turns = 40, seed = 2)
        assertTrue("$before -> $after degrees", abs(after) < abs(before) / 3)
    }

    @Test
    fun `the next drive drifts far less`() {
        val l = GyroLearner()
        val before = l.drive(0.015, -0.03, turns = 40)
        l.use(l.learned()!!)
        val after = l.drive(0.015, -0.03, turns = 40, seed = 2)
        assertTrue("$before -> $after degrees", abs(after) < abs(before) / 4)
    }

    @Test
    fun `what is in use does not change what is learned`() {
        val plain = GyroLearner()
        val corrected = GyroLearner()
        for (l in listOf(plain, corrected)) l.drive(0.015, 0.02, turns = 20)
        corrected.use(corrected.learned()!!)
        for (l in listOf(plain, corrected)) l.drive(0.015, 0.02, turns = 20, seed = 2)
        assertEquals(plain.learned()!!.scale, corrected.learned()!!.scale, 1e-9)
        assertEquals(plain.learned()!!.degPerS, corrected.learned()!!.degPerS, 1e-9)
    }

    @Test
    fun `after a restart little evidence does not spoil what was learned before`() {
        val known = GyroLearner.Correction(0.02, 0.0)
        val l = GyroLearner().apply { use(known); drive(0.02, 0.0, turns = 10) }
        l.learned()?.let { assertEquals("$it", 0.02, it.scale, 0.003) }
        // The gyro has changed: that is found out all the same.
        l.drive(0.005, 0.0, turns = 200)
        assertEquals(0.005, l.learned()!!.scale, 0.004)
    }

    @Test
    fun `forgetting starts afresh`() {
        val l = GyroLearner().apply { drive(0.02, 0.0, turns = 40) }
        l.use(l.learned()!!)
        l.use(GyroLearner.Correction())
        l.clear()
        assertNull(l.learned())
        assertEquals(1.0, l.step(1.0)!!, 0.0)
    }

    @Test
    fun `a place known again before forgetting but told afterwards does not count, nor does nonsense`() {
        val l = GyroLearner()
        val before = l.mark()
        repeat(40) { l.step(0.16) }
        val after = l.mark()
        l.clear()
        repeat(20) { l.known(before, after, 6.3) }
        assertNull(l.learned())
        val now = l.mark()
        repeat(40) { l.step(0.16) }
        l.known(now, l.mark(), Double.NaN)
        repeat(20) { l.known(now, l.mark(), 6.2) }
        assertTrue(l.learned()!!.scale > 0.005)
    }

    @Test
    fun `a good gyro is left alone`() {
        for (seed in 1L..20L) {
            val c = GyroLearner().apply { drive(0.0, 0.0, turns = 40, seed = seed) }.learned() ?: continue
            assertTrue("$c", abs(c.scale) < 0.003 && abs(c.degPerS) < 0.01)
        }
    }

    @Test
    fun `a few turns prove nothing`() {
        val l = GyroLearner()
        assertNull(l.learned())
        l.drive(0.005, 0.0, turns = 6)
        assertNull(l.learned())
    }

    @Test
    fun `a gap in the gyro is not taken for an error`() {
        val l = GyroLearner()
        val before = l.mark()
        l.step(1.0)
        assertNull(l.step(null))
        repeat(50) { l.known(before, l.mark(), 1.05) }
        assertNull(l.learned())
    }

    @Test
    fun `a turn between pictures left out is not taken for an error`() {
        val l = GyroLearner()
        val before = l.mark()
        l.step(1.0)
        ns += 100_000_000
        l.step(0.0)
        repeat(50) { l.known(before, l.mark(), 1.05) }
        assertNull(l.learned())
    }

    @Test
    fun `an impossible error is not believed and a great one bounded`() {
        val l = GyroLearner()
        val before = l.mark()
        repeat(20) { l.step(0.1) }
        repeat(50) { l.known(before, l.mark(), 1.0) }
        assertNull(l.learned())
        val c = GyroLearner().apply { drive(0.039, 0.0, turns = 60) }.learned()!!
        assertTrue("$c", c.scale in 0.03..GyroLearner.MAX_SCALE)
    }
}
