package io.github.invinciblexray.andropi.nav

import io.github.invinciblexray.andropi.nav.control.MotorStartLearner
import org.junit.Assert.assertEquals
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Test

class MotorStartLearnerTest {
    private val learner = MotorStartLearner(lowest = 45, highest = 110)
    private var clock = 0L
    private var x = 0f

    /** Drives for [ms]; motors that start at [startsAt] move the rover 1 cm per tick, seen 0.3 s late. Returns the duties used. */
    private fun drive(ms: Long, startsAt: Int): List<Int> {
        val used = ArrayList<Int>()
        var duty = learner.tick(false, x, 0f, clock)
        val turning = ArrayDeque(listOf(false, false, false))
        repeat((ms / 100).toInt()) {
            clock += 100
            turning.addLast(duty >= startsAt)
            if (turning.removeFirst()) x += 0.01f
            duty = learner.tick(true, x, 0f, clock)
            used += duty
        }
        learner.tick(false, x, 0f, clock)
        return used
    }

    @Test
    fun `goes up until the rover is seen to move, and starts there next time`() {
        val used = drive(2_400, startsAt = 75)
        assertEquals("one step after another", listOf(45, 60, 75), used.distinct().take(3))
        assertTrue("found it: ${learner.learned}", learner.learned!! == 75)
        assertEquals("no trying the next time", listOf(learner.learned), drive(1_000, startsAt = 75).distinct())
    }

    @Test
    fun `motors that start at once are left alone`() {
        assertEquals(listOf(45), drive(3_000, startsAt = 45).distinct())
        assertNull(learner.learned)
    }

    @Test
    fun `a camera that shows the start late does not make motors look weak`() {
        for (lateMs in listOf(300L, 900L, 1_100L)) {
            learner.remember(null)
            var pose = 0f
            for (t in 0..3_000L step 100) {
                if (t >= lateMs) pose += 0.012f
                learner.tick(true, pose, 0f, 100_000L * lateMs + t)
            }
            assertNull("$lateMs ms late", learner.learned)
            learner.tick(false, pose, 0f, 0L)
        }
    }

    @Test
    fun `a rover that is held teaches nothing and never gets more than the limit`() {
        val used = drive(5_000, startsAt = 999)
        assertEquals(110, used.max())
        assertNull(learner.learned)
        assertEquals("back to the start", 45, learner.tick(false, x, 0f, clock))
    }

    @Test
    fun `the value set by hand is the least, a new one starts afresh, off means off`() {
        learner.setByHand = 70
        assertEquals(70, drive(300, startsAt = 45).min())
        learner.remember(60)
        assertNull("less than set by hand", learner.learned)
        learner.remember(95)
        assertEquals(95, learner.tick(false, x, 0f, clock))
        learner.setByHand = 50
        assertNull(learner.learned)
        learner.enabled = false
        assertEquals(listOf(50), drive(2_000, startsAt = 999).distinct())
    }
}
