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
        assertEquals("back to the start", 45, learner.tick(false, x, 0f, clock + MotorStartLearner.FORGET_MS))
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

    /** Like [drive], but for [stopMs] at every one of [stopsAt] the rover is told to stand. */
    private fun driveWithStops(ms: Long, startsAt: Int, stopsAt: List<Long>, stopMs: Long): List<Int> {
        val used = ArrayList<Int>()
        var duty = learner.tick(false, x, 0f, clock)
        val turning = ArrayDeque(listOf(false, false, false))
        for (t in 0L until ms step 100) {
            clock += 100
            val sent = stopsAt.none { t in it until it + stopMs }
            turning.addLast(sent && duty >= startsAt)
            if (turning.removeFirst()) x += 0.01f
            duty = learner.tick(sent, x, 0f, clock)
            if (sent) used += duty
        }
        learner.tick(false, x, 0f, clock)
        return used
    }

    @Test
    fun `a stop of one moment does not take away what just made the motors start`() {
        // Seen in the simulator: they had just begun to turn when one picture said stop.
        val used = driveWithStops(2_500, startsAt = 60, stopsAt = listOf(1_300L, 1_900L), stopMs = 100)
        assertEquals("never back down: $used", used.sorted(), used)
        assertTrue("it got going: $x", x > 0.05f)
        assertEquals(60, learner.learned)
    }

    @Test
    fun `standing does not count as time in which the motors failed to start`() {
        // Driving is asked for every other moment only: half the time, so half the steps.
        val used = driveWithStops(2_000, startsAt = 999, stopsAt = (0L until 2_000L step 200).map { it + 100 }, stopMs = 100)
        assertTrue("$used", used.max() <= 60)
    }

    @Test
    fun `a longer stop forgets what did not lead to motion`() {
        val used = driveWithStops(3_000, startsAt = 999, stopsAt = listOf(1_500L), stopMs = 700)
        assertEquals("from the start again", 45, used[used.size - 8])
    }

    @Test
    fun `a new value set by hand ends the try under way`() {
        for (t in 0L..1_000L step 100) learner.tick(true, 0f, 0f, t)
        learner.setByHand = 90
        assertEquals("not back below it", 90, learner.tick(true, 0.03f, 0f, 1_100L))
        assertEquals(90, learner.tick(true, 0.06f, 0f, 1_200L))
    }
}
