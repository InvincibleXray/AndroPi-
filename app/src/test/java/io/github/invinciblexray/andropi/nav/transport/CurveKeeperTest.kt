package io.github.invinciblexray.andropi.nav.transport

import kotlin.math.abs
import kotlin.math.max
import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Test

class CurveKeeperTest {
    /** Wheels that run at 0.18 m/s or stand, the left one [leftGain] times as fast; the heading comes [lateTicks] late. */
    private fun drive(v: Float, w: Float, ticks: Int, leftGain: Double = 1.0, lateTicks: Int = 1): List<Double> {
        val keeper = CurveKeeper()
        val headings = arrayListOf(0.0)
        for (i in 0 until ticks) {
            val standing = keeper.next(v, w, headings[max(0, headings.size - 1 - lateTicks)].toFloat(), i * 100L, 0.9f)
            val speed = if (v > 0) 0.18 else -0.18
            val left = if (standing == CurveKeeper.Standing.LEFT) 0.0 else speed * leftGain
            val right = if (standing == CurveKeeper.Standing.RIGHT) 0.0 else speed
            headings += headings.last() + Math.toDegrees((right - left) / 0.20 * 0.1)
        }
        return headings
    }

    @Test
    fun turnsAsFarAsAsked_aheadAndBack_toBothSides() {
        for (v in listOf(0.12f, -0.12f)) for (w in listOf(-0.6f, -0.2f, 0.2f, 0.6f)) {
            val asked = Math.toDegrees(w * 3.0)
            assertEquals("v $v w $w", asked, drive(v, w, 30).last(), 8.0)
        }
    }

    @Test
    fun keepsStraight_withOneWheelFaster() {
        val all = drive(0.12f, 0f, 60, leftGain = 1.1)
        assertTrue("$all", all.all { abs(it) < 6.0 })
        assertEquals("nothing to do", 0.0, drive(0.12f, 0f, 30).last(), 0.0)
    }

    @Test
    fun withoutHeading_afterAPause_andAfterAJump_nothingIsMadeUpFor() {
        val k = CurveKeeper()
        for (i in 0..10) k.next(0.12f, 0.8f, 0f, i * 100L, 0.9f)
        assertEquals(CurveKeeper.Standing.LEFT, k.next(0.12f, 0.8f, 0f, 1_100L, 0.9f))
        assertEquals(CurveKeeper.Standing.NONE, k.next(0.12f, 0.8f, null, 1_200L, 0.9f))
        assertEquals(CurveKeeper.Standing.NONE, k.next(0.12f, 0.8f, 0f, 1_300L, 0.9f))
        assertEquals(CurveKeeper.Standing.LEFT, k.next(0.12f, 0.8f, 0f, 1_400L, 0.9f))
        assertEquals("a pause", CurveKeeper.Standing.NONE, k.next(0.12f, 0.8f, 0f, 2_400L, 0.9f))
        k.next(0.12f, 0.8f, 0f, 2_500L, 0.9f)
        assertEquals("the pose was moved", CurveKeeper.Standing.NONE, k.next(0.12f, 0.8f, 90f, 2_600L, 0.9f))
    }

    @Test
    fun acrossHalfATurn_countsTheShortWay() {
        val k = CurveKeeper()
        k.next(0.12f, 0f, 179.5f, 0L, 0.9f)
        assertEquals(CurveKeeper.Standing.NONE, k.next(0.12f, 0f, -179.5f, 100L, 0.9f))
    }
}
