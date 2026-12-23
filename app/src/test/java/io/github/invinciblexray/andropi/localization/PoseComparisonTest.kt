package io.github.invinciblexray.andropi.localization

import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Test
import kotlin.math.PI

class PoseComparisonTest {
    @Test
    fun theSameWay_fromAnotherOrigin_isNoDifference() {
        val c = PoseComparison()
        val own = Place(1.0, 2.0, 0.3)
        val other = Place(-4.0, 0.5, -2.8)
        var step = Place()
        repeat(40) {
            c.add(own + step, other + step)
            step += Place(0.05, 0.0, PI / 80)
        }
        assertEquals(0.0, c.apartM(), 1e-9)
    }

    @Test
    fun aLongerWay_isTold() {
        val c = PoseComparison()
        for (i in 0..50) c.add(Place(i * 0.05), Place(i * 0.052))
        assertEquals(0.1, c.apartM(), 1e-9)
        assertTrue(c.report(), c.report().contains("Apart 0.10 m"))
    }

    @Test
    fun tremblingOnTheSpot_isNoWay() {
        val c = PoseComparison()
        for (i in 0..200) c.add(Place(if (i % 2 == 0) 0.0 else 0.01), Place(if (i % 2 == 0) 0.0 else 0.02))
        assertTrue(c.report(), c.report().contains("(way 0.00 m)"))
    }

    @Test
    fun withoutTheOther_thereIsNothingToSay() {
        val c = PoseComparison()
        c.add(Place(1.0), null)
        assertEquals("", c.report())
        assertEquals(0.0, c.apartM(), 0.0)
    }
}
