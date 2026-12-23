package io.github.invinciblexray.andropi.sensors

import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Test
import kotlin.random.Random

class FrameCadenceTest {
    /** Pictures used per second out of a camera that gives [source] per second. */
    private fun rate(source: Double, wanted: Double, jitterMs: Double = 0.0): Double {
        val c = FrameCadence()
        val r = Random(7)
        return (0 until (source * 60).toInt()).count { c.use(((it * 1000 / source + r.nextDouble() * jitterMs) * 1e6).toLong(), (1000 / wanted).toLong()) } / 60.0
    }

    @Test
    fun `as many come through as were asked for`() {
        for (source in listOf(15.0, 24.0, 25.0, 30.0)) for (wanted in listOf(5.0, 12.0)) assertEquals("$wanted of $source", wanted, rate(source, wanted), 0.4)
        assertEquals("with jitter", 12.0, rate(30.0, 12.0, jitterMs = 8.0), 0.5)
    }

    @Test
    fun `never more than the camera gives, and every one when they are slower than asked for`() {
        assertEquals(10.0, rate(10.0, 12.0), 0.1)
        assertEquals(25.0, rate(25.0, 25.0), 0.3)
    }

    @Test
    fun `after a break it does not hurry, and another clock does not stop it`() {
        val c = FrameCadence()
        assertTrue(c.use(0L, 83))
        val after = (0 until 30).count { c.use(10_000_000_000L + it * 33_000_000L, 83) }
        assertTrue("$after in a second", after in 11..13)
        assertTrue("a clock that starts again", c.use(5L, 83))
        assertTrue("a faster rate at once", c.use(41_000_000L, 40))
    }
}
