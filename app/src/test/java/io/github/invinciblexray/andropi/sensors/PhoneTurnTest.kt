package io.github.invinciblexray.andropi.sensors

import org.junit.Assert.assertEquals
import org.junit.Assert.assertNull
import org.junit.Test

class PhoneTurnTest {
    private val ms = 1_000_000L

    @Test
    fun gravityTellsWhichWayRoundThePhoneIs() {
        fun held(ax: Float, ay: Float) = PhoneTurn().apply { add(ax, ay, 0L) }.degrees
        assertEquals(90, held(9.8f, 0.3f))
        assertEquals(270, held(-9.8f, 0.3f))
        assertEquals(0, held(0.2f, 9.8f))
        assertEquals(180, held(0.2f, -9.8f))
        assertEquals("tilted down a little", 90, held(9.0f, 0.2f))
        assertNull("lying flat says nothing", held(0.1f, 0.2f))
    }

    @Test
    fun aBumpDoesNotTurnThePicture_butTurningThePhoneDoes() {
        val turn = PhoneTurn()
        turn.add(9.8f, 0f, 0L)
        turn.add(-14f, 2f, 100 * ms)
        turn.add(3f, 16f, 200 * ms)
        turn.add(9.8f, 0f, 300 * ms)
        assertEquals(90, turn.degrees)
        for (t in 400..1000 step 60) turn.add(-9.8f, 0f, t * ms)
        assertEquals(270, turn.degrees)
        for (t in 1100..3000 step 60) turn.add(0.1f, 0.2f, t * ms)
        assertEquals("laid flat: keeps what it was", 270, turn.degrees)
    }
}
