package io.github.invinciblexray.andropi.localization

import org.junit.Assert.assertEquals
import org.junit.Test

class StepBridgeTest {
    private val bridge = StepBridge()
    private val dt = 0.0625f

    @Test
    fun `a short gap is filled with the speed measured on both sides`() {
        assertEquals(0f, bridge.measured(0.010f, dt), 1e-6f)
        repeat(2) { bridge.notMeasured(dt) }
        assertEquals("two steps between 10 and 12 mm", 0.022f, bridge.measured(0.012f, dt), 1e-5f)
        assertEquals("only once", 0f, bridge.measured(0.012f, dt), 1e-6f)
    }

    @Test
    fun `a long gap, a change of direction and a beginning without a measurement stay unknown`() {
        bridge.notMeasured(dt)
        assertEquals("nothing before it", 0f, bridge.measured(0.010f, dt), 1e-6f)
        repeat(10) { bridge.notMeasured(dt) }
        assertEquals("too long", 0f, bridge.measured(0.010f, dt), 1e-6f)
        bridge.notMeasured(dt)
        assertEquals("backwards", 0f, bridge.measured(-0.010f, dt), 1e-6f)
        bridge.reset()
        bridge.notMeasured(dt)
        assertEquals("after a reset", 0f, bridge.measured(0.010f, dt), 1e-6f)
    }

    @Test
    fun `small steps at the start count once the rover is known to drive, old noise does not`() {
        repeat(100) { bridge.standing(0.001f, dt) }
        assertEquals("only the last 0.4 s", 0.006f, bridge.measured(0.008f, dt), 1e-5f)
        bridge.standing(-0.002f, dt)
        assertEquals("the other way", 0f, bridge.measured(0.008f, dt), 1e-6f)
    }
}
