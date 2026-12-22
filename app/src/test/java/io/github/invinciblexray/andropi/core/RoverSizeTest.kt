package io.github.invinciblexray.andropi.core

import io.github.invinciblexray.andropi.core.model.RoverSize
import io.github.invinciblexray.andropi.localization.LocalPose
import io.github.invinciblexray.andropi.mapping.ObstacleMemory
import io.github.invinciblexray.andropi.mapping.ObstaclePoint
import org.junit.Assert.assertEquals
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Test
import kotlin.math.hypot

class RoverSizeTest {
    @Test
    fun `not measured means large`() {
        assertEquals(0.35f, NodeSettings().roverSize.widthM, 0f)
        assertEquals("as before the size was a setting", 0.34f, RoverSize().clearanceM, 0.001f)
        assertEquals(RoverSize.DEFAULT_WIDTH_M, RoverSize.sanitize(Float.NaN, RoverSize.DEFAULT_WIDTH_M), 0f)
        assertEquals(RoverSize.MIN_M, RoverSize.sanitize(0f, 1f), 0f)
    }

    @Test
    fun `no corner of a turning rover reaches what the plan keeps away from`() {
        for (size in listOf(RoverSize(), RoverSize(0.15f, 0.20f), RoverSize(0.28f, 0.28f))) {
            assertTrue(size.clearanceM > hypot(size.widthM / 2, size.lengthM / 2))
            assertTrue(size.halfWidthM > size.widthM / 2)
        }
    }

    @Test
    fun `a small rover may pass where a large one may not`() {
        val start = LocalPose()
        val memory = ObstacleMemory()
        repeat(4) { memory.add(List(2) { ObstaclePoint(0.5f, 0.185f) }, start, 0L) }
        assertNotNull(memory.nearestAheadM(start, 0f, 0L))
        memory.roverSize = RoverSize(0.20f, 0.25f)
        assertNull(memory.nearestAheadM(start, 0f, 0L))
    }
}
