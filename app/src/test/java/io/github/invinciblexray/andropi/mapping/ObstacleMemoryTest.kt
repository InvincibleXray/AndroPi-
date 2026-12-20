package io.github.invinciblexray.andropi.mapping

import io.github.invinciblexray.andropi.localization.LocalPose
import org.junit.Assert.assertEquals
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Test

class ObstacleMemoryTest {
    private val memory = ObstacleMemory()
    private val box = List(5) { ObstaclePoint(aheadM = 0.45f, leftM = -0.08f + it * 0.04f) }
    private val start = LocalPose(xM = 0f, yM = 0f, yawDeg = 0f)

    private fun seeBox(from: LocalPose = start, t: Long = 0L) = repeat(4) { memory.add(box, from, t + it * 60L) }

    @Test
    fun `a box stays known after the rover stopped, and comes nearer as the rover moves`() {
        seeBox()
        assertEquals(0.45f, memory.nearestAheadM(start, 0f, 10_000L)!!, 0.07f)
        assertEquals(0.25f, memory.nearestAheadM(LocalPose(xM = 0.2f), 0f, 10_000L)!!, 0.07f)
    }

    @Test
    fun `only what is in the way counts`() {
        seeBox()
        assertNull("turned away", memory.nearestAheadM(LocalPose(yawDeg = 60f), 0f, 1_000L))
        assertNotNull("that sector still looks at it", memory.nearestAheadM(LocalPose(yawDeg = 22.5f), -22.5f, 1_000L))
        assertNull("driven past it at the side", memory.nearestAheadM(LocalPose(yM = 0.5f), 0f, 1_000L))
        assertNull("behind", memory.nearestAheadM(LocalPose(xM = 1f), 0f, 1_000L))
    }

    @Test
    fun `one noisy picture is not an obstacle`() {
        memory.add(box + box, start, 0L)
        assertNull(memory.nearestAheadM(start, 0f, 1L))
        repeat(10) { memory.add(listOf(ObstaclePoint(0.3f + it * 0.07f, 0f)), start, it * 60L) }
        assertNull("single points that never hit the same place", memory.nearestAheadM(start, 0f, 600L)?.takeIf { it < 0.4f })
    }

    @Test
    fun `floor seen behind it removes it, floor seen only up to it does not`() {
        seeBox()
        memory.floorSeen(start, 0f, 0.45f)
        assertNotNull(memory.nearestAheadM(start, 0f, 1_000L))
        memory.floorSeen(start, 0f, 0.8f)
        assertNull(memory.nearestAheadM(start, 0f, 1_000L))
    }

    @Test
    fun `forgotten after a while from afar, never when nearly touching`() {
        seeBox()
        assertNull(memory.nearestAheadM(start, 0f, 40_000L))
        assertNotNull(memory.nearestAheadM(LocalPose(xM = 0.25f), 0f, 400_000L))
        memory.clear()
        assertTrue(memory.positions(start, 0L).isEmpty())
    }

    @Test
    fun rangeSensor_isRememberedAhead_butNotWhileTurning() {
        val memory = ObstacleMemory()
        val pose = LocalPose()
        repeat(10) { memory.addRange(0.47f, pose.copy(yawDeg = it * 20f), it * 100L) }
        assertEquals(emptyList<Pair<Float, Float>>(), memory.positions(pose, 1_000L))
        repeat(10) { memory.addRange(2.0f, pose, 1_000L + it * 100L) } // far away: says little
        assertNull(memory.nearestAheadM(pose, 0f, 2_000L))
        repeat(3) { memory.addRange(0.47f, pose, 2_000L + it * 100L) }
        assertEquals(0.47f, memory.nearestAheadM(pose, 0f, 2_300L)!!, 0.06f)
    }
}
