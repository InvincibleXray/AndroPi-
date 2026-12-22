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
        fun floorAt(ahead: Float) = List(9) { ObstaclePoint(ahead, (-0.16f + it * 0.04f) * ahead / 0.45f) }
        repeat(5) { memory.floorSeen(start, floorAt(0.45f)) }
        assertNotNull(memory.nearestAheadM(start, 0f, 1_000L))
        repeat(5) { memory.floorSeen(start, floorAt(0.8f)) }
        assertNull(memory.nearestAheadM(start, 0f, 1_000L))
    }

    @Test
    fun `floor seen beside a box does not take its edge away`() {
        seeBox() // from -0.08 to 0.08 m
        repeat(20) { memory.floorSeen(start, List(6) { ObstaclePoint(1.0f, 0.28f + it * 0.05f) }) } // passes the box 0.126 m or more to the left
        val left = memory.positions(start, 1_000L).maxOf { it.second }
        assertEquals("the left edge stands where it was measured", 0.06f, left, 0.03f)
    }

    @Test
    fun `a place is where it was measured, not the middle of its cell`() {
        repeat(4) { memory.add(List(4) { ObstaclePoint(aheadM = 0.40f, leftM = 0.19f) }, start, it * 60L) }
        val (x, y) = memory.positions(start, 1_000L).single()
        assertEquals(0.51f, x, 0.005f) // the camera sits 0.11 m ahead of the middle
        assertEquals(0.19f, y, 0.005f)
    }

    @Test
    fun `where the lens sits moves what it saw, not what the range sensor at the front measured`() {
        for (lens in listOf(0.02f, 0.30f)) {
            val seen = ObstacleMemory().apply { cameraAheadM = lens }
            repeat(4) { seen.add(List(4) { ObstaclePoint(aheadM = 0.40f, leftM = 0f) }, start, it * 60L) }
            assertEquals("room in front of the rover", lens + 0.40f - 0.11f, seen.nearestAheadM(start, 0f, 1_000L)!!, 0.005f)
            val measured = ObstacleMemory().apply { cameraAheadM = lens }
            repeat(6) { measured.addRange(0.15f, start, it * 100L) }
            assertEquals(0.15f, measured.nearestAheadM(start, 0f, 1_000L)!!, 0.005f)
        }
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

    @Test
    fun `what a thing hides counts as solid until floor is seen there`() {
        val memory = ObstacleMemory().apply { cameraAheadM = 0f }
        repeat(4) { memory.add(listOf(ObstaclePoint(0.55f, 0f), ObstaclePoint(0.55f, 0f)), start, 0L) }
        fun known() = (memory.positions(start, 0L) + memory.hiddenPositions(start, 0L)).map { it.first }.sorted()
        assertEquals(listOf(0.55f, 0.65f, 0.75f), known().map { Math.round(it * 100) / 100f })
        assertEquals("only the front was measured", 1, memory.positions(start, 0L).size)
        // From the side the camera looks behind it.
        val beside = start.copy(xM = 0.70f, yM = -0.5f, yawDeg = 90f)
        memory.floorSeen(beside, List(3) { ObstaclePoint(0.8f, -0.05f) })
        assertEquals(listOf(0.55f, 0.65f), known().map { Math.round(it * 100) / 100f })
    }
}
