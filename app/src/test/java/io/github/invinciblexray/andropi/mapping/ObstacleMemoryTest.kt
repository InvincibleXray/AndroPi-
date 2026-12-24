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
        fun floorAt(ahead: Float) = List(17) { ObstaclePoint(ahead, (-0.16f + it * 0.02f) * ahead / 0.45f) }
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
        assertEquals(listOf(0.55f, 0.60f, 0.65f, 0.75f), known().map { Math.round(it * 100) / 100f })
        assertEquals("only the front was measured", 1, memory.positions(start, 0L).size)
        // From the side the camera looks behind it.
        val beside = start.copy(xM = 0.70f, yM = -0.5f, yawDeg = 90f)
        repeat(2) { memory.floorSeen(beside, listOf(-0.15f, -0.08f, -0.01f).map { ObstaclePoint(0.8f, it) }, 0L) }
        assertEquals(listOf(0.55f, 0.60f, 0.65f), known().map { Math.round(it * 100) / 100f })
    }

    /** Recorded: past a pillar the rover stood for good, held by a place it had seen empty a second before. */
    @Test
    fun `nothing is supposed where floor was seen just before`() {
        val memory = ObstacleMemory().apply { cameraAheadM = 0f }
        val beside = start.copy(xM = 0.75f, yM = -0.5f, yawDeg = 90f)
        repeat(2) { memory.floorSeen(beside.copy(xM = 0.75f + it * 0.03f), listOf(-0.11f, -0.08f, -0.04f, 0f, 0.04f, 0.08f, 0.11f).map { left -> ObstaclePoint(0.8f, left) }, 0L) }
        fun seeThing(t: Long) = repeat(4) { memory.add(listOf(ObstaclePoint(0.55f, 0f), ObstaclePoint(0.55f, 0f)), start.copy(timestampNs = (t + it) * 1_000_000L), t + it) }
        fun hidden(t: Long) = memory.hiddenPositions(start, t).map { Math.round(it.first * 100) }.sorted()
        seeThing(100L)
        assertEquals("20 cm behind it the floor was seen, 10 cm behind it was not", listOf(60, 65), hidden(104L))
        seeThing(1_000L)
        assertEquals("and it is not supposed again by the next pictures", listOf(60, 65), hidden(1_004L))
        seeThing(ObstacleMemory.SEEN_EMPTY_MS + 2_000L)
        seeThing(ObstacleMemory.SEEN_EMPTY_MS + 2_100L)
        assertEquals("long after that something may stand there again", listOf(60, 65, 75), hidden(ObstacleMemory.SEEN_EMPTY_MS + 2_104L))
    }

    @Test
    fun `half of what tells that floor is empty does not add up with the other half much later`() {
        val memory = ObstacleMemory().apply { cameraAheadM = 0f }
        fun look(t: Long, vararg left: Float) = memory.floorSeen(start.copy(xM = 0.75f, yM = -0.5f, yawDeg = 90f, timestampNs = t * 1_000_000L), left.map { ObstaclePoint(0.8f, it) }, t)
        look(0L, 0f, -0.07f, 0.0f)
        repeat(4) { memory.add(listOf(ObstaclePoint(0.55f, 0f), ObstaclePoint(0.55f, 0f)), start.copy(timestampNs = 14_000_000_000L + it), 14_000L + it) }
        look(29_000L, 0.07f)
        assertEquals(listOf(60, 65, 75), memory.hiddenPositions(start, 29_001L).map { Math.round(it.first * 100) }.sorted())
    }

    @Test
    fun `floor seen on one side only does not tell what a thing hides`() {
        val memory = ObstacleMemory().apply { cameraAheadM = 0f }
        val beside = start.copy(xM = 0.75f, yM = -0.5f, yawDeg = 90f)
        repeat(3) { memory.floorSeen(beside.copy(xM = 0.75f + it * 0.03f), listOf(-0.16f, -0.12f, -0.09f).map { left -> ObstaclePoint(0.8f, left) }) }
        repeat(4) { memory.add(listOf(ObstaclePoint(0.55f, 0f), ObstaclePoint(0.55f, 0f)), start, 100L + it) }
        assertEquals(listOf(60, 65, 75), memory.hiddenPositions(start, 104L).map { Math.round(it.first * 100) }.sorted())
    }

    @Test
    fun `a thin leg counts from the second picture on, with nothing supposed behind it`() {
        val leg = listOf(ObstaclePoint(0.60f, 0.10f))
        memory.addLegs(leg, start, 0L)
        assertTrue("one picture", memory.positions(start, 1L).isEmpty())
        memory.addLegs(leg, start, 60L)
        val (x, y) = memory.positions(start, 61L).single()
        assertEquals(0.60f, x, 0.001f)
        assertEquals(0.10f, y, 0.001f)
        assertTrue(memory.hiddenPositions(start, 61L).isEmpty())
    }

    @Test
    fun `a thin wall keeps its far side when floor is seen past it, and loses it with the wall`() {
        seeBox()
        fun back() = memory.hiddenPositions(start, 1_000L).filter { it.first in 0.59f..0.64f }
        val front = memory.positions(start, 1_000L).map { it.first }.average().toFloat()
        assertTrue("5 cm behind the front", back().any { kotlin.math.abs(it.first - front - 0.05f) < 0.01f })
        val beside = start.copy(xM = 0.75f, yM = -0.6f, yawDeg = 90f)
        repeat(3) { memory.floorSeen(beside, List(3) { ObstaclePoint(0.95f, -0.05f + it * 0.05f) }) }
        assertTrue("floor behind it was seen", back().isNotEmpty())
        repeat(5) { memory.floorSeen(start, List(17) { ObstaclePoint(1.2f, (-0.16f + it * 0.02f) * 1.2f / 0.45f) }) }
        assertTrue("the wall itself is gone", memory.positions(start, 1_000L).isEmpty())
        assertTrue(back().isEmpty())
    }

    /** Recorded: the end of a wall was known to 2 cm and forgotten within a second, because floor was seen past it; then the rover turned into it. */
    @Test
    fun `floor seen past an edge or round a leg does not make it forgotten, floor all over the place does`() {
        // Where lines of sight cross the distance of the thing (0.50 m), seen on floor 1 m away.
        fun see(vararg across: Float) = repeat(20) { memory.floorSeen(start, across.map { ObstaclePoint(1.0f, it / 0.50f) }) }
        repeat(4) { memory.add(listOf(ObstaclePoint(0.50f, 0f), ObstaclePoint(0.50f, 0f)), start, 0L) }
        val ahead = memory.cameraAheadM
        assertEquals(0.50f + ahead, memory.positions(start, 1L).single().first, 0.001f)
        see(0.005f, 0.02f, 0.04f, 0.055f)
        assertEquals("the edge, wrong by 2 cm", 1, memory.positions(start, 1L).size)
        see(-0.05f, -0.03f, 0.03f, 0.05f)
        assertTrue("now floor was seen on both sides and through it", memory.positions(start, 1L).isEmpty())

        repeat(4) { memory.add(listOf(ObstaclePoint(0.50f, 0f), ObstaclePoint(0.50f, 0f)), start, 0L) }
        see(-0.05f, -0.025f, 0.025f, 0.05f)
        assertEquals("a leg of 4 cm hides the floor right behind it", 1, memory.positions(start, 1L).size)
    }

    /** One guess in a corner of a cell where floor was seen, then a thing hides the other corner. */
    @Test
    fun `floor seen in one corner of a cell does not empty the other`() {
        val memory = ObstacleMemory().apply { cameraAheadM = 0f }
        fun hide(x: Float, left: Float, t: Long) = memory.add(listOf(ObstaclePoint(x - 0.20f, left)), start.copy(timestampNs = t * 1_000_000L), t)
        fun near(t: Long) = memory.hiddenPositions(start, t).count { kotlin.math.hypot(it.first - 0.79f, it.second - 0.09f) < 0.03f }
        hide(0.72f, 0.02f, 100L)
        val beside = start.copy(xM = 0.72f, yM = -0.5f, yawDeg = 90f)
        repeat(3) { memory.floorSeen(beside, listOf(-0.11f, -0.08f, -0.04f, 0f, 0.04f, 0.08f, 0.11f).map { left -> ObstaclePoint(0.8f, left) }, 200L) }
        repeat(6) { hide(0.79f, 0.09f, 300L + it) }
        assertEquals(1, near(310L))
    }

    @Test
    fun `a guess once seen empty does not come back while nothing new is measured`() {
        val memory = ObstacleMemory().apply { cameraAheadM = 0f }
        repeat(4) { memory.add(listOf(ObstaclePoint(0.55f, 0f), ObstaclePoint(0.55f, 0f)), start.copy(timestampNs = it * 1_000_000L), 0L + it) }
        val beside = start.copy(xM = 0.75f, yM = -0.5f, yawDeg = 90f)
        fun hidden(t: Long) = memory.hiddenPositions(start, t).count { it.first > 0.7f }
        assertEquals(1, hidden(10L))
        repeat(3) { memory.floorSeen(beside, listOf(-0.11f, -0.08f, -0.04f, 0f, 0.04f, 0.08f, 0.11f).map { left -> ObstaclePoint(0.8f, left) }, 100L) }
        assertEquals(0, hidden(200L))
        assertEquals("the rover still stands there", 0, hidden(ObstacleMemory.SEEN_EMPTY_MS + 5_000L))
    }
}
