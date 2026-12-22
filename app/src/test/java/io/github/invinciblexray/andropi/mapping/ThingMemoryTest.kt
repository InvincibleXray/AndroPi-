package io.github.invinciblexray.andropi.mapping

import io.github.invinciblexray.andropi.core.PerceptionObjectType
import io.github.invinciblexray.andropi.nav.model.WorldObject
import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Test

class ThingMemoryTest {
    private val memory = ThingMemory()

    private fun seen(label: String, x: Float, y: Float, ms: Long, distance: Float = 1.5f, type: PerceptionObjectType = PerceptionObjectType.OBSTACLE) =
        listOf(WorldObject(1, label, type, 0.8f, ms, roverDistanceM = distance, mapXM = x, mapYM = y, widthM = 0.5f))

    @Test
    fun aChairSeenAgainAndAgain_staysWhereItIs_outOfView() {
        repeat(4) { memory.add(seen("chair", 1.5f, 0.2f, it * 200L)) }
        assertTrue("not sure yet", memory.things(1_000).isEmpty())
        repeat(4) { memory.add(seen("chair", 1.6f, 0.3f, 1_000 + it * 200L)) }
        val t = memory.things(60_000).single()
        assertEquals("chair", t.label)
        assertEquals(1.55f, t.xM, 0.06f)
        assertEquals(5, memory.hints(60_000).size)
        assertTrue("not for ever", memory.things(2_000_000).isEmpty())
    }

    @Test
    fun onePictureCountsOnce() {
        repeat(20) { memory.add(seen("chair", 1.5f, 0.2f, 500)) }
        assertTrue(memory.things(600).isEmpty())
    }

    @Test
    fun peopleAndFarThings_areNotRemembered() {
        repeat(10) {
            memory.add(seen("person", 1f, 0f, it * 200L, type = PerceptionObjectType.PERSON))
            memory.add(seen("cat", 1f, 0f, it * 200L))
            memory.add(seen("chair", 4f, 0f, it * 200L, distance = 4f))
        }
        assertTrue(memory.things(2_000).isEmpty())
    }

    @Test
    fun twoChairsApart_areTwo() {
        repeat(6) {
            memory.add(seen("chair", 1f, 0f, it * 200L) + seen("chair", 1f, 1.2f, it * 200L))
        }
        assertEquals(2, memory.things(2_000).size)
    }
}
