package io.github.invinciblexray.andropi.rust

import io.github.invinciblexray.andropi.localization.LocalPose
import io.github.invinciblexray.andropi.mapping.ObstacleMemory
import io.github.invinciblexray.andropi.mapping.ObstaclePoint
import io.github.invinciblexray.andropi.vision.NativeVision
import java.util.Random
import java.util.concurrent.atomic.AtomicReference
import kotlin.concurrent.thread
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Assume.assumeTrue
import org.junit.Before
import org.junit.Test

/** [ObstacleMemory] must say the same whether Kotlin or Rust keeps it. Skipped without the library, see [NativeBrainTest]. */
class NativeMemoryTest {
    @Before
    fun library() = assumeTrue("no library: ${NativeVision.problem}", NativeVision.problem == null)

    private val box = List(5) { ObstaclePoint(aheadM = 0.45f, leftM = -0.08f + it * 0.04f) }
    private val nowhere = LocalPose(xM = Float.NaN)

    private fun <T> kotlin(work: () -> T): T = NativeMemory.using(rust = false, work)
    private fun <T> rust(work: () -> T): T = NativeMemory.using(rust = true, work)

    @Test
    fun longDrives_areRememberedTheSame() {
        val r = NativeMemoryCheck.run(drives = 100, steps = 150)
        println(r.text)
        println(r.hits)
        assertTrue(r.text, r.isSame)
        // The drives must really have remembered something.
        assertTrue("${r.hits}", r.hits.values.all { it > 500 })
    }

    @Test
    fun theMemory_changesHandsInTheMiddleOfADrive_andLosesNothing() {
        var moves = 0
        for (seed in 1_000L until 1_050L) {
            val random = Random(seed)
            val alone = ObstacleMemory()
            val moved = ObstacleMemory()
            var n = 0
            NativeMemoryCheck.drive(seed, 150) { step ->
                n++
                val useRust = random.nextInt(4) != 0
                val before = moved.isInRust
                assertEquals("drive $seed, step $n", kotlin { step.on(alone) }, NativeMemory.using(useRust) { step.on(moved) })
                assertEquals(useRust, moved.isInRust)
                if (before != useRust) moves++
            }
        }
        assertTrue("$moves", moves > 500)
    }

    @Test
    fun afterARefusal_kotlinCarriesOnWithTheSameMemory() {
        for (seed in 2_000L until 2_030L) {
            val alone = ObstacleMemory()
            val refused = ObstacleMemory()
            val refusedAt = 20 + (seed % 50).toInt()
            var n = 0
            NativeMemoryCheck.drive(seed, 150) { step ->
                n++
                assertEquals("drive $seed, step $n", kotlin { step.on(alone) }, rust { step.on(refused) })
                if (n == refusedAt) {
                    assertTrue(refused.isInRust)
                    val before = NativeMemory.refused
                    // A question and a change that are no numbers: Kotlin answers both.
                    if (seed % 2 == 0L) {
                        assertEquals(kotlin { alone.positions(nowhere, step.nowMs) }, rust { refused.positions(nowhere, step.nowMs) })
                    } else {
                        val floor = listOf(ObstaclePoint(1f, Float.NaN), ObstaclePoint(1f, 0f))
                        kotlin { alone.floorSeen(step.pose, floor, step.nowMs) }
                        rust { refused.floorSeen(step.pose, floor, step.nowMs) }
                    }
                    assertEquals(before + 1, NativeMemory.refused)
                    assertFalse(refused.isInRust)
                }
            }
        }
    }

    @Test
    fun aRefusal_holdsUntilTheMemoryIsCleared() = rust {
        val memory = ObstacleMemory()
        repeat(4) { memory.add(box, LocalPose(), it * 60L) }
        val known = memory.positions(LocalPose(), 300L)
        assertTrue(memory.isInRust && known.isNotEmpty())
        memory.nearestAheadM(nowhere, 0f, 300L)
        assertEquals(known, memory.positions(LocalPose(), 300L))
        assertFalse(memory.isInRust)
        memory.clear()
        assertTrue(memory.positions(LocalPose(), 300L).isEmpty())
        assertTrue(memory.isInRust)
    }

    @Test
    fun theAppUsesIt_afterTheComparison_withWhatKotlinRememberedUntilThen() {
        val memory = ObstacleMemory()
        repeat(4) { i -> kotlin { memory.add(box, LocalPose(), i * 60L) } }
        val known = kotlin { memory.positions(LocalPose(), 300L) }
        assertFalse(memory.isInRust)
        assertTrue(NativeMemory.report, NativeMemory.awaitComparison() && NativeMemory.isAvailable)
        println(NativeMemory.report)
        assertEquals(known, memory.positions(LocalPose(), 300L))
        assertTrue(memory.isInRust && known.isNotEmpty())
    }

    @Test
    fun aHandleThatWasFreed_givesNull_alsoWhenFreedTwice() {
        val empty = ObstacleMemory.emptyWords()
        val held = NativeMemory.hold(empty)!!
        assertEquals(empty.toList(), held.words()!!.toList())
        held.free()
        held.free()
        assertNull(held.words())
        assertNull(held.add(box, 0f, LocalPose(), 0L))
        assertNull(held.positions(LocalPose(), 0L))
        assertNull(held.nearestAhead(LocalPose(), 0f, 0.2f, 0L))
        assertNull(held.clear())
        assertNull("too short", NativeMemory.hold(LongArray(3)))
        assertNotNull(NativeMemory.hold(empty))
    }

    @Test
    fun severalThreads_mayUseOneMemory() {
        val memory = ObstacleMemory()
        val problem = AtomicReference<Throwable?>()
        val threads = List(4) { t ->
            thread {
                try {
                    // One of them always wants Kotlin, so that the memory keeps changing hands.
                    NativeMemory.using(rust = t != 0) {
                        repeat(300) { i ->
                            memory.add(box, LocalPose(), i.toLong())
                            memory.positions(LocalPose(), i.toLong())
                            memory.hiddenPositions(LocalPose(), i.toLong())
                        }
                    }
                } catch (e: Throwable) {
                    problem.set(e)
                }
            }
        }
        threads.forEach { it.join() }
        assertNull(problem.get()?.toString(), problem.get())
        assertTrue(kotlin { memory.positions(LocalPose(), 300L) }.isNotEmpty())
    }
}
