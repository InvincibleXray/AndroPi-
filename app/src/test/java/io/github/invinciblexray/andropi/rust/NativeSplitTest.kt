package io.github.invinciblexray.andropi.rust

import io.github.invinciblexray.andropi.core.model.CameraFrame
import io.github.invinciblexray.andropi.core.model.CameraGeometry
import io.github.invinciblexray.andropi.vision.FlowVector
import io.github.invinciblexray.andropi.vision.GeometricVisionPipeline
import io.github.invinciblexray.andropi.vision.NativeVision
import org.junit.After
import org.junit.Assert.assertEquals
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Assume.assumeTrue
import org.junit.Before
import org.junit.Test
import java.nio.ByteBuffer
import java.util.Random

/**
 * The Rust version of telling the floor from things must give exactly the numbers of the Kotlin one. Needs the
 * library for this PC (ROBOBRAIN_LIBRARY, see rust/README.md); without it these tests are skipped.
 */
class NativeSplitTest {
    private val pipeline = GeometricVisionPipeline()

    @Before
    fun library() {
        assumeTrue("no library: ${NativeVision.problem}", NativeVision.problem == null)
        // The function of the app then works in Kotlin.
        NativeSplit.isOn = false
    }

    @After
    fun on() { NativeSplit.isOn = true }

    private fun Random.between(low: Float, high: Float) = low + nextFloat() * (high - low)

    private fun assertSame(what: String, task: NativeSplitCheck.Task) {
        val rust = task.inRust()
        assertNotNull("$what: refused", rust)
        assertEquals(what, task.inApp(pipeline), rust)
    }

    @Test
    fun manyMadeUpDrives_areSplitTheSame() {
        val r = NativeSplitCheck.run(rounds = 3000, w = 160, h = 120)
        println("$r")
        assertTrue(r.text, r.isSame)
        assertTrue("$r", r.withFloor > 100 && r.withObstacles > 100)
    }

    /** Points anywhere, also outside the picture, in pictures of any size, with settings that make no sense. */
    @Test
    fun strangePointsPicturesAndSettings_areSplitTheSame() {
        for (seed in 0 until 3000) {
            val random = Random(seed * 31L + 5)
            val w = 1 + random.nextInt(if (random.nextBoolean()) 6 else 90)
            val h = 1 + random.nextInt(if (random.nextBoolean()) 6 else 90)
            val light = ByteArray(w * h)
            if (random.nextInt(5) != 0) random.nextBytes(light)
            val far = if (random.nextInt(4) == 0) 1e9f else 60f
            val vectors = List(random.nextInt(60)) {
                val x = random.between(-far, w + far)
                val y = random.between(-far, h + far)
                val move = if (random.nextInt(5) == 0) 0f else 8f
                FlowVector(x, y, x + random.between(-move, move), y + random.between(-move, move))
            }
            val geometry = CameraGeometry(random.between(0f, 1f), 0f, random.between(20f, 120f), random.between(20f, 120f), isCalibrated = true)
            val picture = CameraFrame(sequenceNumber = 1, timestampNs = 1, width = w, height = h, yBuffer = ByteBuffer.wrap(light))
            assertSame("seed $seed", NativeSplitCheck.Task(
                picture, vectors, geometry, random.between(-100f, 100f), random.between(0.03f, 2f), if (random.nextInt(9) == 0) 0f else random.between(0f, 0.5f),
                random.between(-20f, w + 20f), random.between(-20f, h + 20f), random.nextBoolean(),
            ))
        }
    }

    @Test
    fun aPaddedPicture_isSplitTheSame() {
        for (seed in 0 until 50) {
            val t = NativeSplitCheck.task(Random(seed.toLong()), 160, 120)
            val luma = t.picture.luma!!
            val padded = ByteArray(120 * (160 + 5) * 2) { 77 }
            for (y in 0 until 120) for (x in 0 until 160) padded[(y * (160 + 5) + x) * 2] = luma[y * 160 + x]
            val picture = CameraFrame(sequenceNumber = 1, timestampNs = 1, width = 160, height = 120, yBuffer = ByteBuffer.wrap(padded), yRowStride = (160 + 5) * 2, yPixelStride = 2)
            val same = NativeSplitCheck.Task(picture, t.vectors, t.geometry, t.pitchDeg, t.speedMps, t.dtSec, t.foeX, t.foeY, t.grainy)
            assertSame("seed $seed", same)
            assertEquals(t.inRust(), same.inRust())
        }
    }

    @Test
    fun whatIsWrong_isRefused_andNoPointsAreFine() {
        val t = NativeSplitCheck.task(Random(1), 160, 120)
        fun rust(
            picture: CameraFrame = t.picture, vectors: List<FlowVector> = t.vectors, pitchDeg: Float = t.pitchDeg, foeX: Float = t.foeX, width: Int = 160, radius: Int = 4,
        ) = NativeSplit.splitNow(picture, vectors, t.geometry, pitchDeg, t.speedMps, t.dtSec, foeX, t.foeY, width, 120, 0.5f, false, radius)
        assertNotNull(rust())
        assertEquals(GeometricVisionPipeline.FloorSplit(emptyList(), null, null, null), rust(vectors = emptyList()))
        assertNull(rust(vectors = listOf(FlowVector(10f, 20f, Float.NaN, 21f))))
        assertNull(rust(pitchDeg = Float.NaN))
        assertNull(rust(foeX = Float.POSITIVE_INFINITY))
        assertNull(rust(width = 161))
        assertNull(rust(radius = -1))
        assertNull(rust(picture = CameraFrame(sequenceNumber = 1, timestampNs = 1, width = 160, height = 120)))
    }

    @Test
    fun theAppUsesIt_afterTheComparison() {
        NativeSplit.isOn = true
        val isUsed = NativeSplit.awaitComparison() && NativeSplit.isAvailable
        println(NativeSplit.report)
        assertTrue(NativeSplit.report, isUsed)
        val t = NativeSplitCheck.task(Random(2), 160, 120)
        assertEquals(t.inRust(), t.inApp(pipeline))
    }
}
