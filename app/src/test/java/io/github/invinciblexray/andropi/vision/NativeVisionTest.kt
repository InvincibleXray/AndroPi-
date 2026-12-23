package io.github.invinciblexray.andropi.vision

import io.github.invinciblexray.andropi.core.model.CameraFrame
import io.github.invinciblexray.andropi.sensors.VisibilityEstimator
import java.nio.ByteBuffer
import java.util.Random
import kotlin.math.sin
import org.junit.After
import org.junit.Assert.assertArrayEquals
import org.junit.Assert.assertEquals
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Assume.assumeTrue
import org.junit.Test

/**
 * The Rust loops must give exactly the numbers of the Kotlin ones, not nearly the same. Needs the library
 * for this PC (ROBOBRAIN_LIBRARY, see rust/README.md); without it these tests are skipped.
 */
class NativeVisionTest {
    @After
    fun on() { NativeVision.isOn = true }

    private fun <T> both(work: () -> T): Pair<T, T> {
        assumeTrue("no library: ${NativeVision.problem}", NativeVision.problem == null)
        NativeVision.isOn = false
        val kotlin = work()
        NativeVision.isOn = true
        return Pair(kotlin, work())
    }

    /** Smooth pattern, blank parts, hard edges and grain, moved by ([dx], [dy]). */
    private fun picture(w: Int, h: Int, dx: Float, dy: Float, grain: Double, seed: Long): CameraFrame {
        val random = Random(seed)
        val b = ByteArray(w * h)
        for (y in 0 until h) for (x in 0 until w) {
            val u = x - dx
            val v = y - dy
            var value = 128 + 45 * sin(u / 7f) * sin(v / 9f) + 30 * sin((u + 2 * v) / 31f)
            if (u > w * 0.6f && v < h * 0.4f) value = 200f
            if ((u.toInt() / 40 + v.toInt() / 40) % 5 == 0) value = 20f
            b[y * w + x] = (value + random.nextGaussian() * grain).toInt().coerceIn(0, 255).toByte()
        }
        return CameraFrame(sequenceNumber = seed, timestampNs = seed, width = w, height = h, yBuffer = ByteBuffer.wrap(b))
    }

    private val sizes = listOf(640 to 480, 640 to 360, 320 to 240, 101 to 77, 40 to 40)

    @Test
    fun corners_areTheSame() {
        for ((w, h) in sizes) for (grain in listOf(0.0, 6.0)) {
            val frame = picture(w, h, 0f, 0f, grain, 1)
            for (max in listOf(150, 20)) {
                val (k, r) = both { ShiTomasiFeatureDetector().detect(frame, max) }
                assertEquals("$w x $h", k, r)
                if (w >= 320) assertTrue("${k.size}", k.size >= 10)
            }
        }
    }

    @Test
    fun grainAndSmoothing_areTheSame() {
        for ((w, h) in sizes) for (grain in listOf(0.0, 3.0, 12.0)) {
            val frame = picture(w, h, 0f, 0f, grain, 2)
            val (k, r) = both { NoisyPicture.noise(frame.luma!!, w, h) }
            assertEquals(k.toRawBits(), r.toRawBits())
            val (a, b) = both { NoisyPicture.smoothed(frame).luma!! }
            assertArrayEquals(a, b)
        }
    }

    @Test
    fun visibility_isTheSame_alsoInAPaddedPicture() {
        for ((w, h) in sizes) for (grain in listOf(0.0, 12.0)) {
            val luma = picture(w, h, 0f, 0f, grain, 6).luma!!
            val (k, r) = both { VisibilityEstimator.fromLuminance(ByteBuffer.wrap(luma), w, h, w, 1, 7L)!! }
            assertEquals(k, r)
            assertEquals(k, VisibilityEstimator.fromGray(FloatArray(w * h) { (luma[it].toInt() and 0xFF).toFloat() }, w, h, 7L))
            val padded = ByteArray(h * (w + 5) * 2)
            for (y in 0 until h) for (x in 0 until w) padded[(y * (w + 5) + x) * 2] = luma[y * w + x]
            assertEquals(k, VisibilityEstimator.fromLuminance(ByteBuffer.wrap(padded), w, h, (w + 5) * 2, 2, 7L))
        }
    }

    @Test
    fun smallPictures_areTheSame() {
        for ((w, h) in sizes) {
            val frame = picture(w, h, 0f, 0f, 5.0, 3)
            val (k, r) = both { SmallImage.of(frame)!!.px }
            assertArrayEquals(k, r, 0f)
        }
    }

    @Test
    fun trackedPoints_areTheSame_bitForBit() {
        var followed = 0
        for ((w, h) in sizes) for ((dx, dy) in listOf(0f to 0f, 1.7f to -0.6f, 11f to 4f, -48f to 2f)) for (grain in listOf(0.0, 8.0)) {
            val prev = picture(w, h, 0f, 0f, grain, 4)
            val now = picture(w, h, dx, dy, grain, 5)
            // Corners, and places at the rim and in blank parts, where nothing can be followed.
            val points = ShiTomasiFeatureDetector().detect(prev, 150) +
                (0 until 60).map { FeaturePoint((it * 37 % w).toFloat(), (it * 53 % h) + 0.4f) }
            val a = SmallImage.of(prev)!!
            val b = SmallImage.of(now)!!
            val turn = TurnFlow(dx / 550f, 550f, w / 2f, h / 2f, 0.002f, -0.004f)
            for (lk in listOf(LucasKanadeOpticalFlow(), LucasKanadeOpticalFlow(windowRadius = 7))) {
                val (k, r) = both {
                    NativeVision.track(lk, prev, now, a, b, points, turn::dx, turn::dy)
                        ?: lk.trackFrom(prev, now, points) { p -> SmallImage.coarse(a, b, p.x, p.y, turn.dx(p.x, p.y), turn.dy(p.x, p.y)) }
                }
                assertEquals("$w x $h moved $dx $dy grain $grain", k, r)
                followed += k.count { it.isValid }
            }
        }
        assertTrue("$followed", followed > 1_000)
    }

    @Test
    fun wrongSizes_giveNull_notACrash() {
        assumeTrue(NativeVision.problem == null)
        assertNull(NativeVision.small(ByteArray(10), 640, 480))
        assertNull(NativeVision.noise(ByteArray(0), 0, 0))
        assertNull(NativeVision.corners(ByteArray(640 * 480), 640, 480, 150, 0.01f, 10, 12, 12, 2))
        assertEquals(0, NativeVision.corners(ByteArray(640 * 480), 640, 480, 150, 0.01f, 10, 2, 12, 2)!!.size)
    }

    @Test
    fun theCheckOnThePhone_comparesAndAllowsTheLibrary() {
        assumeTrue(NativeVision.problem == null)
        assertTrue(NativeVision.awaitComparison() && NativeVision.isAvailable)
        println(NativeVision.report)
        assertTrue(NativeVision.report, NativeVision.report.startsWith("Rust vision in use"))
    }
}
