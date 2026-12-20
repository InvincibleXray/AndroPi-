package io.github.invinciblexray.andropi.vision

import io.github.invinciblexray.andropi.core.model.CameraFrame
import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Test
import java.nio.ByteBuffer

class ShiTomasiFeatureDetectorTest {

    private fun createSyntheticFrame(width: Int = 100, height: Int = 100): Pair<CameraFrame, ByteBuffer> {
        val buf = ByteBuffer.allocate(width * height)
        // Draw high contrast box with clear corners in center
        for (y in 0 until height) {
            for (x in 0 until width) {
                val value = if (x in 30..70 && y in 30..70) 240.toByte() else 16.toByte()
                buf.put(value)
            }
        }
        buf.flip()
        val frame = CameraFrame(
            sequenceNumber = 1L,
            timestampNs = 1_000_000_000L,
            width = width,
            height = height,
            yBuffer = buf,
            yRowStride = width,
            yPixelStride = 1,
        )
        return Pair(frame, buf)
    }

    @Test
    fun detect_findsCornersInSyntheticHighContrastPattern() {
        val (frame, _) = createSyntheticFrame(100, 100)
        val detector = ShiTomasiFeatureDetector(minQuality = 0.01f, sampleStep = 1, borderMargin = 5)
        val features = detector.detect(frame, maxFeatures = 20)

        assertTrue("Expected to detect corners, found ${features.size}", features.isNotEmpty())
        for (f in features) {
            assertTrue("Corner X ${f.x} must be within bounds", f.x in 5.0f..95.0f)
            assertTrue("Corner Y ${f.y} must be within bounds", f.y in 5.0f..95.0f)
            assertTrue("Response must be positive", f.response > 0f)
        }
    }

    @Test
    fun detect_flatImage_returnsEmpty() {
        val width = 100
        val height = 100
        val buf = ByteBuffer.allocate(width * height)
        for (i in 0 until width * height) {
            buf.put(128.toByte())
        }
        buf.flip()

        val frame = CameraFrame(
            sequenceNumber = 1L,
            timestampNs = 1_000_000_000L,
            width = width,
            height = height,
            yBuffer = buf,
            yRowStride = width,
            yPixelStride = 1,
        )

        val detector = ShiTomasiFeatureDetector()
        val features = detector.detect(frame, maxFeatures = 20)
        assertTrue("Flat image should yield 0 features", features.isEmpty())
    }

    @Test
    fun detect_respectsMaxFeaturesLimit() {
        val (frame, _) = createSyntheticFrame(200, 200)
        val detector = ShiTomasiFeatureDetector(sampleStep = 1)
        val features = detector.detect(frame, maxFeatures = 5)

        assertTrue("Should not exceed max features", features.size <= 5)
    }

    /** The plain definition: gradients of the whole 5x5 patch, read pixel by pixel. */
    private fun plainScore(b: ByteBuffer, stride: Int, x: Int, y: Int): Float {
        var a = 0f; var c = 0f; var d = 0f
        for (dy in -2..2) for (dx in -2..2) {
            val o = (y + dy) * stride + x + dx
            fun p(i: Int) = b.get(i).toInt() and 0xFF
            val ix = (p(o + 1) - p(o - 1)) * 0.5f
            val iy = (p(o + stride) - p(o - stride)) * 0.5f
            a += ix * ix; c += ix * iy; d += iy * iy
        }
        return (a + d - kotlin.math.sqrt((a - d) * (a - d) + 4f * c * c)) * 0.5f
    }

    @Test
    fun runningSums_giveExactlyThePlainScore_alsoWithPaddedRows() {
        val w = 160; val h = 120; val stride = 176
        val random = java.util.Random(7)
        val buffer = ByteBuffer.allocateDirect(stride * h)
        for (i in 0 until stride * h) buffer.put(random.nextInt(256).toByte())
        buffer.flip()
        val frame = CameraFrame(sequenceNumber = 1, timestampNs = 1, width = w, height = h, yBuffer = buffer.asReadOnlyBuffer(), yRowStride = stride)
        val points = ShiTomasiFeatureDetector().detect(frame, 120)
        org.junit.Assert.assertTrue("found ${points.size}", points.size > 60)
        for (p in points) org.junit.Assert.assertEquals(plainScore(buffer, stride, p.x.toInt(), p.y.toInt()), p.response, 0f)
        val best = (12 until 28 step 2).maxOf { y -> (12 until 29 step 2).maxOf { x -> plainScore(buffer, stride, x, y) } }
        org.junit.Assert.assertEquals("the strongest corner of the first bucket comes first", best, points[0].response, 0f)
    }
}
