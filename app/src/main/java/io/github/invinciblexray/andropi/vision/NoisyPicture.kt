package io.github.invinciblexray.andropi.vision

import io.github.invinciblexray.andropi.core.model.CameraFrame
import java.nio.ByteBuffer
import kotlin.math.sqrt

/**
 * A camera in a dark room gives a grainy picture. The grain hides the pattern of the floor, so that
 * the way driven is measured far too short. Averaging 5 x 5 pixels takes most of the grain away and
 * leaves the larger pattern. A clean picture is not touched.
 */
internal object NoisyPicture {
    /** Standard deviation, in steps of 0..255, from which the grain disturbs the tracking. */
    const val MIN_NOISE = 4f
    private const val STEP = 24
    private const val SIDE = 6

    fun smoothed(frame: CameraFrame): CameraFrame {
        val luma = frame.luma ?: return frame
        if (noise(luma, frame.width, frame.height) < MIN_NOISE) return frame
        return frame.copy(yBuffer = ByteBuffer.wrap(average5(luma, frame.width, frame.height)), yRowStride = frame.width, yPixelStride = 1)
    }

    /**
     * Grain of the smoothest fifth of small patches: grain is everywhere, a pattern is not. The
     * difference of neighbours is used, so that a slow change of brightness does not count.
     */
    fun noise(luma: ByteArray, width: Int, height: Int): Float {
        NativeVision.noise(luma, width, height)?.let { return it }
        val found = ArrayList<Float>()
        for (y in 0 until height - SIDE step STEP) for (x in 0 until width - SIDE - 1 step STEP) {
            var sum = 0
            for (j in 0 until SIDE) {
                val o = (y + j) * width + x
                for (i in 0 until SIDE) {
                    val d = (luma[o + i + 1].toInt() and 0xFF) - (luma[o + i].toInt() and 0xFF)
                    sum += d * d
                }
            }
            found.add(sqrt(sum / (2f * SIDE * SIDE)))
        }
        if (found.isEmpty()) return 0f
        found.sort()
        return found[found.size / 5]
    }

    /** Mean of 5 x 5 pixels, first along the rows, then along the columns. The border stays as it is. */
    private fun average5(luma: ByteArray, w: Int, h: Int): ByteArray {
        NativeVision.average(luma, w, h)?.let { return it }
        val rows = IntArray(w * h)
        for (y in 0 until h) {
            val o = y * w
            var s = 0
            for (x in 0 until 5) s += luma[o + x].toInt() and 0xFF
            for (x in 2 until w - 2) {
                rows[o + x] = s
                if (x + 3 < w) s += (luma[o + x + 3].toInt() and 0xFF) - (luma[o + x - 2].toInt() and 0xFF)
            }
        }
        val out = luma.copyOf()
        val sums = IntArray(w)
        for (y in 0 until 5) for (x in 0 until w) sums[x] += rows[y * w + x]
        for (y in 2 until h - 2) {
            for (x in 2 until w - 2) out[y * w + x] = ((sums[x] + 12) / 25).toByte()
            if (y + 3 < h) for (x in 0 until w) sums[x] += rows[(y + 3) * w + x] - rows[(y - 2) * w + x]
        }
        return out
    }
}
