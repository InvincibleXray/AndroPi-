package io.github.invinciblexray.andropi.vision

import io.github.invinciblexray.andropi.core.model.CameraFrame
import io.github.invinciblexray.andropi.sensors.VisibilityEstimator
import java.nio.ByteBuffer
import java.util.Random
import kotlin.math.sin

/** Compares the Rust loops with the Kotlin ones on this phone, see [NativeVision]. Takes less than a second. */
internal object NativeVisionCheck {
    data class Result(val isSame: Boolean, val text: String)

    private const val W = 640
    private const val H = 480
    private const val ROUNDS = 5

    /** A pattern with hard edges and grain, moved by ([dx], [dy]) pixels. */
    private fun picture(dx: Float, dy: Float, seed: Long): CameraFrame {
        val random = Random(seed)
        val b = ByteArray(W * H)
        val across = FloatArray(W) { sin((it - dx) / 7f) }
        for (y in 0 until H) {
            val down = sin((y - dy) / 9f)
            for (x in 0 until W) {
                val edge = if ((((x - dx).toInt() / 40) + ((y - dy).toInt() / 40)) % 5 == 0) 20f else 128 + 60 * across[x] * down
                b[y * W + x] = (edge + random.nextInt(25) - 12).toInt().coerceIn(0, 255).toByte()
            }
        }
        return CameraFrame(sequenceNumber = seed, timestampNs = seed, width = W, height = H, yBuffer = ByteBuffer.wrap(b))
    }

    /** Must be called while [NativeVision.isAvailable] is false, so that the normal functions run in Kotlin. */
    fun run(): Result {
        val prev = picture(0f, 0f, 1)
        val now = picture(11f, 4f, 2)
        val luma = prev.luma!!
        val detector = ShiTomasiFeatureDetector()
        val lk = LucasKanadeOpticalFlow()
        val a = SmallImage.of(prev)!!
        val b = SmallImage.of(now)!!
        val points = detector.detect(prev, 150)
        val turn = TurnFlow(0.02f, 550f, W / 2f, H / 2f, 0.002f, -0.004f)
        val different = ArrayList<String>()
        val times = ArrayList<String>()

        fun <T> compare(name: String, kotlin: () -> T, rust: () -> T?, isSame: (T, T) -> Boolean) {
            var k = kotlin()
            var r = rust()
            val best = longArrayOf(Long.MAX_VALUE, Long.MAX_VALUE)
            repeat(ROUNDS) {
                val start = System.nanoTime()
                k = kotlin()
                val middle = System.nanoTime()
                r = rust()
                best[0] = minOf(best[0], middle - start)
                best[1] = minOf(best[1], System.nanoTime() - middle)
            }
            val answer = r
            if (answer == null || !isSame(k, answer)) different.add(name)
            times.add("$name ${best[0] / 10_000 / 100f} -> ${best[1] / 10_000 / 100f}")
        }

        compare("corners", { detector.detect(prev, 150) }, {
            NativeVision.cornersNow(luma, W, H, 150, detector.minQuality, detector.minDistance, detector.patchRadius, detector.borderMargin, detector.sampleStep)
        }) { k, r -> k.size >= 50 && k == r }
        compare("grain", { NoisyPicture.noise(luma, W, H) }, { NativeVision.noiseNow(luma, W, H) }) { k, r -> k > NoisyPicture.MIN_NOISE && k.toRawBits() == r.toRawBits() }
        compare("smoothing", { NoisyPicture.smoothed(prev).luma!! }, { NativeVision.averageNow(luma, W, H) }) { k, r -> k.contentEquals(r) }
        compare("visibility", { VisibilityEstimator.sums(luma, W, H) }, { NativeVision.clearnessNow(luma, W, H) }) { k, r -> k[1] > 0 && k.contentEquals(r) }
        compare("small", { SmallImage.of(prev)!!.px }, { NativeVision.smallNow(luma, W, H) }) { k, r -> k.contentEquals(r) }
        compare("tracking", {
            lk.trackFrom(prev, now, points) { p -> SmallImage.coarse(a, b, p.x, p.y, turn.dx(p.x, p.y), turn.dy(p.x, p.y)) }
        }, { NativeVision.trackNow(lk, prev, now, a, b, points, turn::dx, turn::dy) }) { k, r -> k.count { it.isValid } >= 20 && k == r }

        val ms = "ms Kotlin -> Rust: " + times.joinToString(", ")
        return if (different.isEmpty()) Result(true, "Rust vision in use, same numbers as Kotlin on this phone. $ms")
        else Result(false, "Rust vision not used, other numbers than Kotlin in: ${different.joinToString()}. $ms")
    }
}
