package io.github.invinciblexray.andropi.sensors

import io.github.invinciblexray.andropi.core.Units
import io.github.invinciblexray.andropi.vision.NativeVision
import java.nio.ByteBuffer

/**
 * Output of the on-device visibility heuristic.
 *
 * This is a **deterministic image statistic**, not a machine-learning model. It is the
 * same arithmetic the backend runs in `Robo Web App/backend/app/ai/visibility.py`; the UI
 * labels it "Prototype visibility estimation" for exactly that reason. It correlates with
 * fog but also reacts to darkness, a low-texture wall, and a dirty lens.
 */
data class VisibilityResult(
  /** Blended score, 0..1. Higher = clearer. */
  val score: Float,
  /** `std / mean` — fog flattens this first. */
  val contrast: Float,
  /** Laplacian variance (3×3 aperture). */
  val sharpness: Float,
  /** `(max - min) / 255`. */
  val dynamicRange: Float,
  /** `mean / 255`, reported so darkness can be distinguished from fog. */
  val brightness: Float,
  val width: Int,
  val height: Int,
  val timestamp: Long,
) {
  /** Bands mirror `SafetyThresholds.visibility_*` in `backend/app/core/config.py`. */
  val band: VisibilityBand
    get() =
      when {
        score < 0.10f -> VisibilityBand.STOP
        score < 0.15f -> VisibilityBand.VERY_LOW
        score < 0.35f -> VisibilityBand.LOW
        else -> VisibilityBand.CLEAR
      }

  /** Too dark to tell a plain wall from a covered lens. */
  val isDark: Boolean get() = brightness < 0.12f

  val percent: Int get() = (score * 100f + 0.5f).toInt()
}

enum class VisibilityBand(val label: String) {
  CLEAR("CLEAR"),
  LOW("LOW"),
  VERY_LOW("VERY LOW"),
  STOP("STOP THRESHOLD"),
}

/**
 * Port of the backend's visibility heuristic, kept numerically aligned on purpose.
 *
 * `score = 0.5·contrast_n + 0.3·sharpness_n + 0.2·dynamic_range`, with
 * `contrast_n = min(contrast / 0.6, 1)` and `sharpness_n = min(laplacianVar / 500, 1)`.
 *
 * The `/500` divisor is the backend's **OpenCV** branch (`visibility.py:68`); the
 * numpy-only fallback divides by 300. The backend venv for this project has OpenCV 4.9
 * installed, so `/500` is the live path and the one replicated here.
 *
 * Expect the phone's number and the backend's number for the same instant to differ by a
 * few percent: the phone scores the raw Y plane while the backend scores the JPEG-encoded
 * copy that was uploaded, and JPEG quantisation slightly lowers Laplacian variance. Both
 * are shown in the UI rather than hidden, so the discrepancy is visible instead of
 * surprising.
 */
object VisibilityEstimator {

  private const val CONTRAST_SCALE = 0.6f
  private const val SHARPNESS_SCALE = 500.0f
  private const val SLOW_INTERVAL_MS = 250L

  /**
   * Scores a CameraX `YUV_420_888` luminance plane.
   *
   * @param y the Y plane buffer (may be padded — [rowStride] / [pixelStride] handle it)
   */
  fun fromLuminance(
    y: ByteBuffer,
    width: Int,
    height: Int,
    rowStride: Int,
    pixelStride: Int,
    timestamp: Long,
  ): VisibilityResult? {
    if (width <= 2 || height <= 2 || y.limit() < (height - 1) * rowStride + (width - 1) * pixelStride + 1) return null
    val luma = ByteArray(width * height)
    val from = y.duplicate()
    if (pixelStride == 1 && rowStride == width) {
      from.position(0)
      from.get(luma)
    } else {
      for (row in 0 until height) for (col in 0 until width) luma[row * width + col] = y.get(row * rowStride + col * pixelStride)
    }
    return of(NativeVision.clearness(luma, width, height) ?: sums(luma, width, height), width, height, timestamp)
  }

  /**
   * How often to measure. One unclear picture must not count for longer than it lasts, and the camera going
   * blind must show at once; without the library that would cost too much for every picture.
   */
  val intervalMs: Long get() = if (NativeVision.isAvailable) 0L else SLOW_INTERVAL_MS

  /** Pure entry point — no Android types, fully unit-testable. */
  fun fromGray(gray: FloatArray, width: Int, height: Int, timestamp: Long): VisibilityResult? {
    val n = width * height
    if (n <= 0 || gray.size < n) return null
    var sum = 0.0
    var sumSq = 0.0
    var min = Float.MAX_VALUE
    var max = -Float.MAX_VALUE
    for (i in 0 until n) {
      val v = gray[i]
      sum += v
      sumSq += v.toDouble() * v
      if (v < min) min = v
      if (v > max) max = v
    }
    val edges = if (width < 3 || height < 3) doubleArrayOf(0.0, 0.0) else edges(width, height) { gray[it].toDouble() }
    return of(doubleArrayOf(sum, sumSq, min.toDouble(), max.toDouble(), edges[0], edges[1]), width, height, timestamp)
  }

  /** Sum and sum of squares of the brightness, darkest, brightest, sum and sum of squares of the Laplacian. */
  internal fun sums(luma: ByteArray, width: Int, height: Int): DoubleArray {
    var sum = 0L
    var sumSq = 0L
    var min = 255
    var max = 0
    for (i in 0 until width * height) {
      val v = luma[i].toInt() and 0xFF // Y is unsigned 0..255; Kotlin Bytes are signed.
      sum += v
      sumSq += v * v
      if (v < min) min = v
      if (v > max) max = v
    }
    val edges = edges(width, height) { (luma[it].toInt() and 0xFF).toDouble() }
    return doubleArrayOf(sum.toDouble(), sumSq.toDouble(), min.toDouble(), max.toDouble(), edges[0], edges[1])
  }

  private fun of(sums: DoubleArray, width: Int, height: Int, timestamp: Long): VisibilityResult {
    val n = width * height
    val mean = sums[0] / n
    // Population standard deviation — matches numpy's ddof=0 default.
    val std = Math.sqrt((sums[1] / n - mean * mean).coerceAtLeast(0.0))
    val contrast = (std / (mean + 1e-6)).toFloat()
    val sharp = variance(sums[4], sums[5], n)
    val dynRange = ((sums[3] - sums[2]) / 255).toFloat()

    val contrastN = minOf(contrast / CONTRAST_SCALE, 1f)
    val sharpN = minOf(sharp / SHARPNESS_SCALE, 1f)
    val score = Units.clamp(0.5f * contrastN + 0.3f * sharpN + 0.2f * dynRange)

    return VisibilityResult(
      score = score,
      contrast = contrast,
      sharpness = sharp,
      dynamicRange = dynRange,
      brightness = (mean / 255.0).toFloat(),
      width = width,
      height = height,
      timestamp = timestamp,
    )
  }

  private fun variance(sum: Double, sumSq: Double, n: Int): Float {
    val mean = sum / n
    return (sumSq / n - mean * mean).coerceAtLeast(0.0).toFloat()
  }

  /**
   * Variance of the 3×3 Laplacian response, replicating
   * `cv2.Laplacian(gray, CV_32F).var()`.
   *
   * Kernel `[[0,1,0],[1,-4,1],[0,1,0]]` (OpenCV's `ksize=1` aperture) with
   * `BORDER_REFLECT_101` edge handling and population variance over *all* pixels,
   * borders included — the same set numpy's `.var()` averages over.
   */
  fun laplacianVariance(gray: FloatArray, width: Int, height: Int): Float {
    if (width < 3 || height < 3) return 0f
    val e = edges(width, height) { gray[it].toDouble() }
    return variance(e[0], e[1], width * height)
  }

  /** Sum and sum of squares of the 3×3 Laplacian. */
  private inline fun edges(width: Int, height: Int, at: (Int) -> Double): DoubleArray {
    var sum = 0.0
    var sumSq = 0.0
    for (row in 0 until height) {
      val rowUp = reflect101(row - 1, height) * width
      val rowDown = reflect101(row + 1, height) * width
      val rowMid = row * width
      for (col in 0 until width) {
        val left = at(rowMid + reflect101(col - 1, width))
        val right = at(rowMid + reflect101(col + 1, width))
        val v = at(rowUp + col) + at(rowDown + col) + left + right - 4 * at(rowMid + col)
        sum += v
        sumSq += v * v
      }
    }
    return doubleArrayOf(sum, sumSq)
  }

  /** `BORDER_REFLECT_101`: index −1 maps to 1, index n maps to n−2. */
  private fun reflect101(i: Int, n: Int): Int =
    when {
      i < 0 -> -i
      i >= n -> 2 * n - i - 2
      else -> i
    }
}

