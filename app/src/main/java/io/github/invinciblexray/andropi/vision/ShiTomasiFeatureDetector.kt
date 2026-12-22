package io.github.invinciblexray.andropi.vision

import io.github.invinciblexray.andropi.core.model.CameraFrame
import java.nio.ByteBuffer
import kotlin.math.max
import kotlin.math.min
import kotlin.math.sqrt

/**
 * Interface for 2D visual feature detection on [CameraFrame].
 */
interface FeatureDetector {
    fun detect(frame: CameraFrame, maxFeatures: Int = 150): List<FeaturePoint>
}

/**
 * High-performance Shi-Tomasi (Good Features to Track) corner detector.
 *
 * Computes structure tensor eigenvalues directly on the raw luminance Y-buffer:
 * - Zero RGB / Bitmap conversion
 * - Minimum eigenvalue score: R = min(lambda1, lambda2)
 * - Spatial bucket / grid-based non-maximum suppression for uniform field-of-view coverage
 * - Border exclusion margin
 */
class ShiTomasiFeatureDetector(
    val minQuality: Float = 0.01f,
    val minDistance: Int = 10,
    val patchRadius: Int = 2,
    val borderMargin: Int = 12,
    val sampleStep: Int = 2,
) : FeatureDetector {

    override fun detect(frame: CameraFrame, maxFeatures: Int): List<FeaturePoint> {
        val luma = frame.luma ?: return emptyList()
        val width = frame.width
        val height = frame.height

        if (width < borderMargin * 2 || height < borderMargin * 2) return emptyList()
        NativeVision.corners(luma, width, height, maxFeatures, minQuality, minDistance, patchRadius, borderMargin, sampleStep)?.let { return it }

        val startX = borderMargin
        val endX = width - borderMargin
        val startY = borderMargin
        val endY = height - borderMargin

        // Step 1: Scan candidates and find max eigenvalue response for relative thresholding
        var maxScore = 0.0f
        val candidates = ArrayList<FeaturePoint>(maxFeatures * 2)

        // Grid bucketing: 8 horizontal x 6 vertical buckets
        val numCols = 8
        val numRows = 6
        val bucketWidth = (endX - startX) / numCols
        val bucketHeight = (endY - startY) / numRows
        val buckets = Array(numRows * numCols) { ArrayList<FeaturePoint>() }

        val r = patchRadius
        val side = 2 * r + 1

        // Gradient products summed over the patch height for every column. Moving on by sampleStep
        // columns then only needs a short row of sums instead of the whole patch again.
        // Whole numbers (4 x the real value) keep the result exact.
        val sxx = IntArray(width)
        val sxy = IntArray(width)
        val syy = IntArray(width)

        var y = startY
        while (y < endY) {
            for (px in startX - r until endX + r) {
                var xx = 0; var xy = 0; var yy = 0
                var o = (y - r) * width + px
                repeat(side) {
                    val ix = (luma[o + 1].toInt() and 0xFF) - (luma[o - 1].toInt() and 0xFF)
                    val iy = (luma[o + width].toInt() and 0xFF) - (luma[o - width].toInt() and 0xFF)
                    xx += ix * ix; xy += ix * iy; yy += iy * iy
                    o += width
                }
                sxx[px] = xx; sxy[px] = xy; syy[px] = yy
            }
            var x = startX
            while (x < endX) {
                // 2x2 structure tensor M over the patch
                var xx = 0; var xy = 0; var yy = 0
                for (px in x - r..x + r) { xx += sxx[px]; xy += sxy[px]; yy += syy[px] }
                val m00 = xx * 0.25f
                val m01 = xy * 0.25f
                val m11 = yy * 0.25f

                // Minimum eigenvalue of [m00 m01; m01 m11]
                val trace = m00 + m11
                val diff = m00 - m11
                val disc = sqrt(diff * diff + 4.0f * m01 * m01)
                val lambdaMin = (trace - disc) * 0.5f

                if (lambdaMin > 10.0f) { // base noise floor
                    if (lambdaMin > maxScore) {
                        maxScore = lambdaMin
                    }
                    val pt = FeaturePoint(x.toFloat(), y.toFloat(), lambdaMin)
                    val c = min(numCols - 1, max(0, (x - startX) / bucketWidth))
                    val rIdx = min(numRows - 1, max(0, (y - startY) / bucketHeight))
                    buckets[rIdx * numCols + c].add(pt)
                }

                x += sampleStep
            }
            y += sampleStep
        }

        if (maxScore <= 0.0f) return emptyList()

        val scoreThreshold = maxScore * minQuality
        val quotaPerBucket = max(1, (maxFeatures / (numCols * numRows)) + 1)
        val selected = ArrayList<FeaturePoint>(maxFeatures)

        for (b in buckets) {
            if (b.isEmpty()) continue
            b.sortByDescending { it.response }
            var addedFromBucket = 0
            for (candidate in b) {
                if (candidate.response < scoreThreshold) break
                // Distance suppression against already selected points in bucket
                var isFarEnough = true
                for (sel in selected) {
                    val dX = candidate.x - sel.x
                    val dY = candidate.y - sel.y
                    if (dX * dX + dY * dY < minDistance * minDistance) {
                        isFarEnough = false
                        break
                    }
                }
                if (isFarEnough) {
                    selected.add(candidate)
                    addedFromBucket++
                    if (addedFromBucket >= quotaPerBucket) break
                }
            }
            if (selected.size >= maxFeatures) break
        }

        return selected.take(maxFeatures)
    }
}

