package io.github.invinciblexray.andropi.vision

import io.github.invinciblexray.andropi.core.model.CameraFrame
import io.github.invinciblexray.andropi.core.model.CameraGeometry
import io.github.invinciblexray.andropi.fusion.Point2D
import kotlin.math.abs
import kotlin.math.ceil
import kotlin.math.cos
import kotlin.math.floor
import kotlin.math.max
import kotlin.math.min
import kotlin.math.sin
import kotlin.math.sqrt
import kotlin.math.tan

/**
 * One upright thin leg seen in a camera picture.
 *
 * [foot] is on the floor in the rover frame (x ahead, y left), matching [WallFoot].
 * [fromColumn] is inclusive and [toColumn] is exclusive at [footRow], so `toColumn - fromColumn`
 * is the pixel width used for [widthM].
 */
data class Leg(
    val foot: Point2D,
    val widthM: Float,
    val footRow: Int,
    val fromColumn: Int,
    val toColumn: Int,
)

/**
 * Finds thin upright legs (chairs, tables) from one luma frame.
 *
 * The floor never rises above the horizon, so opposite vertical edges in a band above the horizon
 * belong to something taller than the lens. Each pair with an even interior distinct from both
 * sides is tracked down below the horizon along the exact vertical-edge perspective projection
 * until both edges end at the foot. Checking pixel width against the foot distance rejects wide
 * boxes, far wall stripes, and tile patterns. When evidence is unclear nothing is reported,
 * because a false leg blocks a free path.
 *
 * Not thread-safe: reuses primitive scratch arrays to stay well under 2 ms per 640x480 frame on a
 * phone. Call from one thread at a time only.
 */
object LegFinder {
    private const val MIN_FRAME_WIDTH = 32
    private const val MIN_FRAME_HEIGHT = 32
    private const val MAX_ABS_PITCH_DEG = 85f
    private const val MIN_HORIZON_RATIO = 0.03f
    private const val MAX_HORIZON_RATIO = 0.90f

    // Band above the horizon; the 2% margin keeps floor tiles out under slight pitch error.
    private const val BAND_TOP_RATIO = 0.09f
    private const val BAND_BOTTOM_RATIO = 0.02f
    private const val MIN_BAND_ROWS = 6

    // Physical bounds for a leg standing on the floor ahead of the lens.
    private const val MIN_WIDTH_M = 0.015f
    private const val MAX_WIDTH_M = 0.08f
    private const val MIN_SEARCH_DIST_M = 0.20f
    private const val MAX_DISTANCE_M = 1.30f

    // Edge detection and interior checks in the band (units of 0..255 brightness).
    private const val LEAST_EDGE_CONTRAST = 12f
    private const val EDGE_SIGMAS = 6f
    private const val LEAST_ROW_EDGE = 8f
    private const val ROW_EDGE_SIGMAS = 3.5f
    private const val MAD_TO_SIGMA = 1.4826f
    private const val HIST_BINS = 256
    private const val BAND_HIST_BINS_PER_UNIT = 4f
    private const val NMS_RADIUS = 2
    private const val EDGE_MARGIN_PX = 4
    private const val MIN_PAIR_WIDTH_PX = 4
    private const val INNER_EDGE_RATIO = 0.65f
    private const val OUTER_MIN_PX = 4
    private const val OUTER_MAX_PX = 8
    private const val LEAST_EVEN_STD = 6f
    private const val EVEN_RATIO = 0.35f
    private const val MOST_INSIDE_STD = 28f

    // Row-by-row tracking below the band.
    private const val SEARCH_PX = 4
    private const val DIST_PENALTY = 2f
    private const val MAX_WIDTH_DRIFT_PX = 3.5f
    private const val MAX_WIDTH_DRIFT_RATIO = 0.12f
    private const val MAX_CENTER_DRIFT_PX = 20f
    private const val MAX_SLOPE = 0.12f
    private const val ANCHOR_FOLLOW = 0.2f
    private const val LUMA_FOLLOW = 0.1f
    private const val MAX_LUMA_JUMP = 45f
    private const val LUMA_JUMP_SIGMAS = 6f
    private const val MAX_GAP_ROWS = 6
    private const val RECOVER_ROWS = 2
    private const val MIN_DROP_PX = 12f
    private const val MIN_DROP_RATIO = 0.04f
    private const val MIN_HIT_ROWS = 10
    private const val MIN_HIT_RATIO = 0.70f

    private const val SHARED_EDGE_PX = 5
    private const val INITIAL_CANDIDATES = 32
    private const val FP_SHIFT = 16
    private const val FP_ONE = 1 shl FP_SHIFT
    private const val FP_HALF = 1 shl (FP_SHIFT - 1)

    // Reused scratch storage; only safe when called from one thread at a time.
    private var pixels = ByteArray(0)
    private var strideRow = ByteArray(0)
    private var rowGrad = IntArray(0)
    private var bandGradSum = IntArray(0)
    private var bandLumaSum = IntArray(0)
    private var bandCount = IntArray(0)
    private var meanGrad = FloatArray(0)
    private var meanLuma = FloatArray(0)
    private var posPeaks = IntArray(0)
    private var negPeaks = IntArray(0)
    private val hist = IntArray(HIST_BINS)

    private var candFootRow = IntArray(INITIAL_CANDIDATES)
    private var candFrom = IntArray(INITIAL_CANDIDATES)
    private var candTo = IntArray(INITIAL_CANDIDATES)
    private var candFootX = FloatArray(INITIAL_CANDIDATES)
    private var candFootY = FloatArray(INITIAL_CANDIDATES)
    private var candWidthM = FloatArray(INITIAL_CANDIDATES)
    private var candStrength = FloatArray(INITIAL_CANDIDATES)
    private var candUsed = BooleanArray(INITIAL_CANDIDATES)
    private var candCount = 0

    fun find(frame: CameraFrame, geometry: CameraGeometry, pitchDeg: Float, withinM: Float): List<Leg> {
        val y = frame.yBuffer ?: return emptyList()
        val w = frame.width
        val h = frame.height
        if (w < MIN_FRAME_WIDTH || h < MIN_FRAME_HEIGHT) return emptyList()
        if (frame.yRowStride <= 0 || frame.yPixelStride <= 0) return emptyList()
        if (w.toLong() * h.toLong() > Int.MAX_VALUE) return emptyList()
        if ((w - 1).toLong() * frame.yPixelStride.toLong() + 1L > frame.yRowStride.toLong()) return emptyList()
        if (geometry.heightM <= 0f || !geometry.heightM.isFinite()) return emptyList()
        if (!pitchDeg.isFinite() || abs(pitchDeg) >= MAX_ABS_PITCH_DEG) return emptyList()
        if (!withinM.isFinite() || withinM <= geometry.aheadM) return emptyList()

        val fx = geometry.focalPxX(w)
        val fy = geometry.focalPxY(h)
        if (fx <= 0f || fy <= 0f || !fx.isFinite() || !fy.isFinite()) return emptyList()

        val halfW = w / 2f
        val halfH = h / 2f
        val invFy = 1f / fy
        val pitch = Math.toRadians(pitchDeg.toDouble()).toFloat()
        val sinPitch = sin(pitch)
        val cosPitch = cos(pitch)
        val horizon = halfH - fy * tan(pitch)
        if (horizon < h * MIN_HORIZON_RATIO || horizon > h * MAX_HORIZON_RATIO) return emptyList()

        val bandTop = max(0, (horizon - h * BAND_TOP_RATIO).toInt())
        val bandBottom = (horizon - h * BAND_BOTTOM_RATIO).toInt()
        val bandRows = bandBottom - bandTop + 1
        if (bandRows < MIN_BAND_ROWS || bandBottom >= h - 2) return emptyList()

        val bandRef = (bandTop + bandBottom) * 0.5f
        val sRef = cosPitch - ((bandRef - halfH) * invFy) * sinPitch
        if (sRef <= 0.1f) return emptyList()
        val invSRef = 1f / sRef

        val source = y.duplicate()
        source.clear()
        val needed = (h - 1).toLong() * frame.yRowStride.toLong() + (w - 1).toLong() * frame.yPixelStride.toLong() + 1L
        if (source.capacity().toLong() < needed) return emptyList()

        ensureCapacity(w, h)
        copyRows(source, w, h, bandTop, frame.yRowStride, frame.yPixelStride)

        // Accumulate gradient and brightness in the band above the horizon, aligned along the
        // perspective projection of vertical lines so pitched cameras stay sharp across the frame.
        for (x in 0 until w) {
            bandGradSum[x] = 0
            bandLumaSum[x] = 0
            bandCount[x] = 0
        }
        clearHist()
        var rowHistTotal = 0
        val halfWInt = w / 2

        for (row in bandTop..bandBottom) {
            val base = row * w
            val endC = w - 1
            for (c in 2 until endC) {
                val p0 = pixels[base + c - 2].toInt() and 0xFF
                val p1 = pixels[base + c - 1].toInt() and 0xFF
                val p2 = pixels[base + c].toInt() and 0xFF
                val p3 = pixels[base + c + 1].toInt() and 0xFF
                val g = (p2 + p3) - (p0 + p1)
                rowGrad[c] = g
                if ((c and 3) == 0) {
                    val bin = (if (g < 0) -g else g) shr 1
                    hist[if (bin >= HIST_BINS) HIST_BINS - 1 else bin]++
                    rowHistTotal++
                }
            }

            val s = cosPitch - ((row - halfH) * invFy) * sinPitch
            if (s <= 0.1f) continue
            val scale = s * invSRef
            if (abs(scale - 1f) < 0.0005f) {
                for (c in 2 until endC) {
                    bandGradSum[c] += rowGrad[c]
                    bandLumaSum[c] += pixels[base + c].toInt() and 0xFF
                    bandCount[c]++
                }
            } else {
                val scaleFp = (scale * FP_ONE).toInt()
                var acc = (halfWInt shl FP_SHIFT) - halfWInt * scaleFp + FP_HALF
                for (x in 0 until w) {
                    val c = acc shr FP_SHIFT
                    acc += scaleFp
                    if (c >= 2 && c < endC) {
                        bandGradSum[x] += rowGrad[c]
                        bandLumaSum[x] += pixels[base + c].toInt() and 0xFF
                        bandCount[x]++
                    }
                }
            }
        }

        val rowNoiseSigma = MAD_TO_SIGMA * medianFromHist(rowHistTotal, 1f)
        val rowThreshold2 = 2f * max(LEAST_ROW_EDGE, ROW_EDGE_SIGMAS * rowNoiseSigma)

        val minBandCount = max(MIN_BAND_ROWS, bandRows / 2)
        clearHist()
        var bandHistTotal = 0
        for (x in 0 until w) {
            val cnt = bandCount[x]
            if (cnt >= minBandCount) {
                val mg = bandGradSum[x] / (2f * cnt)
                meanGrad[x] = mg
                meanLuma[x] = bandLumaSum[x].toFloat() / cnt
                val bin = (abs(mg) * BAND_HIST_BINS_PER_UNIT).toInt()
                hist[if (bin >= HIST_BINS) HIST_BINS - 1 else bin]++
                bandHistTotal++
            } else {
                meanGrad[x] = 0f
                meanLuma[x] = 0f
            }
        }

        val bandNoiseSigma = MAD_TO_SIGMA * medianFromHist(bandHistTotal, BAND_HIST_BINS_PER_UNIT)
        val bandThreshold = max(LEAST_EDGE_CONTRAST, EDGE_SIGMAS * bandNoiseSigma)

        // Separate peak lists let opposite edges of a very thin leg sit close without suppressing each other.
        var posCount = 0
        var negCount = 0
        val peakEnd = w - EDGE_MARGIN_PX
        for (x in EDGE_MARGIN_PX until peakEnd) {
            if (bandCount[x] < minBandCount) continue
            val g = meanGrad[x]
            if (g >= bandThreshold && isLocalMaxPositive(x, g)) {
                posPeaks[posCount++] = x
            } else if (-g >= bandThreshold && isLocalMaxNegative(x, -g)) {
                negPeaks[negCount++] = x
            }
        }
        if (posCount == 0 || negCount == 0) return emptyList()

        val maxPairWidthPx = min(w / 2, (MAX_WIDTH_M * fx / MIN_SEARCH_DIST_M).toInt())
        val minDrop = max(MIN_DROP_PX, h * MIN_DROP_RATIO)
        val maxLumaJump = max(MAX_LUMA_JUMP, LUMA_JUMP_SIGMAS * rowNoiseSigma)
        candCount = 0

        // Dark legs: light-to-dark left edge paired with dark-to-light right edge.
        pairAndTrack(
            leftPeaks = negPeaks,
            leftCount = negCount,
            rightPeaks = posPeaks,
            rightCount = posCount,
            sign = -1,
            w = w,
            h = h,
            halfW = halfW,
            halfH = halfH,
            fx = fx,
            fy = fy,
            invFy = invFy,
            sinPitch = sinPitch,
            cosPitch = cosPitch,
            horizon = horizon,
            bandBottom = bandBottom,
            invSRef = invSRef,
            minBandCount = minBandCount,
            bandThreshold = bandThreshold,
            rowThreshold2 = rowThreshold2,
            maxLumaJump = maxLumaJump,
            maxPairWidthPx = maxPairWidthPx,
            minDrop = minDrop,
            heightM = geometry.heightM,
            aheadM = geometry.aheadM,
            withinM = withinM,
        )
        // Light legs: dark-to-light left edge paired with light-to-dark right edge.
        pairAndTrack(
            leftPeaks = posPeaks,
            leftCount = posCount,
            rightPeaks = negPeaks,
            rightCount = negCount,
            sign = 1,
            w = w,
            h = h,
            halfW = halfW,
            halfH = halfH,
            fx = fx,
            fy = fy,
            invFy = invFy,
            sinPitch = sinPitch,
            cosPitch = cosPitch,
            horizon = horizon,
            bandBottom = bandBottom,
            invSRef = invSRef,
            minBandCount = minBandCount,
            bandThreshold = bandThreshold,
            rowThreshold2 = rowThreshold2,
            maxLumaJump = maxLumaJump,
            maxPairWidthPx = maxPairWidthPx,
            minDrop = minDrop,
            heightM = geometry.heightM,
            aheadM = geometry.aheadM,
            withinM = withinM,
        )

        return resolveOverlaps()
    }

    private fun pairAndTrack(
        leftPeaks: IntArray,
        leftCount: Int,
        rightPeaks: IntArray,
        rightCount: Int,
        sign: Int,
        w: Int,
        h: Int,
        halfW: Float,
        halfH: Float,
        fx: Float,
        fy: Float,
        invFy: Float,
        sinPitch: Float,
        cosPitch: Float,
        horizon: Float,
        bandBottom: Int,
        invSRef: Float,
        minBandCount: Int,
        bandThreshold: Float,
        rowThreshold2: Float,
        maxLumaJump: Float,
        maxPairWidthPx: Int,
        minDrop: Float,
        heightM: Float,
        aheadM: Float,
        withinM: Float,
    ) {
        var rightStart = 0
        for (i in 0 until leftCount) {
            val left = leftPeaks[i]
            while (rightStart < rightCount && rightPeaks[rightStart] < left + MIN_PAIR_WIDTH_PX) {
                rightStart++
            }
            for (j in rightStart until rightCount) {
                val right = rightPeaks[j]
                val width = right - left
                if (width > maxPairWidthPx) break

                // Reject pairs spanning another strong edge (for example two adjacent legs).
                val weakerEdge = min(abs(meanGrad[left]), abs(meanGrad[right]))
                val innerLimit = INNER_EDGE_RATIO * weakerEdge
                var hasInnerEdge = false
                val innerEdgeEnd = right - 1
                for (c in left + 2 until innerEdgeEnd) {
                    if (abs(meanGrad[c]) > innerLimit) {
                        hasInnerEdge = true
                        break
                    }
                }
                if (hasInnerEdge) continue

                // Check interior evenness; skip 1 transition pixel on each side for wider legs.
                val inStart = if (width >= 7) left + 1 else left
                val inEnd = if (width >= 7) right - 1 else right
                var sum = 0f
                var sumSq = 0f
                var inCount = 0
                for (c in inStart until inEnd) {
                    if (bandCount[c] >= minBandCount) {
                        val v = meanLuma[c]
                        sum += v
                        sumSq += v * v
                        inCount++
                    }
                }
                if (inCount < 2) continue
                val insideMean = sum / inCount
                val variance = sumSq / inCount - insideMean * insideMean
                val insideStd = if (variance > 0f) sqrt(variance) else 0f

                // Require the interior to differ from both outer sides in the same direction.
                val outerSpan = min(OUTER_MAX_PX, max(OUTER_MIN_PX, width / 2))
                val leftOuterFrom = max(0, left - outerSpan)
                var leftSum = 0f
                var leftOuterCount = 0
                for (c in leftOuterFrom until left) {
                    if (bandCount[c] >= minBandCount) {
                        leftSum += meanLuma[c]
                        leftOuterCount++
                    }
                }
                if (leftOuterCount < 2) continue

                val rightOuterTo = min(w, right + outerSpan)
                var rightSum = 0f
                var rightOuterCount = 0
                for (c in right until rightOuterTo) {
                    if (bandCount[c] >= minBandCount) {
                        rightSum += meanLuma[c]
                        rightOuterCount++
                    }
                }
                if (rightOuterCount < 2) continue

                val sideLeft = (insideMean - leftSum / leftOuterCount) * sign
                val sideRight = (insideMean - rightSum / rightOuterCount) * sign
                val minSide = min(sideLeft, sideRight)
                if (minSide < bandThreshold) continue
                if (insideStd > MOST_INSIDE_STD || insideStd > max(LEAST_EVEN_STD, EVEN_RATIO * minSide)) continue

                trackCandidate(
                    left = left,
                    right = right,
                    sign = sign,
                    initLuma = insideMean,
                    minSide = minSide,
                    w = w,
                    h = h,
                    halfW = halfW,
                    halfH = halfH,
                    fx = fx,
                    fy = fy,
                    invFy = invFy,
                    sinPitch = sinPitch,
                    cosPitch = cosPitch,
                    horizon = horizon,
                    bandBottom = bandBottom,
                    invSRef = invSRef,
                    rowThreshold2 = rowThreshold2,
                    maxLumaJump = maxLumaJump,
                    minDrop = minDrop,
                    heightM = heightM,
                    aheadM = aheadM,
                    withinM = withinM,
                )
            }
        }
    }

    private fun trackCandidate(
        left: Int,
        right: Int,
        sign: Int,
        initLuma: Float,
        minSide: Float,
        w: Int,
        h: Int,
        halfW: Float,
        halfH: Float,
        fx: Float,
        fy: Float,
        invFy: Float,
        sinPitch: Float,
        cosPitch: Float,
        horizon: Float,
        bandBottom: Int,
        invSRef: Float,
        rowThreshold2: Float,
        maxLumaJump: Float,
        minDrop: Float,
        heightM: Float,
        aheadM: Float,
        withinM: Float,
    ) {
        val initWidth = (right - left).toFloat()
        val initLNorm = (left - halfW) * invSRef
        val initRNorm = (right - halfW) * invSRef
        val initCenterNorm = 0.5f * (initLNorm + initRNorm)
        var anchorLNorm = initLNorm
        var anchorRNorm = initRNorm
        var legLuma = initLuma

        var lastBothRow = bandBottom
        var lastL = left
        var lastR = right
        var gap = 0
        var recoverStreak = 0
        var hitRows = 0
        var clipped = false
        val maxC = w - 2

        for (row in bandBottom + 1 until h) {
            val v = (row - halfH) * invFy
            val s = cosPitch - v * sinPitch
            if (s <= 0.1f) break

            val expL = halfW + anchorLNorm * s
            val expR = halfW + anchorRNorm * s
            val expW = initWidth * (s * invSRef)
            if (expL < 2f || expR > w - 2f) {
                clipped = true
                break
            }

            val base = row * w
            val lFrom = max(2, floor(expL).toInt() - SEARCH_PX)
            val lTo = min(maxC, ceil(expL).toInt() + SEARCH_PX)
            val foundL = findRowEdge(base, lFrom, lTo, sign, expL, rowThreshold2)

            val rFrom = max(2, floor(expR).toInt() - SEARCH_PX)
            val rTo = min(maxC, ceil(expR).toInt() + SEARCH_PX)
            val foundR = findRowEdge(base, rFrom, rTo, -sign, expR, rowThreshold2)

            var bothOk = false
            var rowInsideMean = legLuma
            if (foundL >= 0 && foundR >= 0) {
                val wNow = foundR - foundL
                val wTol = max(MAX_WIDTH_DRIFT_PX, expW * MAX_WIDTH_DRIFT_RATIO)
                val center = 0.5f * (foundL + foundR)
                val maxCenterDrift = max(MAX_CENTER_DRIFT_PX, (row - bandBottom) * MAX_SLOPE)
                if (
                    wNow >= MIN_PAIR_WIDTH_PX &&
                    abs(wNow - expW) <= wTol &&
                    abs(center - (halfW + initCenterNorm * s)) <= maxCenterDrift
                ) {
                    val sampleStep = max(1, wNow / 8)
                    var sum = 0
                    var count = 0
                    var cx = foundL
                    while (cx < foundR) {
                        sum += pixels[base + cx].toInt() and 0xFF
                        count++
                        cx += sampleStep
                    }
                    rowInsideMean = sum.toFloat() / count
                    // When bridging a gap, require the interior to resemble the leg so a floor tile cannot re-lock it.
                    if (gap == 0 || abs(rowInsideMean - legLuma) <= maxLumaJump) {
                        bothOk = true
                    }
                }
            }

            if (bothOk) {
                if (gap == 0) {
                    lastBothRow = row
                    lastL = foundL
                    lastR = foundR
                    hitRows++
                    val invS = 1f / s
                    anchorLNorm += ANCHOR_FOLLOW * ((foundL - halfW) * invS - anchorLNorm)
                    anchorRNorm += ANCHOR_FOLLOW * ((foundR - halfW) * invS - anchorRNorm)
                    legLuma += LUMA_FOLLOW * (rowInsideMean - legLuma)
                } else {
                    recoverStreak++
                    if (recoverStreak >= RECOVER_ROWS) {
                        lastBothRow = row
                        lastL = foundL
                        lastR = foundR
                        hitRows += recoverStreak
                        gap = 0
                        recoverStreak = 0
                        val invS = 1f / s
                        anchorLNorm += ANCHOR_FOLLOW * ((foundL - halfW) * invS - anchorLNorm)
                        anchorRNorm += ANCHOR_FOLLOW * ((foundR - halfW) * invS - anchorRNorm)
                        legLuma += LUMA_FOLLOW * (rowInsideMean - legLuma)
                    }
                }
            } else {
                recoverStreak = 0
                gap++
                if (gap >= MAX_GAP_ROWS) break
            }
        }

        if (clipped) return
        if (lastBothRow - horizon < minDrop) return
        val trackedSpan = lastBothRow - bandBottom
        if (trackedSpan <= 0 || hitRows < MIN_HIT_ROWS || hitRows < MIN_HIT_RATIO * trackedSpan) return

        // Same floor projection as WallFoot: x ahead, y left, including geometry.aheadM.
        val v = (lastBothRow - halfH) / fy
        val centerCol = (lastL + lastR - 1) * 0.5f
        val u = (centerCol - halfW) / fx
        val down = sinPitch + v * cosPitch
        if (down <= 0f) return
        val far = heightM / down
        val aheadFromLens = far * (cosPitch - v * sinPitch)
        if (aheadFromLens <= 0f || aheadFromLens > MAX_DISTANCE_M) return
        val ahead = aheadM + aheadFromLens
        if (ahead > withinM) return

        val widthM = (lastR - lastL) * far / fx
        if (widthM < MIN_WIDTH_M || widthM > MAX_WIDTH_M) return

        addCandidate(
            footRow = lastBothRow,
            fromColumn = lastL,
            toColumn = lastR,
            footX = ahead,
            footY = -u * far,
            widthM = widthM,
            strength = minSide * hitRows,
        )
    }

    private fun findRowEdge(
        base: Int,
        from: Int,
        to: Int,
        dirSign: Int,
        expected: Float,
        threshold2: Float,
    ): Int {
        var bestCol = -1
        var bestScore = Float.NEGATIVE_INFINITY
        for (c in from..to) {
            val p0 = pixels[base + c - 2].toInt() and 0xFF
            val p1 = pixels[base + c - 1].toInt() and 0xFF
            val p2 = pixels[base + c].toInt() and 0xFF
            val p3 = pixels[base + c + 1].toInt() and 0xFF
            val edge = ((p2 + p3) - (p0 + p1)) * dirSign
            if (edge >= threshold2) {
                val score = edge - DIST_PENALTY * abs(c - expected)
                if (score > bestScore) {
                    bestScore = score
                    bestCol = c
                }
            }
        }
        return bestCol
    }

    private fun isLocalMaxPositive(x: Int, value: Float): Boolean {
        for (d in -NMS_RADIUS..-1) {
            if (value < meanGrad[x + d]) return false
        }
        for (d in 1..NMS_RADIUS) {
            if (value <= meanGrad[x + d]) return false
        }
        return true
    }

    private fun isLocalMaxNegative(x: Int, value: Float): Boolean {
        for (d in -NMS_RADIUS..-1) {
            if (value < -meanGrad[x + d]) return false
        }
        for (d in 1..NMS_RADIUS) {
            if (value <= -meanGrad[x + d]) return false
        }
        return true
    }

    /** What shows between two legs has opposite edges as well, but both belong to its neighbours. */
    private fun isGapBetweenTwo(i: Int): Boolean {
        var left = false
        var right = false
        for (k in 0 until candCount) {
            if (abs(candTo[k] - candFrom[i]) <= SHARED_EDGE_PX) left = true
            if (abs(candFrom[k] - candTo[i]) <= SHARED_EDGE_PX) right = true
        }
        return left && right
    }

    private fun resolveOverlaps(): List<Leg> {
        if (candCount == 0) return emptyList()
        for (i in 0 until candCount) candUsed[i] = isGapBetweenTwo(i)
        val result = ArrayList<Leg>(min(candCount, 8))
        while (true) {
            var best = -1
            var bestStrength = -1f
            for (i in 0 until candCount) {
                if (!candUsed[i] && candStrength[i] > bestStrength) {
                    bestStrength = candStrength[i]
                    best = i
                }
            }
            if (best < 0) break
            val from = candFrom[best]
            val to = candTo[best]
            result.add(
                Leg(
                    foot = Point2D(candFootX[best], candFootY[best]),
                    widthM = candWidthM[best],
                    footRow = candFootRow[best],
                    fromColumn = from,
                    toColumn = to,
                ),
            )
            candUsed[best] = true
            for (i in 0 until candCount) {
                if (!candUsed[i] && candFrom[i] < to && from < candTo[i]) {
                    candUsed[i] = true
                }
            }
        }
        return result
    }

    private fun addCandidate(
        footRow: Int,
        fromColumn: Int,
        toColumn: Int,
        footX: Float,
        footY: Float,
        widthM: Float,
        strength: Float,
    ) {
        if (candCount == candFootRow.size) {
            val next = candCount * 2
            candFootRow = candFootRow.copyOf(next)
            candFrom = candFrom.copyOf(next)
            candTo = candTo.copyOf(next)
            candFootX = candFootX.copyOf(next)
            candFootY = candFootY.copyOf(next)
            candWidthM = candWidthM.copyOf(next)
            candStrength = candStrength.copyOf(next)
            candUsed = candUsed.copyOf(next)
        }
        val idx = candCount++
        candFootRow[idx] = footRow
        candFrom[idx] = fromColumn
        candTo[idx] = toColumn
        candFootX[idx] = footX
        candFootY[idx] = footY
        candWidthM[idx] = widthM
        candStrength[idx] = strength
    }

    private fun ensureCapacity(w: Int, h: Int) {
        val neededPixels = w * h
        if (pixels.size < neededPixels) pixels = ByteArray(neededPixels)
        if (rowGrad.size < w) {
            rowGrad = IntArray(w)
            bandGradSum = IntArray(w)
            bandLumaSum = IntArray(w)
            bandCount = IntArray(w)
            meanGrad = FloatArray(w)
            meanLuma = FloatArray(w)
            posPeaks = IntArray(w)
            negPeaks = IntArray(w)
        }
    }

    private fun copyRows(
        source: java.nio.ByteBuffer,
        w: Int,
        h: Int,
        startRow: Int,
        rowStride: Int,
        pixelStride: Int,
    ) {
        if (pixelStride == 1) {
            if (rowStride == w) {
                val start = startRow * w
                source.position(start)
                source.get(pixels, start, (h - startRow) * w)
            } else {
                for (row in startRow until h) {
                    source.position(row * rowStride)
                    source.get(pixels, row * w, w)
                }
            }
        } else {
            val rowSpan = (w - 1) * pixelStride + 1
            if (strideRow.size < rowSpan) strideRow = ByteArray(rowSpan)
            val tmp = strideRow
            for (row in startRow until h) {
                source.position(row * rowStride)
                source.get(tmp, 0, rowSpan)
                val dstBase = row * w
                var srcIdx = 0
                for (col in 0 until w) {
                    pixels[dstBase + col] = tmp[srcIdx]
                    srcIdx += pixelStride
                }
            }
        }
    }

    private fun clearHist() {
        for (i in 0 until HIST_BINS) hist[i] = 0
    }

    private fun medianFromHist(total: Int, binsPerUnit: Float): Float {
        if (total <= 0) return 0f
        val half = (total + 1) / 2
        var acc = 0
        for (i in 0 until HIST_BINS) {
            acc += hist[i]
            if (acc >= half) return (i + 0.5f) / binsPerUnit
        }
        return (HIST_BINS - 0.5f) / binsPerUnit
    }
}
