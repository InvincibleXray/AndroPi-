package io.github.invinciblexray.andropi.vision

import io.github.invinciblexray.andropi.core.model.CameraFrame
import kotlin.math.abs
import kotlin.math.hypot
import kotlin.math.max
import kotlin.math.min
import kotlin.math.sqrt

/**
 * How the camera turned between two pictures, about its own axes: to the left, looking further down,
 * and leaning to the right (rad).
 */
data class CameraTurn(val yawRad: Double, val pitchRad: Double = 0.0, val rollRad: Double = 0.0) {
    /** Turn of the rover on the floor, to the left, for a camera that looks [pitchDeg] down. */
    fun headingRad(pitchDeg: Float): Double {
        val p = Math.toRadians(pitchDeg.toDouble())
        return yawRad * kotlin.math.cos(p) - rollRad * kotlin.math.sin(p)
    }
}

/** Image motion caused by the camera turning (pinhole, exact). Signs as in [CameraTurn]. */
internal class TurnFlow(
    val yawRad: Float, val f: Float, val cx: Float, val cy: Float, val pitchRad: Float = 0f, val rollRad: Float = 0f,
) {
    /** Rotation matrix, by rows: at 8 degrees between two pictures the first order alone is 6 px off at the side. */
    private val r = FloatArray(9).also { m ->
        val a = pitchRad.toDouble(); val b = yawRad.toDouble(); val c = -rollRad.toDouble()
        val angle = sqrt(a * a + b * b + c * c)
        val s = if (angle < 1e-6) 1.0 else kotlin.math.sin(angle) / angle
        val k = if (angle < 1e-6) 0.5 else (1 - kotlin.math.cos(angle)) / (angle * angle)
        m[0] = (1 - k * (b * b + c * c)).toFloat(); m[1] = (k * a * b - s * c).toFloat(); m[2] = (k * a * c + s * b).toFloat()
        m[3] = (k * a * b + s * c).toFloat(); m[4] = (1 - k * (a * a + c * c)).toFloat(); m[5] = (k * b * c - s * a).toFloat()
        m[6] = (k * a * c - s * b).toFloat(); m[7] = (k * b * c + s * a).toFloat(); m[8] = (1 - k * (a * a + b * b)).toFloat()
    }

    fun dx(x: Float, y: Float): Float {
        val u = (x - cx) / f; val v = (y - cy) / f
        return f * ((r[0] * u + r[1] * v + r[2]) / (r[6] * u + r[7] * v + r[8]) - u)
    }
    fun dy(x: Float, y: Float): Float {
        val u = (x - cx) / f; val v = (y - cy) / f
        return f * ((r[3] * u + r[4] * v + r[5]) / (r[6] * u + r[7] * v + r[8]) - v)
    }
}

/**
 * Keeps vectors that fit one rigid scene seen from a camera that turns (known from the gyro) and
 * moves along one direction: after removing the turn every vector must point away from (or
 * towards) one image point, with any length, because near things move more than far things.
 */
internal object EgoFlowFilter {
    private const val STATIC_PX = 0.8f

    fun filter(vectors: List<FlowVector>, turn: TurnFlow, foePriorX: Float, foePriorY: Float): RansacResult {
        val n = vectors.size
        if (n < 6) {
            return RansacResult(vectors, 0, mean(vectors) { it.dx }, mean(vectors) { it.dy }, if (n > 0) 1f else 0f, 0)
        }
        val rx = FloatArray(n) { vectors[it].dx - turn.dx(vectors[it].prevX, vectors[it].prevY) }
        val ry = FloatArray(n) { vectors[it].dy - turn.dy(vectors[it].prevX, vectors[it].prevY) }
        var bestX = foePriorX; var bestY = foePriorY; var bestSign = 1; var best = -1
        fun consider(x: Float, y: Float) {
            for (sign in intArrayOf(1, -1)) {
                var c = 0
                for (i in 0 until n) if (fits(vectors[i], rx[i], ry[i], x, y, sign)) c++
                if (c > best) { best = c; bestX = x; bestY = y; bestSign = sign }
            }
        }
        consider(foePriorX, foePriorY)
        var seed = 12345
        var runs = 1
        repeat(24) {
            seed = seed * 1103515245 + 12345; val a = (seed ushr 8) % n
            seed = seed * 1103515245 + 12345; val b = (seed ushr 8) % n
            if (a != b && hypot(rx[a], ry[a]) > 1.5f && hypot(rx[b], ry[b]) > 1.5f) {
                val det = -rx[a] * ry[b] + ry[a] * rx[b]
                if (abs(det) > 0.3f * hypot(rx[a], ry[a]) * hypot(rx[b], ry[b])) {
                    val ddx = vectors[b].prevX - vectors[a].prevX
                    val ddy = vectors[b].prevY - vectors[a].prevY
                    val t = (-ddx * ry[b] + ddy * rx[b]) / det
                    val x = vectors[a].prevX + t * rx[a]
                    val y = vectors[a].prevY + t * ry[a]
                    if (abs(x - foePriorX) < 80f && abs(y - foePriorY) < 60f) { consider(x, y); runs++ }
                }
            }
        }
        val inliers = ArrayList<FlowVector>(best)
        for (i in 0 until n) if (fits(vectors[i], rx[i], ry[i], bestX, bestY, bestSign)) inliers.add(vectors[i])
        return RansacResult(inliers, n - inliers.size, mean(inliers) { it.dx }, mean(inliers) { it.dy }, inliers.size.toFloat() / n, runs)
    }

    private fun fits(v: FlowVector, rx: Float, ry: Float, foeX: Float, foeY: Float, sign: Int): Boolean {
        val len = hypot(rx, ry)
        if (len < STATIC_PX) return true
        val px = v.prevX - foeX; val py = v.prevY - foeY
        val r = hypot(px, py)
        if (r < 4f) return len < 2f
        val along = sign * (rx * px + ry * py) / r
        val across = abs(rx * py - ry * px) / r
        return along > 0f && across <= max(1.2f, 0.12f * len)
    }

    private inline fun mean(v: List<FlowVector>, f: (FlowVector) -> Float): Float {
        if (v.isEmpty()) return 0f
        var s = 0f
        for (x in v) s += f(x)
        return s / v.size
    }
}

/** Quarter-size brightness image: lets the tracker follow motion of 20+ px instead of ~4 px. */
internal class SmallImage(val w: Int, val h: Int, val px: FloatArray) {
    fun at(x: Float, y: Float): Float {
        val cx = x.coerceIn(0f, w - 1.001f); val cy = y.coerceIn(0f, h - 1.001f)
        val x0 = cx.toInt(); val y0 = cy.toInt(); val fx = cx - x0; val fy = cy - y0
        val i = y0 * w + x0
        return (px[i] * (1 - fx) + px[i + 1] * fx) * (1 - fy) + (px[i + w] * (1 - fx) + px[i + w + 1] * fx) * fy
    }

    companion object {
        const val SCALE = 4
        fun of(frame: CameraFrame): SmallImage? {
            val b = frame.luma ?: return null
            val w = frame.width / SCALE; val h = frame.height / SCALE
            NativeVision.small(b, frame.width, frame.height)?.let { return SmallImage(w, h, it) }
            val out = FloatArray(w * h)
            for (y in 0 until h) for (x in 0 until w) {
                var s = 0
                for (j in 0 until SCALE) {
                    val o = (y * SCALE + j) * frame.width + x * SCALE
                    for (i in 0 until SCALE) s += b[o + i].toInt() and 0xFF
                }
                out[y * w + x] = s / 16f
            }
            return SmallImage(w, h, out)
        }

        /** Coarse displacement (full-size px) of the patch at (x, y), starting from a guess. */
        fun coarse(a: SmallImage, b: SmallImage, x: Float, y: Float, guessX: Float, guessY: Float): FloatArray {
            val px = (x - 1.5f) / SCALE; val py = (y - 1.5f) / SCALE
            var u = guessX / SCALE; var v = guessY / SCALE
            val r = 3
            val n = (2 * r + 1) * (2 * r + 1)
            val ix = FloatArray(n); val iy = FloatArray(n); val t = FloatArray(n)
            var g00 = 0f; var g01 = 0f; var g11 = 0f; var k = 0
            for (dy in -r..r) for (dx in -r..r) {
                val qx = px + dx; val qy = py + dy
                t[k] = a.at(qx, qy)
                ix[k] = (a.at(qx + 1, qy) - a.at(qx - 1, qy)) * 0.5f
                iy[k] = (a.at(qx, qy + 1) - a.at(qx, qy - 1)) * 0.5f
                g00 += ix[k] * ix[k]; g01 += ix[k] * iy[k]; g11 += iy[k] * iy[k]; k++
            }
            val det = g00 * g11 - g01 * g01
            val eig = (g00 + g11 - sqrt((g00 - g11) * (g00 - g11) + 4 * g01 * g01)) / 2
            if (det <= 1e-3f || eig < 20f) return floatArrayOf(guessX, guessY)
            for (iter in 0 until 8) {
                var b0 = 0f; var b1 = 0f; k = 0
                for (dy in -r..r) for (dx in -r..r) {
                    val d = b.at(px + u + dx, py + v + dy) - t[k]
                    b0 += ix[k] * d; b1 += iy[k] * d; k++
                }
                val du = -(g11 * b0 - g01 * b1) / det; val dv = -(g00 * b1 - g01 * b0) / det
                u += du; v += dv
                if (du * du + dv * dv < 1e-3f) break
            }
            if (abs(u * SCALE - guessX) > 24f || abs(v * SCALE - guessY) > 24f) return floatArrayOf(guessX, guessY)
            return floatArrayOf(u * SCALE, v * SCALE)
        }
    }
}
