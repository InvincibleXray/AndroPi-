package io.github.invinciblexray.andropi.vision

import kotlin.math.abs
import kotlin.math.cos
import kotlin.math.max
import kotlin.math.sin
import kotlin.math.sqrt

/**
 * What the gyro leaves over when the phone rocks: it knows nothing of the phone moving up and down
 * by a millimetre or two, and its samples never belong to exactly the moment of the picture. Both
 * move the floor in the picture as much as driving does. The floor is flat and its distance is known
 * from the camera height, so all floor points together tell the parts apart.
 *
 * Small values are expected, so with few or contradicting points the answer stays near zero.
 */
internal class FloorShake(
    val yawRad: Float, val pitchRad: Float, val rollRad: Float,
    /** The camera moved up and to the right by this much. */
    val upM: Float, val rightM: Float,
    /** Forward step times the angle (rad) the camera looks further down than assumed, as far as this one pair tells. */
    val tiltStepM: Float,
    /** How much of the real value reaches [tiltStepM]: 1 = all; near 0 = the points could hardly tell. */
    val tiltGain: Float,
    val forwardM: Float, private val cameraPitchRad: Float,
    private val heightM: Float, private val f: Float, private val fy: Float, private val cx: Float, private val cy: Float,
) {
    /** Picture point (x, y) that all points move away from, or null when the rover hardly moved forward. */
    fun foe(): Pair<Float, Float>? {
        val ahead = forwardM * cos(cameraPitchRad) - upM * sin(cameraPitchRad)
        if (abs(ahead) < MIN_FORWARD_M) return null
        return Pair(cx + f * rightM / ahead, cy + fy * (-forwardM * sin(cameraPitchRad) - upM * cos(cameraPitchRad)) / ahead)
    }

    /** The vector of a floor point as if the camera had only moved forward; one above the horizon is unchanged. */
    fun level(v: FlowVector): FlowVector {
        val y = (v.prevY - cy) / fy
        val nearness = (y * cos(cameraPitchRad) + sin(cameraPitchRad)) / heightM
        if (nearness <= 0f) return v
        val x = (v.prevX - cx) / f
        val dx = f * nearness * (-x * sin(cameraPitchRad) * upM - rightM)
        val dy = fy * nearness * (cos(cameraPitchRad) - y * sin(cameraPitchRad)) * upM
        return v.copy(currX = v.currX - dx, currY = v.currY - dy)
    }

    companion object {
        private const val MIN_POINTS = 12
        private const val MIN_FORWARD_M = 0.002f
        /** Expected size of forward step, up, right, yaw, pitch and roll; the step is as good as free. */
        private val EXPECTED = doubleArrayOf(0.2, 0.002, 0.004, 0.003, 0.006, 0.006)
        /** A few degrees of wrong tilt at a normal step. */
        private const val EXPECTED_TILT_STEP_M = 0.001
        private const val UNKNOWNS = 6
        private const val PIXEL_NOISE = 0.5
        private const val MAX_UP_M = 0.006f
        private const val MAX_TURN_RAD = 0.025f

        /** [turn] is the turn by the gyro, [cameraPitchRad] how far the camera looked down in the first picture. */
        fun fit(vectors: List<FlowVector>, turn: TurnFlow, cameraPitchRad: Float, heightM: Float, fy: Float): FloorShake? {
            if (!(heightM > 0f)) return null
            val s = sin(cameraPitchRad.toDouble()); val c = cos(cameraPitchRad.toDouble())
            val f = turn.f.toDouble()
            // Two rows (dx, dy) for each point well below the horizon: columns as in EXPECTED, what was seen, a wrong tilt.
            val rows = ArrayList<DoubleArray>()
            for (v in vectors) {
                val x = (v.prevX - turn.cx) / f; val y = (v.prevY - turn.cy) / fy.toDouble()
                val nearness = (y * c + s) / heightM
                if (nearness * heightM < 0.08) continue
                val steeper = (c - y * s) / heightM // what one more radian of tilt adds to nearness
                rows.add(doubleArrayOf(f * nearness * x * c, -f * nearness * x * s, -f * nearness, f * (1 + x * x), -f * x * y, f * y, (v.dx - turn.dx(v.prevX, v.prevY)).toDouble(), f * x * (steeper * c - nearness * s)))
                rows.add(doubleArrayOf(fy * nearness * (s + y * c), fy * nearness * (c - y * s), 0.0, fy * x * y, -fy * (1 + y * y), -fy * x, (v.dy - turn.dy(v.prevX, v.prevY)).toDouble(), 2 * fy * nearness * steeper * heightM))
            }
            val n = rows.size / 2
            if (n < MIN_POINTS) return null
            var weights = DoubleArray(n) { 1.0 }
            var result = DoubleArray(UNKNOWNS)
            repeat(12) {
                result = solve(rows, weights) ?: return null
                val off = DoubleArray(n) { i -> hypotOff(rows[2 * i], rows[2 * i + 1], result) }
                val typical = max(PIXEL_NOISE, 1.5 * off.sorted()[n / 2])
                // Points that stand above the floor move otherwise and lose their say.
                weights = DoubleArray(n) { i -> val q = off[i] / (3 * typical); if (q >= 1) 0.0 else (1 - q * q) * (1 - q * q) }
            }
            if (weights.count { it > 0.3 } < max(MIN_POINTS, n / 2)) return null
            val (forward, up, right, yaw, pitch) = result.map { it.toFloat() }
            val roll = result[5].toFloat()
            if (abs(up) > MAX_UP_M || listOf(yaw, pitch, roll).any { abs(it) > MAX_TURN_RAD }) return null
            // Only for learning: the correction itself is made with the tilt as assumed.
            val tilt = solve(rows, weights, withTilt = true) ?: return null
            val gain = 1 - tilt[UNKNOWNS + 1] / (EXPECTED_TILT_STEP_M * EXPECTED_TILT_STEP_M)
            return FloorShake(yaw, pitch, roll, up, right, tilt[UNKNOWNS].toFloat(), gain.toFloat().coerceIn(0f, 1f), forward, cameraPitchRad, heightM, turn.f, fy, turn.cx, turn.cy)
        }

        private fun hypotOff(a: DoubleArray, b: DoubleArray, r: DoubleArray): Double {
            var ea = a[UNKNOWNS]; var eb = b[UNKNOWNS]
            for (k in 0 until UNKNOWNS) { ea -= a[k] * r[k]; eb -= b[k] * r[k] }
            return sqrt(ea * ea + eb * eb)
        }

        /**
         * Weighted least squares with the expected sizes as a gentle pull to zero. With [withTilt] two more
         * values follow: forward step times wrong tilt, and the variance left for it.
         */
        private fun solve(rows: List<DoubleArray>, weights: DoubleArray, withTilt: Boolean = false): DoubleArray? {
            val columns = if (withTilt) (0 until UNKNOWNS) + (UNKNOWNS + 1) else (0 until UNKNOWNS).toList()
            val size = columns.size
            val m = Array(size) { DoubleArray(size + 2) }
            for ((i, r) in rows.withIndex()) {
                val w = weights[i / 2] / (PIXEL_NOISE * PIXEL_NOISE)
                for (a in 0 until size) {
                    for (b in 0 until size) m[a][b] += w * r[columns[a]] * r[columns[b]]
                    m[a][size] += w * r[columns[a]] * r[UNKNOWNS]
                }
            }
            for (a in 0 until size) {
                val expected = if (a < UNKNOWNS) EXPECTED[a] else EXPECTED_TILT_STEP_M
                m[a][a] += 1 / (expected * expected)
            }
            m[size - 1][size + 1] = 1.0
            for (p in 0 until size) {
                val best = (p until size).maxByOrNull { abs(m[it][p]) }!!
                val t = m[p]; m[p] = m[best]; m[best] = t
                if (abs(m[p][p]) < 1e-12) return null
                for (a in 0 until size) if (a != p) {
                    val q = m[a][p] / m[p][p]
                    for (b in p until size + 2) m[a][b] -= q * m[p][b]
                }
            }
            val result = DoubleArray(size) { m[it][size] / m[it][it] }
            return if (withTilt) result + m[size - 1][size + 1] / m[size - 1][size - 1] else result
        }
    }
}
