package io.github.invinciblexray.andropi.vision

import io.github.invinciblexray.andropi.core.model.CameraFrame
import io.github.invinciblexray.andropi.core.model.CameraGeometry
import io.github.invinciblexray.andropi.fusion.Point2D
import kotlin.math.abs
import kotlin.math.cos
import kotlin.math.max
import kotlin.math.sin
import kotlin.math.sqrt
import kotlin.math.tan

/**
 * Where upright things meet the floor, from one picture, also standing still and also when they are plain.
 *
 * The floor never reaches the horizon. So what looks the same just above and just below it stands upright and is
 * taller than the lens; it is followed down to where it changes, and the height of the lens gives the distance.
 * Things lower than the lens are not found, and a pattern on a wall can make it seem further away: an answer says
 * where a way ends, no answer says nothing. It must never open a way.
 */
object WallFoot {
    /** Columns the picture is cut into. */
    const val COLUMNS = 16
    private const val STEP_PX = 4
    private const val STEPS_IN_A_ROW = 2
    /** A change of brightness (of 255) that ends a surface, at least. */
    private const val LEAST_CHANGE = 7f
    private const val CHANGE_SIGMAS = 3f
    /**
     * So much pattern above the horizon, and nothing can be said: the change to the floor drowns in it. Measured over
     * 23 recorded drives in 11 rooms: with 12, 157 false feet stood in the open; with 4 (and 2.3 below) 21, and of the
     * 163 right ones in the dead end none was lost.
     */
    private const val MOST_PATTERN = 4f
    /** Above this it is not plain enough to say that it goes on down to the edge of the picture. */
    private const val MOST_PATTERN_TO_EDGE = 2.3f
    private const val FOLLOW = 0.1f
    /** One point with a pattern takes three columns out. */
    private const val MOST_JOINED = 4
    private const val IN_LINE_M = 0.06f

    /**
     * What one picture says. [feet]: where walls meet the floor. [bare]: the end of the measured floor in every column
     * that showed no wall up to there. A column in neither says nothing: then a wall seen before still stands.
     * [joined]: left out of [feet] because of a pattern, but in one line with them, so most likely the same wall up to
     * its corner. Only for keeping the body of the rover clear.
     */
    data class Seen(val feet: List<Point2D>, val bare: List<Point2D>, val joined: List<Point2D> = emptyList()) {
        companion object {
            val NOTHING = Seen(emptyList(), emptyList())
        }
    }

    /**
     * Places on the floor from the middle of the rover (x ahead, y left), nearer than [withinM], one a column at most.
     * [tracked]: points in the picture that could be followed from the last one. Where one lies above the foot, there is
     * something with a pattern, and the map knows it by its points: only plain walls need this. Without that rule the
     * edges of tiles in front of a box were taken for walls. Measured over 37 recorded drives (points as OpenCV's FAST
     * finds them): 18 false feet in the open before, none with it, and 153 of 210 right ones left in the dead end.
     */
    fun find(frame: CameraFrame, geometry: CameraGeometry, pitchDeg: Float, withinM: Float, tracked: List<Pair<Float, Float>> = emptyList()): Seen {
        val y = frame.yBuffer ?: return Seen.NOTHING
        val w = frame.width
        val h = frame.height
        val fx = geometry.focalPxX(w)
        val fy = geometry.focalPxY(h)
        val pitch = Math.toRadians(pitchDeg.toDouble()).toFloat()
        val horizon = h / 2f - fy * tan(pitch)
        if (horizon < h * 0.1f || horizon > h * 0.9f || geometry.heightM <= 0f) return Seen.NOTHING

        fun brightness(row: Int, from: Int, to: Int): Float {
            var sum = 0
            var n = 0
            var x = from
            while (x < to) {
                sum += y.get(row * frame.yRowStride + x * frame.yPixelStride).toInt() and 0xFF
                n++
                x += STEP_PX
            }
            return sum.toFloat() / n
        }

        val found = ArrayList<Point2D>()
        val bare = ArrayList<Point2D>()
        val plain = arrayOfNulls<Point2D>(COLUMNS)
        val patterned = arrayOfNulls<Point2D>(COLUMNS)
        for (column in 0 until COLUMNS) {
            val from = column * w / COLUMNS
            val to = (column + 1) * w / COLUMNS
            val above = ((horizon - 0.09f * h).toInt()..(horizon - 0.02f * h).toInt() step STEP_PX).map { brightness(it, from, to) }
            var usual = above.average().toFloat()
            val pattern = sqrt(above.map { (it - usual) * (it - usual) }.average()).toFloat()
            if (pattern > MOST_PATTERN) continue
            val change = max(LEAST_CHANGE, CHANGE_SIGMAS * pattern)
            var row = (horizon + 0.01f * h).toInt()
            var different = 0
            while (row < h) {
                val now = brightness(row, from, to)
                if (abs(now - usual) > change) {
                    if (++different == STEPS_IN_A_ROW) break
                } else {
                    different = 0
                    usual += FOLLOW * (now - usual)
                }
                row += STEP_PX
            }
            // Down to the edge of the picture: so near that no floor is seen before it.
            if (row >= h && pattern > MOST_PATTERN_TO_EDGE) continue
            val foot = if (row < h) row - STEP_PX else h - 1
            val aside = to - from
            val hasPattern = tracked.any { (px, py) -> py > horizon && py < foot - STEP_PX && px >= from - aside && px < to + aside }
            val v = (foot - h / 2f) / fy
            val u = ((from + to) / 2f - w / 2f) / fx
            val down = sin(pitch) + v * cos(pitch)
            val far = if (down > 0f) geometry.heightM / down else Float.MAX_VALUE
            val ahead = geometry.aheadM + far * (cos(pitch) - v * sin(pitch))
            if (hasPattern) {
                if (ahead <= withinM) patterned[column] = Point2D(ahead, -u * far)
            } else if (ahead <= withinM) {
                plain[column] = Point2D(ahead, -u * far).also { found += it }
            } else bare += Point2D(withinM, -u * (withinM - geometry.aheadM) / cos(pitch))
        }
        return Seen(found, bare, joined(plain, patterned))
    }

    /** Those of [patterned] that go on in the line of the two nearest [plain] ones, up to [MOST_JOINED] columns from them. */
    private fun joined(plain: Array<Point2D?>, patterned: Array<Point2D?>): List<Point2D> = (0 until COLUMNS).mapNotNull { column ->
        val foot = patterned[column] ?: return@mapNotNull null
        foot.takeIf {
            listOf(-1, 1).any { side ->
                val near = (1..MOST_JOINED).map { column + side * it }.firstOrNull { it !in 0 until COLUMNS || patterned[it] == null }
                val a = near?.let { plain.getOrNull(it) } ?: return@any false
                val b = plain.getOrNull(near + side) ?: return@any false
                val across = (b.yM - a.yM).takeIf { abs(it) > 0.005f } ?: return@any false
                abs(a.xM + (b.xM - a.xM) / across * (foot.yM - a.yM) - foot.xM) < IN_LINE_M
            }
        }
    }
}
