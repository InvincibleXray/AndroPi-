package io.github.invinciblexray.andropi.mapping

import io.github.invinciblexray.andropi.localization.LocalPose
import kotlin.math.cos
import kotlin.math.floor
import kotlin.math.hypot
import kotlin.math.sin

/** A point that stands above the floor, as measured from the camera: [aheadM] forward, [leftM] to the left. */
data class ObstaclePoint(val aheadM: Float, val leftM: Float)

/**
 * Remembers where something was seen standing on the floor.
 *
 * Distance comes from motion, so a rover that stopped in front of a box measures nothing any more.
 * Without memory it would take "nothing measured" for "nothing there", creep on and stop again until
 * it touches the box. Here a place stays occupied until the camera, while driving, saw the floor
 * behind it, or until nothing has confirmed it for [FORGET_MS].
 *
 * Thread-safe. Positions are in the map frame of [LocalPose].
 */
class ObstacleMemory {
    private class Cell(var points: Int, var pictures: Int, var lastSeenMs: Long)

    private val cells = HashMap<Long, Cell>()

    /** Adds what one picture showed, taken at [pose]. */
    @Synchronized
    fun add(points: List<ObstaclePoint>, pose: LocalPose, nowMs: Long) {
        val perCell = HashMap<Long, Int>()
        for (p in points) {
            if (p.aheadM !in MIN_RANGE_M..MAX_RANGE_M) continue
            val (x, y) = toMap(p.aheadM + CAMERA_AHEAD_M, p.leftM, pose)
            perCell.merge(key(x, y), 1, Int::plus)
        }
        for ((k, n) in perCell) {
            val cell = cells.getOrPut(k) { Cell(0, 0, nowMs) }
            cell.points += n
            cell.pictures++
            cell.lastSeenMs = nowMs
        }
        cells.entries.removeAll { (k, c) -> isOutdated(k, c, pose, nowMs) }
    }

    private var rangeYawDeg = 0f
    private var rangeSteady = 0

    /**
     * A front range sensor measured something [distanceM] ahead. It already keeps the rover from
     * driving on; remembered here, the planner leads around it instead of asking to drive on for
     * ever. Not used while turning, because the reading is older than the heading.
     */
    @Synchronized
    fun addRange(distanceM: Float?, pose: LocalPose, nowMs: Long) {
        rangeSteady = if (kotlin.math.abs(Math.IEEEremainder((pose.yawDeg - rangeYawDeg).toDouble(), 360.0)) <= 3.0) rangeSteady + 1 else 0
        rangeYawDeg = pose.yawDeg
        if (distanceM == null || distanceM !in MIN_RANGE_M..MAX_SONAR_M || rangeSteady < STEADY_READINGS) return
        add(listOf(-0.05f, 0.05f).flatMap { left -> List(MIN_POINTS / MIN_PICTURES) { ObstaclePoint(distanceM, left) } }, pose, nowMs)
    }

    /** Distance from the camera to the nearest remembered obstacle in the rover's way, or null. */
    @Synchronized
    fun nearestAheadM(pose: LocalPose, directionDeg: Float, nowMs: Long): Float? {
        var nearest: Float? = null
        for ((k, c) in cells) {
            if (!isSolid(c) || isOutdated(k, c, pose, nowMs)) continue
            val (ahead, left) = toBody(k, pose, directionDeg)
            if (ahead <= 0f || kotlin.math.abs(left) > HALF_WIDTH_M) continue
            val fromCamera = (ahead - CAMERA_AHEAD_M).coerceAtLeast(0f)
            if (nearest == null || fromCamera < nearest) nearest = fromCamera
        }
        return nearest
    }

    /** While driving, the floor was seen to be empty up to [upToM] from the camera in this direction. */
    @Synchronized
    fun floorSeen(pose: LocalPose, directionDeg: Float, upToM: Float) {
        cells.keys.removeAll { k ->
            val (ahead, left) = toBody(k, pose, directionDeg)
            ahead > 0f && kotlin.math.abs(left) <= CELL_M && ahead - CAMERA_AHEAD_M < upToM - CELL_M
        }
    }

    /** Map positions (x, y) of everything remembered. */
    @Synchronized
    fun positions(pose: LocalPose, nowMs: Long): List<Pair<Float, Float>> =
        cells.filter { (k, c) -> isSolid(c) && !isOutdated(k, c, pose, nowMs) }.map { center(it.key) }

    @Synchronized
    fun clear() = cells.clear()

    /** One picture may be wrong; noise does not hit the same 10 cm again and again. */
    private fun isSolid(c: Cell) = c.points >= MIN_POINTS && c.pictures >= MIN_PICTURES

    private fun isOutdated(k: Long, c: Cell, pose: LocalPose, nowMs: Long): Boolean {
        val (x, y) = center(k)
        val distance = hypot(x - pose.xM, y - pose.yM)
        // So near that one more try could touch it: only floor seen behind it makes it go away.
        return distance > FAR_M || (nowMs - c.lastSeenMs > FORGET_MS && distance > KEEP_WITHIN_M)
    }

    private fun toMap(ahead: Float, left: Float, pose: LocalPose): Pair<Float, Float> {
        val yaw = Math.toRadians(pose.yawDeg.toDouble())
        return Pair(
            (pose.xM + ahead * cos(yaw) - left * sin(yaw)).toFloat(),
            (pose.yM + ahead * sin(yaw) + left * cos(yaw)).toFloat(),
        )
    }

    private fun toBody(k: Long, pose: LocalPose, directionDeg: Float): Pair<Float, Float> {
        val (x, y) = center(k)
        val a = Math.toRadians((pose.yawDeg + directionDeg).toDouble())
        val dx = x - pose.xM
        val dy = y - pose.yM
        return Pair((dx * cos(a) + dy * sin(a)).toFloat(), (-dx * sin(a) + dy * cos(a)).toFloat())
    }

    private fun key(x: Float, y: Float): Long =
        (floor(x / CELL_M).toLong() shl 32) or (floor(y / CELL_M).toLong() and 0xffffffffL)

    private fun center(k: Long): Pair<Float, Float> =
        Pair(((k shr 32) + 0.5f) * CELL_M, (k.toInt() + 0.5f) * CELL_M)

    companion object {
        const val CELL_M = 0.10f
        /** The camera sits at the front of the rover, the pose is its middle. */
        const val CAMERA_AHEAD_M = 0.11f
        const val MIN_RANGE_M = 0.05f
        /** Further off the measured distance came out up to a third short, and stood in free space. */
        const val MAX_RANGE_M = 0.80f
        const val MIN_POINTS = 4
        /** Only what is in the way now: the beam is wide, further off it says little about where. */
        const val MAX_SONAR_M = 0.60f
        /** Readings (10 per second) with an unchanged heading before one counts. */
        const val STEADY_READINGS = 3
        const val MIN_PICTURES = 2
        /** Half of the rover's width (0.35 m) and half a cell. */
        const val HALF_WIDTH_M = 0.225f
        const val FAR_M = 3.0f
        const val FORGET_MS = 30_000L
        const val KEEP_WITHIN_M = 0.50f
    }
}
