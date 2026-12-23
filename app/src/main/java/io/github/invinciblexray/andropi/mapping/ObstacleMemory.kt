package io.github.invinciblexray.andropi.mapping

import io.github.invinciblexray.andropi.rust.NativeBrain
import io.github.invinciblexray.andropi.core.model.RoverSize
import io.github.invinciblexray.andropi.localization.LocalPose
import kotlin.math.cos
import kotlin.math.floor
import kotlin.math.hypot
import kotlin.math.sin

/** A point that stands above the floor, as measured from the camera: [aheadM] forward, [leftM] to the left. */
data class ObstaclePoint(val aheadM: Float, val leftM: Float)

/** ahead, left, ahead, left ... */
internal fun flat(points: List<ObstaclePoint>) = FloatArray(points.size * 2) { i -> points[i / 2].let { if (i % 2 == 0) it.aheadM else it.leftM } }

/**
 * Remembers where something was seen standing on the floor.
 *
 * Distance comes from motion, so a rover that stopped in front of a box measures nothing any more.
 * Without memory it would take "nothing measured" for "nothing there", creep on and stop again until
 * it touches the box. Here a place stays occupied until the camera, while driving, saw the floor
 * behind it, or until nothing has confirmed it for [FORGET_MS] ([FORGET_LASTING_MS] when well measured).
 *
 * Thread-safe. Positions are in the map frame of [LocalPose].
 */
class ObstacleMemory {
    private class Cell(var points: Int, var pictures: Int, var lastSeenMs: Long) {
        var sumX = 0.0
        var sumY = 0.0
        /** Floor points seen through this place since something was last measured in it. */
        var seenThrough = 0
        /** Where in the cell things were measured, not just its middle. */
        val x get() = (sumX / points).toFloat()
        val y get() = (sumY / points).toFloat()
        /** Known from an earlier run, not measured in this one. */
        var earlier = false
    }

    private val cells = HashMap<Long, Cell>()

    /**
     * What the camera cannot see behind the front of a thing. A box seen from one side has a depth, and
     * a rover that only knows the front curves into it as soon as it is past. Solid until floor is seen there.
     */
    private val hidden = HashMap<Long, Cell>()

    /** Everything well measured in this run and what is known from earlier ones; only floor seen behind it removes it. */
    private val lasting = HashMap<Long, Cell>()

    /** Lens ahead of the middle of the rover, see [io.github.invinciblexray.andropi.core.model.CameraGeometry.aheadM]. */
    @Volatile var cameraAheadM = FRONT_AHEAD_M

    @Volatile var roverSize = RoverSize()

    /** Adds what one picture showed, taken at [pose]; distances are from the lens. */
    @Synchronized
    fun add(points: List<ObstaclePoint>, pose: LocalPose, nowMs: Long) {
        place(points, cameraAheadM, pose, nowMs)
        // Only the front of things: what is seen behind something else has its own front elsewhere.
        val near = points.filter { it.aheadM in MIN_RANGE_M..MAX_RANGE_M }.groupBy { floor(it.leftM / CELL_M).toInt() }.values.flatMap { strip ->
            val front = strip.minOf { it.aheadM }
            strip.filter { it.aheadM <= front + CELL_M }
        }
        for (depth in HIDDEN_DEPTHS_M) put(
            hidden, near.map { ObstaclePoint(it.aheadM + depth, it.leftM) }, cameraAheadM, pose, nowMs,
        )
        hidden.values.removeAll { c -> isOutdated(c, pose, nowMs) }
    }

    private fun place(points: List<ObstaclePoint>, sensorAheadM: Float, pose: LocalPose, nowMs: Long) {
        put(cells, points.filter { it.aheadM in MIN_RANGE_M..MAX_RANGE_M }, sensorAheadM, pose, nowMs)
        for ((k, cell) in cells) if (cell.pictures >= LASTING_PICTURES) lasting[k] = cell
        cells.values.removeAll { c -> isOutdated(c, pose, nowMs) }
    }

    private fun put(cells: HashMap<Long, Cell>, points: List<ObstaclePoint>, sensorAheadM: Float, pose: LocalPose, nowMs: Long) {
        val inPicture = HashSet<Long>()
        for (p in points) {
            val (x, y) = toMap(p.aheadM + sensorAheadM, p.leftM, pose)
            val k = key(x, y)
            val cell = cells.getOrPut(k) { Cell(0, 0, nowMs) }
            cell.points++
            cell.sumX += x
            cell.sumY += y
            if (inPicture.add(k)) cell.pictures++
            cell.lastSeenMs = nowMs
            cell.seenThrough = 0
        }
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
        place(listOf(-0.05f, 0.05f).flatMap { left -> List(MIN_POINTS / MIN_PICTURES) { ObstaclePoint(distanceM, left) } }, FRONT_AHEAD_M, pose, nowMs)
    }

    /** Distance from the front of the rover to the nearest remembered obstacle in its way, or null. */
    @Synchronized
    fun nearestAheadM(pose: LocalPose, directionDeg: Float, nowMs: Long): Float? {
        var nearest: Float? = null
        for (c in cells.values) {
            if (!isSolid(c) || isOutdated(c, pose, nowMs)) continue
            val (ahead, left) = toBody(c, pose, directionDeg)
            if (ahead <= 0f || kotlin.math.abs(left) > roverSize.halfWidthM) continue
            val fromFront = (ahead - FRONT_AHEAD_M).coerceAtLeast(0f)
            if (nearest == null || fromFront < nearest) nearest = fromFront
        }
        return nearest
    }

    /**
     * While driving, these places on the floor were seen, so nothing stands between them and the
     * camera. Only what such a line really crosses goes away: floor beside a box says nothing about its edge.
     */
    @Synchronized
    fun floorSeen(pose: LocalPose, floor: List<ObstaclePoint>) {
        // The same cell must not count one picture twice, also when it stands in two of the lists.
        val all = LinkedHashSet<Cell>().apply { addAll(cells.values); addAll(hidden.values); addAll(lasting.values) }
        countSeenThrough(all, pose, floor)
        for (list in listOf(cells, hidden, lasting)) list.values.removeAll { it.seenThrough >= MIN_SEEN_THROUGH }
    }

    private fun countSeenThrough(places: Collection<Cell>, pose: LocalPose, floor: List<ObstaclePoint>) {
        if (places.isEmpty() || floor.isEmpty()) return
        val counts = NativeBrain.seenThrough(NativeBrain.flat(places.map { Pair(it.x, it.y) }), flat(floor), pose, cameraAheadM, CELL_M, SEEN_THROUGH_M)
        for ((i, c) in places.withIndex()) {
            if (counts != null) {
                c.seenThrough += counts[i].toInt()
                continue
            }
            val (ahead, left) = toBody(c, pose, 0f)
            val fromCamera = ahead - cameraAheadM
            if (fromCamera > 0f) c.seenThrough += floor.count { p ->
                fromCamera < p.aheadM - CELL_M && kotlin.math.abs(p.leftM * fromCamera / p.aheadM - left) <= SEEN_THROUGH_M
            }
        }
    }

    /** What an earlier run found around this place, in the map of this one. */
    @Synchronized
    fun loadEarlier(places: List<Pair<Float, Float>>) {
        for ((x, y) in places) {
            if (!x.isFinite() || !y.isFinite()) continue
            lasting.getOrPut(key(x, y)) { Cell(1, 0, 0L).apply { sumX = x.toDouble(); sumY = y.toDouble(); earlier = true } }
        }
    }

    /** Places known only from an earlier run: good for choosing a way, not a measurement. */
    @Synchronized
    fun earlierPositions(): List<Pair<Float, Float>> = lasting.values.filter { it.earlier }.map { Pair(it.x, it.y) }

    /** Everything worth keeping for the next run from this place. */
    @Synchronized
    fun lastingPositions(): List<Pair<Float, Float>> = lasting.values.map { Pair(it.x, it.y) }

    /** Map positions (x, y) of everything measured. */
    @Synchronized
    fun positions(pose: LocalPose, nowMs: Long): List<Pair<Float, Float>> =
        cells.values.filter { c -> isSolid(c) && !isOutdated(c, pose, nowMs) }.map { Pair(it.x, it.y) }

    /** Where the camera could not see behind them. */
    @Synchronized
    fun hiddenPositions(pose: LocalPose, nowMs: Long): List<Pair<Float, Float>> =
        hidden.filterKeys { k -> cells[k]?.let(::isSolid) != true }.values
            .filter { c -> isSolid(c) && !isOutdated(c, pose, nowMs) }.map { Pair(it.x, it.y) }

    @Synchronized
    fun clear() {
        cells.clear()
        hidden.clear()
        lasting.clear()
    }

    /** One picture may be wrong; noise does not hit the same 10 cm again and again. */
    private fun isSolid(c: Cell) = c.points >= MIN_POINTS && c.pictures >= MIN_PICTURES

    private fun isOutdated(c: Cell, pose: LocalPose, nowMs: Long): Boolean {
        val distance = hypot(c.x - pose.xM, c.y - pose.yM)
        // So near that one more try could touch it: only floor seen behind it makes it go away.
        return distance > FAR_M || (nowMs - c.lastSeenMs > (if (c.pictures >= LASTING_PICTURES) FORGET_LASTING_MS else FORGET_MS) && distance > KEEP_WITHIN_M)
    }

    private fun toMap(ahead: Float, left: Float, pose: LocalPose): Pair<Float, Float> {
        val yaw = Math.toRadians(pose.yawDeg.toDouble())
        return Pair(
            (pose.xM + ahead * cos(yaw) - left * sin(yaw)).toFloat(),
            (pose.yM + ahead * sin(yaw) + left * cos(yaw)).toFloat(),
        )
    }

    private fun toBody(c: Cell, pose: LocalPose, directionDeg: Float): Pair<Float, Float> {
        val a = Math.toRadians((pose.yawDeg + directionDeg).toDouble())
        val dx = c.x - pose.xM
        val dy = c.y - pose.yM
        return Pair((dx * cos(a) + dy * sin(a)).toFloat(), (-dx * sin(a) + dy * cos(a)).toFloat())
    }

    private fun key(x: Float, y: Float): Long =
        (floor(x / CELL_M).toLong() shl 32) or (floor(y / CELL_M).toLong() and 0xffffffffL)

    companion object {
        const val CELL_M = 0.10f
        /** The front of the rover with its range sensor; the pose is its middle. */
        const val FRONT_AHEAD_M = 0.11f
        const val MIN_RANGE_M = 0.05f
        /** Further off the measured distance came out up to a third short, and stood in free space. */
        const val MAX_RANGE_M = 0.80f
        const val MIN_POINTS = 4
        /** Straight behind the front of a thing: along the line of sight it would seem wider than it is. */
        val HIDDEN_DEPTHS_M = floatArrayOf(0.10f, 0.20f)
        /** Only what is in the way now: the beam is wide, further off it says little about where. */
        const val MAX_SONAR_M = 0.60f
        /** Readings (10 per second) with an unchanged heading before one counts. */
        const val STEADY_READINGS = 3
        const val MIN_PICTURES = 2
        /** Seen in this many pictures, a thing is worth remembering for the next run. */
        const val LASTING_PICTURES = 8
        /** A line of sight this near to a place goes through it. */
        const val SEEN_THROUGH_M = 0.03f
        const val MIN_SEEN_THROUGH = 3
        const val FAR_M = 3.0f
        const val FORGET_MS = 30_000L
        /** Well measured: the rover often comes back to its other side later than after half a minute. */
        const val FORGET_LASTING_MS = 180_000L
        const val KEEP_WITHIN_M = 0.50f
    }
}
