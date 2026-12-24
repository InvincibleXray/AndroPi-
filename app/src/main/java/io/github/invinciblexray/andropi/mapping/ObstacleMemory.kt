package io.github.invinciblexray.andropi.mapping

import io.github.invinciblexray.andropi.rust.NativeBrain
import io.github.invinciblexray.andropi.rust.NativeMemory
import io.github.invinciblexray.andropi.core.model.RoverSize
import io.github.invinciblexray.andropi.localization.LocalPose
import java.util.TreeMap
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
 *
 * The same is written in Rust ([NativeMemory], `memory.rs`), which does the work where it can; the places are then kept there,
 * and come back here when it refuses something. Whoever changes a number here has to change it there too.
 */
class ObstacleMemory {
    private class Cell(var points: Int, var pictures: Int, var lastSeenMs: Long) {
        var sumX = 0.0
        var sumY = 0.0
        /** Lines of sight to the floor behind it since something was last measured here: through this place, left and right of it. */
        val seenPast = IntArray(3)
        /**
         * Only floor seen on both sides too tells that nothing stands here. Past the edge of a box floor is always seen
         * within a few centimetres of its last place, and round a thin leg on both sides: that made the rover forget what it then touched.
         */
        val isSeenThrough get() = seenPast[0] >= MIN_SEEN_THROUGH && seenPast[1] >= MIN_SEEN_BESIDE && seenPast[2] >= MIN_SEEN_BESIDE
        /** Where in the cell things were measured, not just its middle. */
        val x get() = (sumX / points).toFloat()
        val y get() = (sumY / points).toFloat()
        /** Straight behind what was measured, as the rover looked: sums like [sumX]. No points: nothing is supposed there. */
        var backPoints = 0
        var backX = 0.0
        var backY = 0.0
        /** Known from an earlier run, not measured in this one. */
        var earlier = false
        /** Only for what is supposed: compared with the floor seen before. */
        var isChecked = false
        /** Since when floor is known to be here instead of what was supposed. */
        var emptySinceMs: Long? = null
    }

    /** All three lists in the order of their keys: a list that comes out must not depend on what was in it before, nor on who keeps it. */
    private val cells = TreeMap<Long, Cell>()

    /**
     * What the camera cannot see behind the front of a thing. A box seen from one side has a depth, and
     * a rover that only knows the front curves into it as soon as it is past. Solid until floor is seen there.
     */
    private val hidden = TreeMap<Long, Cell>()

    /** The floor as seen from the last places, see [supposeOnlyUnseen]. */
    private class View(val pose: LocalPose, val floor: List<ObstaclePoint>)
    private val views = ArrayDeque<View>()

    /** Everything well measured in this run and what is known from earlier ones; only floor seen behind it removes it. */
    private val lasting = TreeMap<Long, Cell>()

    /** Lens ahead of the middle of the rover, see [io.github.invinciblexray.andropi.core.model.CameraGeometry.aheadM]. */
    @Volatile var cameraAheadM = FRONT_AHEAD_M

    @Volatile var roverSize = RoverSize()

    /** The memory in Rust, while it is there. The lists here are empty then. */
    private var held: NativeMemory.Held? = null

    /** Rust refused something: until [clear] the memory stays here, instead of moving to and fro. */
    private var isRefused = false

    /** What Rust remembered could not be read back. */
    private var isLost = false

    internal val isInRust: Boolean
        @Synchronized get() = held != null

    /** What Rust answers to [work], or null when the work is to be done here; everything remembered is here then. */
    private fun <T : Any> inRust(work: (NativeMemory.Held) -> T?): T? {
        if (NativeMemory.isAvailable) {
            val rust = held ?: moveToRust()
            if (rust != null) work(rust)?.let { return it }
            if (!isRefused) android.util.Log.w("ObstacleMemory", "Rust refused, the memory stays in Kotlin until it is cleared")
            isRefused = true
        }
        moveBack()
        return null
    }

    private fun moveToRust(): NativeMemory.Held? {
        if (isRefused) return null
        held = NativeMemory.hold(words())
        if (held != null) forgetAll()
        return held
    }

    private fun moveBack() {
        val rust = held ?: return
        // Whatever fails here, for want of memory say: as long as it was not read completely, it stays in Rust.
        val words = rust.words()
        if (words != null) read(words) else {
            // Reading refuses nothing that is held, so this should never happen. If it does, "nothing remembered" must not
            // be taken for "nothing there".
            isLost = true
            android.util.Log.e("ObstacleMemory", "What was remembered in Rust is lost: the way ahead counts as closed until the memory is cleared")
        }
        held = null
        rust.free()
    }

    /** Everything remembered, in the order in which `memory.rs` reads and writes it. */
    private fun words(): LongArray {
        val lists = listOf(cells, hidden, lasting)
        val w = NativeMemory.Words(LongArray(6 + CELL_WORDS * lists.sumOf { it.size } + views.sumOf { 5 + 2 * it.floor.size }))
        w.put(rangeYawDeg)
        w.put(rangeSteady)
        for (list in lists) {
            w.put(list.size)
            for ((k, c) in list) {
                val isShared = list === lasting && cells[k] === c
                w.put(k)
                w.put((if (c.earlier) IS_EARLIER else 0) + (if (c.isChecked) IS_CHECKED else 0) + (if (c.emptySinceMs != null) IS_EMPTY else 0) + (if (isShared) IS_SHARED else 0))
                w.put(c.points)
                w.put(c.pictures)
                w.put(c.lastSeenMs)
                w.put(c.sumX)
                w.put(c.sumY)
                for (n in c.seenPast) w.put(n)
                w.put(c.backPoints)
                w.put(c.backX)
                w.put(c.backY)
                w.put(c.emptySinceMs ?: 0L)
            }
        }
        w.put(views.size)
        for (view in views) {
            w.put(view.pose.timestampNs)
            w.put(view.pose.xM)
            w.put(view.pose.yM)
            w.put(view.pose.yawDeg)
            w.put(2 * view.floor.size)
            for (p in view.floor) {
                w.put(p.aheadM)
                w.put(p.leftM)
            }
        }
        return w.all
    }

    private fun read(words: LongArray) {
        forgetAll()
        val w = NativeMemory.Words(words)
        rangeYawDeg = w.float()
        rangeSteady = w.int()
        for (list in listOf(cells, hidden, lasting)) repeat(w.int()) {
            val k = w.long()
            val flags = w.int()
            val c = Cell(w.int(), w.int(), w.long())
            c.sumX = w.double()
            c.sumY = w.double()
            for (i in 0..2) c.seenPast[i] = w.int()
            c.backPoints = w.int()
            c.backX = w.double()
            c.backY = w.double()
            val emptySinceMs = w.long()
            c.earlier = flags and IS_EARLIER != 0
            c.isChecked = flags and IS_CHECKED != 0
            c.emptySinceMs = if (flags and IS_EMPTY != 0) emptySinceMs else null
            // One object in both lists: what is measured there from now on changes the lasting place too.
            list[k] = if (flags and IS_SHARED != 0) cells.getValue(k) else c
        }
        repeat(w.int()) {
            val pose = LocalPose(timestampNs = w.long(), xM = w.float(), yM = w.float(), yawDeg = w.float())
            views.addLast(View(pose, List(w.int() / 2) { ObstaclePoint(w.float(), w.float()) }))
        }
    }

    private fun forgetAll() {
        cells.clear()
        hidden.clear()
        views.clear()
        lasting.clear()
    }

    /** Adds what one picture showed, taken at [pose]; distances are from the lens. */
    @Synchronized
    fun add(points: List<ObstaclePoint>, pose: LocalPose, nowMs: Long) {
        if (inRust { it.add(points, cameraAheadM, pose, nowMs) } != null) return
        place(points, cameraAheadM, pose, nowMs, hasBack = true)
        // Only the front of things: what is seen behind something else has its own front elsewhere.
        val near = points.filter { it.aheadM in MIN_RANGE_M..MAX_RANGE_M }.groupBy { floor(it.leftM / CELL_M).toInt() }.values.flatMap { strip ->
            val front = strip.minOf { it.aheadM }
            strip.filter { it.aheadM <= front + CELL_M }
        }
        hidden.values.removeAll { c -> isOutdated(c, pose, nowMs) || c.emptySinceMs != null && !isKnownEmpty(c, nowMs) }
        // Each depth by itself: where both fall into one place a single picture is enough, which errs on the careful side.
        for (depth in HIDDEN_DEPTHS_M) put(
            hidden, near.map { ObstaclePoint(it.aheadM + depth, it.leftM) }, cameraAheadM, pose, nowMs,
        )
        hidden.values.removeAll { c -> isOutdated(c, pose, nowMs) }
        supposeOnlyUnseen(pose, nowMs)
    }

    /**
     * What a thing hides is only a guess: floor seen there from another place, shortly before, is not. Otherwise the
     * guess stays for good once the rover is past the thing, and holds it fast beside nothing.
     */
    private fun supposeOnlyUnseen(pose: LocalPose, nowMs: Long) {
        val new = hidden.values.filter { !it.isChecked && isSolid(it) }
        if (new.isEmpty()) return
        new.forEach { it.isChecked = true }
        for (view in views.asReversed()) {
            val ageMs = (pose.timestampNs - view.pose.timestampNs) / 1_000_000L
            if (ageMs !in 0..SEEN_EMPTY_MS) break
            val open = new.filter { it.emptySinceMs == null }
            if (open.isEmpty()) break
            countSeenThrough(open, view.pose, view.floor)
            for (c in open) if (c.isSeenThrough) c.emptySinceMs = nowMs - ageMs
        }
        // What was seen before must not add up with what is seen much later.
        new.forEach { it.seenPast.fill(0) }
    }

    private fun isKnownEmpty(c: Cell, nowMs: Long) = c.emptySinceMs?.let { nowMs - it in 0..SEEN_EMPTY_MS } == true

    /**
     * Thin legs seen in one picture, [legs] from the middle of the rover. They hold only a few points to follow, so
     * [add] learns of them late or never. Nothing is supposed behind them: a leg is as deep as it is wide.
     */
    @Synchronized
    fun addLegs(legs: List<ObstaclePoint>, pose: LocalPose, nowMs: Long) {
        if (inRust { it.addLegs(legs, pose, nowMs) } != null) return
        place(legs.flatMap { leg -> List(MIN_POINTS / MIN_PICTURES) { leg } }, 0f, pose, nowMs, maxRangeM = MAX_LEG_RANGE_M)
    }

    private fun place(points: List<ObstaclePoint>, sensorAheadM: Float, pose: LocalPose, nowMs: Long, hasBack: Boolean = false, maxRangeM: Float = MAX_RANGE_M) {
        put(cells, points.filter { it.aheadM in MIN_RANGE_M..maxRangeM }, sensorAheadM, pose, nowMs, hasBack)
        for ((k, cell) in cells) if (cell.pictures >= LASTING_PICTURES) lasting[k] = cell
        cells.values.removeAll { c -> isOutdated(c, pose, nowMs) }
    }

    private fun put(cells: TreeMap<Long, Cell>, points: List<ObstaclePoint>, sensorAheadM: Float, pose: LocalPose, nowMs: Long, hasBack: Boolean = false) {
        val yaw = Math.toRadians(pose.yawDeg.toDouble())
        val inPicture = HashSet<Long>()
        for (p in points) {
            val (x, y) = toMap(p.aheadM + sensorAheadM, p.leftM, pose)
            val k = key(x, y)
            val cell = cells.getOrPut(k) { Cell(0, 0, nowMs) }
            if ((cell.isChecked || cell.emptySinceMs != null) && hypot(x - cell.x, y - cell.y) > CHECKED_WITHIN_M) {
                // Another corner of the same cell: that place was not compared with the floor yet, and the old one,
                // seen empty, must not pull it over there.
                if (cell.emptySinceMs != null) {
                    cell.points = 0
                    cell.pictures = 0
                    cell.sumX = 0.0
                    cell.sumY = 0.0
                    inPicture.remove(k)
                }
                cell.isChecked = false
                cell.emptySinceMs = null
            }
            cell.points++
            cell.sumX += x
            cell.sumY += y
            if (hasBack) {
                cell.backPoints++
                cell.backX += x + THINNEST_M * cos(yaw)
                cell.backY += y + THINNEST_M * sin(yaw)
            }
            if (inPicture.add(k)) cell.pictures++
            cell.lastSeenMs = nowMs
            cell.seenPast.fill(0)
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
        if (inRust { it.addRange(distanceM, pose, nowMs) } != null) return
        rangeSteady = if (kotlin.math.abs(Math.IEEEremainder((pose.yawDeg - rangeYawDeg).toDouble(), 360.0)) <= 3.0) rangeSteady + 1 else 0
        rangeYawDeg = pose.yawDeg
        if (distanceM == null || distanceM !in MIN_RANGE_M..MAX_SONAR_M || rangeSteady < STEADY_READINGS) return
        place(listOf(-0.05f, 0.05f).flatMap { left -> List(MIN_POINTS / MIN_PICTURES) { ObstaclePoint(distanceM, left) } }, FRONT_AHEAD_M, pose, nowMs)
    }

    /** Distance from the front of the rover to the nearest remembered obstacle in its way, or null. */
    @Synchronized
    fun nearestAheadM(pose: LocalPose, directionDeg: Float, nowMs: Long): Float? {
        if (isLost) return 0f
        inRust { it.nearestAhead(pose, directionDeg, roverSize.halfWidthM, nowMs) }?.let { return it.firstOrNull()?.toFloat() }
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
    fun floorSeen(pose: LocalPose, floor: List<ObstaclePoint>, nowMs: Long = System.currentTimeMillis()) {
        if (inRust { it.floorSeen(floor, cameraAheadM, pose, nowMs) } != null) return
        // The same cell must not count one picture twice, also when it stands in two of the lists.
        val all = LinkedHashSet<Cell>().apply { addAll(cells.values); addAll(hidden.values); addAll(lasting.values) }
        countSeenThrough(all, pose, floor)
        for (list in listOf(cells, lasting)) list.values.removeAll { it.isSeenThrough }
        for (c in hidden.values) if (c.isSeenThrough) { c.emptySinceMs = nowMs; c.seenPast.fill(0) }
        // The same view again tells nothing new.
        val last = views.lastOrNull()?.pose
        if (floor.isNotEmpty() && (last == null || hypot(pose.xM - last.xM, pose.yM - last.yM) >= VIEW_STEP_M ||
                kotlin.math.abs(Math.IEEEremainder((pose.yawDeg - last.yawDeg).toDouble(), 360.0)) >= VIEW_STEP_DEG)
        ) {
            views.addLast(View(pose, floor))
            if (views.size > MAX_VIEWS) views.removeFirst()
        }
    }

    private fun countSeenThrough(places: Collection<Cell>, pose: LocalPose, floor: List<ObstaclePoint>) {
        if (places.isEmpty() || floor.isEmpty()) return
        val counts = NativeBrain.seenThrough(NativeBrain.flat(places.map { Pair(it.x, it.y) }), flat(floor), pose, cameraAheadM, CELL_M, SEEN_THROUGH_M, SEEN_BESIDE_M.start, SEEN_BESIDE_M.endInclusive)
        for ((i, c) in places.withIndex()) {
            if (counts != null) {
                for (k in 0..2) c.seenPast[k] += counts[3 * i + k].toInt()
                continue
            }
            val (ahead, left) = toBody(c, pose, 0f)
            val fromCamera = ahead - cameraAheadM
            if (fromCamera > 0f) for (p in floor) {
                if (fromCamera >= p.aheadM - CELL_M) continue
                val beside = p.leftM * fromCamera / p.aheadM - left
                if (kotlin.math.abs(beside) <= SEEN_THROUGH_M) c.seenPast[0]++
                else if (kotlin.math.abs(beside) in SEEN_BESIDE_M) c.seenPast[if (beside > 0f) 1 else 2]++
            }
        }
    }

    /** What an earlier run found around this place, in the map of this one. */
    @Synchronized
    fun loadEarlier(places: List<Pair<Float, Float>>) {
        if (inRust { it.loadEarlier(places) } != null) return
        for ((x, y) in places) {
            if (!x.isFinite() || !y.isFinite()) continue
            lasting.getOrPut(key(x, y)) { Cell(1, 0, 0L).apply { sumX = x.toDouble(); sumY = y.toDouble(); earlier = true } }
        }
    }

    /** Places known only from an earlier run: good for choosing a way, not a measurement. */
    @Synchronized
    fun earlierPositions(): List<Pair<Float, Float>> =
        inRust { it.lastingPositions(onlyEarlier = true) } ?: lasting.values.filter { it.earlier }.map { Pair(it.x, it.y) }

    /** Everything worth keeping for the next run from this place. */
    @Synchronized
    fun lastingPositions(): List<Pair<Float, Float>> =
        inRust { it.lastingPositions(onlyEarlier = false) } ?: lasting.values.map { Pair(it.x, it.y) }

    /** Map positions (x, y) of everything measured. */
    @Synchronized
    fun positions(pose: LocalPose, nowMs: Long): List<Pair<Float, Float>> =
        inRust { it.positions(pose, nowMs) } ?: cells.values.filter { c -> isSolid(c) && !isOutdated(c, pose, nowMs) }.map { Pair(it.x, it.y) }

    /** Where the camera could not see behind them. */
    @Synchronized
    fun hiddenPositions(pose: LocalPose, nowMs: Long): List<Pair<Float, Float>> {
        inRust { it.hiddenPositions(pose, nowMs) }?.let { return it }
        return hidden.filterKeys { k -> cells[k]?.let(::isSolid) != true }.values
            .filter { c -> c.emptySinceMs == null && isSolid(c) && !isOutdated(c, pose, nowMs) }.map { Pair(it.x, it.y) } + backs(pose, nowMs)
    }

    /** The far side of thin walls: floor seen past them removes [hidden], and the rover cut the corner it did not know of. */
    private fun backs(pose: LocalPose, nowMs: Long) = cells.values.filter { c -> c.backPoints > 0 && isSolid(c) && !isOutdated(c, pose, nowMs) }
        .map { Pair((it.backX / it.backPoints).toFloat(), (it.backY / it.backPoints).toFloat()) }

    @Synchronized
    fun clear() {
        if (inRust { it.clear() } == null) forgetAll()
        isRefused = false
        isLost = false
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
        /** What a memory that knows nothing looks like in Rust. */
        internal fun emptyWords(): LongArray = ObstacleMemory().words()

        const val CELL_M = 0.10f
        /** The front of the rover with its range sensor; the pose is its middle. */
        const val FRONT_AHEAD_M = 0.11f
        const val MIN_RANGE_M = 0.05f
        /** Further off the measured distance came out up to a third short, and stood in free space. */
        const val MAX_RANGE_M = 0.80f
        /** The foot of a leg is measured by the height of the lens, not by motion: right to a centimetre still at 1 m. */
        const val MAX_LEG_RANGE_M = 1.25f
        const val MIN_POINTS = 4
        /** Straight behind the front of a thing: along the line of sight it would seem wider than it is. */
        val HIDDEN_DEPTHS_M = floatArrayOf(0.10f, 0.20f)
        /** Nothing measured is taken for thinner than this. */
        const val THINNEST_M = 0.05f
        /** Only what is in the way now: the beam is wide, further off it says little about where. */
        const val MAX_SONAR_M = 0.60f
        /** Readings (10 per second) with an unchanged heading before one counts. */
        const val STEADY_READINGS = 3
        const val MIN_PICTURES = 2
        /** Seen in this many pictures, a thing is worth remembering for the next run. */
        const val LASTING_PICTURES = 8
        /** A line of sight this near to a place goes through it. */
        const val SEEN_THROUGH_M = 0.01f
        const val MIN_SEEN_THROUGH = 2
        /** Further off than an edge is wrong by, see [Cell.isSeenThrough]. */
        val SEEN_BESIDE_M = 0.03f..0.06f
        const val MIN_SEEN_BESIDE = 1
        const val FAR_M = 3.0f
        /** So long floor seen at a place counts more than the guess that something is hidden there. */
        const val SEEN_EMPTY_MS = 15_000L
        /** A cell is a decimetre wide: floor seen in one corner of it says nothing about the other. */
        const val CHECKED_WITHIN_M = 0.05f
        /** A picture taken this far from the last one shows the floor along other lines. */
        const val VIEW_STEP_M = 0.02f
        const val VIEW_STEP_DEG = 3.0
        const val MAX_VIEWS = 60
        const val FORGET_MS = 30_000L
        /** Well measured: the rover often comes back to its other side later than after half a minute. */
        const val FORGET_LASTING_MS = 180_000L
        const val KEEP_WITHIN_M = 0.50f

        /** One place in [words], and its flags; the same stand in `memory.rs`. */
        private const val CELL_WORDS = 14
        private const val IS_EARLIER = 1
        private const val IS_CHECKED = 2
        private const val IS_EMPTY = 4
        /** Among the lasting ones: the very object that stands in [cells]. */
        private const val IS_SHARED = 8
    }
}
