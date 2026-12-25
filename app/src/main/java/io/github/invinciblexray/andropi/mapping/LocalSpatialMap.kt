package io.github.invinciblexray.andropi.mapping

import io.github.invinciblexray.andropi.core.model.RoverSize
import io.github.invinciblexray.andropi.localization.Landmark
import io.github.invinciblexray.andropi.localization.LocalPose
import kotlin.math.hypot

/**
 * Bounded 2D spatial grid map with temporal decay and bounded keyframe storage.
 * Designed for constant memory footprint and zero heap allocation on the Cortex-A53 hot path.
 */
class LocalSpatialMap(
    val gridWidth: Int = GRID_CELLS,
    val gridHeight: Int = GRID_CELLS,
    val resolutionM: Float = CELL_M,
    private val maxKeyframes: Int = 12,
    private val confidenceDecayPerSec: Float = 0.92f,
    internal val minConfidenceThreshold: Float = 0.20f,
) {
    // Pre-allocated cells
    val cells: Array<Array<LocalMapCell>> = Array(gridWidth) { gx ->
        Array(gridHeight) { gy ->
            val xm = (gx - gridWidth / 2) * resolutionM
            val ym = (gy - gridHeight / 2) * resolutionM
            LocalMapCell(
                gridX = gx,
                gridY = gy,
                mapXM = xm,
                mapYM = ym,
                state = MapCellState.UNCERTAIN,
                confidence = 0.0f,
                lastUpdatedMs = 0L,
            )
        }
    }

    private val keyframes = mutableListOf<Keyframe>()
    /** Copy of the keyframe list (safe to iterate while the camera thread adds keyframes). */
    val storedKeyframes: List<Keyframe> get() = synchronized(this) { keyframes.toList() }

    private var nextKeyframeId = 1
    var lastDecayTimeMs: Long = 0L

    /**
     * Measured obstacle positions (x, y) in metres, finer than the cells. Written by the mapper
     * together with the cells they lie in, which are OCCUPIED.
     */
    var obstaclePoints: List<Pair<Float, Float>> = emptyList()

    /**
     * Not seen because one of [obstaclePoints] is in front. The rover must not brush against it, but no
     * way is refused for it: ways lead over places seen free only, and these are not.
     */
    var hiddenPoints: List<Pair<Float, Float>> = emptyList()

    /** Everything the rover must not touch. */
    val solidPoints: List<Pair<Float, Float>> get() = obstaclePoints + hiddenPoints

    /** Where something most likely stands though it was not measured: no way is refused for it, but ways keep off it like off a thing. */
    val guessedPoints: List<Pair<Float, Float>> get() = hiddenPoints + wallFeet

    /** Where something stood in an earlier run. Ways lead around it as long as there is another one. */
    var earlierPoints: List<Pair<Float, Float>> = emptyList()

    /** Where a look around found no way on. No way leads there before the rover has looked around where it is now. */
    var deadEnds: List<Pair<Float, Float>> = emptyList()

    /** Feet of walls seen in several pictures of this drive. No corner turns into them; ways go by [deadEnds]. */
    var wallFeet: List<Pair<Float, Float>> = emptyList()

    /** Where such a wall most likely goes on up to its corner. Only the body of the rover keeps clear of it, no way is chosen by it. */
    var wallEnds: List<Pair<Float, Float>> = emptyList()

    /** Where the rover itself stood in the last moments, see [noteStanding]: nothing else can stand there. */
    @Volatile var stood: List<LocalPose> = emptyList()
    private val stoodUntil = ArrayDeque<Pair<LocalPose, Long>>()

    /** The rover is at [pose]. Remembered for [STOOD_MS] after it left. */
    fun noteStanding(pose: LocalPose, nowMs: Long) {
        val last = stoodUntil.lastOrNull()?.first
        val isSame = last != null && hypot(pose.xM - last.xM, pose.yM - last.yM) < STOOD_STEP_M &&
            kotlin.math.abs(Math.IEEEremainder((pose.yawDeg - last.yawDeg).toDouble(), 360.0)) < STOOD_STEP_DEG
        if (isSame) stoodUntil[stoodUntil.lastIndex] = Pair(last!!, nowMs) else stoodUntil.addLast(Pair(pose, nowMs))
        while (stoodUntil.size > MAX_STOOD || nowMs - stoodUntil.first().second > STOOD_MS) stoodUntil.removeFirst()
        stood = stoodUntil.map { it.first }
    }

    /** How far the middle of the rover keeps from [obstaclePoints], see [RoverSize.clearanceM]. */
    var clearanceM = RoverSize().clearanceM

    /**
     * Cells the middle of the rover must stay out of because of obstacles. An occupied cell keeps
     * [inflationCells] cells around it clear. Where the obstacle was measured to the decimetre the
     * distance counts from there: a quarter-metre cell on each side would close a gap that the
     * rover fits through. [withEarlier]: also where something stood in an earlier run.
     *
     * [rover]: where it is now. Standing nearer to something than [clearanceM] it could not leave any
     * more, so the first steps only have to bring it no nearer to that thing.
     */
    fun obstacleMask(inflationCells: Int, withEarlier: Boolean = false, rover: LocalPose? = null): Array<BooleanArray> {
        val mask = Array(gridWidth) { BooleanArray(gridHeight) }
        val measured = Array(gridWidth) { BooleanArray(gridHeight) }
        val reach = kotlin.math.ceil(clearanceM / resolutionM).toInt() + 1
        for ((i, point) in (if (withEarlier) obstaclePoints + earlierPoints else obstaclePoints).withIndex()) {
            val (x, y) = point
            val px = Math.round(x / resolutionM) + gridWidth / 2
            val py = Math.round(y / resolutionM) + gridHeight / 2
            val roverM = if (rover == null) clearanceM else kotlin.math.hypot(x - rover.xM, y - rover.yM)
            for (gx in px - reach..px + reach) for (gy in py - reach..py + reach) {
                if (gx !in 0 until gridWidth || gy !in 0 until gridHeight) continue
                if (gx == px && gy == py && i < obstaclePoints.size) measured[gx][gy] = true
                val cell = cells[gx][gy]
                val away = kotlin.math.hypot(cell.mapXM - x, cell.mapYM - y)
                if (away > clearanceM) continue
                val isWayOut = rover != null && roverM < clearanceM && away >= roverM &&
                    kotlin.math.hypot(cell.mapXM - rover.xM, cell.mapYM - rover.yM) <= WAY_OUT_M
                if (!isWayOut) mask[gx][gy] = true
            }
        }
        for (gx in 0 until gridWidth) for (gy in 0 until gridHeight) {
            if (cells[gx][gy].state != MapCellState.OCCUPIED) continue
            mask[gx][gy] = true
            if (measured[gx][gy]) continue
            for (ix in -inflationCells..inflationCells) for (iy in -inflationCells..inflationCells) {
                if (kotlin.math.hypot(ix.toDouble(), iy.toDouble()) > inflationCells) continue
                val nx = gx + ix
                val ny = gy + iy
                if (nx in 0 until gridWidth && ny in 0 until gridHeight) mask[nx][ny] = true
            }
        }
        return mask
    }

    /**
     * What a step into each cell costs on top of its length, x + y * width: a way close by a thing is longer than one a
     * little further off. Nothing is forbidden by it; a narrow gap costs the same everywhere and is driven as before.
     */
    fun nearCosts(inflationCells: Int, withEarlier: Boolean = false): FloatArray {
        val costs = FloatArray(gridWidth * gridHeight)
        val measured = BooleanArray(gridWidth * gridHeight)
        val reach = kotlin.math.ceil((clearanceM + SPARE_M) / resolutionM).toInt() + 1
        fun near(gx: Int, gy: Int, spareM: Float) {
            val cost = NEAR_COST * (1f - spareM.coerceAtLeast(0f) / SPARE_M)
            if (cost > costs[gy * gridWidth + gx]) costs[gy * gridWidth + gx] = cost
        }
        for ((i, point) in ((if (withEarlier) obstaclePoints + earlierPoints else obstaclePoints) + guessedPoints).withIndex()) {
            val (x, y) = point
            val px = Math.round(x / resolutionM) + gridWidth / 2
            val py = Math.round(y / resolutionM) + gridHeight / 2
            for (gx in maxOf(px - reach, 0)..minOf(px + reach, gridWidth - 1)) for (gy in maxOf(py - reach, 0)..minOf(py + reach, gridHeight - 1)) {
                if (gx == px && gy == py && i < obstaclePoints.size) measured[gy * gridWidth + gx] = true
                val cell = cells[gx][gy]
                near(gx, gy, kotlin.math.hypot(cell.mapXM - x, cell.mapYM - y) - clearanceM)
            }
        }
        val n = inflationCells + kotlin.math.ceil(SPARE_M / resolutionM).toInt()
        for (gy in 0 until gridHeight) for (gx in 0 until gridWidth) {
            if (cells[gx][gy].state != MapCellState.OCCUPIED || measured[gy * gridWidth + gx]) continue
            for (ix in -n..n) for (iy in -n..n) {
                val nx = gx + ix
                val ny = gy + iy
                if (nx !in 0 until gridWidth || ny !in 0 until gridHeight) continue
                near(nx, ny, (kotlin.math.hypot(ix.toFloat(), iy.toFloat()) - inflationCells) * resolutionM)
            }
        }
        return costs
    }

    /**
     * Updates an individual cell with fresh observation.
     */
    fun updateCell(gridX: Int, gridY: Int, state: MapCellState, confidence: Float, timestampMs: Long) {
        if (gridX !in 0 until gridWidth || gridY !in 0 until gridHeight) return

        val cell = cells[gridX][gridY]
        if (cell.state == MapCellState.UNCERTAIN) {
            cell.state = state
            cell.confidence = confidence.coerceIn(0f, 1f)
        } else {
            if (cell.state == state) {
                // Reinforce observation
                cell.confidence = (cell.confidence + confidence * 0.25f).coerceIn(0f, 1f)
            } else if (state == MapCellState.OCCUPIED) {
                // Safety conservative bias: Occupied evidence overrides Free if confident
                if (confidence >= 0.40f) {
                    cell.state = MapCellState.OCCUPIED
                    cell.confidence = confidence
                } else {
                    cell.confidence = (cell.confidence - confidence * 0.3f).coerceAtLeast(0f)
                    if (cell.confidence < minConfidenceThreshold) {
                        cell.state = MapCellState.UNCERTAIN
                    }
                }
            } else if (state == MapCellState.FREE) {
                // Free evidence cautiously decrements occupied confidence
                cell.confidence = (cell.confidence - confidence * 0.25f).coerceAtLeast(0f)
                if (cell.confidence < minConfidenceThreshold) {
                    cell.state = MapCellState.FREE
                    cell.confidence = confidence * 0.5f
                }
            } else {
                cell.confidence = (cell.confidence * 0.5f + confidence * 0.5f).coerceIn(0f, 1f)
            }
        }
        cell.lastUpdatedMs = timestampMs
    }

    /** State of every cell as its number in [MapCellState], x + y * [gridWidth]. */
    fun states() = ByteArray(gridWidth * gridHeight) { cells[it % gridWidth][it / gridWidth].state.ordinal.toByte() }

    fun confidences() = FloatArray(gridWidth * gridHeight) { cells[it % gridWidth][it / gridWidth].confidence }

    /** Takes over what was worked out from [states] and [confidences]; [touched]: 1 for cells updated at [nowMs]. */
    internal fun takeOver(states: ByteArray, confidence: FloatArray, touched: ByteArray, nowMs: Long) {
        for (i in states.indices) {
            val cell = cells[i % gridWidth][i / gridWidth]
            cell.state = STATES[states[i].toInt()]
            cell.confidence = confidence[i]
            if (touched[i].toInt() != 0) cell.lastUpdatedMs = nowMs
        }
    }

    /** Nothing is known about this cell any more. */
    fun forgetCell(gridX: Int, gridY: Int) {
        cells[gridX][gridY].state = MapCellState.UNCERTAIN
        cells[gridX][gridY].confidence = 0f
    }

    /**
     * Applies temporal decay across all cells.
     */
    fun decay(nowMs: Long) {
        fadeSinceLast(nowMs)?.let(::fade)
    }

    /** What is left of the confidence after the time since the last call, null when none has passed. */
    internal fun fadeSinceLast(nowMs: Long): Float? {
        val last = lastDecayTimeMs
        lastDecayTimeMs = nowMs
        if (last <= 0L) return null
        val dtSec = ((nowMs - last) / 1000.0f).coerceIn(0.0f, 10.0f)
        return if (dtSec <= 0f) null else Math.pow(confidenceDecayPerSec.toDouble(), dtSec.toDouble()).toFloat()
    }

    internal fun fade(decayFactor: Float) {
        for (x in 0 until gridWidth) {
            for (y in 0 until gridHeight) {
                val cell = cells[x][y]
                if (cell.state != MapCellState.UNCERTAIN) {
                    cell.confidence *= decayFactor
                    if (cell.confidence < minConfidenceThreshold) {
                        cell.state = MapCellState.UNCERTAIN
                        cell.confidence = 0.0f
                    }
                }
            }
        }
    }

    /**
     * Considers creating a keyframe if rover has moved sufficiently since last keyframe.
     */
    fun maybeCreateKeyframe(
        pose: LocalPose,
        landmarks: List<Landmark>,
        timestampNs: Long,
        minTransM: Float = 0.40f,
        minRotDeg: Float = 20.0f,
    ): Boolean {
        val lastKf = keyframes.lastOrNull()
        val shouldCreate = if (lastKf == null) {
            true
        } else {
            val dist = hypot(pose.xM - lastKf.pose.xM.toDouble(), pose.yM - lastKf.pose.yM.toDouble()).toFloat()
            val rotDiff = Math.abs(pose.yawDeg - lastKf.pose.yawDeg)
            dist >= minTransM || rotDiff >= minRotDeg
        }

        if (shouldCreate) {
            if (keyframes.size >= maxKeyframes) {
                keyframes.removeAt(0) // Enforce bounded memory
            }
            keyframes.add(
                Keyframe(
                    id = nextKeyframeId++,
                    pose = pose,
                    landmarks = landmarks.map { it.copy() },
                    timestampNs = timestampNs,
                )
            )
            return true
        }
        return false
    }

    /**
     * Summarizes current local map occupancy.
     */
    fun getSummary(nowMs: Long = System.currentTimeMillis(), isRelocalized: Boolean = false): LocalMapState {
        var occupied = 0
        var free = 0
        var uncertain = 0
        var totalConf = 0.0f

        for (x in 0 until gridWidth) {
            for (y in 0 until gridHeight) {
                val cell = cells[x][y]
                when (cell.state) {
                    MapCellState.OCCUPIED -> {
                        occupied++
                        totalConf += cell.confidence
                    }
                    MapCellState.FREE -> {
                        free++
                        totalConf += cell.confidence
                    }
                    MapCellState.UNCERTAIN -> uncertain++
                }
            }
        }

        return summaryOf(nowMs, isRelocalized, occupied, free, uncertain, totalConf)
    }

    internal fun summaryOf(nowMs: Long, isRelocalized: Boolean, occupied: Int, free: Int, uncertain: Int, totalConf: Float): LocalMapState {
        val nonUncertainCount = occupied + free
        val mapConf = if (nonUncertainCount > 0) (totalConf / nonUncertainCount).coerceIn(0f, 1f) else 0.0f

        return LocalMapState(
            timestampMs = nowMs,
            activeLandmarksCount = keyframes.lastOrNull()?.landmarks?.size ?: 0,
            keyframesCount = keyframes.size,
            occupiedCellsCount = occupied,
            freeCellsCount = free,
            uncertainCellsCount = uncertain,
            mapConfidence = mapConf,
            isRelocalized = isRelocalized,
        )
    }

    /**
     * Consistent deep copy of the map for readers on other threads (navigation planner).
     * Writers ([LocalSpatialMapper]) mutate under `synchronized(map)`; the planner must plan on
     * a snapshot so it never sees a half-updated grid.
     */
    fun snapshot(): LocalSpatialMap = synchronized(this) {
        val copy = LocalSpatialMap(
            gridWidth = gridWidth,
            gridHeight = gridHeight,
            resolutionM = resolutionM,
            maxKeyframes = maxKeyframes,
            confidenceDecayPerSec = confidenceDecayPerSec,
            minConfidenceThreshold = minConfidenceThreshold,
        )
        for (x in 0 until gridWidth) {
            for (y in 0 until gridHeight) {
                val src = cells[x][y]
                val dst = copy.cells[x][y]
                dst.state = src.state
                dst.confidence = src.confidence
                dst.lastUpdatedMs = src.lastUpdatedMs
            }
        }
        copy.obstaclePoints = obstaclePoints
        copy.earlierPoints = earlierPoints
        copy.deadEnds = deadEnds
        copy.wallFeet = wallFeet
        copy.wallEnds = wallEnds
        copy.hiddenPoints = hiddenPoints
        copy.stood = stood
        copy.clearanceM = clearanceM
        copy.keyframes.addAll(keyframes)
        copy.nextKeyframeId = nextKeyframeId
        copy.lastDecayTimeMs = lastDecayTimeMs
        copy
    }

    fun clear() {
        for (x in 0 until gridWidth) {
            for (y in 0 until gridHeight) {
                cells[x][y].state = MapCellState.UNCERTAIN
                cells[x][y].confidence = 0.0f
                cells[x][y].lastUpdatedMs = 0L
            }
        }
        obstaclePoints = emptyList()
        earlierPoints = emptyList()
        deadEnds = emptyList()
        wallFeet = emptyList()
        wallEnds = emptyList()
        hiddenPoints = emptyList()
        stoodUntil.clear()
        stood = emptyList()
        keyframes.clear()
        nextKeyframeId = 1
        lastDecayTimeMs = 0L
    }

    companion object {
        /** A quarter of a metre was too coarse: whether a gap was open depended on where the lines of the grid ran. */
        const val CELL_M = 0.10f
        /** 6 m by 6 m, the start of the drive in the middle. */
        const val GRID_CELLS = 60
        /** 20 m by 20 m: the floor of a house. Only what lies near the rover is ever filled, the rest costs memory alone. */
        const val HOUSE_CELLS = 200
        /** So much further than [clearanceM] the rover keeps from things where there is room. */
        const val SPARE_M = 0.15f
        /** A step right beside a thing counts like this many more. */
        const val NEAR_COST = 2f
        /** This near to the rover, places only have to be no nearer to a thing than the rover is now. */
        const val WAY_OUT_M = 0.30f
        const val STOOD_MS = 30_000L
        private const val STOOD_STEP_M = 0.02f
        private const val STOOD_STEP_DEG = 5.0
        private const val MAX_STOOD = 60
        private val STATES = MapCellState.values()
    }
}

