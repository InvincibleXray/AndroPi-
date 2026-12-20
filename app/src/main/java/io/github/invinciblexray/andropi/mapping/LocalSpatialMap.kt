package io.github.invinciblexray.andropi.mapping

import io.github.invinciblexray.andropi.localization.Landmark
import io.github.invinciblexray.andropi.localization.LocalPose
import kotlin.math.hypot

/**
 * Bounded 2D spatial grid map with temporal decay and bounded keyframe storage.
 * Designed for constant memory footprint and zero heap allocation on the Cortex-A53 hot path.
 */
class LocalSpatialMap(
    val gridWidth: Int = 24,
    val gridHeight: Int = 24,
    val resolutionM: Float = 0.25f,
    private val maxKeyframes: Int = 12,
    private val confidenceDecayPerSec: Float = 0.92f,
    private val minConfidenceThreshold: Float = 0.20f,
) {
    // 576 pre-allocated cells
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
     * Cells the middle of the rover must stay out of because of obstacles. An occupied cell keeps
     * [inflationCells] cells around it clear. Where the obstacle was measured to the decimetre the
     * distance counts from there: a quarter-metre cell on each side would close a gap that the
     * rover fits through.
     */
    fun obstacleMask(inflationCells: Int): Array<BooleanArray> {
        val mask = Array(gridWidth) { BooleanArray(gridHeight) }
        val measured = Array(gridWidth) { BooleanArray(gridHeight) }
        val reach = kotlin.math.ceil(POINT_CLEARANCE_M / resolutionM).toInt() + 1
        for ((x, y) in obstaclePoints) {
            val px = Math.round(x / resolutionM) + gridWidth / 2
            val py = Math.round(y / resolutionM) + gridHeight / 2
            for (gx in px - reach..px + reach) for (gy in py - reach..py + reach) {
                if (gx !in 0 until gridWidth || gy !in 0 until gridHeight) continue
                if (gx == px && gy == py) measured[gx][gy] = true
                if (kotlin.math.hypot(cells[gx][gy].mapXM - x, cells[gx][gy].mapYM - y) <= POINT_CLEARANCE_M) mask[gx][gy] = true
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

    /**
     * Applies temporal decay across all cells.
     */
    fun decay(nowMs: Long) {
        if (lastDecayTimeMs <= 0L) {
            lastDecayTimeMs = nowMs
            return
        }
        val dtSec = ((nowMs - lastDecayTimeMs) / 1000.0f).coerceIn(0.0f, 10.0f)
        lastDecayTimeMs = nowMs
        if (dtSec <= 0f) return

        val decayFactor = Math.pow(confidenceDecayPerSec.toDouble(), dtSec.toDouble()).toFloat()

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
        var nonUncertainCount = 0

        for (x in 0 until gridWidth) {
            for (y in 0 until gridHeight) {
                val cell = cells[x][y]
                when (cell.state) {
                    MapCellState.OCCUPIED -> {
                        occupied++
                        totalConf += cell.confidence
                        nonUncertainCount++
                    }
                    MapCellState.FREE -> {
                        free++
                        totalConf += cell.confidence
                        nonUncertainCount++
                    }
                    MapCellState.UNCERTAIN -> uncertain++
                }
            }
        }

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
        keyframes.clear()
        nextKeyframeId = 1
        lastDecayTimeMs = 0L
    }

    companion object {
        /** Half the length of the rover (0.225 m), 0.05 m for the 10 cm points, and room for cutting corners of the path. */
        const val POINT_CLEARANCE_M = 0.34f
    }
}

