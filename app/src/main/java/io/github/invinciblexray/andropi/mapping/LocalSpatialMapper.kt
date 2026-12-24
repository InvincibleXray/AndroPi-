package io.github.invinciblexray.andropi.mapping

import io.github.invinciblexray.andropi.rust.NativeBrain
import io.github.invinciblexray.andropi.fusion.FusedWorldState
import io.github.invinciblexray.andropi.localization.Landmark
import io.github.invinciblexray.andropi.localization.LocalPose
import kotlin.math.cos
import kotlin.math.sin
import kotlinx.coroutines.flow.MutableStateFlow
import kotlinx.coroutines.flow.StateFlow
import kotlinx.coroutines.flow.asStateFlow

/**
 * Concrete local spatial mapper implementing [MappingEngine].
 * Transforms Phase 4 egocentric visual occupancy observations into the persistent
 * local map frame anchored to the rover's startup origin.
 */
class LocalSpatialMapper(
    val spatialMap: LocalSpatialMap = LocalSpatialMap(),
    val transformer: MapCoordinateTransformer = MapCoordinateTransformer(),
) : MappingEngine {

    /** Where something was seen standing on the floor; kept while the rover stands still. */
    val obstacles = ObstacleMemory()

    companion object {
        /** With a map as large as a house. */
        fun forHouse() = LocalSpatialMapper(
            LocalSpatialMap(LocalSpatialMap.HOUSE_CELLS, LocalSpatialMap.HOUSE_CELLS),
            MapCoordinateTransformer(gridWidthCells = LocalSpatialMap.HOUSE_CELLS, gridHeightCells = LocalSpatialMap.HOUSE_CELLS),
        )

        /** The rover turns inside a circle through its corners, but not more than this is taken for free. */
        private const val FOOTPRINT_RADIUS_M = 0.225f
        /** What the vision says about a direction counts this far to both sides of its middle. */
        private const val HALF_STRIP_M = 0.125f
        /** Lower things than this could stand under a line of sight without being seen. */
        private const val SEEN_HEIGHT_M = 0.08f
        /** So many lines of sight to the floor make a place free, like in [ObstacleMemory.floorSeen]. */
        private const val MIN_FLOOR_LINES = 3
        private const val FLOOR_LINES_MS = 3_000L
        private const val FLOOR_CONFIDENCE = 0.8f
    }

    /** Lines of sight that met the floor in a cell lately, and when the last one did. */
    private val floorLines = IntArray(spatialMap.gridWidth * spatialMap.gridHeight)
    private val floorLinesMs = LongArray(spatialMap.gridWidth * spatialMap.gridHeight)
    /** Cells of the last picture that hold a measured obstacle. */
    private var solidCells: Set<Pair<Int, Int>> = emptySet()

    private val _mapStateFlow = MutableStateFlow(LocalMapState())
    val mapStateFlow: StateFlow<LocalMapState> = _mapStateFlow.asStateFlow()

    /**
     * Integrates Phase 4 visual occupancy grid cells and rover pose into the persistent local map.
     *
     * [floorSeen]: places where the floor itself was seen, from a lens [cameraHeightM] above it.
     */
    fun updateFromVision(
        occupancyCells: List<io.github.invinciblexray.andropi.vision.OccupancyCell>,
        roverPose: LocalPose,
        landmarks: List<Landmark>,
        timestampNs: Long,
        isRelocalized: Boolean = false,
        floorSeen: List<ObstaclePoint> = emptyList(),
        cameraHeightM: Float = 0f,
        nowMs: Long = System.currentTimeMillis(),
    ): LocalMapState = synchronized(spatialMap) {

        // Remembered obstacles do not fade, so that the planner keeps leading around them.
        spatialMap.obstaclePoints = obstacles.positions(roverPose, nowMs)
        spatialMap.hiddenPoints = obstacles.hiddenPositions(roverPose, nowMs)
        spatialMap.earlierPoints = obstacles.earlierPositions()
        spatialMap.noteStanding(roverPose, nowMs)
        spatialMap.clearanceM = obstacles.roverSize.clearanceM
        val solid = spatialMap.obstaclePoints.mapNotNullTo(HashSet()) { (x, y) -> transformer.mapToGrid(io.github.invinciblexray.andropi.fusion.Point2D(x, y)) }
        val fade = spatialMap.fadeSinceLast(nowMs)

        val done = addInRust(occupancyCells, roverPose, floorSeen, cameraHeightM, solid, fade, nowMs)
        if (done == null) addPicture(occupancyCells, roverPose, floorSeen, cameraHeightM, solid, fade, nowMs)
        solidCells = solid

        // Register keyframe if rover moved sufficiently
        spatialMap.maybeCreateKeyframe(
            pose = roverPose,
            landmarks = landmarks,
            timestampNs = timestampNs,
        )

        // Update summary state flow
        val summary = if (done == null) spatialMap.getSummary(nowMs, isRelocalized)
        else spatialMap.summaryOf(nowMs, isRelocalized, done[0].toInt(), done[1].toInt(), done[2].toInt(), done[3].toFloat())
        _mapStateFlow.value = summary
        summary
    }

    private fun footprintM() = minOf(FOOTPRINT_RADIUS_M, kotlin.math.hypot(obstacles.roverSize.widthM, obstacles.roverSize.lengthM) / 2)

    /** [addPicture] in Rust: numbers of occupied, free and unknown cells and the sum of their confidence, or null when nothing was done. */
    private fun addInRust(
        occupancyCells: List<io.github.invinciblexray.andropi.vision.OccupancyCell>, pose: LocalPose, floorSeen: List<ObstaclePoint>, cameraHeightM: Float,
        solid: Set<Pair<Int, Int>>, fade: Float?, nowMs: Long,
    ): DoubleArray? {
        val map = spatialMap
        if (!NativeBrain.isAvailable || transformer.gridWidthCells != map.gridWidth || transformer.gridHeightCells != map.gridHeight || transformer.gridResolutionM != map.resolutionM) return null
        val stretches = FloatArray(occupancyCells.size * 5)
        occupancyCells.forEachIndexed { i, c ->
            stretches[5 * i] = MapCoordinateTransformer.azimuthDeg(c.sector)
            stretches[5 * i + 1] = c.minDistanceM
            stretches[5 * i + 2] = c.maxDistanceM
            stretches[5 * i + 3] = transformer.mapCellState(c.state).ordinal.toFloat()
            stretches[5 * i + 4] = c.confidence
        }
        fun numbers(cells: Set<Pair<Int, Int>>) = IntArray(cells.size).also { out -> cells.forEachIndexed { i, (gx, gy) -> out[i] = gy * map.gridWidth + gx } }
        val states = map.states()
        val confidence = map.confidences()
        val touched = ByteArray(states.size)
        val summary = NativeBrain.addToMap(
            map, nowMs, states, confidence, touched, floorLines, floorLinesMs, stretches, flat(floorSeen), numbers(solidCells), numbers(solid),
            map.minConfidenceThreshold, pose, footprintM(), obstacles.cameraAheadM, cameraHeightM, fade,
        ) ?: return null
        map.takeOver(states, confidence, touched, nowMs)
        return summary
    }

    private fun addPicture(
        occupancyCells: List<io.github.invinciblexray.andropi.vision.OccupancyCell>, roverPose: LocalPose, floorSeen: List<ObstaclePoint>, cameraHeightM: Float,
        solid: Set<Pair<Int, Int>>, fade: Float?, nowMs: Long,
    ) {
        // 1. Mark the rover's immediate footprint at current pose as FREE when tracked
        val roverGridCoords = transformer.mapToGrid(io.github.invinciblexray.andropi.fusion.Point2D(roverPose.xM, roverPose.yM))
        if (roverGridCoords != null) {
            spatialMap.updateCell(
                gridX = roverGridCoords.first,
                gridY = roverGridCoords.second,
                state = MapCellState.FREE,
                confidence = 0.95f,
                timestampMs = nowMs,
            )
        }

        // The rover turns on the spot inside this circle, so nothing stands there. A cell that was
        // measured as occupied stays occupied.
        val res = transformer.gridResolutionM
        val footprintM = footprintM()
        val around = kotlin.math.ceil(footprintM / res).toInt()
        for (dx in -around..around) for (dy in -around..around) {
            val cell = transformer.mapToGrid(io.github.invinciblexray.andropi.fusion.Point2D(roverPose.xM + dx * res, roverPose.yM + dy * res)) ?: continue
            val (gx, gy) = cell
            val centerX = (gx - transformer.originGridX) * res
            val centerY = (gy - transformer.originGridY) * res
            if (kotlin.math.hypot(centerX - roverPose.xM, centerY - roverPose.yM) > footprintM) continue
            if (spatialMap.cells[gx][gy].state == MapCellState.OCCUPIED) continue
            spatialMap.updateCell(gx, gy, MapCellState.FREE, confidence = 0.95f, timestampMs = nowMs)
        }

        // 2. Transform each Phase 4 egocentric polar cell to persistent local map frame
        for (i in occupancyCells.indices) {
            val cell = occupancyCells[i]
            // A hazard mark says "something in this direction"; how far is a guess, and as an obstacle
            // it stood in the map where nothing was, even on the goal. It makes the place unknown, so
            // the rover stays out. What was measured becomes an obstacle below.
            val mapState = transformer.mapCellState(cell.state).let { if (it == MapCellState.OCCUPIED) MapCellState.UNCERTAIN else it }
            val isHazard = cell.state == io.github.invinciblexray.andropi.vision.OccupancyCellState.OCCUPIED

            // The strip along the middle of the sector, every cell once.
            for ((gx, gy) in strip(cell.sector, cell.minDistanceM, cell.maxDistanceM, roverPose)) {
                // Nothing measured does not take back what was seen free; only time or a hazard does.
                if (!isHazard && mapState == MapCellState.UNCERTAIN && spatialMap.cells[gx][gy].state == MapCellState.FREE) continue
                spatialMap.updateCell(gx, gy, mapState, cell.confidence, nowMs)
            }
        }
        markFloor(floorSeen, cameraHeightM, roverPose, nowMs)

        for ((gx, gy) in solidCells - solid) {
            // The obstacle turned out to stand beside this cell or is gone: unknown until it is seen free.
            if (spatialMap.cells[gx][gy].state == MapCellState.OCCUPIED) spatialMap.forgetCell(gx, gy)
        }
        for ((gx, gy) in solid) spatialMap.updateCell(gx, gy, MapCellState.OCCUPIED, confidence = 0.9f, timestampMs = nowMs)

        // 3. Apply temporal decay to fade stale dynamic evidence
        fade?.let(spatialMap::fade)
    }

    private fun strip(sector: io.github.invinciblexray.andropi.fusion.CorridorSector, fromM: Float, toM: Float, pose: LocalPose): Set<Pair<Int, Int>> {
        val res = transformer.gridResolutionM
        val azimuth = Math.toRadians(MapCoordinateTransformer.azimuthDeg(sector).toDouble())
        val cells = HashSet<Pair<Int, Int>>()
        val sideSteps = (HALF_STRIP_M / res).toInt()
        val steps = kotlin.math.ceil((toM - fromM) / (res / 2)).toInt()
        for (i in 0..steps) for (side in -sideSteps..sideSteps) {
            val r = fromM + (toM - fromM) * i / steps
            val across = side * res
            val body = io.github.invinciblexray.andropi.fusion.Point2D(
                (r * cos(azimuth) - across * sin(azimuth)).toFloat(), (r * sin(azimuth) + across * cos(azimuth)).toFloat(),
            )
            transformer.mapToGrid(transformer.bodyToMap(body, pose))?.let(cells::add)
        }
        return cells
    }

    /**
     * The floor itself was seen at these places. A line of sight comes down to the floor, so only its
     * last part runs low enough that nothing can stand under it.
     */
    private fun markFloor(floor: List<ObstaclePoint>, cameraHeightM: Float, pose: LocalPose, nowMs: Long) {
        if (floor.isEmpty() || cameraHeightM <= 0f) return
        val ahead = obstacles.cameraAheadM
        val lowPart = (SEEN_HEIGHT_M / cameraHeightM).coerceAtMost(1f)
        val touched = HashSet<Pair<Int, Int>>()
        for (p in floor) {
            val steps = kotlin.math.ceil(p.aheadM * lowPart / (transformer.gridResolutionM / 2)).toInt().coerceAtLeast(1)
            val line = HashSet<Pair<Int, Int>>()
            for (i in 0..steps) {
                val part = 1f - lowPart * i / steps
                val body = io.github.invinciblexray.andropi.fusion.Point2D(ahead + p.aheadM * part, p.leftM * part)
                transformer.mapToGrid(transformer.bodyToMap(body, pose))?.let(line::add)
            }
            for (cell in line) {
                val i = cell.second * spatialMap.gridWidth + cell.first
                if (nowMs - floorLinesMs[i] > FLOOR_LINES_MS) floorLines[i] = 0
                floorLines[i]++
                floorLinesMs[i] = nowMs
            }
            touched += line
        }
        for ((gx, gy) in touched) if (floorLines[gy * spatialMap.gridWidth + gx] >= MIN_FLOOR_LINES) {
            spatialMap.updateCell(gx, gy, MapCellState.FREE, FLOOR_CONFIDENCE, nowMs)
        }
    }

    override fun updateMap(world: FusedWorldState) {
        // Multi-sensor regression compatibility stub
        synchronized(spatialMap) {
            spatialMap.decay(System.currentTimeMillis())
            _mapStateFlow.value = spatialMap.getSummary(System.currentTimeMillis())
        }
    }

    override fun clear() {
        synchronized(spatialMap) {
            spatialMap.clear()
            obstacles.clear()
            floorLines.fill(0)
            solidCells = emptySet()
            _mapStateFlow.value = LocalMapState()
        }
    }
}

