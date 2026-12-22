package io.github.invinciblexray.andropi.mapping

import io.github.invinciblexray.andropi.fusion.FusedWorldState
import io.github.invinciblexray.andropi.localization.Landmark
import io.github.invinciblexray.andropi.localization.LocalPose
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

    private companion object {
        /** Half the length of the rover (NavigationWorldModel.roverLengthM). */
        const val FOOTPRINT_RADIUS_M = 0.225f
    }

    private val _mapStateFlow = MutableStateFlow(LocalMapState())
    val mapStateFlow: StateFlow<LocalMapState> = _mapStateFlow.asStateFlow()

    /**
     * Integrates Phase 4 visual occupancy grid cells and rover pose into the persistent local map.
     */
    fun updateFromVision(
        occupancyCells: List<io.github.invinciblexray.andropi.vision.OccupancyCell>,
        roverPose: LocalPose,
        landmarks: List<Landmark>,
        timestampNs: Long,
        isRelocalized: Boolean = false,
    ): LocalMapState = synchronized(spatialMap) {
        val nowMs = System.currentTimeMillis()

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
        for (dx in -1..1) for (dy in -1..1) {
            val cell = transformer.mapToGrid(io.github.invinciblexray.andropi.fusion.Point2D(roverPose.xM + dx * res, roverPose.yM + dy * res)) ?: continue
            val (gx, gy) = cell
            val centerX = (gx - transformer.originGridX) * res
            val centerY = (gy - transformer.originGridY) * res
            if (kotlin.math.hypot(centerX - roverPose.xM, centerY - roverPose.yM) > FOOTPRINT_RADIUS_M) continue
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

            // Continuously sample along the radial range of the cell
            var r = cell.minDistanceM
            while (r <= cell.maxDistanceM + 0.01f) {
                val bodyPt = transformer.polarDistanceToBody(cell.sector, r)
                val mapPt = transformer.bodyToMap(bodyPt, roverPose)
                val gridCoords = transformer.mapToGrid(mapPt)
                if (gridCoords != null) {
                    val (gx, gy) = gridCoords
                    // Nothing measured does not take back what was seen free; only time or a hazard does.
                    if (!isHazard && mapState == MapCellState.UNCERTAIN && spatialMap.cells[gx][gy].state == MapCellState.FREE) {
                        r += transformer.gridResolutionM
                        continue
                    }
                    spatialMap.updateCell(
                        gridX = gx,
                        gridY = gy,
                        state = mapState,
                        confidence = cell.confidence,
                        timestampMs = nowMs,
                    )
                }
                r += transformer.gridResolutionM
            }
        }

        // Remembered obstacles do not fade, so that the planner keeps leading around them.
        spatialMap.obstaclePoints = obstacles.positions(roverPose, nowMs)
        spatialMap.hiddenPoints = obstacles.hiddenPositions(roverPose, nowMs)
        spatialMap.earlierPoints = obstacles.earlierPositions()
        spatialMap.clearanceM = obstacles.roverSize.clearanceM
        for ((x, y) in spatialMap.obstaclePoints) {
            val (gx, gy) = transformer.mapToGrid(io.github.invinciblexray.andropi.fusion.Point2D(x, y)) ?: continue
            spatialMap.updateCell(gx, gy, MapCellState.OCCUPIED, confidence = 0.9f, timestampMs = nowMs)
        }

        // 2. Apply temporal decay to fade stale dynamic evidence
        spatialMap.decay(nowMs)

        // 3. Register keyframe if rover moved sufficiently
        spatialMap.maybeCreateKeyframe(
            pose = roverPose,
            landmarks = landmarks,
            timestampNs = timestampNs,
        )

        // 4. Update summary state flow
        val summary = spatialMap.getSummary(nowMs, isRelocalized)
        _mapStateFlow.value = summary
        summary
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
            _mapStateFlow.value = LocalMapState()
        }
    }
}

