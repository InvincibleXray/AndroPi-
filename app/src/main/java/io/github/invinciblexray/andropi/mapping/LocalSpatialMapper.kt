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

        // 2. Transform each Phase 4 egocentric polar cell to persistent local map frame
        for (i in occupancyCells.indices) {
            val cell = occupancyCells[i]
            val mapState = transformer.mapCellState(cell.state)

            // Continuously sample along the radial range of the cell
            var r = cell.minDistanceM
            while (r <= cell.maxDistanceM + 0.01f) {
                val bodyPt = transformer.polarDistanceToBody(cell.sector, r)
                val mapPt = transformer.bodyToMap(bodyPt, roverPose)
                val gridCoords = transformer.mapToGrid(mapPt)
                if (gridCoords != null) {
                    val (gx, gy) = gridCoords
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
            _mapStateFlow.value = LocalMapState()
        }
    }
}

