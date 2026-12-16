package io.github.invinciblexray.andropi.mapping

import io.github.invinciblexray.andropi.fusion.FusedWorldState

data class OccupancyCell(val x: Int, val y: Int, val occupancyProbability: Float)

/**
 * 2D Local Costmap & Occupancy Grid mapping boundary interface.
 */
interface MappingEngine {
    /** Clears the local map. */
    fun clear()

    /** Integrates a fused world observation into the occupancy grid. */
    fun updateMap(world: FusedWorldState)
}

