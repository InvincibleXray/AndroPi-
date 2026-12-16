package io.github.invinciblexray.andropi.mapping

import org.junit.Assert.assertEquals
import org.junit.Test

/**
 * C7 (engine core review 2026-12-16): the nav loop plans on a snapshot of the map, so the camera
 * thread writing the live map can never change cells under the planner mid-tick.
 */
class MapSnapshotTest {

    @Test
    fun snapshot_isADeepCopy_independentOfLaterWrites() {
        val mapper = LocalSpatialMapper()
        val live = mapper.spatialMap
        live.cells[5][5].state = MapCellState.FREE
        live.cells[5][5].confidence = 0.9f

        val snap = live.snapshot()
        assertEquals(MapCellState.FREE, snap.cells[5][5].state)
        assertEquals(0.9f, snap.cells[5][5].confidence, 0.0001f)

        // Later writes to the live map (camera thread) must not leak into the snapshot.
        live.cells[5][5].state = MapCellState.OCCUPIED
        live.cells[5][5].confidence = 0.2f
        assertEquals(MapCellState.FREE, snap.cells[5][5].state)
        assertEquals(0.9f, snap.cells[5][5].confidence, 0.0001f)

        // ...and the other way round.
        snap.cells[6][6].state = MapCellState.OCCUPIED
        assertEquals(MapCellState.UNCERTAIN, live.cells[6][6].state)
    }

    @Test
    fun mapperClear_resetsLiveMap() {
        val mapper = LocalSpatialMapper()
        mapper.spatialMap.cells[3][3].state = MapCellState.OCCUPIED
        mapper.clear()
        assertEquals(MapCellState.UNCERTAIN, mapper.spatialMap.cells[3][3].state)
    }
}
