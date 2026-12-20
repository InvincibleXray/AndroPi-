package io.github.invinciblexray.andropi.nav

import io.github.invinciblexray.andropi.fusion.CorridorSector
import io.github.invinciblexray.andropi.fusion.Point2D
import io.github.invinciblexray.andropi.localization.LocalPose
import io.github.invinciblexray.andropi.localization.TrackingQuality
import io.github.invinciblexray.andropi.mapping.LocalSpatialMap
import io.github.invinciblexray.andropi.mapping.LocalSpatialMapper
import io.github.invinciblexray.andropi.mapping.MapCellState
import io.github.invinciblexray.andropi.mapping.MapCoordinateTransformer
import io.github.invinciblexray.andropi.nav.model.GoalValidator
import io.github.invinciblexray.andropi.nav.model.LocalGoal
import io.github.invinciblexray.andropi.nav.model.NavigationWorldModel
import io.github.invinciblexray.andropi.nav.planner.AStarGridPlanner
import io.github.invinciblexray.andropi.nav.planner.PlanningResult
import io.github.invinciblexray.andropi.vision.GeometryTrustLevel
import io.github.invinciblexray.andropi.vision.LocalVisualOccupancyGrid
import io.github.invinciblexray.andropi.vision.MotionState
import io.github.invinciblexray.andropi.vision.OccupancyCell
import io.github.invinciblexray.andropi.vision.OccupancyCellState
import io.github.invinciblexray.andropi.vision.SectorClearancePolicy
import io.github.invinciblexray.andropi.vision.SectorRisk
import io.github.invinciblexray.andropi.vision.SectorTtc
import io.github.invinciblexray.andropi.fusion.VisualFreeSpaceEvidence
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertTrue
import org.junit.Test

/**
 * Regression test suite verifying the stationary camera-based clearance bootstrap,
 * continuous radial map projection, and end-to-end autonomous goal acceptance.
 */
class StationaryPerceptionBootstrapTest {

    // F1 safety fix: the stationary bootstrap used to emit a 1.8 m clearance, which marked
    // Ring 0 AND Ring 1 [0.7..1.5m] FREE although nothing measured that range (a textured wall
    // 0.4 m ahead has features too). It now emits only the creep zone (0.5 m), so only Ring 0
    // [0.2..0.7m] may become FREE; Ring 1 and beyond must stay not-FREE.
    @Test
    fun stationaryClearance_integratesIntoOccupancyGridWhenConfident() {
        val grid = LocalVisualOccupancyGrid()

        val evidence = VisualFreeSpaceEvidence(
            sector = CorridorSector.CENTER,
            confidence = 0.85f,
            isFresh = true,
            clearanceDistanceM = SectorClearancePolicy.CREEP_ZONE_M,
            risk = SectorRisk.SAFE,
            featureCount = 25,
            isDivergent = false,
        )

        val summary = grid.update(
            evidenceList = listOf(evidence),
            motionState = MotionState.STATIONARY,
            yawRateDps = 0.0f,
        )

        assertTrue("Free cells must be greater than zero", summary.freeCellsCount > 0)

        // Only Center Ring 0 [0.2..0.7m] (the creep zone ring) is marked FREE
        val centerCells = grid.cells.filter { it.sector == CorridorSector.CENTER }
        val ring0 = centerCells.first { it.ringIndex == 0 }
        val ring1 = centerCells.first { it.ringIndex == 1 }

        assertEquals(OccupancyCellState.FREE, ring0.state)
        assertTrue(ring0.confidence >= 0.20f)
        assertTrue("Ring 1 must not be FREE from a stationary bootstrap", ring1.state != OccupancyCellState.FREE)
        assertTrue(centerCells.filter { it.ringIndex >= 1 }.none { it.state == OccupancyCellState.FREE })
    }

    @Test
    fun stationaryClearance_rejectsClearanceWhenZeroConfidence() {
        val grid = LocalVisualOccupancyGrid()

        val lowConfidenceEvidence = VisualFreeSpaceEvidence(
            sector = CorridorSector.CENTER,
            confidence = 0.0f, // e.g. insufficient inliers or untrusted geometry
            isFresh = true,
            clearanceDistanceM = 1.8f,
            risk = SectorRisk.SAFE,
            featureCount = 0,
            isDivergent = false,
        )

        val summary = grid.update(
            evidenceList = listOf(lowConfidenceEvidence),
            motionState = MotionState.STATIONARY,
            yawRateDps = 0.0f,
        )

        assertEquals("No cells should be marked FREE with 0 confidence", 0, summary.freeCellsCount)
        val centerRing0 = grid.cells.first { it.sector == CorridorSector.CENTER && it.ringIndex == 0 }
        assertEquals(OccupancyCellState.UNCERTAIN, centerRing0.state)
    }

    @Test
    fun localSpatialMapper_mapsContinuousCorridorAndRoverFootprint() {
        val spatialMap = LocalSpatialMap(gridWidth = 24, gridHeight = 24, resolutionM = 0.25f)
        val transformer = MapCoordinateTransformer(gridResolutionM = 0.25f, gridWidthCells = 24, gridHeightCells = 24)
        val mapper = LocalSpatialMapper(spatialMap = spatialMap, transformer = transformer)

        val occupancyCells = listOf(
            OccupancyCell(
                sector = CorridorSector.CENTER,
                ringIndex = 0,
                minDistanceM = 0.2f,
                maxDistanceM = 0.7f,
                state = OccupancyCellState.FREE,
                confidence = 0.85f,
            ),
            OccupancyCell(
                sector = CorridorSector.CENTER,
                ringIndex = 1,
                minDistanceM = 0.7f,
                maxDistanceM = 1.5f,
                state = OccupancyCellState.FREE,
                confidence = 0.85f,
            ),
        )

        mapper.updateFromVision(
            occupancyCells = occupancyCells,
            roverPose = LocalPose.ORIGIN,
            landmarks = emptyList(),
            timestampNs = 1_000_000L,
        )

        // Origin cell (12, 12) where the rover stands must be FREE
        assertEquals("Rover footprint must be marked FREE", MapCellState.FREE, spatialMap.cells[12][12].state)

        // All intermediate cells up to +1.5m (gx = 18) must be FREE with zero UNCERTAIN gaps
        for (gx in 12..18) {
            assertEquals("Grid cell ($gx, 12) along forward corridor must be FREE", MapCellState.FREE, spatialMap.cells[gx][12].state)
        }
    }

    @Test
    fun endToEnd_stationaryRoverAcceptsForwardGoalAndPlansPath() {
        val spatialMap = LocalSpatialMap(gridWidth = 24, gridHeight = 24, resolutionM = 0.25f)
        val transformer = MapCoordinateTransformer(gridResolutionM = 0.25f, gridWidthCells = 24, gridHeightCells = 24)
        val mapper = LocalSpatialMapper(spatialMap = spatialMap, transformer = transformer)

        // Simulate MEASURED clearance (moving, TTC x measured speed >= 0.8 m) marking Center Ring 0
        // and Ring 1 as FREE. F1: a stationary bootstrap alone no longer produces Ring 1 FREE
        // (see endToEnd_stationaryCreepZoneOnly_neverPlansBeyondCreepZone).
        val occupancyCells = listOf(
            OccupancyCell(
                sector = CorridorSector.CENTER,
                ringIndex = 0,
                minDistanceM = 0.2f,
                maxDistanceM = 0.7f,
                state = OccupancyCellState.FREE,
                confidence = 0.85f,
            ),
            OccupancyCell(
                sector = CorridorSector.CENTER,
                ringIndex = 1,
                minDistanceM = 0.7f,
                maxDistanceM = 1.5f,
                state = OccupancyCellState.FREE,
                confidence = 0.85f,
            ),
        )

        mapper.updateFromVision(
            occupancyCells = occupancyCells,
            roverPose = LocalPose.ORIGIN,
            landmarks = emptyList(),
            timestampNs = 1_000_000L,
        )

        val worldModel = NavigationWorldModel(
            pose = LocalPose.ORIGIN.copy(trackingState = TrackingQuality.TRACKING),
            spatialMap = spatialMap,
            geometryTrust = GeometryTrustLevel.TRUSTED,
            motionState = MotionState.STATIONARY,
            timestampMs = System.currentTimeMillis(),
        )

        // Test goal at +1.5m forward (the exact UI sample goal)
        val goal = LocalGoal(targetX = 1.5f, targetY = 0.0f)
        val validation = GoalValidator.validate(goal, worldModel)

        assertTrue("Goal at +1.5m must be validated successfully in cleared corridor: ${validation.reason}", validation.isValid)

        // Test A* path planning through the cleared corridor
        val planner = AStarGridPlanner(maxIterations = 500)
        val planResult = planner.planPath(worldModel, goal)

        assertTrue("Planner must find a valid path", planResult is PlanningResult.Success)
        val path = (planResult as PlanningResult.Success).path
        assertFalse("Planned path must have waypoints", path.isEmpty)
        val finalWaypoint = path.waypoints.last()
        assertEquals(1.5f, finalWaypoint.xM, 0.25f)
        assertEquals(0.0f, finalWaypoint.yM, 0.25f)
    }

    // ---------------------------------------------------------------------------------------
    // F1: stationary bootstrap may only clear the creep zone
    // ---------------------------------------------------------------------------------------

    private fun staticSectorTtc(name: String) = SectorTtc(name, null, null, SectorRisk.SAFE, 0)

    /** Runs the pipeline's per-sector policy exactly as GeometricVisionPipeline does when stationary. */
    private fun stationaryEvidence(sector: CorridorSector, sectorInliers: Int): VisualFreeSpaceEvidence {
        val decision = SectorClearancePolicy.decide(
            sectorTtc = staticSectorTtc(sector.name),
            sectorInlierCount = sectorInliers,
            isStationaryBootstrap = true,
            stationaryConfidence = 0.85f,
            movingConfidence = 0.0f,
            measuredForwardSpeedMps = null,
            safeTtcThresholdSec = 5.0f,
        )
        return VisualFreeSpaceEvidence(
            sector = sector,
            confidence = decision.confidence,
            isFresh = true,
            clearanceDistanceM = decision.clearanceM,
            risk = SectorRisk.SAFE,
            featureCount = decision.featureCount,
            isDivergent = false,
            minTtcSec = null,
        )
    }

    @Test
    fun stationaryBootstrap_texturedWallCloseAhead_neverFreesBeyondCreepZone() {
        // Rover stopped 0.4 m in front of a richly textured wall: 60 tracked features in every
        // sector, zero flow → TTC null → risk SAFE. Features are NOT evidence of free space.
        val grid = LocalVisualOccupancyGrid()
        val evidence = CorridorSector.values().map { stationaryEvidence(it, sectorInliers = 60) }
        evidence.forEach {
            assertTrue("Bootstrap clearance must be <= creep zone", it.clearanceDistanceM <= SectorClearancePolicy.CREEP_ZONE_M)
        }

        // Several frames to make sure nothing accumulates further out.
        repeat(5) {
            grid.update(evidenceList = evidence, motionState = MotionState.STATIONARY, yawRateDps = 0.0f)
        }

        val freeBeyondCreep = grid.cells.filter {
            it.state == OccupancyCellState.FREE && it.minDistanceM >= SectorClearancePolicy.CREEP_ZONE_M
        }
        assertTrue("No cell starting beyond 0.5 m may be FREE: $freeBeyondCreep", freeBeyondCreep.isEmpty())
        // The nearest ring (0.2..0.7 m) is the only one the bootstrap may clear.
        grid.cells.filter { it.state == OccupancyCellState.FREE }.forEach { assertEquals(0, it.ringIndex) }
    }

    @Test
    fun stationaryBootstrap_tooFewSectorFeatures_clearsNothing() {
        val decision = SectorClearancePolicy.decide(
            sectorTtc = staticSectorTtc("CENTER"),
            sectorInlierCount = 3,
            isStationaryBootstrap = true,
            stationaryConfidence = 0.85f,
            movingConfidence = 0.0f,
            measuredForwardSpeedMps = null,
            safeTtcThresholdSec = 5.0f,
        )
        assertEquals(0.0f, decision.confidence, 0.0f)
    }

    @Test
    fun endToEnd_stationaryCreepZoneOnly_neverPlansBeyondCreepZone() {
        val grid = LocalVisualOccupancyGrid()
        grid.update(
            evidenceList = CorridorSector.values().map { stationaryEvidence(it, sectorInliers = 60) },
            motionState = MotionState.STATIONARY,
            yawRateDps = 0.0f,
        )

        val spatialMap = LocalSpatialMap(gridWidth = 24, gridHeight = 24, resolutionM = 0.25f)
        val transformer = MapCoordinateTransformer(gridResolutionM = 0.25f, gridWidthCells = 24, gridHeightCells = 24)
        val mapper = LocalSpatialMapper(spatialMap = spatialMap, transformer = transformer)
        mapper.updateFromVision(
            occupancyCells = grid.cells,
            roverPose = LocalPose.ORIGIN,
            landmarks = emptyList(),
            timestampNs = 1_000_000L,
        )

        val worldModel = NavigationWorldModel(
            pose = LocalPose.ORIGIN.copy(trackingState = TrackingQuality.TRACKING),
            spatialMap = spatialMap,
            geometryTrust = GeometryTrustLevel.TRUSTED,
            motionState = MotionState.STATIONARY,
            timestampMs = System.currentTimeMillis(),
        )

        // +1.5 m lies in space the stationary camera cannot measure → UNKNOWN IS NOT SAFE: the goal
        // may be set, but nothing is planned past the cells that were really seen free.
        val goal = LocalGoal(targetX = 1.5f, targetY = 0.0f)
        val planner = AStarGridPlanner(maxIterations = 500)
        assertTrue(planner.planPath(worldModel, goal) is PlanningResult.Failure)
        val partial = planner.planFrontierSubgoal(worldModel, goal)
        if (partial is PlanningResult.Success) {
            for (wp in partial.path.waypoints) {
                assertEquals(MapCellState.FREE, spatialMap.cells[wp.gridX][wp.gridY].state)
                assertTrue("not past the creep zone: ${wp.xM} m", wp.xM <= 0.75f)
            }
        }
    }
}

