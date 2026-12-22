package io.github.invinciblexray.andropi.nav

import io.github.invinciblexray.andropi.localization.LocalPose
import io.github.invinciblexray.andropi.localization.TrackingQuality
import io.github.invinciblexray.andropi.mapping.LocalSpatialMap
import io.github.invinciblexray.andropi.mapping.MapCellState
import io.github.invinciblexray.andropi.nav.model.GoalValidator
import io.github.invinciblexray.andropi.nav.model.LocalGoal
import io.github.invinciblexray.andropi.nav.model.NavigationWorldModel
import io.github.invinciblexray.andropi.nav.planner.AStarGridPlanner
import io.github.invinciblexray.andropi.nav.planner.PathValidator
import io.github.invinciblexray.andropi.nav.planner.PlanningResult
import io.github.invinciblexray.andropi.vision.GeometryTrustLevel
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertTrue
import org.junit.Before
import org.junit.Test

/**
 * Deterministic unit tests covering:
 * A. Goal validation
 * B. A* path generation
 * C. Blocked path (detour around obstacle)
 * D. Unknown-cell rejection ("UNKNOWN IS NOT SAFE")
 * E. Rover footprint collision (narrow gap rejection)
 * F. Path validity check
 * G. Path replanning on obstacle emergence
 * H. Goal reached tolerance
 */
class GoalAndPlanningTest {

    private lateinit var map: LocalSpatialMap
    private lateinit var planner: AStarGridPlanner
    private lateinit var pathValidator: PathValidator

    @Before
    fun setUp() {
        map = LocalSpatialMap(gridWidth = 24, gridHeight = 24, resolutionM = 0.25f)
        planner = AStarGridPlanner(maxIterations = 500)
        pathValidator = PathValidator(maxPathAgeMs = 5000L)
    }

    private fun createWorldModel(
        pose: LocalPose = LocalPose.ORIGIN.copy(trackingState = TrackingQuality.TRACKING),
        trust: GeometryTrustLevel = GeometryTrustLevel.TRUSTED,
    ): NavigationWorldModel {
        return NavigationWorldModel(
            pose = pose,
            spatialMap = map,
            geometryTrust = trust,
            timestampMs = System.currentTimeMillis(),
        )
    }

    private fun markFreeCorridor(startX: Int, endX: Int, startY: Int, endY: Int) {
        for (x in startX..endX) {
            for (y in startY..endY) {
                map.cells[x][y].state = MapCellState.FREE
                map.cells[x][y].confidence = 0.90f
            }
        }
    }

    // --- A. GOAL VALIDATION TESTS ---
    @Test
    fun testGoalValidation_AcceptsValidGoalInFreeSpace() {
        // Mark area around (1.0m, 0.0m) as free (grid center is at (12, 12))
        markFreeCorridor(10, 18, 10, 14)
        val wm = createWorldModel()
        val goal = LocalGoal(targetX = 1.0f, targetY = 0.0f)

        val result = GoalValidator.validate(goal, wm)
        assertTrue("Expected valid goal in free space", result.isValid)
    }

    @Test
    fun testGoalValidation_RejectsGoalOutOfBounds() {
        val wm = createWorldModel()
        val goal = LocalGoal(targetX = 5.0f, targetY = 0.0f) // Outside 6m x 6m bounds

        val result = GoalValidator.validate(goal, wm)
        assertFalse(result.isValid)
        assertTrue(result.reason?.contains("outside") == true)
    }

    @Test
    fun testGoalValidation_RejectsGoalInOccupiedCell() {
        markFreeCorridor(10, 18, 10, 14)
        // Mark cell at (1.0m, 0.0m) -> (16, 12) as OCCUPIED
        map.cells[16][12].state = MapCellState.OCCUPIED
        map.cells[16][12].confidence = 0.95f

        val wm = createWorldModel()
        val goal = LocalGoal(targetX = 1.0f, targetY = 0.0f)

        val result = GoalValidator.validate(goal, wm)
        assertFalse(result.isValid)
        assertTrue(result.reason?.contains("occupied") == true)
    }

    @Test
    fun testGoalInUnknownSpace_isAccepted_butNothingIsDrivenThroughUnknown() {
        // Only 0.5 m ahead is seen, as for a rover that has not moved yet. The goal lies beyond.
        markFreeCorridor(10, 14, 10, 14)
        val wm = createWorldModel()
        val goal = LocalGoal(targetX = 2.0f, targetY = 0.0f)

        assertTrue("A goal may lie in space not seen yet", GoalValidator.validate(goal, wm).isValid)
        assertTrue("UNKNOWN IS NOT SAFE: no full path", planner.planPath(wm, goal) is PlanningResult.Failure)
        val partial = planner.planFrontierSubgoal(wm, goal) as PlanningResult.Success
        assertTrue(partial.path.isPartial)
        for (wp in partial.path.waypoints) {
            assertEquals("every waypoint must be seen free", MapCellState.FREE, map.cells[wp.gridX][wp.gridY].state)
        }
    }

    @Test
    fun testGoalInUnknownSpace_withNothingSeenFree_givesNoPathAtAll() {
        val wm = createWorldModel() // whole map UNCERTAIN
        val goal = LocalGoal(targetX = 1.0f, targetY = 0.0f)

        assertTrue(planner.planPath(wm, goal) is PlanningResult.Failure)
        assertTrue(planner.planFrontierSubgoal(wm, goal) is PlanningResult.Failure)
    }

    @Test
    fun testGoalValidation_RejectsGoalWhenLocalizationLost() {
        markFreeCorridor(10, 18, 10, 14)
        val wm = createWorldModel(pose = LocalPose.ORIGIN.copy(trackingState = TrackingQuality.LOST))
        val goal = LocalGoal(targetX = 1.0f, targetY = 0.0f)

        val result = GoalValidator.validate(goal, wm)
        assertFalse("Goal must be rejected when localization is lost", result.isValid)
        assertTrue(result.reason?.contains("lost") == true)
    }

    // --- B. A* PATH GENERATION TESTS ---
    @Test
    fun testAStarPlanner_PlansStraightPathInFreeCorridor() {
        // Create 3m forward free corridor from origin (12, 12) to (20, 12)
        markFreeCorridor(10, 22, 10, 14)
        val wm = createWorldModel()
        val goal = LocalGoal(targetX = 1.5f, targetY = 0.0f)

        val result = planner.planPath(wm, goal)
        assertTrue("A* must find straight path in clear corridor", result is PlanningResult.Success)

        val success = result as PlanningResult.Success
        assertTrue("Path should contain waypoints", success.path.size >= 2)
        assertEquals(0.0f, success.path.waypoints.first().xM, 0.25f)
        assertEquals(1.5f, success.path.waypoints.last().xM, 0.25f)
    }

    // --- C. BLOCKED PATH DETOUR TESTS ---
    @Test
    fun testAStarPlanner_FindsDetourAroundObstacle() {
        // Free corridor with obstacle directly in front at (1.0m, 0.0m)
        markFreeCorridor(10, 22, 8, 16)
        // Block direct forward route at X=1.0m (cell gx=16, gy=12)
        map.cells[16][12].state = MapCellState.OCCUPIED
        map.cells[16][12].confidence = 0.95f

        val wm = createWorldModel()
        val goal = LocalGoal(targetX = 2.0f, targetY = 0.0f)

        val result = planner.planPath(wm, goal)
        assertTrue("A* must find detour around obstacle", result is PlanningResult.Success)

        val success = result as PlanningResult.Success
        // Ensure no waypoint on the path is at the obstacle location (16, 12)
        for (wp in success.path.waypoints) {
            val gx = ((wp.xM / map.resolutionM) + map.gridWidth / 2f).toInt()
            val gy = ((wp.yM / map.resolutionM) + map.gridHeight / 2f).toInt()
            assertFalse("Path waypoint must not intersect obstacle", gx == 16 && gy == 12)
        }
    }

    // --- D. UNKNOWN-CELL REJECTION TESTS ---
    @Test
    fun testAStarPlanner_RejectsTraversalThroughUnknownCells() {
        // Only origin cell is marked free, rest of map is UNCERTAIN
        map.cells[12][12].state = MapCellState.FREE
        map.cells[12][12].confidence = 0.9f
        // Goal at (1.5m, 0m) is UNCERTAIN
        val wm = createWorldModel()
        val goal = LocalGoal(targetX = 1.5f, targetY = 0.0f)

        val result = planner.planPath(wm, goal)
        assertTrue("A* must fail when path traverses unknown terrain", result is PlanningResult.Failure)
    }

    // --- E. ROVER FOOTPRINT COLLISION TESTS ---
    @Test
    fun testAStarPlanner_RejectsNarrowGapSmallerThanRoverFootprint() {
        // Rover footprint is 0.35m wide; in 0.25m grid, inflation requires at least 2 clear cells lateral width
        // Create narrow 1-cell corridor bounded by obstacles on both sides
        for (gx in 10..20) {
            map.cells[gx][11].state = MapCellState.OCCUPIED // obstacle left
            map.cells[gx][12].state = MapCellState.FREE     // 1 cell wide (0.25m < 0.35m + safety margin)
            map.cells[gx][13].state = MapCellState.OCCUPIED // obstacle right
        }

        val wm = createWorldModel()
        val goal = LocalGoal(targetX = 1.5f, targetY = 0.0f)

        val result = planner.planPath(wm, goal)
        assertTrue("Path planner must reject narrow gap smaller than rover footprint", result is PlanningResult.Failure)
    }

    // --- F. PATH VALIDITY TESTS ---
    @Test
    fun testPathValidator_ValidatesClearPath() {
        markFreeCorridor(10, 20, 10, 14)
        val wm = createWorldModel()
        val goal = LocalGoal(targetX = 1.0f, targetY = 0.0f)

        val planResult = planner.planPath(wm, goal) as PlanningResult.Success
        val validation = pathValidator.validatePath(planResult.path, wm)
        assertTrue("Clear path must be valid", validation.isValid)
    }

    // --- G. PATH REPLANNING TESTS ---
    @Test
    fun testPathValidator_InvalidatesPathWhenObstacleSuddenlyAppears() {
        markFreeCorridor(10, 20, 10, 14)
        val wm = createWorldModel()
        val goal = LocalGoal(targetX = 1.5f, targetY = 0.0f)

        val planResult = planner.planPath(wm, goal) as PlanningResult.Success
        assertTrue(pathValidator.validatePath(planResult.path, wm).isValid)

        // Dynamic obstacle suddenly appears along the path at (1.0m, 0.0m) -> cell (16, 12)
        map.cells[16][12].state = MapCellState.OCCUPIED
        map.cells[16][12].confidence = 0.95f

        val updatedValidation = pathValidator.validatePath(planResult.path, wm)
        assertFalse("Path must become invalid when obstacle appears on segment", updatedValidation.isValid)
        assertTrue(updatedValidation.reason?.contains("Obstacle") == true)
    }

    // --- H. GOAL REACHED TESTS ---
    @Test
    fun testGoalDistance_DetectsArrivalWithinTolerance() {
        val goal = LocalGoal(targetX = 1.0f, targetY = 0.0f, positionToleranceM = 0.20f)
        // Position at 0.90m is 0.10m away (inside 0.20m tolerance)
        assertTrue(goal.distanceTo(0.90f, 0.0f) <= goal.positionToleranceM)
        // Position at 0.70m is 0.30m away (outside 0.20m tolerance)
        assertFalse(goal.distanceTo(0.70f, 0.0f) <= goal.positionToleranceM)
    }

    // --- N2. FRONTIER PURSUIT (KNOWN-FREE SUBGOAL) TESTS ---
    @Test
    fun testFrontierSubgoal_GoalBehindUncertainBand_PathEndsAtNearestReachableFreeCell() {
        markFreeCorridor(12, 15, 10, 14) // rover pocket
        markFreeCorridor(18, 20, 10, 14) // known-free island holding the goal; gx 16..17 stay UNCERTAIN
        val wm = createWorldModel()
        val goal = LocalGoal(targetX = 1.75f, targetY = 0.0f) // cell (19, 12)

        assertTrue(GoalValidator.validate(goal, wm).isValid)
        assertTrue("Full A* must still refuse to cross UNCERTAIN cells", planner.planPath(wm, goal) is PlanningResult.Failure)

        val result = planner.planFrontierSubgoal(wm, goal)
        assertTrue("Frontier subgoal expected, got $result", result is PlanningResult.Success)
        val path = (result as PlanningResult.Success).path
        assertTrue(path.isPartial)
        assertEquals(15, path.waypoints.last().gridX)
        assertEquals(12, path.waypoints.last().gridY)
        for (wp in path.waypoints) {
            assertEquals("Partial path must stay on known FREE cells", MapCellState.FREE, map.cells[wp.gridX][wp.gridY].state)
        }
    }

    @Test
    fun testFrontierSubgoal_RejectsOccupiedGoal() {
        markFreeCorridor(12, 15, 10, 14)
        markFreeCorridor(18, 20, 10, 14)
        map.cells[19][12].state = MapCellState.OCCUPIED
        val wm = createWorldModel()
        val goal = LocalGoal(targetX = 1.75f, targetY = 0.0f)

        assertFalse(GoalValidator.validate(goal, wm).isValid)
        assertTrue(planner.planFrontierSubgoal(wm, goal) is PlanningResult.Failure)
    }

    @Test
    fun testFrontierSubgoal_RejectsGoalWalledOffByObstacles() {
        markFreeCorridor(12, 15, 10, 14)
        markFreeCorridor(19, 21, 10, 14)
        for (gy in 0 until 24) {
            map.cells[17][gy].state = MapCellState.OCCUPIED // full-height wall
        }
        val wm = createWorldModel()
        val goal = LocalGoal(targetX = 2.0f, targetY = 0.0f) // cell (20, 12)

        val result = planner.planFrontierSubgoal(wm, goal)
        assertTrue("Obstacle-walled goal must not trigger frontier creep", result is PlanningResult.Failure)
        assertTrue((result as PlanningResult.Failure).reason.contains("walled", ignoreCase = true))
    }

    @Test
    fun testFrontierSubgoal_NoProgressPossible_ReportsWaitingForPerception() {
        map.cells[12][12].state = MapCellState.FREE
        map.cells[18][12].state = MapCellState.FREE
        val wm = createWorldModel()
        val goal = LocalGoal(targetX = 1.5f, targetY = 0.0f)

        val result = planner.planFrontierSubgoal(wm, goal)
        assertTrue(result is PlanningResult.Failure)
        assertTrue((result as PlanningResult.Failure).reason.startsWith("WAITING_FOR_PERCEPTION"))
    }

    @Test
    fun testFrontierSubgoal_RejectsGoalOutsideMap() {
        markFreeCorridor(12, 15, 10, 14)
        val wm = createWorldModel()
        assertTrue(planner.planFrontierSubgoal(wm, LocalGoal(targetX = 10.0f, targetY = 0.0f)) is PlanningResult.Failure)
    }

    @Test
    fun testFrontierSubgoal_GoesSidewaysAroundAnObstacle_whenThatIsTheWayToTheGoal() {
        // As measured on the phone: rover at (0.18, 0), box at 0.75 m ahead and to the right.
        val start = LocalPose(xM = 0.18f, trackingState = TrackingQuality.TRACKING)
        markFreeCorridor(12, 13, 11, 14)
        markFreeCorridor(14, 14, 13, 14)
        for (y in 11..12) { map.cells[15][y].state = MapCellState.OCCUPIED; map.cells[15][y].confidence = 0.9f }
        val result = planner.planFrontierSubgoal(createWorldModel(pose = start), LocalGoal(targetX = 1.75f, targetY = 0f))
        assertTrue("$result", result is PlanningResult.Success)
        val path = (result as PlanningResult.Success).path
        assertTrue(path.isPartial)
        assertTrue("passes on the left: ${path.waypoints}", path.waypoints.last().yM >= 0.25f)
        val blocked = planner.buildInflatedCollisionGrid(createWorldModel(pose = start))
        assertTrue(path.waypoints.drop(1).all { !blocked[it.gridX][it.gridY] })
    }

    @Test
    fun testMeasuredObstacles_leaveAGapOpenThatTheCellsWouldClose() {
        // As measured on the phone: a box edge at y = -0.15 and another thing at y = -0.95, both 0.5 m ahead.
        markFreeCorridor(11, 20, 8, 13)
        for (y in listOf(11, 8)) map.cells[14][y].state = MapCellState.OCCUPIED
        assertTrue("whole cells close it", planner.buildInflatedCollisionGrid(createWorldModel())[14].slice(8..11).all { it })
        map.obstaclePoints = listOf(0.45f to -0.15f, 0.55f to -0.15f, 0.45f to -0.95f, 0.55f to -0.95f)
        val blocked = planner.buildInflatedCollisionGrid(createWorldModel())
        assertFalse("0.8 m wide: the middle is open", blocked[14][10])
        for ((x, y) in map.obstaclePoints) for (gx in 0 until 24) for (gy in 0 until 24) {
            val c = map.cells[gx][gy]
            if (!blocked[gx][gy]) assertTrue(kotlin.math.hypot(c.mapXM - x, c.mapYM - y) > 0.30f)
        }
        assertTrue("unknown stays closed", blocked[14][5])
    }

    @Test
    fun testFrontierSubgoal_staysOnTheSideTheRoverFaces() {
        // Box straight ahead, both sides equally far: no turning back and forth.
        markFreeCorridor(12, 13, 9, 15)
        map.cells[15][12].state = MapCellState.OCCUPIED
        for (yaw in listOf(60f, -60f)) {
            val wm = createWorldModel(pose = LocalPose(yawDeg = yaw, trackingState = TrackingQuality.TRACKING))
            val result = planner.planFrontierSubgoal(wm, LocalGoal(targetX = 2.0f, targetY = 0f))
            assertTrue("$result", result is PlanningResult.Success)
            val end = (result as PlanningResult.Success).path.waypoints.last()
            assertTrue("yaw $yaw leads to ${end.yM}", end.yM * yaw > 0f)
        }
    }

    @Test
    fun aGoalThatSeemsTooCloseToAThing_isApproachedOnFreeCells_andRefusedOnlyWhenNoneIsNearer() {
        markFreeCorridor(11, 15, 10, 14)
        val goal = LocalGoal(targetX = 1.5f, targetY = 0f)
        map.obstaclePoints = listOf(1.25f to -0.10f)
        val result = planner.planFrontierSubgoal(createWorldModel(), goal)
        assertTrue("$result", result is PlanningResult.Success)
        val path = (result as PlanningResult.Success).path
        val blocked = planner.buildInflatedCollisionGrid(createWorldModel())
        assertTrue("keeps its distance", path.waypoints.drop(1).none { blocked[it.gridX][it.gridY] })
        val end = path.waypoints.last()
        val there = createWorldModel().let { it.copy(pose = it.pose.copy(xM = end.xM, yM = end.yM)) }
        val refused = planner.planFrontierSubgoal(there, goal)
        assertEquals(AStarGridPlanner.GOAL_NEAR_OBSTACLE, (refused as PlanningResult.Failure).reason)
    }
}
