package io.github.invinciblexray.andropi.mapping

import io.github.invinciblexray.andropi.core.model.RoverSize
import io.github.invinciblexray.andropi.localization.LocalPose
import io.github.invinciblexray.andropi.localization.TrackingQuality
import io.github.invinciblexray.andropi.nav.model.LocalGoal
import io.github.invinciblexray.andropi.nav.model.NavigationWorldModel
import io.github.invinciblexray.andropi.nav.planner.AStarGridPlanner
import io.github.invinciblexray.andropi.nav.planner.PathValidator
import io.github.invinciblexray.andropi.nav.planner.PlanningResult
import kotlin.math.hypot
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Test

/** The map with 10 cm cells, as the app uses it. */
class FineMapTest {
    private val size = RoverSize(0.28f, 0.28f)
    private val planner = AStarGridPlanner()

    private fun freeMap() = LocalSpatialMap().also { m ->
        m.clearanceM = size.clearanceM
        for (column in m.cells) for (c in column) { c.state = MapCellState.FREE; c.confidence = 0.9f }
    }

    private fun LocalSpatialMap.stands(points: List<Pair<Float, Float>>) {
        obstaclePoints = points
        for ((x, y) in points) if (y > -2.9f && y < 2.8f) cell(x, y).state = MapCellState.OCCUPIED
    }

    private fun LocalSpatialMap.cell(x: Float, y: Float) =
        cells[Math.round(x / resolutionM) + gridWidth / 2][Math.round(y / resolutionM) + gridHeight / 2]

    private fun world(m: LocalSpatialMap, pose: LocalPose = LocalPose()) =
        NavigationWorldModel(pose = pose.copy(trackingState = TrackingQuality.TRACKING), spatialMap = m, roverSize = size, timestampMs = System.currentTimeMillis())

    /** Two walls across the way with a gap of [widthM] whose middle is at [middle]. */
    private fun gap(widthM: Float, middle: Float) = (0..40).flatMap { i ->
        val off = widthM / 2 + i * 0.08f
        listOf(1f to middle + off, 1f to middle - off)
    }

    @Test
    fun whetherAGapIsOpen_dependsOnItsWidth_notOnWhereItIs() {
        // The middle of the rover keeps 0.25 m: 0.51 m is what it needs, and a cell is 0.10 m wide.
        for (k in 0..10) {
            val middle = -0.25f + k * 0.05f
            val open = freeMap().apply { stands(gap(0.65f, middle)) }
            assertTrue("0.65 m wide at $middle", planner.planPath(world(open), LocalGoal(2f, 0f)) is PlanningResult.Success)
            val closed = freeMap().apply { stands(gap(0.45f, middle)) }
            assertTrue("0.45 m wide at $middle", planner.planPath(world(closed), LocalGoal(2f, 0f)) is PlanningResult.Failure)
        }
    }

    @Test
    fun plannedWays_keepTheClearanceFromEverythingMeasured() {
        val things = gap(0.65f, 0.12f)
        val map = freeMap().apply { stands(things) }
        val path = (planner.planPath(world(map), LocalGoal(2f, 0.3f)) as PlanningResult.Success).path
        for (i in 1 until path.waypoints.size) for (s in 0..20) {
            val a = path.waypoints[i - 1]
            val b = path.waypoints[i]
            val x = a.xM + (b.xM - a.xM) * s / 20
            val y = a.yM + (b.yM - a.yM) * s / 20
            val nearest = things.minOf { (ox, oy) -> hypot(ox - x, oy - y) }
            assertTrue("$nearest m at $x, $y", nearest >= size.halfWidthM)
        }
    }

    /** It used to pass a pillar as near as allowed with two metres of free floor beside it. */
    @Test
    fun whereThereIsRoom_theWayKeepsFurtherOffAThing() {
        val map = freeMap().apply { stands(listOf(1f to 0f)) }
        val way = (planner.planPath(world(map), LocalGoal(2f, 0f)) as PlanningResult.Success).path.waypoints
        var nearest = Float.MAX_VALUE
        for ((a, b) in way.zipWithNext()) for (s in 0..40) {
            nearest = minOf(nearest, hypot(a.xM + (b.xM - a.xM) * s / 40 - 1f, a.yM + (b.yM - a.yM) * s / 40))
        }
        assertTrue("$nearest m from it, $way", nearest > size.clearanceM + 0.07f)
    }

    /** A box is deeper than the front of it that was measured: the way turned in behind the front and brushed its corner. */
    @Test
    fun theWayKeepsOffTheHiddenPartOfAThing_butIsNotRefusedForIt() {
        val front = listOf(1f to 0.2f)
        val hidden = listOf(1.1f to 0.2f, 1.2f to 0.2f, 1.3f to 0.2f)
        val goal = LocalGoal(1.7f, 0.5f)
        fun nearest(m: LocalSpatialMap): Float {
            val way = (planner.planPath(world(m), goal) as PlanningResult.Success).path.waypoints
            return way.zipWithNext().minOf { (a, b) ->
                (0..40).minOf { s -> hidden.minOf { (x, y) -> hypot(a.xM + (b.xM - a.xM) * s / 40 - x, a.yM + (b.yM - a.yM) * s / 40 - y) } }
            }
        }
        val map = freeMap().apply { stands(front); hiddenPoints = hidden }
        val off = nearest(map)
        assertTrue("$off m from the hidden part", off > size.clearanceM + 0.05f)
        val between = freeMap().apply { stands(gap(0.65f, 0f)); hiddenPoints = listOf(1.1f to 0f) }
        assertTrue(planner.planPath(world(between), LocalGoal(2f, 0f)) is PlanningResult.Success)
    }

    @Test
    fun standingCloseToSomething_theRoverMayLeaveIt_butNotGetNearer() {
        val map = freeMap().apply { stands(listOf(0.18f to 0f)) }
        val w = world(map)
        val away = planner.planPath(w, LocalGoal(-1f, 0f))
        assertTrue("$away", away is PlanningResult.Success)
        assertTrue(PathValidator().validatePath((away as PlanningResult.Success).path, w).isValid)
        val around = (planner.planPath(w, LocalGoal(1f, 0f)) as PlanningResult.Success).path
        assertTrue("${around.waypoints}", around.waypoints.all { hypot(it.xM - 0.18f, it.yM) >= 0.17f })
        val mask = map.obstacleMask(1, rover = w.pose)
        assertTrue("towards it stays closed", mask[31][30])
        assertTrue("the thing itself too", mask[32][30])
    }

    @Test
    fun aGoalBesideAThing_isReachedFromWhereItCountsAsReached() {
        val map = freeMap().apply { stands(listOf(1f to 0f)) }
        // 0.20 m beside it: too near for the middle of the rover, but 0.08 m further off it has arrived.
        val end = (planner.planPath(world(map), LocalGoal(1f, 0.20f)) as PlanningResult.Success).path.waypoints.last()
        assertTrue(hypot(end.xM - 1f, end.yM) > size.clearanceM)
        assertTrue(hypot(end.xM - 1f, end.yM - 0.20f) <= 0.15f)
        assertTrue(planner.planPath(world(map), LocalGoal(1f, 0.02f)) is PlanningResult.Failure)
    }

    private fun LocalSpatialMapper.sees(vararg floor: ObstaclePoint, times: Int = 3, pose: LocalPose = LocalPose()) = repeat(times) {
        updateFromVision(emptyList(), pose, emptyList(), timestampNs = 1L, floorSeen = floor.toList(), cameraHeightM = 0.2f)
    }

    @Test
    fun floorSeenAtAPlace_makesItFree_butNotWhatTheLineOfSightPassesHighAbove() {
        val mapper = LocalSpatialMapper()
        mapper.obstacles.cameraAheadM = 0f
        val map = mapper.spatialMap
        mapper.sees(ObstaclePoint(1.5f, 0.5f), times = 2)
        assertEquals("two lines may be wrong", MapCellState.UNCERTAIN, map.cell(1.5f, 0.5f).state)
        mapper.sees(ObstaclePoint(1.5f, 0.5f), times = 1)
        assertEquals(MapCellState.FREE, map.cell(1.5f, 0.5f).state)
        assertEquals("line 5 cm above the floor", MapCellState.FREE, map.cell(1.1f, 0.37f).state)
        assertEquals("line 12 cm above the floor", MapCellState.UNCERTAIN, map.cell(0.6f, 0.2f).state)
        assertEquals("beside it", MapCellState.UNCERTAIN, map.cell(1.5f, 0.3f).state)
        assertEquals("behind it", MapCellState.UNCERTAIN, map.cell(1.7f, 0.57f).state)
    }

    @Test
    fun aMeasuredObstacle_isNotTakenBackByFloorSeenOverIt_andLeavesNoTraceWhenItIsGone() {
        val mapper = LocalSpatialMapper()
        mapper.obstacles.cameraAheadM = 0f
        val now = System.currentTimeMillis()
        repeat(3) { mapper.obstacles.add(List(2) { ObstaclePoint(0.7f, 0f) }, LocalPose(), now) }
        mapper.sees(ObstaclePoint(0.9f, 0f), times = 10)
        assertEquals(MapCellState.OCCUPIED, mapper.spatialMap.cell(0.7f, 0f).state)
        mapper.obstacles.clear()
        mapper.sees(times = 1)
        assertEquals("unknown until it is seen free", MapCellState.UNCERTAIN, mapper.spatialMap.cell(0.7f, 0f).state)
        mapper.sees(ObstaclePoint(0.9f, 0f), times = 1)
        assertEquals(MapCellState.FREE, mapper.spatialMap.cell(0.7f, 0f).state)
        assertFalse(mapper.spatialMap.obstacleMask(1)[37][30])
    }
}
