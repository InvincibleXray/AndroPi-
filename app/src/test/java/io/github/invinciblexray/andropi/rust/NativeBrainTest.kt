package io.github.invinciblexray.andropi.rust

import io.github.invinciblexray.andropi.localization.LocalPose
import io.github.invinciblexray.andropi.mapping.LocalSpatialMap
import io.github.invinciblexray.andropi.mapping.MapCellState
import io.github.invinciblexray.andropi.nav.model.LocalGoal
import io.github.invinciblexray.andropi.nav.model.NavigationWorldModel
import io.github.invinciblexray.andropi.nav.planner.AStarGridPlanner
import io.github.invinciblexray.andropi.nav.planner.PlanningResult
import io.github.invinciblexray.andropi.vision.NativeVision
import org.junit.Assert.assertEquals
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Assume.assumeTrue
import org.junit.Before
import org.junit.Test

/**
 * The Rust versions of way, map and place must give the results of the Kotlin ones. Needs the library for
 * this PC (ROBOBRAIN_LIBRARY, see rust/README.md); without it these tests are skipped.
 */
class NativeBrainTest {
    @Before
    fun library() = assumeTrue("no library: ${NativeVision.problem}", NativeVision.problem == null)

    @Test
    fun everyTask_hasTheSameResults() {
        val r = NativeBrainCheck.run(rounds = 20)
        println(r.text)
        println(r.hits)
        assertTrue(r.text, r.isSame)
        // The tasks must really have led somewhere.
        assertTrue("${r.hits}", r.hits.getValue("way") > 100 && r.hits.getValue("floor step") > 50 && r.hits.getValue("map") > 500 && r.hits.getValue("landmarks") > 50)
    }

    @Test
    fun theAppUsesIt_afterTheComparison() {
        val isUsed = NativeBrain.awaitComparison() && NativeBrain.isAvailable
        assertTrue(NativeBrain.report, isUsed)
        // The same tasks as on the phone; each must have something in it.
        val hits = NativeBrainCheck.run().hits
        println("short check: $hits")
        assertTrue("$hits", hits.values.all { it >= 5 })
    }

    @Test
    fun aValueThatIsNoNumber_isRefused_andKotlinDoesIt() {
        NativeBrain.using(rust = true) {
            val refused = NativeBrain.refused
            assertNull(NativeBrain.seenThrough(floatArrayOf(Float.NaN, 0f), floatArrayOf(1f, 0f), LocalPose.ORIGIN, 0f, 0.1f, 0.01f, 0.03f, 0.06f))
            assertEquals(refused + 1, NativeBrain.refused)
        }
    }

    @Test
    fun unknownCells_areNeverDrivenOver() {
        NativeBrain.using(rust = true) {
            val map = LocalSpatialMap()
            for (gx in 28..50) for (gy in 25..35) map.updateCell(gx, gy, MapCellState.FREE, 0.9f, 1L)
            val world = NavigationWorldModel(spatialMap = map)
            val goal = LocalGoal(1.5f, 0f)
            assertNotNull((AStarGridPlanner().planPath(world, goal) as PlanningResult.Success).path)
            // A strip nobody has seen lies across the way.
            for (gy in 0 until map.gridHeight) map.forgetCell(38, gy)
            assertTrue(AStarGridPlanner().planPath(world, goal) is PlanningResult.Failure)
            val partly = AStarGridPlanner().planFrontierSubgoal(world, goal) as PlanningResult.Success
            assertTrue("${partly.path.waypoints}", partly.path.isPartial && partly.path.waypoints.all { it.gridX < 38 })
        }
    }
}
