package io.github.invinciblexray.andropi.rust

import io.github.invinciblexray.andropi.flight.FlightReplay
import io.github.invinciblexray.andropi.localization.LocalPose
import io.github.invinciblexray.andropi.mapping.LocalSpatialMap
import io.github.invinciblexray.andropi.nav.control.WayChooser
import io.github.invinciblexray.andropi.nav.model.LocalGoal
import io.github.invinciblexray.andropi.nav.model.NavigationWorldModel
import io.github.invinciblexray.andropi.nav.planner.AStarGridPlanner
import io.github.invinciblexray.andropi.nav.planner.PlanningResult
import io.github.invinciblexray.andropi.vision.NativeVision
import java.io.File
import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Assume.assumeTrue
import org.junit.Test

/**
 * Ways through the maps of recorded drives, looked for with both versions. Needs the library
 * (ROBOBRAIN_LIBRARY) and a folder with recordings (ANDROPI_SIM_REPLAY).
 */
class NativeBrainReplayTest {
    private var found = 0
    private var asked = 0

    private fun ways(map: LocalSpatialMap, pose: LocalPose): List<Any?> {
        val world = NavigationWorldModel(pose = pose, spatialMap = map)
        return listOf(1.5f to 0f, 2.5f to 0f, 2.5f to 1f, 2f to -1.5f, 0f to 0f, pose.xM + 1f to pose.yM).flatMap { (x, y) ->
            val goal = LocalGoal(x, y)
            listOf(AStarGridPlanner().planPath(world, goal), AStarGridPlanner().planFrontierSubgoal(world, goal)).flatMap { r ->
                asked++
                val path = (r as? PlanningResult.Success)?.path ?: return@flatMap listOf((r as PlanningResult.Failure).reason, r.expandedNodes)
                found++
                val chooser = WayChooser()
                listOf(path.waypoints, path.totalLengthM, r.expandedNodes) + listOf(true, false, true).map { chooser.choose(path, pose, map, 0.1f, it) }
            }
        }
    }

    @Test
    fun recordedDrives_giveTheSameWays() {
        val files = File(System.getenv("ANDROPI_SIM_REPLAY").orEmpty()).listFiles().orEmpty().filter { it.name.endsWith(".flight") }
        assumeTrue("no recordings", files.isNotEmpty())
        assumeTrue("no library: ${NativeVision.problem}", NativeVision.problem == null)
        val refused = NativeBrain.refused
        for (file in files) {
            val replay = FlightReplay()
            var n = 0
            replay.onTick = { _, localizer, mapper ->
                if (n++ % 3 == 0) {
                    val map = mapper.spatialMap.snapshot()
                    val pose = localizer.localPoseFlow.value
                    assertEquals("${file.name}, tick $n", NativeBrain.using(false) { ways(map, pose) }, NativeBrain.using(true) { ways(map, pose) })
                }
            }
            file.inputStream().buffered().use { replay.run(it) }
        }
        println("COMPARED ${asked / 2} searches in ${files.size} drives, ${found / 2} found a way")
        assertTrue("$found", found > 0)
        assertEquals(refused, NativeBrain.refused)
    }
}
