package io.github.invinciblexray.andropi.rust

import io.github.invinciblexray.andropi.core.model.CameraFrame
import io.github.invinciblexray.andropi.core.model.CameraGeometry
import io.github.invinciblexray.andropi.core.ImuReading
import io.github.invinciblexray.andropi.fusion.CorridorSector
import io.github.invinciblexray.andropi.core.model.CommandedMotion
import io.github.invinciblexray.andropi.localization.GroundPlaneOdometry
import io.github.invinciblexray.andropi.localization.LandmarkManager
import io.github.invinciblexray.andropi.localization.LocalPose
import io.github.invinciblexray.andropi.localization.LocalRelocalizer
import io.github.invinciblexray.andropi.localization.PoseComplementaryFilter
import io.github.invinciblexray.andropi.localization.TiltLearner
import io.github.invinciblexray.andropi.localization.VisualRelativeMotion
import io.github.invinciblexray.andropi.mapping.Keyframe
import io.github.invinciblexray.andropi.mapping.LocalSpatialMapper
import io.github.invinciblexray.andropi.mapping.ObstaclePoint
import io.github.invinciblexray.andropi.nav.control.WayChooser
import io.github.invinciblexray.andropi.nav.model.LocalGoal
import io.github.invinciblexray.andropi.nav.model.NavigationWorldModel
import io.github.invinciblexray.andropi.nav.planner.AStarGridPlanner
import io.github.invinciblexray.andropi.nav.planner.PlannedPath
import io.github.invinciblexray.andropi.nav.planner.PlanningResult
import io.github.invinciblexray.andropi.nav.planner.Waypoint
import io.github.invinciblexray.andropi.vision.FlowVector
import io.github.invinciblexray.andropi.vision.OccupancyCell
import io.github.invinciblexray.andropi.vision.OccupancyCellState
import java.nio.ByteBuffer
import java.util.Random
import kotlin.math.cos
import kotlin.math.sin
import kotlin.math.tan

/**
 * Does the same made-up tasks with the Rust versions and the Kotlin ones, through the same functions the
 * app uses, and compares every number, see [NativeBrain]. The drives lead through a made-up room, so that the
 * maps look like real ones.
 */
internal object NativeBrainCheck {
    /** [hits]: per task, how many results had something in them (a way, a measured step ...). */
    data class Result(val isSame: Boolean, val text: String, val hits: Map<String, Int>)

    /** Everything a task produced, to be compared. */
    private class Facts {
        val all = ArrayList<Any?>()
        var hits = 0
        fun add(vararg facts: Any?) { all.addAll(facts) }
    }

    private fun Random.between(low: Float, high: Float) = low + nextFloat() * (high - low)

    fun run(rounds: Int = 2): Result {
        val different = ArrayList<String>()
        val times = ArrayList<String>()
        val hits = LinkedHashMap<String, Int>()
        val refusedBefore = NativeBrain.refused
        fun compare(name: String, times0: Int, task: (Random) -> Facts) {
            val ns = longArrayOf(0, 0)
            var n = 0
            for (seed in 0 until times0) {
                val results = listOf(false, true).map { rust ->
                    val start = System.nanoTime()
                    val r = NativeMemory.inKotlin { NativeBrain.using(rust) { task(Random(seed * 7919L + 13)) } }
                    ns[if (rust) 1 else 0] += System.nanoTime() - start
                    r
                }
                n += results[0].hits
                if (results[0].all != results[1].all) {
                    if (name !in different) different.add(name)
                }
            }
            hits[name] = n
            if (n == 0) different.add("$name (nothing to compare)")
            times.add("$name ${ns[0] / times0 / 10_000 / 100f} -> ${ns[1] / times0 / 10_000 / 100f}")
        }
        compare("map", rounds) { drive(it, plan = false) }
        compare("way", rounds * 2) { drive(it, plan = true) }
        compare("floor step", rounds * 5, ::floorSteps)
        compare("pose", rounds * 2, ::poses)
        compare("landmarks", rounds, ::landmarks)
        val refused = NativeBrain.refused - refusedBefore
        if (refused > 0) different.add("$refused tasks refused")
        val ms = "ms Kotlin -> Rust: " + times.joinToString(", ")
        return if (different.isEmpty()) Result(true, "Rust brain in use, same numbers as Kotlin on this phone. $ms", hits)
        else Result(false, "Rust brain not used, other results than Kotlin in: ${different.joinToString()}. $ms", hits)
    }

    /** A rover drives through a room with boxes; its pictures measure what stands near and see the floor. */
    private fun drive(random: Random, plan: Boolean): Facts {
        val facts = Facts()
        val mapper = LocalSpatialMapper()
        val map = mapper.spatialMap
        val planner = AStarGridPlanner()
        val ways = WayChooser()
        var yaw = random.between(-180f, 180f)
        val ahead = Math.toRadians(yaw.toDouble()).toFloat()
        // Something always stands near the way, so that every drive measures something.
        val boxes = List(3 + random.nextInt(8)) { Triple(random.between(-2.5f, 2.8f), random.between(-2.5f, 2.5f), random.between(0.05f, 0.35f)) }
            .filter { (x, y, r) -> kotlin.math.hypot(x, y) > r + 0.3f } + Triple(0.9f * cos(ahead) - 0.15f * sin(ahead), 0.9f * sin(ahead) + 0.15f * cos(ahead), 0.12f)
        if (random.nextBoolean()) mapper.obstacles.loadEarlier(List(20) { Pair(random.between(-2.9f, 2.9f), random.between(-2.9f, 2.9f)) })
        var x = 0f
        var y = 0f
        var now = 1_000_000L
        val goal = LocalGoal(random.between(-2.9f, 2.9f), random.between(-2.9f, 2.9f), positionToleranceM = random.between(0.1f, 0.3f))
        var lastEnd: Waypoint? = null
        repeat(40) { i ->
            now += 60 + random.nextInt(60)
            if (random.nextInt(6) == 0) yaw += random.between(-60f, 60f)
            val a = Math.toRadians(yaw.toDouble())
            x = (x + 0.04f * cos(a).toFloat()).coerceIn(-2.6f, 2.6f)
            y = (y + 0.04f * sin(a).toFloat()).coerceIn(-2.6f, 2.6f)
            val pose = LocalPose(timestampNs = now, xM = x, yM = y, yawDeg = yaw)
            val measured = ArrayList<ObstaclePoint>()
            val floor = ArrayList<ObstaclePoint>()
            repeat(60) {
                val ray = Math.toRadians(random.between(-30f, 30f).toDouble())
                var d = 0.1f
                val end = random.between(0.3f, 2f)
                while (d < end) {
                    val ahead = (d * cos(ray)).toFloat() + mapper.obstacles.cameraAheadM
                    val left = (d * sin(ray)).toFloat()
                    val px = x + ahead * cos(a) - left * sin(a)
                    val py = y + ahead * sin(a) + left * cos(a)
                    if (boxes.any { (bx, by, r) -> kotlin.math.hypot(px - bx, py - by) < r }) break
                    d += 0.02f
                }
                val point = ObstaclePoint((d * cos(ray)).toFloat(), (d * sin(ray)).toFloat())
                if (d < end) measured.add(point) else floor.add(point)
            }
            mapper.obstacles.add(measured, pose, now)
            mapper.obstacles.floorSeen(pose, floor, now)
            val cells = CorridorSector.values().flatMap { sector ->
                listOf(0.2f to 0.7f, 0.7f to 1.5f, 1.5f to 2.5f, 2.5f to 4f).mapIndexed { ring, (from, to) ->
                    OccupancyCell(sector, ring, from, to, OccupancyCellState.values()[minOf(random.nextInt(8), 3) % 3], confidence = random.nextFloat())
                }
            }
            val summary = mapper.updateFromVision(cells, pose, emptyList(), now, floorSeen = floor, cameraHeightM = 0.2f, nowMs = now)
            facts.add(summary, map.obstaclePoints, map.hiddenPoints, map.earlierPoints)
            if (!plan) facts.hits += map.obstaclePoints.size
            if (!plan || i % 5 != 4) return@repeat

            val world = NavigationWorldModel(pose = pose, spatialMap = map.snapshot())
            // Ways keep off the feet of plain walls too.
            world.spatialMap.wallFeet = List(random.nextInt(4)) { Pair(random.between(-2.9f, 2.9f), random.between(-2.9f, 2.9f)) }
            for (partly in listOf(false, true)) {
                val r = if (partly) planner.planFrontierSubgoal(world, goal, lastEnd) else planner.planPath(world, goal)
                val path = (r as? PlanningResult.Success)?.path
                facts.add((r as? PlanningResult.Failure)?.reason, path?.waypoints, path?.totalLengthM, (r as? PlanningResult.Success)?.expandedNodes, (r as? PlanningResult.Failure)?.expandedNodes)
                if (path == null) continue
                facts.hits++
                if (partly) lastEnd = path.waypoints.last()
                for (mayDrive in listOf(true, false, true)) facts.add(ways.choose(path, pose, world.spatialMap, 0.1f, mayDrive), ways.isGoingAround(pose))
            }
            // Also into the unknown, where the rover may not go.
            val straight = PlannedPath(listOf(Waypoint(goal.targetX, goal.targetY, 0, 0)), 1f, now)
            facts.add(ways.choose(straight, pose, world.spatialMap, 0.1f, random.nextBoolean()))
        }
        facts.add(map.states().toList(), map.confidences().toList(), map.cells.flatMap { row -> row.map { it.lastUpdatedMs } })
        facts.add(mapper.obstacles.lastingPositions())
        return facts
    }

    /** Points on the floor and on boxes, before and after a step of the camera. */
    private fun floorSteps(random: Random): Facts {
        val facts = Facts()
        val h = 480
        val geometry = CameraGeometry(heightM = random.between(0.1f, 0.4f), mountPitchDeg = random.between(5f, 35f), hfovDeg = 65f, vfovDeg = 50f, isCalibrated = random.nextBoolean())
        val fy = geometry.focalPxY(h)
        val step = random.between(-0.03f, 0.06f)
        val wrong = Math.toRadians(random.between(-3f, 3f).toDouble())
        val grain = random.between(0f, 0.6f)
        val onBox = random.nextFloat() * 0.6f
        val vectors = List(random.nextInt(120)) {
            val z = random.between(0.2f, 4f)
            val height = if (random.nextFloat() < onBox) geometry.heightM * random.between(0.2f, 0.9f) else geometry.heightM
            fun row(at: Float) = (h / 2 + fy * tan(kotlin.math.atan2(height, at) - Math.toRadians(geometry.mountPitchDeg.toDouble()) - wrong)).toFloat() + grain * random.nextGaussian().toFloat()
            FlowVector(100f, row(z), 100f, row(z - step), 0.9f, isValid = random.nextInt(10) != 0)
        }
        val r = GroundPlaneOdometry.estimate(vectors, geometry, random.between(-2f, 2f), 640, h, 0.066f, random.nextBoolean())
        // Angles are only passed on; the last bit of a double may differ between two mathematics libraries.
        facts.add(r?.copy(floorSteps = emptyList()), r?.floorSteps?.map { it.declinationRad.toFloat() to it.stepM })
        val floor = vectors.indices.map { TiltLearner.FloorStep(random.between(0.05f, 1.2f).toDouble(), step.toDouble() + 0.001 * random.nextGaussian()) }
        val tilt = floor.takeIf { it.size >= TiltLearner.MIN_POINTS }?.let(TiltLearner::errorDeg)
        facts.add(tilt)
        if (r != null) facts.hits++
        return facts
    }

    private fun poses(random: Random): Facts {
        val facts = Facts()
        val filter = PoseComplementaryFilter()
        var pose = LocalPose.ORIGIN
        repeat(100) {
            val seen = VisualRelativeMotion(
                it.toLong(), random.between(-0.05f, if (random.nextInt(10) == 0) 0.6f else 0.08f), 0f, random.between(-0.3f, 0.3f),
                random.nextFloat(), random.nextFloat(), random.nextFloat(), isValid = random.nextInt(6) != 0,
            )
            fun small() = if (random.nextBoolean()) 0.001f else random.between(-0.3f, 0.3f)
            val imu = if (random.nextInt(5) == 0) null else ImuReading(axG = small(), ayG = small(), azG = small(), yawRateDps = if (random.nextBoolean()) 0.5f else random.between(-200f, 200f))
            val command = if (random.nextBoolean()) null else CommandedMotion(if (random.nextBoolean()) 0f else 0.2f, 0f, emergencyStop = random.nextInt(9) == 0, sentAtMs = 1_000L)
            pose = filter.update(
                pose, seen, imu, random.nextInt(8) != 0, random.between(0.005f, 0.2f), it.toLong(), command, 1_000L + random.nextInt(600),
                if (random.nextBoolean()) null else random.between(-0.4f, 0.4f),
            )
            facts.add(pose)
            facts.hits++
        }
        return facts
    }

    private fun landmarks(random: Random): Facts {
        val facts = Facts()
        val manager = LandmarkManager()
        val keyframes = ArrayList<Keyframe>()
        val w = 160
        val h = 120
        val luma = ByteArray(w * h).also(random::nextBytes)
        val frame = CameraFrame(1, 1, w, h, yBuffer = ByteBuffer.wrap(luma))
        var points = List(30) { Pair(random.between(0f, w - 1f), random.between(0f, h - 1f)) }
        repeat(12) { i ->
            val pose = LocalPose(xM = 0.1f * i, yM = 0.02f * i, yawDeg = 5f * i)
            val next = points.map { (x, y) -> Pair((x + random.between(-4f, 4f)).coerceIn(0f, w - 1f), (y + random.between(-4f, 4f)).coerceIn(0f, h - 1f)) }
            val flow = points.zip(next) { a, b -> FlowVector(a.first, a.second, b.first, b.second, random.nextFloat()) }
            manager.update(flow, pose, frame.takeIf { i % 4 != 3 }, i.toLong())
            for (l in manager.activeLandmarks) facts.add(l.id, l.mapXM, l.mapYM, l.imageX, l.imageY, l.observationCount, l.quality, l.lastSeenTimestampNs, l.descriptor.toList())
            points = next.map { if (random.nextInt(5) == 0) Pair(random.between(0f, w - 1f), random.between(0f, h - 1f)) else it }
            if (i % 3 == 0) keyframes.add(Keyframe(i, pose, manager.activeLandmarks.filter { random.nextInt(3) != 0 }.map { it.copy() }, i.toLong()))
            val found = LocalRelocalizer().attemptRelocalization(pose, manager.activeLandmarks, keyframes)
            facts.add(found)
            if (found.isSuccess) facts.hits++
        }
        return facts
    }
}
