package io.github.invinciblexray.andropi.nav

import io.github.invinciblexray.andropi.core.model.RoverSize
import io.github.invinciblexray.andropi.core.model.SafetyState
import io.github.invinciblexray.andropi.esp32.transport.MockTransport
import io.github.invinciblexray.andropi.localization.LocalPose
import io.github.invinciblexray.andropi.localization.TrackingQuality
import io.github.invinciblexray.andropi.mapping.LocalSpatialMap
import io.github.invinciblexray.andropi.mapping.MapCellState
import io.github.invinciblexray.andropi.nav.model.LocalGoal
import io.github.invinciblexray.andropi.nav.model.NavigationWorldModel
import io.github.invinciblexray.andropi.nav.planner.AStarGridPlanner
import io.github.invinciblexray.andropi.nav.planner.PlanningResult
import io.github.invinciblexray.andropi.nav.state.NavigationState
import io.github.invinciblexray.andropi.nav.transport.RoverCommandSender
import io.github.invinciblexray.andropi.vision.GeometryTrustLevel
import io.github.invinciblexray.andropi.vision.RecommendedCorridor
import kotlinx.coroutines.runBlocking
import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Test
import kotlin.math.abs
import kotlin.math.cos
import kotlin.math.hypot
import kotlin.math.sin

/**
 * A rover in a dead end with plain walls. The camera finds nothing on them: close to one it has nothing to
 * follow, and none of them ever comes into the map. The only way out is behind it.
 */
class DeadEndTest {
    private val size = RoverSize(widthM = 0.16f, lengthM = 0.22f)

    /** Walls as (x0, y0, x1, y1). Open towards negative x. */
    private val pocket = listOf(floatArrayOf(0.42f, -0.56f, 0.42f, 0.56f), floatArrayOf(-0.35f, 0.56f, 0.42f, 0.56f), floatArrayOf(-0.35f, -0.56f, 0.42f, -0.56f))
    private val closedBox = pocket + listOf(floatArrayOf(-0.35f, -0.56f, -0.35f, 0.56f))

    private class Run(val state: NavigationState, val faced: Set<Int>, val nearestM: Float, val turnedDeg: Float, val lastTurnS: Float, val told: String)

    /** [showsFeet]: the walls differ from the floor, so that it can be seen where they meet. */
    private fun drive(walls: List<FloatArray>, seconds: Int, showsFeet: Boolean): Run = runBlocking {
        val points = walls.flatMap { (x0, y0, x1, y1) -> (0..60).map { Pair(x0 + (x1 - x0) * it / 60, y0 + (y1 - y0) * it / 60) } }
        val map = LocalSpatialMap().apply { clearanceM = size.clearanceM }
        val navigator = AutonomousNavigator(commandSender = RoverCommandSender(MockTransport().apply { open() }))
        val start = System.currentTimeMillis()
        var now = start
        var x = 0f; var y = 0f; var yaw = 0f
        var stoodTicks = 0
        /** How far the rover's width can go straight on in [direction]. */
        fun roomM(direction: Double): Float = points.mapNotNull { (px, py) ->
            val ahead = (px - x) * cos(direction) + (py - y) * sin(direction)
            val left = -(px - x) * sin(direction) + (py - y) * cos(direction)
            if (ahead > 0 && abs(left) < 0.11) ahead.toFloat() else null
        }.minOrNull() ?: 9f
        fun feet() = (-8..7).map { i ->
            val b = Math.toRadians(i * 4.25 + 2.1)
            val a = Math.toRadians(yaw.toDouble()) + b
            val m = points.filter { (px, py) -> val dx = px - x; val dy = py - y; dx * cos(a) + dy * sin(a) > 0 && abs(dy * cos(a) - dx * sin(a)) < 0.02 }.minOfOrNull { hypot(it.first - x, it.second - y) }
            // The floor is seen from 0.4 m on only.
            val ahead = m?.let { maxOf(it * cos(b).toFloat(), 0.4f) } ?: 9f
            io.github.invinciblexray.andropi.fusion.Point2D(minOf(ahead, 0.9f), minOf(ahead, 0.9f) * kotlin.math.tan(b).toFloat())
        }.partition { it.xM < 0.9f }.let { (feet, bare) -> io.github.invinciblexray.andropi.vision.WallFoot.Seen(feet, bare) }
        fun free(cx: Float, cy: Float, r: Float) {
            for (c in map.cells.flatten()) if (hypot(c.mapXM - cx, c.mapYM - cy) <= r) { c.state = MapCellState.FREE; c.confidence = 0.8f; c.lastUpdatedMs = now }
        }
        fun see(): NavigationWorldModel {
            free(x, y, 0.14f)
            map.decay(now)
            val a = Math.toRadians(yaw.toDouble())
            val room = roomM(a)
            val isPlain = room < 0.62f
            // Standing, the floor of the next half metre counts as free, in a strip as wide as the rover.
            if (!isPlain && stoodTicks >= 2) for (i in 1..11) free(x + 0.05f * i * cos(a).toFloat(), y + 0.05f * i * sin(a).toFloat(), 0.12f)
            return NavigationWorldModel(
                LocalPose(xM = x, yM = y, yawDeg = yaw, trackingState = if (isPlain) TrackingQuality.DEGRADED else TrackingQuality.TRACKING, confidence = if (isPlain) 0.41f else 0.95f),
                map.snapshot(), geometryTrust = if (isPlain) GeometryTrustLevel.UNTRUSTED else GeometryTrustLevel.TRUSTED,
                recommendedCorridor = if (isPlain) RecommendedCorridor.NONE_AVAILABLE else RecommendedCorridor.CENTER_CREEP,
                roverSize = size, timestampMs = now, isNothingToFollow = isPlain, wallFeet = if (showsFeet) feet() else null,
                wallFeetPose = LocalPose(xM = x, yM = y, yawDeg = yaw, trackingState = TrackingQuality.TRACKING),
            )
        }
        free(0f, 0f, 0.3f)
        // It came in from behind and saw the floor there.
        for (i in 0..10) free(-0.05f * i, 0f, 0.12f)
        assertTrue(navigator.setGoal(LocalGoal(1.4f, 0f), see().copy(geometryTrust = GeometryTrustLevel.TRUSTED), now).isValid)
        val faced = HashSet<Int>()
        var nearest = 9f; var turned = 0f; var lastTurn = 0f
        for (i in 1..seconds * 10) {
            now += 100
            navigator.tick(see(), SafetyState.NOMINAL.copy(evaluatedAtMs = now, telemetryTimestampMs = now), true, now)
            if (navigator.activeGoal.value == null) break
            val c = navigator.lastSafetyVerdict.value!!.safeCommand
            val spot = c.linearVelocityMps == 0f && c.angularVelocityRadS != 0f
            if (spot) { yaw += if (c.angularVelocityRadS > 0) 20f else -20f; turned += 20f; lastTurn = i / 10f }
            else {
                yaw += Math.toDegrees(c.angularVelocityRadS * 0.1).toFloat()
                x += c.linearVelocityMps * 0.1f * cos(Math.toRadians(yaw.toDouble())).toFloat()
                y += c.linearVelocityMps * 0.1f * sin(Math.toRadians(yaw.toDouble())).toFloat()
            }
            stoodTicks = if (c.linearVelocityMps == 0f && c.angularVelocityRadS == 0f) stoodTicks + 1 else 0
            // The camera sees 34 degrees to both sides.
            if (stoodTicks >= 3) faced += (0 until 12).filter { abs(Math.IEEEremainder(yaw - it * 30.0, 360.0)) <= 25 }
            // From the outline of the rover, not from its middle.
            nearest = minOf(nearest, points.minOf { (px, py) ->
                val a = Math.toRadians(yaw.toDouble())
                val ahead = abs((px - x) * cos(a) + (py - y) * sin(a)) - size.lengthM / 2
                val aside = abs((py - y) * cos(a) - (px - x) * sin(a)) - size.widthM / 2
                (if (ahead < 0 && aside < 0) maxOf(ahead, aside) else hypot(maxOf(ahead, 0.0), maxOf(aside, 0.0))).toFloat()
            })
        }
        val s = navigator.stateMachine.snapshot.value
        Run(s.state, faced, nearest, turned, lastTurn, "${s.state} ${s.reason}, stood facing ${faced.sorted()} of 12, nearest wall $nearest m, turned $turned deg, last turn at $lastTurn s, ${(now - start) / 1000f} s, at $x $y")
            .also { println("DEAD END: ${it.told}") }
    }

    @Test
    fun getsOutOfADeadEnd_andReachesTheGoalBehindIt() {
        val run = drive(pocket, seconds = 90, showsFeet = true)
        assertEquals(run.told, NavigationState.GOAL_REACHED, run.state)
        assertTrue("never into a wall: ${run.told}", run.nearestM > 0f)
    }

    @Test
    fun getsOutOfADeadEnd_whoseWallsLookLikeTheFloor() {
        val run = drive(pocket, seconds = 200, showsFeet = false)
        assertEquals(run.told, NavigationState.GOAL_REACHED, run.state)
        assertTrue("never into a wall: ${run.told}", run.nearestM > 0f)
    }

    @Test
    fun withoutAnyWayOut_looksAllTheWayRoundOnce_andThenStandsAndSaysSo() {
        val run = drive(closedBox, seconds = 300, showsFeet = false)
        assertEquals("every direction was looked at: ${run.told}", 12, run.faced.size)
        assertTrue("never into a wall: ${run.told}", run.nearestM > 0f)
        assertTrue("does not turn for ever: ${run.told}", run.lastTurnS < 60f)
        assertEquals(run.told, NavigationState.STOPPING, run.state)
    }

    /** Free floor from -1.5 m to 0.3 m, half a metre wide. */
    private fun corridor() = LocalSpatialMap().apply {
        clearanceM = size.clearanceM
        for (c in cells.flatten()) if (c.mapXM in -1.5f..0.3f && abs(c.mapYM) <= 0.25f) { c.state = MapCellState.FREE; c.confidence = 0.9f }
    }

    private fun world(map: LocalSpatialMap) = NavigationWorldModel(LocalPose(trackingState = TrackingQuality.TRACKING), map, geometryTrust = GeometryTrustLevel.TRUSTED, roverSize = size)

    @Test
    fun aNewPlaceToLookFrom_isAwayFromTheOldOnes_andOnlyOverFloorSeenFree() {
        val planner = AStarGridPlanner()
        val map = corridor()
        val from = listOf(0f to 0f)
        val path = (planner.planToNewPlace(world(map), LocalGoal(1.4f, 0f), from) as PlanningResult.Success).path
        val end = path.waypoints.last()
        assertTrue("behind: $end", end.xM <= -AStarGridPlanner.NEW_PLACE_M + 0.01f && end.xM > -0.8f)
        assertTrue("creeps there", path.isPartial)
        for (w in path.waypoints) assertEquals(MapCellState.FREE, map.cells[w.gridX][w.gridY].state)
        for (c in map.cells.flatten()) if (c.mapXM < -0.3f) c.state = MapCellState.UNCERTAIN
        assertTrue("nowhere seen free that is far enough", planner.planToNewPlace(world(map), LocalGoal(1.4f, 0f), from) is PlanningResult.Failure)
    }

    @Test
    fun noWayLeadsIntoADeadEnd_andWithoutAnotherOneItWaits() {
        val planner = AStarGridPlanner()
        val map = corridor()
        assertTrue("on towards the goal", planner.planFrontierSubgoal(world(map), LocalGoal(1.4f, 0f)) is PlanningResult.Success)
        map.deadEnds = (-6..6).map { 0.35f to it * 0.05f } + (-6..6).map { 0.2f to it * 0.05f }
        val r = planner.planFrontierSubgoal(world(map), LocalGoal(1.4f, 0f))
        assertTrue("$r", r is PlanningResult.Failure && r.reason.startsWith(AutonomousNavigator.WAITING_FOR_PERCEPTION))
        assertTrue("the hints of earlier runs are as before", map.earlierPoints.isEmpty())
    }

    @Test
    fun theWayOn_isStraightToTheGoal_andAroundWhatIsKnown() {
        val planner = AStarGridPlanner()
        val map = LocalSpatialMap().apply { clearanceM = size.clearanceM }
        val goal = LocalGoal(1.4f, 0.3f)
        assertEquals("nothing known", kotlin.math.atan2(0.3f, 1.4f), planner.wayOn(world(map), goal)!!, 1e-4f)
        val wall = (-20..6).map { 0.6f to it * 0.05f }
        map.deadEnds = wall
        val bearing = Math.toDegrees(planner.wayOn(world(map), goal)!!.toDouble())
        assertTrue("past its left end, 0.3 m aside: $bearing", bearing in 40.0..75.0)
        assertTrue("the hints of earlier runs are as before", map.earlierPoints.isEmpty())
        map.deadEnds = (0 until 72).map { val a = Math.toRadians(it * 5.0); (0.7 * cos(a)).toFloat() to (0.7 * sin(a)).toFloat() }
        assertEquals("walled off", null, planner.wayOn(world(map), goal))
    }

    private fun seen(feet: List<io.github.invinciblexray.andropi.fusion.Point2D>, pictureYaw: Float, nowYaw: Float, ms: Long, bare: List<io.github.invinciblexray.andropi.fusion.Point2D> = emptyList()) =
        world(LocalSpatialMap()).copy(pose = LocalPose(yawDeg = nowYaw, trackingState = TrackingQuality.TRACKING), timestampMs = ms,
            wallFeet = io.github.invinciblexray.andropi.vision.WallFoot.Seen(feet, bare), wallFeetPose = LocalPose(yawDeg = pictureYaw, trackingState = TrackingQuality.TRACKING))

    @Test
    fun theFootOfAWall_isRememberedWhereThePictureShowedIt_notWhereTheRoverHasTurnedToSince() {
        val look = io.github.invinciblexray.andropi.nav.control.LookAround()
        var w = seen(emptyList(), 0f, 0f, 0)
        for (k in 1..3) {
            w = seen(listOf(io.github.invinciblexray.andropi.fusion.Point2D(0.5f, 0f)), pictureYaw = 0f, nowYaw = 40f, ms = k * 100L)
            look.applyTo(w)
        }
        val (x, y) = w.spatialMap.wallFeet.single()
        assertEquals(0.5f, x, 0.03f)
        assertEquals(0f, y, 0.03f)
        assertEquals(w.spatialMap.wallFeet, w.spatialMap.deadEnds)
    }

    @Test
    fun aFootSeenAFewTimes_andThenNotAnyMore_isNoWall() {
        val look = io.github.invinciblexray.andropi.nav.control.LookAround()
        val foot = io.github.invinciblexray.andropi.fusion.Point2D(0.6f, 0f)
        val floor = io.github.invinciblexray.andropi.fusion.Point2D(0.9f, 0f)
        fun show(isThere: Boolean, k: Int, bare: List<io.github.invinciblexray.andropi.fusion.Point2D> = listOf(floor)) = seen(if (isThere) listOf(foot) else emptyList(), 0f, 0f, k * 100L, if (isThere) emptyList() else bare).also { look.applyTo(it) }.spatialMap.wallFeet.size
        var k = 0
        repeat(4) { show(true, ++k) }
        assertEquals(1, show(true, ++k))
        repeat(20) { assertEquals("a picture that says nothing there is no evidence", 1, show(false, ++k, bare = emptyList())) }
        repeat(20) { assertEquals("nor is the floor beside it", 1, show(false, ++k, bare = listOf(io.github.invinciblexray.andropi.fusion.Point2D(0.9f, 0.3f)))) }
        repeat(5) { assertEquals("still as often seen as not", 1, show(false, ++k)) }
        assertEquals("the floor there is bare", 0, show(false, ++k))
    }

    @Test
    fun onePictureAlone_orFewLongApart_makeNoWall() {
        val look = io.github.invinciblexray.andropi.nav.control.LookAround()
        val feet = (-3..3).map { io.github.invinciblexray.andropi.fusion.Point2D(0.5f, it * 0.01f) }
        for (k in 1..6) {
            // The same picture comes to several ticks; the next one three seconds later.
            val picture = seen(feet, 0f, 0f, 0L)
            repeat(4) {
                val w = picture.copy(timestampMs = k * 3_000L + it)
                look.applyTo(w)
                assertTrue("picture $k", w.spatialMap.deadEnds.isEmpty())
            }
        }
    }

    @Test
    fun atTheGoalBeforeAPlainWall_itHasArrived_andOtherTroubleIsTold() = runBlocking {
        suspend fun navigator() = AutonomousNavigator(commandSender = RoverCommandSender(MockTransport().apply { open() }))
        val now = System.currentTimeMillis()
        fun blind(x: Float) = world(corridor()).copy(pose = LocalPose(xM = x, trackingState = TrackingQuality.TRACKING), geometryTrust = GeometryTrustLevel.UNTRUSTED, isNothingToFollow = true, timestampMs = now)
        val safe = io.github.invinciblexray.andropi.core.model.SafetyState.NOMINAL
        val there = navigator()
        assertTrue(there.setGoal(LocalGoal(0.3f, 0f), world(corridor()).copy(timestampMs = now), now).isValid)
        there.tick(blind(0.25f), safe, isTransportConnected = true, nowMs = now)
        assertEquals(NavigationState.GOAL_REACHED, there.stateMachine.currentState)
        val held = navigator()
        assertTrue(held.setGoal(LocalGoal(0.3f, 0f), world(corridor()).copy(timestampMs = now), now).isValid)
        held.tick(blind(0f), safe.copy(holdStill = true), isTransportConnected = true, nowMs = now)
        assertEquals("the operator sees why it stands", NavigationState.PERCEPTION_UNCERTAIN, held.stateMachine.currentState)
    }
}
