package io.github.invinciblexray.andropi.nav.planner

import io.github.invinciblexray.andropi.rust.NativeBrain
import io.github.invinciblexray.andropi.mapping.LocalSpatialMap
import io.github.invinciblexray.andropi.mapping.MapCellState
import io.github.invinciblexray.andropi.nav.model.LocalGoal
import io.github.invinciblexray.andropi.nav.model.NavigationWorldModel
import java.util.PriorityQueue
import kotlin.math.abs
import kotlin.math.hypot
import kotlin.math.roundToInt

/**
 * 2D spatial waypoint along a planned route.
 */
data class Waypoint(
    val xM: Float,
    val yM: Float,
    val gridX: Int = 0,
    val gridY: Int = 0,
)

/**
 * Validated collision-free path planned across the local spatial map.
 */
data class PlannedPath(
    val waypoints: List<Waypoint>,
    val totalLengthM: Float,
    val generatedAtMs: Long = System.currentTimeMillis(),
    /**
     * True when this path does NOT end at the goal but at the known-FREE cell nearest to it
     * (frontier pursuit, see [AStarGridPlanner.planFrontierSubgoal]). The navigator caps speed
     * to a creep speed and re-plans every tick while following a partial path.
     */
    val isPartial: Boolean = false,
) {
    val isEmpty: Boolean get() = waypoints.isEmpty()
    val size: Int get() = waypoints.size

    companion object {
        val EMPTY = PlannedPath(emptyList(), 0.0f)
    }
}

/**
 * Outcome of a path planning query.
 */
sealed interface PlanningResult {
    data class Success(
        val path: PlannedPath,
        val expandedNodes: Int,
        val planningTimeMs: Long,
    ) : PlanningResult

    data class Failure(
        val reason: String,
        val expandedNodes: Int = 0,
        val planningTimeMs: Long = 0L,
    ) : PlanningResult
}

/**
 * Deterministic, bounded A* path planner operating over the occupancy grid.
 *
 * Enforces:
 * 1. "UNKNOWN IS NOT SAFE" — uncertain / unknown cells are rejected as untraversable.
 * 2. Rover Footprint Inflation — obstacle cells are expanded by the rover bounding radius + safety margin.
 * 3. Bounded Iterations — capped at [maxIterations], about every cell of the map once, to guarantee zero compute spikes on Cortex-A53.
 * 4. Deterministic Tie-Breaking — strictly deterministic priority order.
 * 5. Lightweight Path Smoothing — line-of-sight shortcutting without heavy solvers.
 */
class AStarGridPlanner(
    private val maxIterations: Int = LocalSpatialMap.HOUSE_CELLS * LocalSpatialMap.HOUSE_CELLS,
) {
    private data class Node(
        val gx: Int,
        val gy: Int,
        val gCost: Float,
        val fCost: Float,
        val parent: Node? = null,
    ) : Comparable<Node> {
        override fun compareTo(other: Node): Int {
            val c = this.fCost.compareTo(other.fCost)
            return if (c != 0) c else this.gCost.compareTo(other.gCost)
        }
    }

    /**
     * Plans a collision-free path from current pose to [goal] using the world model.
     */
    fun planPath(worldModel: NavigationWorldModel, goal: LocalGoal): PlanningResult =
        preferringEarlier(worldModel) { withEarlier -> planPath(worldModel, goal, withEarlier) }

    /**
     * First around everything that stood here in an earlier run. When that leaves no way, only what
     * was measured in this run counts: the thing may be gone, and every cell driven was seen free now.
     * But not back into a dead end: then there is no way yet, and the rover has to look around first.
     */
    private fun preferringEarlier(worldModel: NavigationWorldModel, plan: (withEarlier: Boolean) -> PlanningResult): PlanningResult {
        val map = worldModel.spatialMap
        if (map.deadEnds.isNotEmpty()) {
            val earlier = map.earlierPoints
            try {
                map.earlierPoints = earlier + map.deadEnds
                (plan(true) as? PlanningResult.Success)?.let { return it }
                map.earlierPoints = map.deadEnds
                if (earlier.isNotEmpty()) (plan(true) as? PlanningResult.Success)?.let { return it }
            } finally {
                map.earlierPoints = earlier
            }
            return plan(false) as? PlanningResult.Failure ?: PlanningResult.Failure(WAITING)
        }
        if (map.earlierPoints.isEmpty()) return plan(false)
        return plan(true) as? PlanningResult.Success ?: plan(false)
    }

    private fun planPath(worldModel: NavigationWorldModel, goal: LocalGoal, withEarlier: Boolean): PlanningResult {
        val startTime = System.currentTimeMillis()
        val map = worldModel.spatialMap

        val startGx = ((worldModel.pose.xM / map.resolutionM) + map.gridWidth / 2f).roundToInt()
            .coerceIn(0, map.gridWidth - 1)
        val startGy = ((worldModel.pose.yM / map.resolutionM) + map.gridHeight / 2f).roundToInt()
            .coerceIn(0, map.gridHeight - 1)

        val goalGx = ((goal.targetX / map.resolutionM) + map.gridWidth / 2f).roundToInt()
        val goalGy = ((goal.targetY / map.resolutionM) + map.gridHeight / 2f).roundToInt()

        if (goalGx !in 0 until map.gridWidth || goalGy !in 0 until map.gridHeight) {
            return PlanningResult.Failure(
                "Goal ($goalGx, $goalGy) outside map bounds",
                planningTimeMs = System.currentTimeMillis() - startTime,
            )
        }

        inRust(worldModel, goal, withEarlier, partly = false, lastEnd = null, startTime)?.let { return it }

        // Build footprint-inflated collision grid
        val inflatedBlocked = buildInflatedCollisionGrid(worldModel, withEarlier = withEarlier)

        // Validate goal cell isn't blocked
        val (endGx, endGy) = cellAtGoal(goal, map, inflatedBlocked) ?: return PlanningResult.Failure(
            GOAL_NEAR_OBSTACLE,
            planningTimeMs = System.currentTimeMillis() - startTime,
        )

        val near = map.nearCosts(inflationCells(worldModel), withEarlier)
        val (goalNode, iterations) = aStarSearch(map, inflatedBlocked, near, startGx, startGy, endGx, endGy, maxIterations)

        val elapsed = System.currentTimeMillis() - startTime
        if (goalNode == null) {
            return PlanningResult.Failure(
                if (iterations >= maxIterations) searchTooLong() else NO_WAY,
                expandedNodes = iterations,
                planningTimeMs = elapsed,
            )
        }

        // Reconstruct raw grid waypoints
        val rawWaypoints = wayTo(goalNode, map)

        // Apply lightweight path smoothing
        val smoothed = smoothPath(rawWaypoints, inflatedBlocked, near, map)
        val totalLength = calculatePathLength(smoothed)

        return PlanningResult.Success(
            path = PlannedPath(smoothed, totalLength, System.currentTimeMillis()),
            expandedNodes = iterations,
            planningTimeMs = elapsed,
        )
    }

    /**
     * Frontier pursuit ("known-free subgoal creep").
     *
     * Use only after [planPath] failed. Returns a PARTIAL path (isPartial = true) that ends at
     * the reachable known-FREE cell closest to [goal], when — and only when — the goal is
     * unreachable merely because UNCERTAIN cells lie in between:
     *
     * 1. Goal cell outside the map or on an OCCUPIED cell -> Failure.
     * 2. Classification check: an A* on a grid where only inflated OCCUPIED cells block must
     *    reach the goal. This optimistic grid is used ONLY to decide "blocked by unknown vs.
     *    blocked by obstacles"; it is never returned or driven. If it fails the goal is walled
     *    off by obstacles -> Failure (no pointless creeping).
     * 3. BFS over the strict grid (UNCERTAIN blocked + footprint inflation, exactly as
     *    [planPath]) from the rover cell; the reached cell nearest to the goal is the subgoal.
     *    UNCERTAIN is never traversed.
     * 4. If the subgoal is not at least [MIN_PROGRESS_M] closer to the goal than the rover cell ->
     *    Failure("WAITING_FOR_PERCEPTION ...").
     *
     * [lastEnd]: where the last partial path ended. Another place has to be clearly better than going
     * on there, or the rover turns to and fro between two that are equally good.
     */
    fun planFrontierSubgoal(worldModel: NavigationWorldModel, goal: LocalGoal, lastEnd: Waypoint? = null): PlanningResult =
        preferringEarlier(worldModel) { withEarlier -> planFrontierSubgoal(worldModel, goal, lastEnd, withEarlier) }

    /**
     * After looking all the way round in vain: the reachable known-FREE cell with the shortest way to go that is
     * [NEW_PLACE_M] away from every place in [lookedFrom]. It may be further from the goal than here, as the way
     * out of a dead end is. The same strict cells as always; never through what a look found closed.
     */
    fun planToNewPlace(worldModel: NavigationWorldModel, goal: LocalGoal, lookedFrom: List<Pair<Float, Float>>, lastEnd: Waypoint? = null): PlanningResult =
        preferringEarlier(worldModel) { withEarlier -> planFrontierSubgoal(worldModel, goal, lastEnd, withEarlier, lookedFrom) }

    private fun planFrontierSubgoal(worldModel: NavigationWorldModel, goal: LocalGoal, lastEnd: Waypoint?, withEarlier: Boolean, lookedFrom: List<Pair<Float, Float>>? = null): PlanningResult {
        val startTime = System.currentTimeMillis()
        val map = worldModel.spatialMap
        val w = map.gridWidth
        val h = map.gridHeight

        val startGx = ((worldModel.pose.xM / map.resolutionM) + w / 2f).roundToInt().coerceIn(0, w - 1)
        val startGy = ((worldModel.pose.yM / map.resolutionM) + h / 2f).roundToInt().coerceIn(0, h - 1)
        val goalGx = ((goal.targetX / map.resolutionM) + w / 2f).roundToInt()
        val goalGy = ((goal.targetY / map.resolutionM) + h / 2f).roundToInt()

        if (goalGx !in 0 until w || goalGy !in 0 until h) {
            return PlanningResult.Failure("Goal ($goalGx, $goalGy) outside map bounds")
        }
        if (lookedFrom == null) inRust(worldModel, goal, withEarlier, partly = true, lastEnd, startTime)?.let { return it }
        if (map.cells[goalGx][goalGy].state == MapCellState.OCCUPIED) {
            return PlanningResult.Failure(GOAL_ON_OBSTACLE)
        }

        // 2. Obstacle-only classification grid (analysis only, never driven).
        val obstacleOnly = buildInflatedCollisionGrid(worldModel, uncertainIsBlocked = false, withEarlier = withEarlier)
        // The back of a thing seen from the front is only roughly known. So a goal that seems too close
        // to it is approached as long as there are free cells nearer to it, and refused after that.
        val end = cellAtGoal(goal, map, obstacleOnly)
        val goalSeemsTooClose = end == null
        val (endGx, endGy) = end ?: Pair(goalGx, goalGy)
        // Way still to go from every cell, around the known obstacles. Going around one starts
        // sideways, which the straight distance to the goal would count as no progress.
        val wayToGo = distancesTo(endGx, endGy, obstacleOnly, startGx, startGy)
        if (wayToGo[startGy * w + startGx] == Double.MAX_VALUE) {
            return PlanningResult.Failure(if (goalSeemsTooClose) GOAL_NEAR_OBSTACLE else GOAL_WALLED_OFF)
        }

        // 3. BFS over strictly known-free, footprint-safe cells.
        val strict = buildInflatedCollisionGrid(worldModel, withEarlier = withEarlier)
        val parent = IntArray(w * h) { -1 }
        val visited = BooleanArray(w * h)
        fun idx(x: Int, y: Int) = y * w + x
        val queue = ArrayDeque<Int>()
        visited[idx(startGx, startGy)] = true
        queue.addLast(idx(startGx, startGy))

        var bestIdx = idx(startGx, startGy)
        val startDist = wayToGo[bestIdx]
        var bestDist = startDist
        // Both sides of an obstacle are often equally far. Turning takes time too, so stay with the
        // side the rover already faces instead of changing it with every new picture.
        fun turnCost(gx: Int, gy: Int): Double {
            val bearing = Math.toDegrees(kotlin.math.atan2((gy - startGy).toDouble(), (gx - startGx).toDouble()))
            return Math.abs(Math.IEEEremainder(bearing - worldModel.pose.yawDeg, 360.0)) / 180.0 * HALF_TURN_COST_M / map.resolutionM
        }
        var expanded = 0

        while (queue.isNotEmpty()) {
            val cur = queue.removeFirst()
            expanded++
            val cx = cur % w
            val cy = cur / w
            for (i in 0 until 8) {
                val nx = cx + NEIGHBOR_DX[i]
                val ny = cy + NEIGHBOR_DY[i]
                if (nx !in 0 until w || ny !in 0 until h) continue
                val nIdx = idx(nx, ny)
                if (visited[nIdx]) continue
                if (strict[nx][ny]) continue
                // Strict known-FREE only (belt and braces on top of the blocked grid).
                if (map.cells[nx][ny].state != MapCellState.FREE) continue
                // Corner cutting prevention for diagonal moves
                if (i >= 4 && (strict[cx + NEIGHBOR_DX[i]][cy] || strict[cx][cy + NEIGHBOR_DY[i]])) continue
                visited[nIdx] = true
                parent[nIdx] = cur
                queue.addLast(nIdx)
                val x = map.cells[nx][ny].mapXM
                val y = map.cells[nx][ny].mapYM
                if (lookedFrom == null) {
                    if (startDist - wayToGo[nIdx] < MIN_PROGRESS_M / map.resolutionM) continue
                } else if (wayToGo[nIdx] == Double.MAX_VALUE || lookedFrom.any { hypot(it.first - x, it.second - y) < NEW_PLACE_M }) continue
                val isElsewhere = lastEnd != null && hypot(x - lastEnd.xM, y - lastEnd.yM) > SAME_END_M
                val d = wayToGo[nIdx] + turnCost(nx, ny) + if (isElsewhere) CHANGE_COST_M / map.resolutionM else 0f
                // BFS order => on equal distance the first (shortest-hop) cell wins.
                if (bestIdx == idx(startGx, startGy) || d < bestDist - 1e-6) {
                    bestDist = d
                    bestIdx = nIdx
                }
            }
        }

        val elapsed = System.currentTimeMillis() - startTime
        // 4. Require real progress.
        if (bestIdx == idx(startGx, startGy)) {
            return PlanningResult.Failure(
                if (goalSeemsTooClose) GOAL_NEAR_OBSTACLE else WAITING,
                expandedNodes = expanded,
                planningTimeMs = elapsed,
            )
        }

        // The end is chosen; the way there keeps off things where it can.
        val near = map.nearCosts(inflationCells(worldModel), withEarlier)
        val (endNode, _) = aStarSearch(map, strict, near, startGx, startGy, bestIdx % w, bestIdx / w, maxIterations)
        val raw = if (endNode != null) wayTo(endNode, map) else mutableListOf<Waypoint>()
        var c = if (endNode != null) -1 else bestIdx
        while (c != -1) {
            val gx = c % w
            val gy = c / w
            raw.add(Waypoint((gx - w / 2f) * map.resolutionM, (gy - h / 2f) * map.resolutionM, gx, gy))
            c = parent[c]
        }
        if (endNode == null) raw.reverse()
        val smoothed = smoothPath(raw, strict, near, map)
        return PlanningResult.Success(
            path = PlannedPath(smoothed, calculatePathLength(smoothed), System.currentTimeMillis(), isPartial = true),
            expandedNodes = expanded,
            planningTimeMs = elapsed,
        )
    }

    /**
     * Where the way to the goal leads from here (map heading in radians), around everything known, dead ends too, and
     * as if the unknown were free. Only to know where to look: nothing is ever driven by it. Null when walled off.
     */
    fun wayOn(worldModel: NavigationWorldModel, goal: LocalGoal): Float? {
        val map = worldModel.spatialMap
        val w = map.gridWidth
        val h = map.gridHeight
        val startGx = ((worldModel.pose.xM / map.resolutionM) + w / 2f).roundToInt().coerceIn(0, w - 1)
        val startGy = ((worldModel.pose.yM / map.resolutionM) + h / 2f).roundToInt().coerceIn(0, h - 1)
        val goalGx = ((goal.targetX / map.resolutionM) + w / 2f).roundToInt()
        val goalGy = ((goal.targetY / map.resolutionM) + h / 2f).roundToInt()
        if (goalGx !in 0 until w || goalGy !in 0 until h) return null
        val earlier = map.earlierPoints
        val blocked = try {
            map.earlierPoints = earlier + map.deadEnds
            buildInflatedCollisionGrid(worldModel, uncertainIsBlocked = false, withEarlier = true)
        } finally {
            map.earlierPoints = earlier
        }
        val (endGx, endGy) = cellAtGoal(goal, map, blocked) ?: Pair(goalGx, goalGy)
        val toGo = distancesTo(endGx, endGy, blocked, startGx, startGy)
        if (toGo[startGy * w + startGx] == Double.MAX_VALUE) return null
        // The rover may stand inside the margin of a thing; that blocks no view of the way.
        blocked[startGx][startGy] = false
        fun at(x: Int, y: Int) = Waypoint((x - w / 2f) * map.resolutionM, (y - h / 2f) * map.resolutionM, x, y)
        val start = at(startGx, startGy)
        var cur = start
        var seen = start
        while (toGo[cur.gridY * w + cur.gridX] > 0.0) {
            val next = (0 until 8).map { at(cur.gridX + NEIGHBOR_DX[it], cur.gridY + NEIGHBOR_DY[it]) }
                .filter { it.gridX in 0 until w && it.gridY in 0 until h }
                .minBy { toGo[it.gridY * w + it.gridX] }
            if (toGo[next.gridY * w + next.gridX] >= toGo[cur.gridY * w + cur.gridX]) break
            if (cur !== start && !hasLineOfSight(start, next, blocked, map)) break
            cur = next
            seen = next
        }
        if (seen === start) return null
        val isGoal = seen.gridX == goalGx && seen.gridY == goalGy
        return kotlin.math.atan2((if (isGoal) goal.targetY else seen.yM) - worldModel.pose.yM, (if (isGoal) goal.targetX else seen.xM) - worldModel.pose.xM)
    }

    private fun searchTooLong() = "A* exceeded search budget ($maxIterations steps)"

    /** The same search in Rust, or null when it has to be done here. */
    private fun inRust(
        worldModel: NavigationWorldModel, goal: LocalGoal, withEarlier: Boolean, partly: Boolean, lastEnd: Waypoint?, startTime: Long,
    ): PlanningResult? {
        val map = worldModel.spatialMap
        val r = NativeBrain.plan(
            partly, map, withEarlier, worldModel.pose, goal.targetX, goal.targetY, goal.positionToleranceM,
            inflationCells(worldModel), maxIterations, lastEnd?.let { Pair(it.xM, it.yM) },
        ) ?: return null
        val elapsed = System.currentTimeMillis() - startTime
        val reason = when (r.code) {
            NativeBrain.FOUND -> {
                val way = r.way.map { (gx, gy) -> Waypoint((gx - map.gridWidth / 2f) * map.resolutionM, (gy - map.gridHeight / 2f) * map.resolutionM, gx, gy) }
                val path = PlannedPath(way, calculatePathLength(way), System.currentTimeMillis(), isPartial = partly)
                return PlanningResult.Success(path, expandedNodes = r.expanded, planningTimeMs = elapsed)
            }
            NativeBrain.GOAL_ON_OBSTACLE -> GOAL_ON_OBSTACLE
            NativeBrain.GOAL_NEAR_OBSTACLE -> GOAL_NEAR_OBSTACLE
            NativeBrain.GOAL_WALLED_OFF -> GOAL_WALLED_OFF
            NativeBrain.NO_WAY -> NO_WAY
            NativeBrain.TOO_LONG -> searchTooLong()
            NativeBrain.WAITING -> WAITING
            else -> return null
        }
        return PlanningResult.Failure(reason, expandedNodes = r.expanded, planningTimeMs = elapsed)
    }

    private fun inflationCells(worldModel: NavigationWorldModel) =
        (worldModel.inflationRadiusM / worldModel.spatialMap.resolutionM).toInt().coerceAtLeast(1)

    /** The cell that is not [blocked] nearest to the goal, among those from which it counts as reached. */
    private fun cellAtGoal(goal: LocalGoal, map: LocalSpatialMap, blocked: Array<BooleanArray>): Pair<Int, Int>? {
        val gx = ((goal.targetX / map.resolutionM) + map.gridWidth / 2f).roundToInt()
        val gy = ((goal.targetY / map.resolutionM) + map.gridHeight / 2f).roundToInt()
        if (!blocked[gx][gy]) return Pair(gx, gy)
        // The rover stops anywhere in the cell.
        val nearM = goal.positionToleranceM - map.resolutionM / 2
        val reach = (nearM / map.resolutionM).toInt() + 1
        var best: Pair<Int, Int>? = null
        var bestM = nearM
        for (x in gx - reach..gx + reach) for (y in gy - reach..gy + reach) {
            if (x !in 0 until map.gridWidth || y !in 0 until map.gridHeight || blocked[x][y]) continue
            val d = hypot(map.cells[x][y].mapXM - goal.targetX, map.cells[x][y].mapYM - goal.targetY)
            if (d <= bestM) {
                bestM = d
                best = Pair(x, y)
            }
        }
        return best
    }

    /** Bounded 8-connected A* over [blocked]; returns (goal node or null, iterations used). */
    private fun aStarSearch(
        map: LocalSpatialMap,
        blocked: Array<BooleanArray>,
        near: FloatArray,
        startGx: Int,
        startGy: Int,
        goalGx: Int,
        goalGy: Int,
        iterationBudget: Int,
    ): Pair<Node?, Int> {
        // Search state
        val openList = PriorityQueue<Node>()
        val closedList = BooleanArray(map.gridWidth * map.gridHeight)
        val gCosts = FloatArray(map.gridWidth * map.gridHeight) { Float.MAX_VALUE }

        fun idx(x: Int, y: Int): Int = y * map.gridWidth + x

        val h0 = heuristic(startGx, startGy, goalGx, goalGy)
        val startNode = Node(startGx, startGy, 0.0f, h0)
        openList.add(startNode)
        gCosts[idx(startGx, startGy)] = 0.0f

        var iterations = 0
        var goalNode: Node? = null

        while (openList.isNotEmpty() && iterations < iterationBudget) {
            iterations++
            val current = openList.poll() ?: break

            if (current.gx == goalGx && current.gy == goalGy) {
                goalNode = current
                break
            }

            val curIdx = idx(current.gx, current.gy)
            if (closedList[curIdx]) continue
            closedList[curIdx] = true

            for (i in 0 until 8) {
                val nx = current.gx + NEIGHBOR_DX[i]
                val ny = current.gy + NEIGHBOR_DY[i]

                if (nx !in 0 until map.gridWidth || ny !in 0 until map.gridHeight) continue
                val nIdx = idx(nx, ny)
                if (closedList[nIdx]) continue

                // Check collision (inflated obstacle or unknown)
                // Exception: allow start node position itself
                if (blocked[nx][ny] && !(nx == startGx && ny == startGy)) continue

                // Corner cutting prevention for diagonal moves
                if (i >= 4) {
                    if (blocked[current.gx + NEIGHBOR_DX[i]][current.gy] ||
                        blocked[current.gx][current.gy + NEIGHBOR_DY[i]]
                    ) {
                        continue
                    }
                }

                val tentativeG = current.gCost + MOVE_COSTS[i] * (1f + near[nIdx])
                if (tentativeG < gCosts[nIdx]) {
                    gCosts[nIdx] = tentativeG
                    val fCost = tentativeG + heuristic(nx, ny, goalGx, goalGy)
                    openList.add(Node(nx, ny, tentativeG, fCost, current))
                }
            }
        }
        return goalNode to iterations
    }

    /**
     * Builds footprint-inflated collision grid where blocked = true if cell is OCCUPIED
     * or within [worldModel.inflationRadiusM] of an obstacle, or is UNCERTAIN ("UNKNOWN IS NOT SAFE").
     */
    fun buildInflatedCollisionGrid(
        worldModel: NavigationWorldModel,
        uncertainIsBlocked: Boolean = true,
        withEarlier: Boolean = false,
    ): Array<BooleanArray> {
        val map = worldModel.spatialMap
        val blocked = map.obstacleMask(inflationCells(worldModel), withEarlier, worldModel.pose)
        if (uncertainIsBlocked) {
            // UNKNOWN IS NOT SAFE: unknown cells are blocked
            for (gx in 0 until map.gridWidth) for (gy in 0 until map.gridHeight) {
                if (map.cells[gx][gy].state == MapCellState.UNCERTAIN) blocked[gx][gy] = true
            }
        }
        return blocked
    }

    /** Dijkstra from the goal over everything that is not a known obstacle. Analysis only, never driven. */
    private fun distancesTo(goalGx: Int, goalGy: Int, blocked: Array<BooleanArray>, startGx: Int, startGy: Int): DoubleArray {
        val w = blocked.size
        val h = blocked[0].size
        val dist = DoubleArray(w * h) { Double.MAX_VALUE }
        // The rover may stand inside the margin of an obstacle; it still has to get out.
        fun isBlocked(x: Int, y: Int) = blocked[x][y] && !(x == startGx && y == startGy)
        val queue = java.util.PriorityQueue<Pair<Double, Int>>(compareBy { it.first })
        dist[goalGy * w + goalGx] = 0.0
        queue.add(0.0 to goalGy * w + goalGx)
        while (queue.isNotEmpty()) {
            val (d, cur) = queue.poll()!!
            if (d > dist[cur]) continue
            val cx = cur % w
            val cy = cur / w
            for (i in 0 until 8) {
                val nx = cx + NEIGHBOR_DX[i]
                val ny = cy + NEIGHBOR_DY[i]
                if (nx !in 0 until w || ny !in 0 until h || isBlocked(nx, ny)) continue
                if (i >= 4 && (isBlocked(nx, cy) || isBlocked(cx, ny))) continue
                val next = d + if (i >= 4) 1.414 else 1.0
                if (next < dist[ny * w + nx]) {
                    dist[ny * w + nx] = next
                    queue.add(next to ny * w + nx)
                }
            }
        }
        return dist
    }

    private fun wayTo(end: Node, map: LocalSpatialMap): MutableList<Waypoint> {
        val way = mutableListOf<Waypoint>()
        var at: Node? = end
        while (at != null) {
            way.add(Waypoint((at.gx - map.gridWidth / 2f) * map.resolutionM, (at.gy - map.gridHeight / 2f) * map.resolutionM, at.gx, at.gy))
            at = at.parent
        }
        way.reverse()
        return way
    }

    /**
     * Line-of-sight path smoothing shortcutting redundant intermediate grid nodes. A short cut never comes nearer to a
     * thing than the way it replaces.
     */
    private fun smoothPath(
        waypoints: List<Waypoint>,
        inflatedBlocked: Array<BooleanArray>,
        near: FloatArray,
        map: LocalSpatialMap,
    ): List<Waypoint> {
        if (waypoints.size <= 2) return waypoints

        val smoothed = mutableListOf<Waypoint>()
        smoothed.add(waypoints.first())

        var currentIdx = 0
        while (currentIdx < waypoints.size - 1) {
            var furthestVisible = currentIdx + 1
            for (candidate in (waypoints.size - 1) downTo (currentIdx + 2)) {
                val nearest = (currentIdx..candidate).maxOf { near[waypoints[it].gridY * map.gridWidth + waypoints[it].gridX] }
                if (hasLineOfSight(waypoints[currentIdx], waypoints[candidate], inflatedBlocked, map, near, nearest)) {
                    furthestVisible = candidate
                    break
                }
            }
            smoothed.add(waypoints[furthestVisible])
            currentIdx = furthestVisible
        }

        return smoothed
    }

    /**
     * Bresenham / Raycast line-of-sight test between two waypoints.
     */
    private fun hasLineOfSight(
        w1: Waypoint,
        w2: Waypoint,
        inflatedBlocked: Array<BooleanArray>,
        map: LocalSpatialMap,
        near: FloatArray? = null,
        nearest: Float = 0f,
    ): Boolean {
        val dist = hypot(w2.xM - w1.xM, w2.yM - w1.yM)
        val steps = (dist / (map.resolutionM * 0.5f)).toInt().coerceAtLeast(2)

        for (s in 1 until steps) {
            val t = s.toFloat() / steps
            val xm = w1.xM + (w2.xM - w1.xM) * t
            val ym = w1.yM + (w2.yM - w1.yM) * t

            val gx = ((xm / map.resolutionM) + map.gridWidth / 2f).roundToInt()
            val gy = ((ym / map.resolutionM) + map.gridHeight / 2f).roundToInt()

            if (gx !in 0 until map.gridWidth || gy !in 0 until map.gridHeight) return false
            if (inflatedBlocked[gx][gy]) return false
            if (near != null && near[gy * map.gridWidth + gx] > nearest) return false
        }
        return true
    }

    companion object {
        const val GOAL_ON_OBSTACLE = "Goal lies within an occupied obstacle cell"
        const val GOAL_NEAR_OBSTACLE = "Goal is inside an obstacle or safety-inflated footprint buffer"
        const val GOAL_WALLED_OFF = "Goal is walled off by obstacles (not only by unknown space)"
        private const val NO_WAY = "No collision-free path exists to goal"
        private const val WAITING = "WAITING_FOR_PERCEPTION: no reachable known-FREE cell closer to the goal"
        // 8-connected neighbor offsets (first 4 axial, last 4 diagonal)
        /** A half turn counts like a metre of driving: about what it takes in time. */
        private const val HALF_TURN_COST_M = 1.0
        private const val SAME_END_M = 0.35f
        private const val CHANGE_COST_M = 0.4f
        /** Nearer to a place it has looked from, it would see the same again. */
        const val NEW_PLACE_M = 0.45f
        /** A place that brings the rover less than this nearer to the goal is no real progress. */
        private const val MIN_PROGRESS_M = 0.25
        private val NEIGHBOR_DX = intArrayOf(0, 0, 1, -1, 1, 1, -1, -1)
        private val NEIGHBOR_DY = intArrayOf(1, -1, 0, 0, 1, -1, 1, -1)
        private val MOVE_COSTS = floatArrayOf(1.0f, 1.0f, 1.0f, 1.0f, 1.4142f, 1.4142f, 1.4142f, 1.4142f)
    }

    private fun heuristic(x1: Int, y1: Int, x2: Int, y2: Int): Float {
        // Euclidean distance with tie-breaker factor
        return hypot((x1 - x2).toDouble(), (y1 - y2).toDouble()).toFloat() * 1.001f
    }

    private fun calculatePathLength(waypoints: List<Waypoint>): Float {
        var total = 0.0f
        for (i in 0 until waypoints.size - 1) {
            total += hypot(
                waypoints[i + 1].xM - waypoints[i].xM,
                waypoints[i + 1].yM - waypoints[i].yM,
            )
        }
        return total
    }
}

