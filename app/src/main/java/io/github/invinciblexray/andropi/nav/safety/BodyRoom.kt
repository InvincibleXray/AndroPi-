package io.github.invinciblexray.andropi.nav.safety

import io.github.invinciblexray.andropi.core.model.RoverSize
import io.github.invinciblexray.andropi.mapping.MapCellState
import io.github.invinciblexray.andropi.nav.model.NavigationWorldModel
import kotlin.math.abs
import kotlin.math.ceil
import kotlin.math.cos
import kotlin.math.hypot
import kotlin.math.max
import kotlin.math.sin

/**
 * Whether the outline of the rover, a rectangle, has room for a motion among everything it remembers.
 * Beside a thing it may stand nearer than its corners reach when it turns on the spot (measured: 4 mm
 * were left), and the camera sees nothing behind it.
 */
object BodyRoom {
    /** The next step of a turn on the spot, with what it swings on after the command. */
    private const val TURN_AHEAD_DEG = 30
    private const val TURN_STEP_DEG = 5
    private const val BACK_STEP_M = 0.02f
    /** So far back there must be room before the rover moves backwards at all. */
    const val BACK_AHEAD_M = 0.06f
    /** Nearer than before by more than this counts as nearer. */
    private const val NEARER_M = 0.002f
    /** Room to the side when going exactly straight on: to what stands beside the rover, and to what is only supposed behind a thing. */
    const val BESIDE_M = 0.015f

    /** True when turning on the spot to the side of [w] brings a corner too near to a remembered thing. */
    fun turnTouches(w: Float, world: NavigationWorldModel, marginM: Float = RoverSize.PLACE_ERROR_M): Boolean {
        if (w == 0f) return false
        val near = near(world, marginM)
        if (near.isEmpty()) return false
        val yaw = Math.toRadians(world.pose.yawDeg.toDouble()).toFloat()
        val side = if (w > 0) 1 else -1
        return (TURN_STEP_DEG..TURN_AHEAD_DEG step TURN_STEP_DEG).any { deg ->
            comesNearer(near, world, world.pose.xM, world.pose.yM, yaw + side * Math.toRadians(deg.toDouble()).toFloat(), yaw, marginM)
        }
    }

    /**
     * True when driving on in this curve for [sec] brings a corner too near to a remembered thing. A corner reaches
     * further than half the width, which is all that is kept free beside a straight way.
     */
    fun curveTouches(v: Float, w: Float, world: NavigationWorldModel, sec: Float, steps: Int, marginM: Float = RoverSize.PLACE_ERROR_M): Boolean {
        val near = near(world, marginM + v * sec)
        if (near.isEmpty()) return false
        val yaw = Math.toRadians(world.pose.yawDeg.toDouble()).toFloat()
        return (1..steps).any { step ->
            val t = sec * step / steps
            val middle = yaw + w * t / 2
            comesNearer(near, world, world.pose.xM + v * t * cos(middle), world.pose.yM + v * t * sin(middle), yaw + w * t, yaw, marginM)
        }
    }

    /**
     * True when straight back, [BACK_AHEAD_M] far, everything under the rover was seen free, or it stood there itself
     * a moment ago, and it comes nearer to nothing it remembers. Unknown is not free.
     */
    fun isBackFree(world: NavigationWorldModel, marginM: Float = RoverSize.PLACE_ERROR_M): Boolean = isStraightFree(world, -1, marginM)

    /**
     * The same straight ahead. What is only supposed to stand behind a thing, never measured, may be passed at
     * [BESIDE_M]: with the full margin the rover stood for good beside a pillar, on floor it had seen free.
     */
    fun isAheadFree(world: NavigationWorldModel, marginM: Float = RoverSize.PLACE_ERROR_M): Boolean = isStraightFree(world, 1, marginM)

    private fun isStraightFree(world: NavigationWorldModel, way: Int, marginM: Float): Boolean {
        val yaw = Math.toRadians(world.pose.yawDeg.toDouble()).toFloat()
        val all = near(world, marginM + BACK_AHEAD_M)
        val guessed = if (way > 0) all.filter { it in world.spatialMap.hiddenPoints && it !in world.spatialMap.obstaclePoints } else emptyList()
        val near = all - guessed.toSet()
        val halfL = world.roverSize.lengthM / 2
        val halfW = world.roverSize.widthM / 2
        // Closer together than a cell of the map is wide, so that none is left out.
        val probes = ceil(world.roverSize.widthM / (world.spatialMap.resolutionM / 2)).toInt().coerceAtLeast(2)
        var gone = BACK_STEP_M
        while (gone <= BACK_AHEAD_M + 0.001f) {
            val x = world.pose.xM + way * gone * cos(yaw)
            val y = world.pose.yM + way * gone * sin(yaw)
            for (i in 0..probes) {
                val side = -halfW + 2 * halfW * i / probes
                if (!isFree(x + way * halfL * cos(yaw) - side * sin(yaw), y + way * halfL * sin(yaw) + side * cos(yaw), world)) return false
            }
            if (comesNearer(near, world, x, y, yaw, yaw, marginM) || comesNearer(guessed, world, x, y, yaw, yaw, BESIDE_M)) return false
            gone += BACK_STEP_M
        }
        return true
    }

    /** Feet of walls count for every motion: what stops a turn must not be driven at to make room for it. */
    private fun near(world: NavigationWorldModel, extraM: Float): List<Pair<Float, Float>> {
        val reach = hypot(world.roverSize.widthM, world.roverSize.lengthM) / 2 + extraM
        return (world.spatialMap.solidPoints + world.spatialMap.wallFeet + world.spatialMap.wallEnds).filter { (x, y) -> hypot(x - world.pose.xM, y - world.pose.yM) < reach }
    }

    /** What is too near already does not hold the rover fast: it only must not get nearer still. */
    private fun comesNearer(
        near: List<Pair<Float, Float>>, world: NavigationWorldModel, x: Float, y: Float, yaw: Float, yawNow: Float, marginM: Float,
    ): Boolean = near.any { (px, py) ->
        val now = gap(px, py, world.pose.xM, world.pose.yM, yawNow, world.roverSize)
        val then = gap(px, py, x, y, yaw, world.roverSize)
        // Under its middle nothing can stand, the rover is there itself. Nearer to the edge the size may be guessed.
        val isUnderIt = now < -RoverSize.PLACE_ERROR_M && hypot(px - world.pose.xM, py - world.pose.yM) < minOf(world.roverSize.widthM, world.roverSize.lengthM) / 2
        !isUnderIt && then < marginM && then < now - NEARER_M
    }

    /** From the outline of a rover at ([x], [y]) to a point; negative inside. */
    internal fun gap(px: Float, py: Float, x: Float, y: Float, yaw: Float, size: RoverSize): Float {
        val dx = px - x
        val dy = py - y
        val ahead = abs(dx * cos(yaw) + dy * sin(yaw)) - size.lengthM / 2
        val aside = abs(-dx * sin(yaw) + dy * cos(yaw)) - size.widthM / 2
        return if (ahead > 0 || aside > 0) hypot(max(ahead, 0f), max(aside, 0f)) else max(ahead, aside)
    }

    /** Next to one of the long sides, between front and back, with [BESIDE_M] of air: unequal motors drift. */
    internal fun isBeside(px: Float, py: Float, world: NavigationWorldModel): Boolean {
        val yaw = Math.toRadians(world.pose.yawDeg.toDouble()).toFloat()
        val dx = px - world.pose.xM
        val dy = py - world.pose.yM
        return abs(dx * cos(yaw) + dy * sin(yaw)) <= world.roverSize.lengthM / 2 && abs(-dx * sin(yaw) + dy * cos(yaw)) >= world.roverSize.widthM / 2 + BESIDE_M
    }

    /** Ahead of the front now, and after [goneM] straight on beside the rover, less than [keepM] from its middle line. */
    internal fun isPassedTooClose(px: Float, py: Float, world: NavigationWorldModel, goneM: Float, keepM: Float): Boolean {
        val yaw = Math.toRadians(world.pose.yawDeg.toDouble()).toFloat()
        val dx = px - world.pose.xM
        val dy = py - world.pose.yM
        val ahead = dx * cos(yaw) + dy * sin(yaw) - world.roverSize.lengthM / 2
        return ahead > 0f && ahead < goneM && abs(-dx * sin(yaw) + dy * cos(yaw)) < keepM
    }

    private fun isFree(x: Float, y: Float, world: NavigationWorldModel): Boolean {
        // A cell with something in it is a whole decimetre; that thing itself is kept clear of by its measured place.
        if (world.spatialMap.stood.any { p -> gap(x, y, p.xM, p.yM, Math.toRadians(p.yawDeg.toDouble()).toFloat(), world.roverSize) <= 0f }) return true
        val map = world.spatialMap
        val gx = Math.round(x / map.resolutionM) + map.gridWidth / 2
        val gy = Math.round(y / map.resolutionM) + map.gridHeight / 2
        return gx in 0 until map.gridWidth && gy in 0 until map.gridHeight && map.cells[gx][gy].state == MapCellState.FREE
    }
}
