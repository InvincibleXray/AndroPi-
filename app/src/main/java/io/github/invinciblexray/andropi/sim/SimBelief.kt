package io.github.invinciblexray.andropi.sim

import io.github.invinciblexray.andropi.localization.LocalPose
import io.github.invinciblexray.andropi.mapping.LocalSpatialMap
import io.github.invinciblexray.andropi.mapping.MapCellState
import io.github.invinciblexray.andropi.nav.model.LocalGoal
import io.github.invinciblexray.andropi.nav.planner.PlannedPath
import java.util.Locale

/**
 * What the app thinks (position, map, route), sent to the simulator so that it can draw it next to
 * the truth and measure the error. Report only: nothing in the app depends on it.
 */
object SimBelief {
    fun encode(
        run: Int,
        originTMs: Long,
        pose: LocalPose,
        map: LocalSpatialMap,
        goal: LocalGoal?,
        path: PlannedPath?,
        navState: String,
        navReason: String,
    ): String {
        val poseTMs = if (pose.timestampNs > 0L) pose.timestampNs / 1_000_000L else originTMs
        return buildString(4_096) {
            append("{\"type\":\"belief\",\"run\":").append(run)
            append(",\"t_ms\":").append(poseTMs).append(",\"origin_t_ms\":").append(originTMs)
            append(",\"x\":").append(num(pose.xM)).append(",\"y\":").append(num(pose.yM))
            append(",\"yaw_deg\":").append(num(pose.yawDeg))
            append(",\"tracking\":").append(text(pose.trackingState.name))
            append(",\"nav\":").append(text(navState)).append(",\"reason\":").append(text(navReason))
            append(",\"goal\":").append(if (goal == null) "null" else point(goal.targetX, goal.targetY))
            append(",\"path\":[")
            path?.waypoints.orEmpty().take(MAX_PATH_POINTS).joinTo(this, ",") { point(it.xM, it.yM) }
            append("],\"cell_m\":").append(num(map.resolutionM))
            append(",\"occ\":[").append(cells(map, MapCellState.OCCUPIED))
            append("],\"free\":[").append(cells(map, MapCellState.FREE)).append("]}")
        }
    }

    private fun cells(map: LocalSpatialMap, state: MapCellState): String =
        map.cells.asSequence().flatMap { it.asSequence() }.filter { it.state == state }.joinToString(",") { point(it.mapXM, it.mapYM) }

    private fun point(x: Float, y: Float) = "[${num(x)},${num(y)}]"

    private fun num(v: Float) = if (v.isFinite()) String.format(Locale.US, "%.3f", v) else "0"

    private fun text(s: String) =
        kotlinx.serialization.json.JsonPrimitive(s.take(MAX_TEXT)).toString()

    private const val MAX_TEXT = 120
    private const val MAX_PATH_POINTS = 200
}
