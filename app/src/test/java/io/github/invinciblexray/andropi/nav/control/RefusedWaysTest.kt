package io.github.invinciblexray.andropi.nav.control

import io.github.invinciblexray.andropi.core.model.MotionCommand
import io.github.invinciblexray.andropi.core.model.SafetyState
import io.github.invinciblexray.andropi.esp32.transport.MockTransport
import io.github.invinciblexray.andropi.localization.LocalPose
import io.github.invinciblexray.andropi.localization.TrackingQuality
import io.github.invinciblexray.andropi.mapping.LocalSpatialMap
import io.github.invinciblexray.andropi.mapping.MapCellState
import io.github.invinciblexray.andropi.nav.AutonomousNavigator
import io.github.invinciblexray.andropi.nav.model.LocalGoal
import io.github.invinciblexray.andropi.nav.model.NavigationWorldModel
import io.github.invinciblexray.andropi.nav.safety.NavigationSafetyGate
import io.github.invinciblexray.andropi.nav.transport.RoverCommandSender
import io.github.invinciblexray.andropi.vision.GeometryTrustLevel
import kotlinx.coroutines.runBlocking
import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Test
import kotlin.math.cos
import kotlin.math.hypot
import kotlin.math.sin

class RefusedWaysTest {
    private fun pose(x: Float = 0f, yawDeg: Float = 0f) = LocalPose(xM = x, yawDeg = yawDeg, trackingState = TrackingQuality.TRACKING)

    @Test
    fun aWayIsClosed_afterASecondOfRefusals_inThatDirectionOnly_forAWhile() {
        val ways = RefusedWays()
        for (t in 0L..900L step 100) ways.note(pose(), true, t)
        assertFalse(ways.isClosed(pose(), 950L))
        for (t in 1_000L..1_100L step 100) ways.note(pose(), true, t)
        assertTrue(ways.isClosed(pose(), 1_200L))
        assertFalse(ways.isClosed(pose(yawDeg = 30f), 1_200L))
        assertFalse("somewhere else", ways.isClosed(pose(x = 0.2f), 1_200L))

        for (t in 2_000L..3_100L step 100) ways.note(pose(x = 0.2f), true, t)
        assertTrue(ways.isClosed(pose(x = 0.2f), 3_200L))
        assertFalse("tried again later", ways.isClosed(pose(x = 0.2f), 3_200L + RefusedWays.CLOSED_MS))
        for (t in 20_000L..25_000L step 100) ways.note(pose(x = 0.2f), t % 500L != 0L, t)
        assertFalse("a refusal now and then is nothing", ways.isClosed(pose(x = 0.2f), 25_000L))
    }

    /** What happened in the corridor: a point in the map beside the straight way, and the rover stood there for ever. */
    @Test
    fun roverRefusedByTheGate_turnsInsteadOfStandingForEver() = runBlocking {
        val map = LocalSpatialMap().apply { for (gx in 10..58) for (gy in 10..50) updateCell(gx, gy, MapCellState.FREE, 0.9f, 1L) }
        val navigator = AutonomousNavigator(commandSender = RoverCommandSender(MockTransport().apply { open() }))
        var now = System.currentTimeMillis()
        var x = 0f
        var y = 0f
        var yaw = 0f
        fun world() = NavigationWorldModel(LocalPose(xM = x, yM = y, yawDeg = yaw, trackingState = TrackingQuality.TRACKING), map, geometryTrust = GeometryTrustLevel.TRUSTED, timestampMs = now)
        fun safe() = SafetyState.NOMINAL.copy(evaluatedAtMs = now, telemetryTimestampMs = now)
        assertTrue(navigator.setGoal(LocalGoal(1.5f, 0f), world(), now).isValid)
        var stand = 0
        var longestStand = 0
        var nearest = 1f
        var refusals = 0
        repeat(300) { i ->
            now += 100
            // Beside the rover: the way ahead stays free for the planner, only the gate looks at it.
            if (i == 20) map.hiddenPoints = listOf(Pair(x + 0.10f, y + 0.02f))
            navigator.tick(world(), safe(), true, now)
            val verdict = navigator.lastSafetyVerdict.value!!
            if (NavigationSafetyGate.TOO_CLOSE_BESIDE in verdict.reasons) refusals++
            val c: MotionCommand = verdict.safeCommand
            yaw += Math.toDegrees(c.angularVelocityRadS * 0.1).toFloat()
            x += c.linearVelocityMps * 0.1f * cos(Math.toRadians(yaw.toDouble())).toFloat()
            y += c.linearVelocityMps * 0.1f * sin(Math.toRadians(yaw.toDouble())).toFloat()
            map.hiddenPoints.firstOrNull()?.let { (px, py) -> nearest = minOf(nearest, hypot(x - px, y - py)) }
            stand = if (c.linearVelocityMps == 0f && c.angularVelocityRadS == 0f && navigator.activeGoal.value != null) stand + 1 else 0
            longestStand = maxOf(longestStand, stand)
        }
        val told = "stood for ${longestStand / 10f} s, refused $refusals times, nearest $nearest; now at $x $y, ${navigator.stateMachine.snapshot.value}"
        println("REFUSED: $told")
        assertTrue(told, refusals > 0)
        assertTrue(told, longestStand < 50)
        assertTrue(told, nearest > 0.09f)
    }
}
