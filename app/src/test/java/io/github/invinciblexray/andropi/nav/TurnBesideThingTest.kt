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
import io.github.invinciblexray.andropi.nav.safety.BodyRoom
import io.github.invinciblexray.andropi.nav.state.NavigationState
import io.github.invinciblexray.andropi.nav.safety.NavigationSafetyGate
import io.github.invinciblexray.andropi.nav.transport.RoverCommandSender
import io.github.invinciblexray.andropi.vision.GeometryTrustLevel
import kotlinx.coroutines.runBlocking
import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Test
import kotlin.math.cos
import kotlin.math.sin

/** The whole navigator, with a rover that does what the gate lets through, beside a thing it has to turn away from. */
class TurnBesideThingTest {
    private val size = RoverSize(widthM = 0.16f, lengthM = 0.22f)

    private class Run(val state: NavigationState, val nearestM: Float, val backM: Float, val longestStandS: Float, val noRoomTicks: Int, val told: String)

    /** [thing] beside the start, the goal behind it. [goneAfterS]: from then on the map does not hold it any more. */
    private fun drive(thing: Pair<Float, Float>, goal: LocalGoal, freeBehind: Boolean, freeAhead: Boolean = true, goneAfterS: Float = 1e6f, seenBehind: Boolean = true): Run = runBlocking {
        val map = LocalSpatialMap()
        for (cell in map.cells.flatten()) if (freeBehind || cell.mapXM > -0.06f) { cell.state = MapCellState.FREE; cell.confidence = 0.9f }
        if (!freeAhead) for (cell in map.cells.flatten()) if (cell.mapXM in 0.15f..0.25f && kotlin.math.abs(cell.mapYM) < 0.15f) cell.state = MapCellState.UNCERTAIN
        if (!seenBehind) for (cell in map.cells.flatten()) if (cell.mapXM in -0.25f..-0.06f && kotlin.math.abs(cell.mapYM) < 0.15f) cell.state = MapCellState.UNCERTAIN
        map.obstaclePoints = listOf(thing)
        map.clearanceM = size.clearanceM
        val navigator = AutonomousNavigator(commandSender = RoverCommandSender(MockTransport().apply { open() }))
        val start = System.currentTimeMillis()
        var now = start
        var x = 0f; var y = 0f; var yaw = 0f
        fun world() = NavigationWorldModel(
            LocalPose(xM = x, yM = y, yawDeg = yaw, trackingState = TrackingQuality.TRACKING), map,
            geometryTrust = GeometryTrustLevel.TRUSTED, roverSize = size, timestampMs = now,
        )
        assertTrue(navigator.setGoal(goal, world(), now).isValid)
        var nearest = 1f; var back = 0f; var stand = 0; var longest = 0; var noRoom = 0
        for (i in 1..500) {
            now += 100
            if (i > goneAfterS * 10) map.obstaclePoints = emptyList()
            // Once it looks that way it sees the floor there.
            if (!seenBehind && cos(Math.toRadians(yaw.toDouble())) < -0.5) for (cell in map.cells.flatten()) if (cell.mapXM in -0.25f..-0.06f) { cell.state = MapCellState.FREE; cell.confidence = 0.9f }
            navigator.tick(world(), SafetyState.NOMINAL.copy(evaluatedAtMs = now, telemetryTimestampMs = now), true, now)
            if (navigator.activeGoal.value == null) break
            val c = navigator.lastSafetyVerdict.value!!.safeCommand
            if (navigator.stateMachine.snapshot.value.reason == NavigationSafetyGate.NO_ROOM_TO_TURN) noRoom++
            // On the spot it turns at 200 degrees a second whatever is asked.
            val spot = c.linearVelocityMps == 0f && c.angularVelocityRadS != 0f
            repeat(5) {
                yaw += if (spot) (if (c.angularVelocityRadS > 0) 4f else -4f) else Math.toDegrees(c.angularVelocityRadS * 0.02).toFloat()
                x += c.linearVelocityMps * 0.02f * cos(Math.toRadians(yaw.toDouble())).toFloat()
                y += c.linearVelocityMps * 0.02f * sin(Math.toRadians(yaw.toDouble())).toFloat()
                if (i <= goneAfterS * 10) nearest = minOf(nearest, BodyRoom.gap(thing.first, thing.second, x, y, Math.toRadians(yaw.toDouble()).toFloat(), size))
            }
            if (c.linearVelocityMps < 0f) {
                back -= c.linearVelocityMps * 0.1f
                val rearX = x - size.lengthM / 2 * cos(Math.toRadians(yaw.toDouble())).toFloat()
                assertTrue("back into the unknown, rear at $rearX", freeBehind || rearX >= -0.05f)
            }
            stand = if (c.linearVelocityMps == 0f && c.angularVelocityRadS == 0f) stand + 1 else 0
            longest = maxOf(longest, stand)
        }
        val s = navigator.stateMachine.snapshot.value
        Run(s.state, nearest, back, longest / 10f, noRoom, "${s.state} ${s.reason}, nearest $nearest m, back $back m, stood ${longest / 10f} s, no room $noRoom ticks, ${(now - start) / 1000f} s, at $x $y")
            .also { println("BESIDE: ${it.told}") }
    }

    @Test
    fun beside_a_thing_itGoesBackALittle_turnsWithRoom_andArrives() {
        val run = drive(thing = Pair(0.075f, 0.126f), goal = LocalGoal(-0.6f, 0.9f), freeBehind = true)
        assertEquals(run.told, NavigationState.GOAL_REACHED, run.state)
        assertTrue(run.told, run.nearestM >= 0.02f)
        assertTrue(run.told, run.backM > 0.02f)
    }

    /** It stood silently for ever once: every direction closed, and none opened again when the thing was gone. */
    @Test
    fun withoutRoom_andNothingKnownBehind_itSaysSo_andGoesOnWhenThereIsRoomAgain() {
        val run = drive(thing = Pair(0.075f, 0.126f), goal = LocalGoal(0.2f, 1.0f), freeBehind = false, freeAhead = false, goneAfterS = 6f)
        assertEquals(run.told, NavigationState.GOAL_REACHED, run.state)
        assertTrue(run.told, run.nearestM >= 0.02f)
        assertTrue(run.told, run.noRoomTicks > 0)
        assertTrue(run.told, run.longestStandS < 15f)
    }

    @Test
    fun nothingKnownBehind_butFreeAhead_itGoesOnALittle_andArrives() {
        val run = drive(thing = Pair(0.075f, 0.126f), goal = LocalGoal(0.2f, 1.0f), freeBehind = false)
        assertEquals(run.told, NavigationState.GOAL_REACHED, run.state)
        assertTrue(run.told, run.nearestM >= 0.02f)
        assertTrue(run.told, run.longestStandS < 5f)
    }

    /** Simulator, dead end: held on the right, nothing on the left, and it stood there until the end of the drive. Turning on
     * round the long way by a rule of its own was tried and took 28 s instead of 11. */
    @Test
    fun noRoomOnOneSide_norAheadNorBack_getsAwayAllTheSame() {
        val r = drive(Pair(0.075f, 0.126f), LocalGoal(-0.6f, 0.9f), freeBehind = true, freeAhead = false, seenBehind = false)
        assertEquals(r.told, NavigationState.GOAL_REACHED, r.state)
        assertTrue(r.told, r.nearestM > 0.01f && r.longestStandS < 5f && r.backM == 0f)
    }
}
