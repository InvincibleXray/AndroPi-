package io.github.invinciblexray.andropi.nav.safety

import io.github.invinciblexray.andropi.core.model.MotionCommand
import io.github.invinciblexray.andropi.core.model.RoverSize
import io.github.invinciblexray.andropi.core.model.SafetyState
import io.github.invinciblexray.andropi.localization.LocalPose
import io.github.invinciblexray.andropi.localization.TrackingQuality
import io.github.invinciblexray.andropi.mapping.LocalSpatialMap
import io.github.invinciblexray.andropi.mapping.MapCellState
import io.github.invinciblexray.andropi.nav.control.BackingOff
import io.github.invinciblexray.andropi.nav.model.NavigationWorldModel
import io.github.invinciblexray.andropi.vision.GeometryTrustLevel
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Test

class BodyRoomTest {
    private val now = System.currentTimeMillis()
    private val size = RoverSize(widthM = 0.16f, lengthM = 0.22f)

    private fun world(vararg things: Pair<Float, Float>, free: Boolean = true, x: Float = 0f, yawDeg: Float = 0f, atMs: Long = now) = NavigationWorldModel(
        LocalPose(xM = x, yawDeg = yawDeg, trackingState = TrackingQuality.TRACKING),
        LocalSpatialMap().apply {
            if (free) for (gx in 10..58) for (gy in 10..50) updateCell(gx, gy, MapCellState.FREE, 0.9f, 1L)
            obstaclePoints = things.toList()
        },
        geometryTrust = GeometryTrustLevel.TRUSTED, roverSize = size, timestampMs = atMs,
    )

    private fun vet(c: MotionCommand, w: NavigationWorldModel) =
        NavigationSafetyGate().vetCommand(c, w, SafetyState.NOMINAL.copy(evaluatedAtMs = now, telemetryTimestampMs = now), true, now)

    private fun auto(v: Float, w: Float) = MotionCommand(linearVelocityMps = v, angularVelocityRadS = w, source = "AUTONOMOUS_NAV")

    /** Where the box stood in the recorded drive that touched it. */
    private val beside = Pair(0.074f, 0.126f)

    @Test
    fun gap_isMeasuredFromTheRectangle() {
        assertEquals(0.04f, BodyRoom.gap(0f, 0.12f, 0f, 0f, 0f, size), 1e-4f)
        assertEquals(0.05f, BodyRoom.gap(0.14f, 0.12f, 0f, 0f, 0f, size), 1e-4f)
        assertTrue(BodyRoom.gap(0.05f, 0f, 0f, 0f, 0f, size) < 0f)
        assertEquals("turned by a quarter", 0.01f, BodyRoom.gap(0f, 0.12f, 0f, 0f, Math.PI.toFloat() / 2, size), 1e-4f)
    }

    @Test
    fun turningACornerIntoAThing_isRefused_turningAwayAndDrivingOnAreNot() {
        assertTrue(BodyRoom.turnTouches(0.6f, world(beside)))
        val into = vet(auto(0f, 0.6f), world(beside))
        assertEquals(0f, into.safeCommand.angularVelocityRadS)
        assertTrue(NavigationSafetyGate.NO_ROOM_TO_TURN in into.reasons)

        assertEquals(0.6f, vet(auto(0f, 0.6f), world()).safeCommand.angularVelocityRadS)
        assertEquals("nothing near", 0.6f, vet(auto(0f, 0.6f), world(Pair(0.3f, 0.2f))).safeCommand.angularVelocityRadS)
        assertEquals("ahead of the corner: turning away", -0.6f, vet(auto(0f, -0.6f), world(Pair(0.10f, 0.115f))).safeCommand.angularVelocityRadS)
        assertEquals("straight past it", 0.12f, vet(auto(0.12f, 0f), world(Pair(-0.05f, 0.12f))).safeCommand.linearVelocityMps)
    }

    /** Recorded beside a pillar: 5 mm less than the usual distance to the side, and the rover stood there for good. */
    @Test
    fun whatIsBesideItAlready_doesNotStopItGoingStraightOn_whatComesTowardsItDoes() {
        val wide = RoverSize(widthM = 0.23f, lengthM = 0.22f)
        fun speed(thing: Pair<Float, Float>, w: Float = 0f) = vet(auto(0.12f, w), world(thing).copy(roverSize = wide)).safeCommand.linearVelocityMps
        assertEquals("beside its front half", 0.12f, speed(Pair(0.08f, -0.14f)))
        assertEquals("only 1 cm of air: unequal motors would drift into it", 0f, speed(Pair(0.08f, -0.125f)))
        assertEquals("ahead of its front, as near to the side", 0f, speed(Pair(0.14f, -0.14f)))
        assertEquals("straight ahead", 0f, speed(Pair(0.15f, 0f)))
        assertEquals("not in a curve towards it", 0f, speed(Pair(0.08f, -0.14f), w = -0.5f))
        assertEquals("half under it: not known how it stands there", 0f, speed(Pair(0.10f, -0.08f)))
    }

    @Test
    fun whereItsBodyJustStood_itMayGoBackTo_butNotIntoAThingNorBesideThatPlace() {
        val from = LocalPose(xM = -0.10f, trackingState = TrackingQuality.TRACKING)
        fun back(vararg things: Pair<Float, Float>, stood: List<LocalPose> = listOf(from)) = world(*things, free = false).let { w ->
            w.spatialMap.stood = stood
            vet(auto(-0.12f, 0f), w).safeCommand.linearVelocityMps
        }
        assertEquals("came from there", -0.12f, back())
        assertEquals("never been there", 0f, back(stood = emptyList()))
        assertEquals("came from further to the side", 0f, back(stood = listOf(from.copy(yM = 0.05f))))
        assertEquals("something stands there now", 0f, back(Pair(-0.17f, 0f)))
    }

    /** The middle of the rover keeps half its width from the thing all the way; its corner does not. */
    @Test
    fun aCurveThatBringsOnlyACornerNear_isRefused_straightOnAndAwayAreNot() {
        val end = Pair(0.05f, 0.135f)
        val into = vet(auto(0.10f, 1.0f), world(end))
        assertEquals(0f, into.safeCommand.linearVelocityMps)
        assertTrue(NavigationSafetyGate.TOO_CLOSE_BESIDE in into.reasons)
        assertEquals("straight on", 0.10f, vet(auto(0.10f, 0f), world(end)).safeCommand.linearVelocityMps)
        assertEquals("nothing there", 0.10f, vet(auto(0.10f, 1.0f), world()).safeCommand.linearVelocityMps)
    }

    /** A curve that the gate stops must not go on as a turn on the spot beside the thing. */
    @Test
    fun aCurveThatIsStopped_doesNotBecomeATurnIntoTheThing() {
        val v = vet(auto(0.2f, 1.5f), world(beside))
        assertEquals(0f, v.safeCommand.linearVelocityMps)
        assertEquals(0f, v.safeCommand.angularVelocityRadS)
    }

    @Test
    fun backwards_onlyOverFloorSeenFree_andNotIntoAThing() {
        assertEquals(-0.12f, vet(auto(-0.12f, 0f), world()).safeCommand.linearVelocityMps)
        assertEquals("unknown", 0f, vet(auto(-0.12f, 0f), world(free = false)).safeCommand.linearVelocityMps)
        assertEquals("a thing behind", 0f, vet(auto(-0.12f, 0f), world(Pair(-0.17f, 0f))).safeCommand.linearVelocityMps)
        val manual = MotionCommand(linearVelocityMps = -0.2f, source = "OPERATOR_MANUAL")
        assertEquals("the operator sees more", -0.2f, vet(manual, world(free = false)).safeCommand.linearVelocityMps)
    }

    @Test
    fun goesBackUntilThereIsRoom_thenTurns() {
        val backing = BackingOff()
        var x = 0f
        var t = now
        var turned = false
        for (i in 0 until 40) {
            t += 100
            val c = backing.check(auto(0f, 0.6f), world(Pair(0.09f, 0.115f), x = x, atMs = t), t)
            if (c.angularVelocityRadS != 0f) { turned = true; break }
            assertTrue("only back", c.linearVelocityMps < 0f)
            x += c.linearVelocityMps * 0.1f
        }
        assertTrue("turned after going back ${-x} m", turned)
        assertTrue("went back ${-x} m", -x in 0.03f..BackingOff.MAX_BACK_M + 0.02f)
    }

    @Test
    fun neverToAndFroWithoutEnd_andNotBackIntoTheUnknown() {
        val blocked = BackingOff().check(auto(0f, 0.6f), world(beside, free = false), now)
        assertEquals(0f, blocked.linearVelocityMps)
        assertEquals(0f, blocked.angularVelocityRadS)

        val backing = BackingOff()
        var t = now
        var backTicks = 0
        // The camera sees no motion: wheels that slip, or a floor without a pattern.
        repeat(600) { t += 100; if (backing.check(auto(0f, 0.6f), world(beside, atMs = t), t).linearVelocityMps < 0f) backTicks++ }
        assertTrue("$backTicks ticks blind", backTicks in 3..9)
    }

    /** Seen in the simulator: a centimetre back the way ahead looked right again, and from there the turn: to and fro for seconds. */
    @Test
    fun onceItGoesBack_itDoesSoForAFewCentimetres() {
        val backing = BackingOff()
        var x = 0f
        var t = now
        fun step(wanted: MotionCommand): Float {
            t += 100
            return backing.check(wanted, world(beside, x = x, atMs = t), t).linearVelocityMps.also { x += it * 0.1f }
        }
        assertTrue(step(auto(0f, 0.6f)) < 0f)
        var back = 0
        while (step(auto(0.12f, 0f)) < 0f) back++
        assertTrue("went on back for $back ticks, to $x", back >= 2 && x in -0.08f..-0.025f)
        t += 100
        assertEquals("a stop is a stop", 0f, backing.check(MotionCommand.STOP, world(beside, x = x, atMs = t), t).linearVelocityMps)
    }

    /** Along a wall no place is better than the one before. */
    @Test
    fun alongAWall_notFurtherBackThanTheLimit_inAll() {
        val wall = (-20..20).map { Pair(it * 0.05f, 0.115f) }.toTypedArray()
        val backing = BackingOff()
        var x = 0f
        var t = now
        var backM = 0f
        var onM = 0f
        repeat(600) { i ->
            t += 100
            // Now and then a picture is missing and it wants to stand.
            val c = backing.check(if (i % 15 == 7) MotionCommand.STOP else auto(0f, 0.6f), world(*wall, x = x, atMs = t), t)
            x += c.linearVelocityMps * 0.1f
            if (c.linearVelocityMps < 0f) backM -= c.linearVelocityMps * 0.1f else onM += c.linearVelocityMps * 0.1f
        }
        assertTrue("went back $backM m", backM in 0.03f..BackingOff.MAX_BACK_M + 0.02f)
        assertTrue("then on $onM m, once", onM in 0.03f..BackingOff.MAX_ON_M + 0.02f)
    }

    /** Recorded: beside points that were not there, nothing known behind, half a metre free ahead. It stood for ever. */
    @Test
    fun noRoomBehind_goesOnAhead_untilItCanTurn_butNotIntoTheUnknownOrAThing() {
        fun w(x: Float, t: Long, vararg more: Pair<Float, Float>, unknownFromM: Float = 9f) = world(beside, *more, x = x, atMs = t).apply {
            for (cell in spatialMap.cells.flatten()) if (cell.mapXM < -0.08f || cell.mapXM > unknownFromM) cell.state = MapCellState.UNCERTAIN
        }
        val backing = BackingOff()
        var x = 0f
        var t = now
        var turned = false
        for (i in 0 until 60) {
            t += 100
            val c = backing.check(auto(0f, 0.6f), w(x, t), t)
            if (c.angularVelocityRadS != 0f) { turned = true; break }
            assertTrue("only ahead", c.linearVelocityMps > 0f)
            assertEquals(BackingOff.Doing.GOING_ON, backing.doing)
            x += c.linearVelocityMps * 0.1f
        }
        assertTrue("turned after $x m", turned && x in 0.05f..BackingOff.MAX_ON_M + 0.02f)

        assertEquals("unknown ahead", 0f, BackingOff().check(auto(0f, 0.6f), w(0f, now, unknownFromM = 0.12f), now).linearVelocityMps)
        assertEquals("a thing ahead", 0f, BackingOff().check(auto(0f, 0.6f), w(0f, now, Pair(0.17f, 0f)), now).linearVelocityMps)
    }

    /** Simulator, pillars: the gate held it for two seconds, and then it stood for good though the way was free again. */
    @Test
    fun whileTheGateHoldsIt_theTimeForGoingOnDoesNotRunOut_andAnotherWayIsLookedFor() {
        fun w(x: Float, t: Long) = world(beside, x = x, atMs = t).apply {
            for (cell in spatialMap.cells.flatten()) if (cell.mapXM < -0.08f) cell.state = MapCellState.UNCERTAIN
        }
        val backing = BackingOff()
        var t = now
        var others = 0
        repeat(60) {
            t += 100
            assertTrue("tick $it", backing.check(auto(0f, 0.6f), w(0f, t), t).linearVelocityMps > 0f)
            if (backing.held(t)) others++
        }
        assertTrue("other ways looked for: $others", others in 4..6)
        // Driven without moving, it still ends.
        repeat(40) { t += 100; backing.check(auto(0f, 0.6f), w(0f, t), t); backing.notHeld() }
        assertEquals(BackingOff.Doing.NO_ROOM, backing.doing)
    }

    /** What was driven by the usual commands since does not count: at the next tight place it may go on again. */
    @Test
    fun afterDrivingOn_theNextTightPlaceHasItsOwnLimit_butRollingOnGivesNoNewOne() {
        fun w(x: Float, t: Long) = world(Pair(x + beside.first, beside.second), x = x, atMs = t).apply {
            for (cell in spatialMap.cells.flatten()) if (cell.mapXM < x - 0.08f) cell.state = MapCellState.UNCERTAIN
        }
        for ((drivenM, mayGoOn) in listOf(0.05f to false, 0.15f to true)) {
            val backing = BackingOff()
            var x = 0f
            var t = now
            // The same thing beside it all along: goes on until the limit.
            while (t < now + 6_000) { t += 100; x += backing.check(auto(0f, 0.6f), w(x, t), t).linearVelocityMps * 0.1f }
            assertTrue("went on $x m", x in 0.2f..BackingOff.MAX_ON_M + 0.02f)
            val from = x
            while (x < from + drivenM) { t += 100; x += backing.check(auto(0.1f, 0f), w(x, t), t).linearVelocityMps * 0.1f }
            t += 1_000
            assertEquals("driven $drivenM m", mayGoOn, backing.check(auto(0f, 0.6f), w(x, t), t).linearVelocityMps > 0f)
        }
    }

    /** The foot of a slanted wall ahead of the corner stops the turn. It must not send the rover on towards that wall, or back into one. */
    @Test
    fun theFootOfAWall_stopsTheTurn_andIsNotDrivenAt() {
        fun w(foot: Pair<Float, Float>, unknownBehind: Boolean) = world().apply {
            spatialMap.wallFeet = listOf(foot)
            if (unknownBehind) for (cell in spatialMap.cells.flatten()) if (cell.mapXM < -0.08f) cell.state = MapCellState.UNCERTAIN
        }
        val ahead = w(Pair(0.13f, 0.07f), unknownBehind = true)
        assertTrue(BodyRoom.turnTouches(-0.6f, ahead))
        val c = BackingOff().check(auto(0f, -0.6f), ahead, now)
        assertEquals("towards the wall", 0f, c.linearVelocityMps)
        assertEquals(0f, c.angularVelocityRadS)
        assertTrue("nothing behind", BodyRoom.isBackFree(world()))
        assertTrue("a wall behind", !BodyRoom.isBackFree(w(Pair(-0.15f, 0f), unknownBehind = false)))
    }

    @Test
    fun standsFirst_whenItWasTurningAMomentAgo() {
        val backing = BackingOff()
        backing.check(auto(0f, 0.6f), world(), now)
        assertEquals(0f, backing.check(auto(0f, 0.6f), world(beside, atMs = now + 100), now + 100).linearVelocityMps)
        assertEquals(BackingOff.Doing.SETTLING, backing.doing)
        assertTrue(backing.check(auto(0f, 0.6f), world(beside, atMs = now + 500), now + 500).linearVelocityMps < 0f)
    }

    /** A cell nobody has seen, between two that are free. */
    @Test
    fun oneUnknownCellBehind_isEnoughToStay() {
        for (left in listOf(-0.1f, 0f, 0.1f)) {
            val w = world().copy(roverSize = RoverSize())
            assertTrue(BodyRoom.isBackFree(w))
            for (cell in w.spatialMap.cells.flatten()) {
                if (kotlin.math.abs(cell.mapYM - left) < 0.01f && cell.mapXM < -0.2f) cell.state = MapCellState.UNCERTAIN
            }
            assertFalse("unknown at $left", BodyRoom.isBackFree(w))
        }
    }

    /** A point where the rover itself stands is an error of the map: it must not hold the rover for ever. */
    @Test
    fun aPointInsideTheOutline_doesNotForbidTurning_oneAtItsEdgeDoes() {
        assertFalse(BodyRoom.turnTouches(0.6f, world(Pair(0.045f, 0.02f))))
        assertTrue("a centimetre of error", BodyRoom.turnTouches(0.6f, world(Pair(0.10f, 0f))))
    }

    @Test
    fun otherCommandsPassUnchanged() {
        val backing = BackingOff()
        for (c in listOf(auto(0.2f, 0.5f), auto(0f, 0f), MotionCommand.STOP)) assertEquals(c, backing.check(c, world(beside), now))
        assertFalse(backing.doing == BackingOff.Doing.GOING_BACK)
    }

    /** Recorded past a pillar: 1.8 cm beside a place only supposed behind it, no room to turn, and the rover stood there for good. */
    @Test
    fun whatIsOnlySupposed_mayBePassedNearer_butOnlyStraightOn_andNeverAtOnce() {
        val wide = RoverSize(widthM = 0.23f, lengthM = 0.22f)
        fun guess(left: Float, ahead: Float = 0.12f) = world().copy(roverSize = wide).also { it.spatialMap.hiddenPoints = listOf(Pair(ahead, left)) }
        fun speed(w: NavigationWorldModel, turn: Float = 0f) = vet(auto(0.12f, turn), w).safeCommand.linearVelocityMps
        assertTrue(BodyRoom.isAheadFree(guess(-0.133f)))
        assertEquals("straight past it", 0.12f, speed(guess(-0.133f)))
        assertEquals("not in a curve towards it", 0f, speed(guess(-0.133f), turn = -0.5f))
        assertFalse("1 cm is too little for a guess too", BodyRoom.isAheadFree(guess(-0.125f)))
        assertEquals(0f, speed(guess(-0.125f)))
        assertEquals("straight ahead", 0f, speed(guess(0f, ahead = 0.15f)))
        val measured = world(Pair(0.12f, -0.133f)).copy(roverSize = wide)
        assertFalse("measured things keep their 3 cm", BodyRoom.isAheadFree(measured))
        assertEquals(0f, speed(measured))
    }
}
