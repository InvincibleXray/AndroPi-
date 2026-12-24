package io.github.invinciblexray.andropi.nav

import io.github.invinciblexray.andropi.core.model.RoverSize
import io.github.invinciblexray.andropi.localization.LocalPose
import io.github.invinciblexray.andropi.mapping.LocalSpatialMap
import io.github.invinciblexray.andropi.mapping.MapCellState
import io.github.invinciblexray.andropi.nav.control.SteerInSteps
import io.github.invinciblexray.andropi.nav.control.WayChooser
import io.github.invinciblexray.andropi.nav.planner.PlannedPath
import io.github.invinciblexray.andropi.nav.planner.Waypoint
import kotlin.math.abs
import kotlin.math.cos
import kotlin.math.sign
import kotlin.math.sin
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Test

class WayChooserTest {
    private val size = RoverSize(0.28f, 0.28f)
    private val chooser = WayChooser()

    private fun map(things: List<Pair<Float, Float>> = emptyList(), free: (Float, Float) -> Boolean = { _, _ -> true }) = LocalSpatialMap().also { m ->
        m.clearanceM = size.clearanceM
        for (column in m.cells) for (c in column) if (free(c.mapXM, c.mapYM)) { c.state = MapCellState.FREE; c.confidence = 0.9f }
        m.obstaclePoints = things
    }

    private fun path(vararg p: Pair<Float, Float>) = PlannedPath(p.map { Waypoint(it.first, it.second) }, 1f)
    private fun choose(p: PlannedPath, m: LocalSpatialMap, pose: LocalPose = LocalPose(), mayDrive: Boolean = true) =
        chooser.choose(p, pose, m, size.halfWidthM, mayDrive)
    private fun WayChooser.Choice.deg() = Math.toDegrees(headingRad.toDouble())

    @Test
    fun nothingInTheWay_itFollowsThePath() {
        val c = choose(path(0f to 0f, 1f to 0f), map())!!
        assertTrue(c.drive)
        assertEquals(0.0, c.deg(), 0.1)
        assertFalse("a sharp turn is made on the spot", choose(path(0f to 0f, 0f to 1f), map())!!.drive)
    }

    @Test
    fun aThingBesideTheWay_isPassedOnTheFreeSide() {
        val c = choose(path(0f to 0f, 1f to 0f), map(listOf(0.35f to -0.10f)))!!
        assertTrue(c.drive)
        assertTrue("to the left of it: ${c.deg()}", c.deg() in 10.0..50.0)
    }

    @Test
    fun aPlainWall_isKeptAwayFromLikeAnyThing() {
        val m = map().apply { wallFeet = listOf(0.35f to -0.10f) }
        assertTrue("to the left of it", choose(path(0f to 0f, 1f to 0f), m)!!.deg() in 10.0..50.0)
    }

    @Test
    fun wallsRememberedTooNear_leaveNoWay_soItGoesByWhatWasMeasured() {
        // A corridor whose sides were both remembered 10 cm too far in.
        val sides = (0..4).flatMap { listOf(it * 0.1f to 0.10f, it * 0.1f to -0.10f) }
        val m = map { x, _ -> x > -0.05f }.apply { wallFeet = sides }
        val c = choose(path(0f to 0f, 1f to 0f), m)
        assertTrue("$c", c != null && c.drive && abs(c.deg()) < 1.0)
    }

    /** The feet of a corridor whose sides were both remembered 10 cm too far in: with them there is no way. */
    private val tooNear = (0..4).flatMap { listOf(it * 0.1f to 0.10f, it * 0.1f to -0.10f) }

    @Test
    fun whenTheWallsLeaveNoWay_thatTryClosesNoDirection() {
        val m = map { x, _ -> x > -0.05f }.apply { wallFeet = tooNear }
        assertNull("it faces the way", choose(path(0f to 0f, 1f to 0.1f), m, mayDrive = false))
        assertFalse("nothing measured is in the way", chooser.isGoingAround(LocalPose()))
        assertTrue("it goes the way", choose(path(0f to 0f, 1f to 0.1f), m)!!.deg() in 0.0..10.0)
    }

    @Test
    fun whenTheWallsLeaveNoWay_itStillStaysWithTheSideItChose() {
        val m = map(listOf(0.33f to 0f)) { x, _ -> x > -0.05f }
        val first = choose(path(0f to 0f, 1f to 0f), m)!!
        m.wallFeet = tooNear
        val side = if (first.headingRad > 0) -1 else 1
        for (k in 1..4) {
            val again = choose(path(0f to 0f, 1f to side * 0.1f), m, LocalPose(yawDeg = side * 5f))!!
            assertEquals("tick $k", sign(first.headingRad), sign(again.headingRad))
        }
    }

    @Test
    fun itNeverChoosesAWayOverPlacesNotSeenFree() {
        val onlyAhead = map { _, y -> abs(y) < 0.12f }
        assertEquals(0.0, choose(path(0f to 0f, 1f to 0f), onlyAhead)!!.deg(), 10.0)
        onlyAhead.obstaclePoints = listOf(0.35f to 0f)
        assertNull("no way beside the thing was seen", WayChooser().choose(path(0f to 0f, 1f to 0f), LocalPose(), onlyAhead, size.halfWidthM, true)?.takeIf { it.drive })
    }

    @Test
    fun bothSidesEquallyGood_itStaysWithTheFirstChoice() {
        val m = map(listOf(0.33f to 0f))
        val first = choose(path(0f to 0f, 1f to 0f), m)!!
        for (k in 1..12) {
            // Heading and path jitter to the other side.
            val side = if (first.headingRad > 0) -1 else 1
            val again = choose(path(0f to 0f, 1f to side * 0.1f), m, LocalPose(yawDeg = side * (k % 4) * 5f))!!
            assertEquals("tick $k", sign(first.headingRad), sign(again.headingRad))
        }
    }

    @Test
    fun aFacedDirectionThatStaysClosed_isNotChosenAgainFromHere() {
        val m = map(listOf(0.33f to 0f))
        val p = path(0f to 0f, 1f to 0f)
        var yaw = 0f
        val faced = ArrayList<Float>()
        repeat(20) {
            val c = choose(p, m, LocalPose(yawDeg = yaw), mayDrive = false) ?: return@repeat
            assertFalse(c.drive)
            yaw = c.deg().toFloat()
            assertTrue("$yaw again after $faced", faced.none { abs(it - yaw) < 19f })
            faced.add(yaw)
        }
        assertTrue("$faced", faced.size in 3..18)
        assertNotNull("somewhere else it tries again", choose(p, m, LocalPose(xM = -0.2f, yawDeg = 40f), mayDrive = false))
    }

    @Test
    fun whileStillTurning_noDirectionIsClosed_andTheTurnGoesOn() {
        val m = map(listOf(0.33f to 0f))
        val p = path(0f to 0f, 1f to 0f)
        assertNull("nothing chosen yet: wait", chooser.choose(p, LocalPose(), m, size.halfWidthM, mayDrive = false, isSettled = false))
        assertFalse(chooser.isGoingAround(LocalPose()))
        val first = choose(p, m, mayDrive = false)!!
        assertTrue(chooser.isGoingAround(LocalPose()))
        val half = LocalPose(yawDeg = first.deg().toFloat() / 2)
        assertEquals(first, chooser.choose(p, half, m, size.halfWidthM, mayDrive = false, isSettled = false))
        assertNull(chooser.choose(p, LocalPose(yawDeg = first.deg().toFloat()), m, size.halfWidthM, mayDrive = false, isSettled = false))
        assertEquals("the way there is open: on along it, not back", first.deg(), choose(p, m, LocalPose(yawDeg = first.deg().toFloat()))!!.deg(), 25.0)
    }

    @Test
    fun creeping_theRoverReallyTurnsIntoTheChosenDirection() {
        // The firmware's rule: a wheel that moves at all gets at least 45 of 255.
        fun wheel(mps: Float) = if (abs(mps) < 0.002f) 0f else sign(mps) * maxOf(abs(mps), SteerInSteps.MIN_WHEEL_MPS)
        val steer = SteerInSteps()
        for (wantedDeg in listOf(10f, -25f, 45f)) {
            val wanted = Math.toRadians(wantedDeg.toDouble()).toFloat()
            val headings = ArrayDeque(List(3) { 0f }) // the measured heading is 0.2 s old
            var x = 0f
            var y = 0f
            var least = 0f
            var most = 0f
            for (k in 0 until 20) {
                val w = steer.turnRate(0.12f, wanted, headings.first(), 100_000L + (k - 2) * 100L)
                val left = wheel(0.12f - w * 0.1f)
                val right = wheel(0.12f + w * 0.1f)
                val h = headings.last() + (right - left) / 0.2f * 0.1f
                x += (left + right) / 2 * 0.1f * cos(h)
                y += (left + right) / 2 * 0.1f * sin(h)
                headings.addLast(h)
                headings.removeFirst()
                least = minOf(least, h)
                most = maxOf(most, h)
            }
            steer.reset()
            assertEquals("$wantedDeg", wanted, headings.last(), 0.125f)
            assertTrue("no swinging past it", most <= maxOf(wanted, 0f) + 0.09f && least >= minOf(wanted, 0f) - 0.09f)
            assertTrue("and gets on: $x $y", x > 0.18f)
        }
    }

    /** Recorded: 0.22 m/s and 2.21 rad/s. The sender refuses more than 2, and the rover stood for the rest of the drive. */
    @Test
    fun noCurveIsFasterThanTheRoverTakes_andItStaysTheSameCurve() {
        for (v in listOf(0.05f, 0.12f, 0.2f, 0.22f, 0.35f)) for (h in listOf(-1.5f, -0.4f, 0.4f, 1.5f)) {
            val w = SteerInSteps().turnRate(v, h, 0f, 1_000L)
            assertTrue("$v towards $h: $w", kotlin.math.abs(w) in 0.1f..SteerInSteps.MAX_TURN_RAD_S && w * h > 0)
        }
        val (v, w) = SteerInSteps.withinLimit(0.22f, -2.21f)
        assertEquals(-2f, w, 0f)
        assertEquals("same radius", 0.22f / 2.21f, v / 2f, 1e-4f)
        assertEquals(Pair(0.1f, 1.5f), SteerInSteps.withinLimit(0.1f, 1.5f))
    }
}
