package io.github.invinciblexray.andropi.nav.planner

import io.github.invinciblexray.andropi.localization.KnownPlaces
import io.github.invinciblexray.andropi.localization.LocalPose
import io.github.invinciblexray.andropi.localization.Place
import io.github.invinciblexray.andropi.nav.model.LocalGoal
import org.junit.Assert.assertNotSame
import org.junit.Assert.assertSame
import org.junit.Assert.assertTrue
import org.junit.Test
import java.util.concurrent.Executor
import kotlin.math.abs

class FarWayTest {
    private val places = KnownPlaces(
        object : KnownPlaces.Finder {
            override val isAvailable = true
            override fun view(picture: KnownPlaces.Picture, at: Place) = ByteArray(1)
            override fun match(known: ByteArray, picture: KnownPlaces.Picture, at: Place, searchM: Double, searchDeg: Double): KnownPlaces.Match? = null
            override fun spread(places: List<Place>, steps: List<KnownPlaces.Step>): Pair<List<Place>, List<Boolean>>? = null
        },
        Executor { it.run() },
    )
    private var nowMs = 1_000L

    private fun drive(vararg corners: Pair<Float, Float>) {
        for ((a, b) in corners.toList().zipWithNext()) for (i in 0..20) {
            nowMs += 300
            val pose = LocalPose(xM = a.first + (b.first - a.first) * i / 20, yM = a.second + (b.second - a.second) * i / 20)
            places.look(pose, nowMs) { KnownPlaces.Picture(ByteArray(1), 1, 1, 1.0, 1.0, 0.2, 0.0, 0.0, FloatArray(16)) }
        }
    }

    private val home = LocalGoal(0f, 0f)

    /** Round a wall: 3 m ahead, 3 m to the left, 3 m back. The start is then 3 m to the side, but behind the wall. */
    private fun roundTheWall() = drive(0f to 0f, 3f to 0f, 3f to 3f, 0f to 3f)

    @Test
    fun home_isReachedTheWayItCame() {
        roundTheWall()
        val far = FarWay()
        var x = 0f
        var y = 3f
        var target = far.towards(home, LocalPose(xM = x, yM = y), places, nowMs)
        assertTrue("first back along the way, not through the wall: ${target.targetX}, ${target.targetY}", target.targetX > 0.8f && target.targetY > 2.8f)
        var cameThroughFarEnd = false
        repeat(400) {
            nowMs += 100
            target = far.towards(home, LocalPose(xM = x, yM = y), places, nowMs)
            val d = target.distanceTo(x, y)
            if (d > 0.03f) {
                x += (target.targetX - x) / d * 0.03f
                y += (target.targetY - y) / d * 0.03f
            }
            if (x > 2.2f && abs(y - 1.5f) < 0.3f) cameThroughFarEnd = true
        }
        assertTrue("came by the far end", cameThroughFarEnd)
        assertTrue("home, at $x, $y", home.distanceTo(x, y) < 0.1f)
    }

    /** Simulator, big house: back to the start 2 m ahead it drove 18 m round the whole house, the way it came. */
    @Test
    fun aNearGoalAndALongWayRound_straightThereFirst_andRoundWhenThatGetsNoNearer() {
        drive(0f to 0f, 5f to 0f, 5f to 5f, 0f to 5f, 0f to 2f)
        val straight = FarWay()
        for (i in 0..40) {
            nowMs += 500
            assertSame("at $i", home, straight.towards(home, LocalPose(yM = 2f - i * 0.04f), places, nowMs))
        }
        val held = FarWay()
        var roundAfterMs: Long? = null
        val fromMs = nowMs
        repeat(300) {
            nowMs += 100
            if (held.towards(home, LocalPose(yM = 2f), places, nowMs) !== home && roundAfterMs == null) roundAfterMs = nowMs - fromMs
        }
        assertTrue("round after $roundAfterMs ms", roundAfterMs != null && roundAfterMs!! in 14_000L..20_000L)
    }

    @Test
    fun theTargetStaysTheSameObject_untilItIsNear() {
        roundTheWall()
        val far = FarWay()
        val first = far.towards(home, LocalPose(xM = 0f, yM = 3f), places, nowMs)
        assertSame(first, far.towards(home, LocalPose(xM = 0.3f, yM = 3f), places, nowMs + 100))
        assertNotSame(first, far.towards(home, LocalPose(xM = first.targetX - 0.2f, yM = 3f), places, nowMs + 200))
    }

    /** Recorded: the next place lay beside a door post, and the rover stood 25 s before "Goal blocked" with the goal metres away. */
    @Test
    fun aBlockedPlaceOnTheWay_isReplacedByAnother() {
        roundTheWall()
        val far = FarWay()
        val at = LocalPose(xM = 0f, yM = 3f)
        val seen = ArrayList<Float>()
        repeat(6) {
            val target = far.towards(home, at, places, nowMs)
            assertNotSame("still on the way", home, target)
            seen.add(target.targetX)
            far.blocked(target, nowMs)
        }
        assertTrue("each one elsewhere: $seen", seen.zipWithNext().all { (a, b) -> abs(a - b) > 0.2f })
        assertSame("then the goal itself for a while", home, far.towards(home, at, places, nowMs + 100))
        assertNotSame("and the way again", home, far.towards(home, at, places, nowMs + 5_000))
    }

    @Test
    fun aWayBlockedAgainAndAgain_isGivenUp_soThatALookAroundCanEnd() {
        roundTheWall()
        val far = FarWay()
        val at = LocalPose(xM = 0f, yM = 3f)
        var changes = 0
        var last: LocalGoal? = null
        repeat(1_200) {
            nowMs += 100
            val target = far.towards(home, at, places, nowMs)
            if (target !== last) changes++
            last = target
            if (target !== home) far.blocked(target, nowMs)
        }
        assertTrue("$changes changes in two minutes", changes <= 22)
        assertSame(home, last)
    }

    @Test
    fun onlyThePlaceItIsDrivingTo_canBeBlocked() {
        roundTheWall()
        val far = FarWay()
        val at = LocalPose(xM = 0f, yM = 3f)
        val target = far.towards(home, at, places, nowMs)
        far.blocked(home, nowMs)
        assertSame(target, far.towards(home, at, places, nowMs + 100))
    }

    @Test
    fun aGoalNobodyDroveTo_isLeftToThePlanner() {
        roundTheWall()
        val goal = LocalGoal(-3f, 3f)
        assertSame(goal, FarWay().towards(goal, LocalPose(xM = 0f, yM = 3f), places, nowMs))
    }

    @Test
    fun aNearGoal_orNoPlaces_changeNothing() {
        roundTheWall()
        val goal = LocalGoal(0.5f, 3f)
        assertSame(goal, FarWay().towards(goal, LocalPose(xM = 0f, yM = 3f), places, nowMs))
        assertSame(home, FarWay().towards(home, LocalPose(xM = 0f, yM = 3f), null, nowMs))
    }

    @Test
    fun aWayThatIsClosedNow_isGivenUp() {
        roundTheWall()
        val far = FarWay()
        val pose = LocalPose(xM = 0f, yM = 3f)
        assertNotSame(home, far.towards(home, pose, places, nowMs))
        var last = home
        repeat(300) { last = far.towards(home, pose, places, nowMs + it * 100L) }
        assertSame(home, last)
    }
}
