package io.github.invinciblexray.andropi.nav

import io.github.invinciblexray.andropi.core.PerceptionObjectType
import io.github.invinciblexray.andropi.localization.LocalPose
import io.github.invinciblexray.andropi.nav.model.WorldObject
import kotlin.math.hypot
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Test

class FollowMeTest {
    private val follow = FollowMe().apply { start() }

    private fun person(x: Float, y: Float, ms: Long, id: Int = 1, type: PerceptionObjectType = PerceptionObjectType.PERSON) =
        WorldObject(trackId = id, label = "person", objectType = type, confidence = 0.8f, timestampMs = ms, roverDistanceM = hypot(x, y), mapXM = x, mapYM = y)

    private fun goal(s: FollowMe.Step) = (s as FollowMe.Step.GoTo).goal

    @Test
    fun theGoalIsBehindThePerson_andStaysWhileThePersonHardlyMoves() {
        val g = goal(follow.step(listOf(person(3f, 0f, 0)), LocalPose(), 0))
        assertEquals(3f - FollowMe.GAP_M, g.targetX, 0.01f)
        assertEquals(FollowMe.Step.KeepGoal, follow.step(listOf(person(3.1f, 0.05f, 100)), LocalPose(), 100))
        assertEquals(3.6f - FollowMe.GAP_M, goal(follow.step(listOf(person(3.6f, 0f, 200)), LocalPose(), 200)).targetX, 0.01f)
    }

    @Test
    fun nearThePerson_itStands_andAStepIsNoReasonToStart() {
        assertTrue(follow.step(listOf(person(1.0f, 0f, 0)), LocalPose(), 0) is FollowMe.Step.Wait)
        assertTrue(follow.step(listOf(person(1.4f, 0f, 100)), LocalPose(), 100) is FollowMe.Step.Wait)
        assertTrue(follow.step(listOf(person(1.6f, 0f, 200)), LocalPose(), 200) is FollowMe.Step.GoTo)
    }

    @Test
    fun itStaysWithItsPerson() {
        follow.step(listOf(person(2f, 0f, 0, id = 7)), LocalPose(), 0)
        // Somebody else walks past nearer.
        val s = follow.step(listOf(person(1.3f, 1f, 100, id = 8), person(2.6f, 0f, 100, id = 7)), LocalPose(), 100)
        assertEquals(2.6f - FollowMe.GAP_M, goal(s).targetX, 0.01f)
        // Its track broke off; a new one starts where it was.
        val again = follow.step(listOf(person(3.1f, 0f, 200, id = 9)), LocalPose(), 200)
        assertEquals(3.1f - FollowMe.GAP_M, goal(again).targetX, 0.01f)
        // Another one far from there is somebody else.
        assertEquals(FollowMe.Step.KeepGoal, follow.step(listOf(person(1.0f, 2.5f, 300, id = 10)), LocalPose(), 300))
    }

    @Test
    fun outOfView_itGoesToTheLastPlace_thenGivesUp() {
        follow.step(listOf(person(3f, 0f, 0)), LocalPose(), 0)
        assertEquals(FollowMe.Step.KeepGoal, follow.step(emptyList(), LocalPose(), 1_000))
        assertEquals(FollowMe.Step.KeepGoal, follow.step(emptyList(), LocalPose(xM = 1f), 4_000))
        assertTrue(follow.step(emptyList(), LocalPose(xM = 1.9f), 5_000) is FollowMe.Step.Wait)
        assertTrue(follow.step(emptyList(), LocalPose(xM = 1.9f), 9_000) is FollowMe.Step.GaveUp)
        assertFalse(follow.isActive)
    }

    @Test
    fun oldPicturesAndOtherThings_areNobody() {
        assertTrue(follow.step(listOf(person(2f, 0f, 0)), LocalPose(), 5_000) is FollowMe.Step.Wait)
        assertTrue(follow.step(listOf(person(2f, 0f, 5_000, type = PerceptionObjectType.OBSTACLE)), LocalPose(), 5_000) is FollowMe.Step.Wait)
        assertTrue(follow.step(emptyList(), LocalPose(), 5_000 + FollowMe.NOBODY_MS + 1) is FollowMe.Step.GaveUp)
    }

    /** A person walks a square at 0.25 m/s, the rover drives straight to each goal at 0.3 m/s. */
    @Test
    fun followingAWalk_itNeverComesNearerThanTheGap_andKeepsUp() {
        var x = 0f
        var y = 0f
        var px = 1.5f
        var py = 0f
        var g: io.github.invinciblexray.andropi.nav.model.LocalGoal? = null
        for (k in 0 until 400) {
            val ms = k * 100L
            when (k / 80) { 0 -> px += 0.025f; 1 -> py += 0.025f; 2 -> px -= 0.025f; 3 -> py -= 0.025f }
            when (val s = follow.step(listOf(person(px, py, ms)), LocalPose(xM = x, yM = y), ms)) {
                is FollowMe.Step.GoTo -> g = s.goal
                is FollowMe.Step.Wait -> g = null
                else -> Unit
            }
            g?.let { t ->
                val d = hypot(t.targetX - x, t.targetY - y)
                if (d > 0.03f) { x += (t.targetX - x) / d * 0.03f; y += (t.targetY - y) / d * 0.03f }
            }
            val away = hypot(px - x, py - y)
            assertTrue("$away at $k", away in FollowMe.GAP_M - 0.35f..2.2f)
        }
    }
}
