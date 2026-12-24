package io.github.invinciblexray.andropi.rust

import io.github.invinciblexray.andropi.core.model.MotionCommand
import io.github.invinciblexray.andropi.core.model.RoverSize
import io.github.invinciblexray.andropi.core.model.SafetyState
import io.github.invinciblexray.andropi.localization.LocalPose
import io.github.invinciblexray.andropi.localization.TrackingQuality
import io.github.invinciblexray.andropi.mapping.LocalSpatialMap
import io.github.invinciblexray.andropi.nav.control.BackingOff
import io.github.invinciblexray.andropi.nav.model.NavigationWorldModel
import io.github.invinciblexray.andropi.nav.safety.HoldStill
import io.github.invinciblexray.andropi.nav.safety.NavigationSafetyGate
import io.github.invinciblexray.andropi.vision.GeometryTrustLevel
import io.github.invinciblexray.andropi.vision.NativeVision
import org.junit.After
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Assume.assumeTrue
import org.junit.Test

/**
 * Turning, stopping and going back must be decided in Rust as in Kotlin. The comparisons need the library for this PC
 * (ROBOBRAIN_LIBRARY, see rust/README.md) and are skipped without it; the made-up answers need none.
 */
class NativeDecideTest {
    private val now = 1_700_000_000_000L

    @After
    fun noMadeUpAnswers() {
        NativeDecide.fake = null
        NativeGate.startAnew()
    }

    private fun library() = assumeTrue("no library: ${NativeVision.problem}", NativeVision.problem == null)

    @Test
    fun thousandsOfMadeUpMoments_areDecidedTheSame_alsoInTurns() {
        library()
        val r = NativeDecideCheck.run(rounds = 400)
        println(r.text)
        println(r.hits)
        assertTrue(r.text, r.isSame)
        // Each outcome must really have come up, or the comparison says nothing about it.
        val expected = BackingOff.Doing.values().map { "$it" } + listOf(
            "other way", "allowance used up", "more starts over seen floor", "way closed", "straight on", "steers", "EMPTY_PATH", "GOAL_REACHED", "FORWARD", "TURN_LEFT", "TURN_RIGHT",
            "ARC_LEFT", "ARC_RIGHT", "turns to the path", "open", "holds still", "holds still again", "losing sight", "place remembered",
            "turns for a step", "stands after a step", "learned a short step", "learned a longer step",
            "wall remembered", "wall goes on", "way ends by a guess", "the long way round", "looks further left", "looks further right", "looks all the way round",
            "saw a way", "looked everywhere", "looked from too many places", "no room for a look", "closed what it cannot see",
        )
        for (name in expected) assertTrue("$name: ${r.hits}", (r.hits[name] ?: 0) >= 20)
    }

    @Test
    fun theAppUsesIt_afterTheComparison() {
        library()
        val isUsed = NativeDecide.awaitComparison() && NativeDecide.isAvailable
        assertTrue(NativeDecide.report, isUsed)
    }

    @Test
    fun noAnswerOrOneOfNoUse_leavesItToKotlin_andForgetsNothing() {
        val useless = listOf<(Int, DoubleArray) -> DoubleArray?>(
            { _, _ -> null }, { _, _ -> throw UnsatisfiedLinkError("gone") }, { _, _ -> DoubleArray(500) { Double.NaN } }, { _, _ -> DoubleArray(18) { 99.0 } },
        )
        for ((name, work) in NativeDecideCheck.DRIVES) for (seed in 1L..5L) {
            val kotlin = NativeDecideCheck.drive(seed, work) { false }.all
            for ((i, answer) in useless.withIndex()) {
                // For others eighteen numbers may be a right count.
                if (i == 3 && name != "backing off") continue
                NativeDecide.fake = answer
                val refused = NativeDecide.refused
                assertEquals("$name, answer $i", kotlin, NativeDecideCheck.drive(seed, work) { true }.all)
                assertTrue("$name, answer $i was asked for", NativeDecide.refused > refused)
                NativeDecide.fake = null
            }
        }
    }

    @Test
    fun rightCountOfImpossibleNumbers_changesNothing() {
        // The first number may be one that can be; the rest cannot.
        for (first in listOf(0.0, 1.0, 99.0)) for (name in listOf("turning in steps", "looking around")) for (seed in 1L..5L) {
            val work = NativeDecideCheck.DRIVES.getValue(name)
            val kotlin = NativeDecideCheck.drive(seed, work) { false }.all
            NativeDecide.fake = { what, _ ->
                when (what) {
                    NativeDecide.TURN_STEP -> DoubleArray(58) { if (it == 0) first else 99.0 }
                    NativeDecide.LOOK_NEXT -> DoubleArray(40) { if (it == 0) first else 99.0 }
                    NativeDecide.LOOK_FACING_BLIND -> DoubleArray(40) { if (it == 0) first else 99.0 }
                    // Of so many changed spots there is not one.
                    NativeDecide.LOOK_AT_FEET -> doubleArrayOf(1.0 + first)
                    else -> null
                }
            }
            val refused = NativeDecide.refused
            assertEquals("$name, first $first", kotlin, NativeDecideCheck.drive(seed, work) { true }.all)
            assertTrue("$name: it is told that Rust was of no use", NativeDecide.refused > refused)
            NativeDecide.fake = null
        }
    }

    @Test
    fun questionsWithoutEnd_leaveTheLookToKotlin() {
        for (question in listOf(doubleArrayOf(3.0), doubleArrayOf(4.0, 30.0))) {
            val work = NativeDecideCheck.DRIVES.getValue("looking around")
            val kotlin = NativeDecideCheck.drive(3L, work) { false }.all
            NativeDecide.fake = { what, _ -> if (what == NativeDecide.LOOK_NEXT) question else null }
            assertEquals(kotlin, NativeDecideCheck.drive(3L, work) { true }.all)
            NativeDecide.fake = null
        }
    }

    @Test
    fun goingBackOverUnknownFloor_isStoppedByTheGate_whateverWasDecided() {
        // "Go back", at the start of it, with nothing to remember.
        NativeDecide.fake = { _, _ -> DoubleArray(19).also { it[0] = 2.0; it[1] = BackingOff.Doing.GOING_BACK.ordinal.toDouble() } }
        val world = NavigationWorldModel(
            LocalPose(trackingState = TrackingQuality.TRACKING), LocalSpatialMap(), geometryTrust = GeometryTrustLevel.TRUSTED,
            roverSize = RoverSize(0.16f, 0.22f), timestampMs = now,
        )
        val told = NativeDecide.using(rust = true) { BackingOff().check(MotionCommand(0f, 0.6f, source = "TURN_TO_PATH"), world, now) }
        assertEquals(-BackingOff.BACK_MPS, told.linearVelocityMps)
        val verdict = NavigationSafetyGate().vetCommand(told, world, SafetyState.NOMINAL, true, now)
        assertEquals(0f, verdict.safeCommand.linearVelocityMps)
        assertEquals(listOf(NavigationSafetyGate.NOT_FREE_BEHIND), verdict.reasons)
    }

    @Test
    fun troubleRightNow_isNeverTalkedAway() {
        // "Go on", although the picture is not clear.
        NativeDecide.fake = { _, _ -> DoubleArray(10) }
        val trouble = SafetyState(holdStill = true, reasons = listOf("too dark"))
        val hold = HoldStill()
        NativeDecide.using(rust = true) {
            assertTrue(hold.next(trouble, false, now, now).holdStill)
            assertEquals(0L, hold.lastsMs(now))
            val estop = SafetyState(isEmergencyStop = true)
            assertEquals(estop, hold.next(estop, false, now, now + 100))
        }
        // Just over, nothing new seen yet: Rust alone does not let it go.
        val refused = NativeDecide.refused
        assertTrue(NativeDecide.using(rust = true) { HoldStill().also { it.next(trouble, false, now, now) }.next(SafetyState.NOMINAL, true, now, now + 50) }.holdStill)
        assertTrue(NativeDecide.refused > refused)
        NativeDecide.fake = null
        assertFalse(NativeDecide.using(rust = false) { hold.next(SafetyState.NOMINAL, true, now, now + 200) }.holdStill)
    }
}
