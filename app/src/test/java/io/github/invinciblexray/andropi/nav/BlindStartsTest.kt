package io.github.invinciblexray.andropi.nav

import io.github.invinciblexray.andropi.localization.LocalPose
import io.github.invinciblexray.andropi.nav.control.BlindStarts
import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Test

class BlindStartsTest {
    private val here = LocalPose(xM = 1f, yawDeg = 175f)
    private val b = BlindStarts().apply { isUsedUp(here) }

    private fun start(pose: LocalPose = here) {
        b.note(pose, drivesForward = true, isAllowance = true, isMeasuredFree = false)
        b.note(pose, drivesForward = false, isAllowance = false, isMeasuredFree = false)
    }

    @Test
    fun startingAgainAndAgainWithoutMeasuring_closesTheDirectionUntilTheRoverMoved() {
        repeat(BlindStarts.MAX_STARTS) {
            assertFalse(b.isUsedUp(here))
            start()
        }
        assertTrue(b.isUsedUp(here))
        assertTrue("across 180 degrees", b.isUsedUp(here.copy(yawDeg = -177f)))
        assertFalse("another direction", b.isUsedUp(here.copy(yawDeg = 120f)))
        assertTrue("and back", b.isUsedUp(here))
        assertFalse("another place", b.isUsedUp(here.copy(xM = 1.2f)))
    }

    @Test
    fun aMeasuredFreeWay_givesTheAllowanceBack() {
        repeat(BlindStarts.MAX_STARTS) { start() }
        b.note(here, drivesForward = true, isAllowance = false, isMeasuredFree = true)
        assertFalse(b.isUsedUp(here))
    }

    @Test
    fun drivingOnIsOneStart() {
        repeat(10) { b.note(here, drivesForward = true, isAllowance = true, isMeasuredFree = false) }
        assertFalse(b.isUsedUp(here))
    }

    /** Recorded: both starts used up by the jerk of BO motors, 0.3 m of free floor to the goal, and it stood there for good. */
    @Test
    fun floorSeenAhead_givesAFewMoreStartsAfterAPause_butNotForEver() {
        var now = 10_000L
        fun go() {
            b.note(here, drivesForward = true, isAllowance = true, isMeasuredFree = false, nowMs = now)
            assertFalse("it goes on once started", b.isUsedUp(here, isFloorSeen = true, nowMs = now + 100))
            b.note(here, drivesForward = false, isAllowance = false, isMeasuredFree = false, nowMs = now + 200)
        }
        repeat(BlindStarts.MAX_STARTS) { go() }
        assertTrue("not at once", b.isUsedUp(here, isFloorSeen = true, nowMs = now + 1_000))
        repeat(BlindStarts.MORE_STARTS) {
            now += BlindStarts.PAUSE_MS
            assertTrue("unknown floor", b.isUsedUp(here, isFloorSeen = false, nowMs = now))
            assertFalse("start $it", b.isUsedUp(here, isFloorSeen = true, nowMs = now))
            go()
        }
        assertTrue(b.isUsedUp(here, isFloorSeen = true, nowMs = now + 60_000))
    }

    @Test
    fun turningBackIntoExhaustedHeadingWhileDriving_staysUsedUp() {
        val p0 = here.copy(yawDeg = 0f)
        val p25 = here.copy(yawDeg = 25f)
        var now = 10_000L
        repeat(BlindStarts.MAX_STARTS) {
            b.note(p0, drivesForward = true, isAllowance = true, isMeasuredFree = false, nowMs = now)
            b.note(p0, drivesForward = false, isAllowance = false, isMeasuredFree = false, nowMs = now + 100)
            now += 200
        }
        repeat(BlindStarts.MORE_STARTS) {
            now = now - 200 + BlindStarts.PAUSE_MS
            assertFalse(b.isUsedUp(p0, isFloorSeen = true, nowMs = now))
            b.note(p0, drivesForward = true, isAllowance = true, isMeasuredFree = false, nowMs = now)
            b.note(p0, drivesForward = false, isAllowance = false, isMeasuredFree = false, nowMs = now + 100)
            now += 200
        }
        assertTrue(b.isUsedUp(p0, isFloorSeen = true, nowMs = 30_000L))
        assertFalse(b.isUsedUp(p25, isFloorSeen = true, nowMs = 30_000L))
        b.note(p25, drivesForward = true, isAllowance = true, isMeasuredFree = false, nowMs = 30_000L)
        assertTrue("0 deg already used all starts", b.isUsedUp(p0, isFloorSeen = true, nowMs = 30_100L))
    }

    @Test
    fun floorLossMidDrive_closesImmediatelyAndRespectsExactPauseBoundary() {
        var now = 10_000L
        repeat(BlindStarts.MAX_STARTS) {
            b.note(here, drivesForward = true, isAllowance = true, isMeasuredFree = false, nowMs = now)
            b.note(here, drivesForward = false, isAllowance = false, isMeasuredFree = false, nowMs = now + 100L)
            now += 200L
        }
        val lastStartMs = 10_200L
        assertTrue(b.isUsedUp(here, isFloorSeen = true, nowMs = lastStartMs + BlindStarts.PAUSE_MS - 1L))
        val start3Ms = lastStartMs + BlindStarts.PAUSE_MS
        assertFalse(b.isUsedUp(here, isFloorSeen = true, nowMs = start3Ms))
        b.note(here, drivesForward = true, isAllowance = true, isMeasuredFree = false, nowMs = start3Ms)
        assertFalse(b.isUsedUp(here, isFloorSeen = true, nowMs = start3Ms + 100L))
        assertTrue("losing floor mid-drive must close immediately", b.isUsedUp(here, isFloorSeen = false, nowMs = start3Ms + 100L))
        b.note(here, drivesForward = false, isAllowance = false, isMeasuredFree = false, nowMs = start3Ms + 100L)
        assertTrue(b.isUsedUp(here, isFloorSeen = true, nowMs = start3Ms + BlindStarts.PAUSE_MS - 1L))
        assertFalse(b.isUsedUp(here, isFloorSeen = true, nowMs = start3Ms + BlindStarts.PAUSE_MS))
    }

    /** Nothing is noted while the rover is held still, for example by a blurred picture. */
    @Test
    fun aStartAfterBeingHeldStill_isAStartOfItsOwn() {
        repeat(BlindStarts.MAX_STARTS) {
            b.note(here, drivesForward = true, isAllowance = true, isMeasuredFree = false, nowMs = 10_000L + it * 1_000L)
        }
        assertTrue("used up, and the last tick driving is a second ago", b.isUsedUp(here, isFloorSeen = true, nowMs = 12_000L))
    }
}
