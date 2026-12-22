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
}
