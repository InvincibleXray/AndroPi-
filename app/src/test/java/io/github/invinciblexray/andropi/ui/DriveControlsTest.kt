package io.github.invinciblexray.andropi.ui

import io.github.invinciblexray.andropi.core.MirrorLevel
import io.github.invinciblexray.andropi.core.MirrorVerdict
import io.github.invinciblexray.andropi.ui.components.DrivePadOwner
import io.github.invinciblexray.andropi.ui.components.common.Tone
import io.github.invinciblexray.andropi.ui.screens.driveNotice
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Test

/** Rules of the hold-to-drive buttons and of the one warning shown below them. */
class DriveControlsTest {

    @Test
    fun onlyTheFirstFingerDrives() {
        val pad = DrivePadOwner()
        val first = Any()
        val second = Any()
        assertTrue(pad.claim(first))
        assertFalse(pad.claim(second))
        assertFalse("lifting the ignored finger must not stop the rover", pad.release(second))
        assertTrue(pad.owns(first))
        assertTrue("lifting the driving finger stops it", pad.release(first))
        assertTrue(pad.claim(second))
    }

    @Test
    fun stopEndsAPressThatIsStillHeld() {
        val pad = DrivePadOwner()
        val press = Any()
        pad.claim(press)
        pad.releaseAll()
        assertFalse(pad.owns(press))
        assertFalse(pad.release(press))
    }

    @Test
    fun notice_showsStopBeforeHeldBeforeCaution() {
        val caution = MirrorVerdict(MirrorLevel.CAUTION, listOf("Obstacle close"))
        val stop = MirrorVerdict(MirrorLevel.LOCAL_ESTOP, listOf("Tilt"))
        assertEquals("Emergency stop", driveNotice(stop, "held")!!.title)
        assertEquals("Rover is held", driveNotice(caution, "held")!!.title)
        assertEquals(Tone.WARN, driveNotice(caution, null)!!.tone)
        assertNull(driveNotice(MirrorVerdict.nominal(), null))
    }
}
