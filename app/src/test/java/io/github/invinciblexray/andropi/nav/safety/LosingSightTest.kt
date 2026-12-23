package io.github.invinciblexray.andropi.nav.safety

import io.github.invinciblexray.andropi.localization.LocalPose
import io.github.invinciblexray.andropi.mapping.LocalSpatialMap
import io.github.invinciblexray.andropi.nav.model.NavigationWorldModel
import io.github.invinciblexray.andropi.vision.RecommendedCorridor
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertSame
import org.junit.Assert.assertTrue
import org.junit.Test

class LosingSightTest {
    private val sight = LosingSight()
    private var t = 1_000L

    /** 15 pictures a second. */
    private fun see(score: Float, pictures: Int = 1) = repeat(pictures) { t += 66; sight.look(score, t) }
    private fun world() = NavigationWorldModel(LocalPose.ORIGIN, LocalSpatialMap(), isKnownThingAhead = true, isWayAheadUnmeasured = true)

    @Test
    fun drivingIntoThePlainBox_isNoticedBeforeNothingIsSeen() {
        // Measured in the simulator's room "pocket"; after the last value the camera sees nothing.
        for (v in listOf(.54f, .53f, .51f, .50f, .49f, .46f, .43f, .43f, .39f, .36f)) see(v, 5)
        assertFalse(sight.isLosing)
        for (v in listOf(.33f, .33f, .33f, .33f, .32f, .31f, .27f)) see(v, 5)
        assertTrue(sight.isLosing)
        val w = sight.applyTo(world(), droveForward = true, nowMs = t)
        assertEquals(RecommendedCorridor.NONE_AVAILABLE, w.recommendedCorridor)
        assertFalse(w.isKnownThingAhead || w.isWayAheadUnmeasured)
        assertEquals(3, w.spatialMap.earlierPoints.size)
        assertEquals(LosingSight.LOSING_SIGHT, w.wayClosedBy)

        // Turned away: free again, the place is remembered for a while only, and once.
        see(0.5f, 3)
        val after = sight.applyTo(world(), droveForward = false, nowMs = t)
        assertEquals(RecommendedCorridor.CENTER, after.recommendedCorridor)
        assertEquals(3, after.spatialMap.earlierPoints.size)
        assertEquals(0, sight.applyTo(world(), droveForward = false, nowMs = t + 200_000L).spatialMap.earlierPoints.size)
    }

    @Test
    fun theOrdinaryRooms_neverTrigger() {
        see(0.60f, 300)
        for (v in listOf(0.42f, 0.37f, 0.366f, 0.55f)) see(v, 30)
        assertFalse(sight.isLosing)
        val w = world()
        assertSame(w, sight.applyTo(w, droveForward = true, nowMs = t))
    }

    @Test
    fun aPlainPlace_isNormalWhenItWasAlwaysPlain_andOnePictureSaysNothing() {
        see(0.28f, 100)
        assertFalse("nothing to lose here", sight.isLosing)
        sight.reset()
        see(0.5f, 100)
        see(0.1f)
        see(0.5f)
        see(0.1f)
        assertFalse(sight.isLosing)
        repeat(5) { sight.look(0.1f, t) } // the same picture again
        assertFalse(sight.isLosing)
    }

    @Test
    fun lightsOff_closesTheWay_butTurningLeavesNoSpotsAround() {
        see(0.55f, 100)
        see(0.12f, 3)
        assertTrue(sight.isLosing)
        assertEquals(0, sight.applyTo(world(), droveForward = false, nowMs = t).spatialMap.earlierPoints.size)
        see(0.12f, 3_000)
        assertTrue("dark stays dark", sight.isLosing)
        assertEquals(0, sight.applyTo(world(), droveForward = true, nowMs = t).spatialMap.earlierPoints.size)
        see(0.5f, 2)
        assertFalse(sight.isLosing)
    }
}
