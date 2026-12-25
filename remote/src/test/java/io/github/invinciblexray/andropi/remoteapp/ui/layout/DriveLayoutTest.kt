package io.github.invinciblexray.andropi.remoteapp.ui.layout

import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Test

class DriveLayoutTest {
    private fun baseInput(
        widthDp: Float,
        heightDp: Float,
        fontScale: Float = 1.0f,
        linkConnected: Boolean = true,
        statusFresh: Boolean = true,
        isStopped: Boolean = false,
        estopPending: Boolean = false,
        isAutonomous: Boolean = false,
    ) = DriveLayoutInput(
        viewportWidthDp = widthDp,
        viewportHeightDp = heightDp,
        fontScale = fontScale,
        linkConnected = linkConnected,
        statusFresh = statusFresh,
        isStopped = isStopped,
        estopPending = estopPending,
        isAutonomous = isAutonomous,
    )

    @Test
    fun portrait1080x2340FitsWithoutScrollingAndKeepsFourByThree() {
        // 1080x2340 px at 440 dpi = 392.7 x 850.9 dp; subtract 40 dp status + 48 dp nav bar = 762.9 dp.
        val plan = computeDriveLayout(baseInput(widthDp = 392.7f, heightDp = 762.9f))

        assertEquals(DriveOrientation.PORTRAIT, plan.orientation)
        assertFalse("1080x2340 portrait manual must fit without scrolling", plan.scrollRequired)
        assertEquals(PicturePlacement.TOP, plan.picturePlacement)
        assertEquals(PadPlacement.BELOW_MODE, plan.padPlacement)
        assertEquals(EstopPlacement.BOTTOM_FULL, plan.estopPlacement)
        assertEquals(PadSlotContent.DRIVE_PAD, plan.padSlot)

        // Exact 4:3 picture and sensible minimum.
        assertEquals(4f / 3f, plan.pictureWidthDp / plan.pictureHeightDp, 0.01f)
        assertTrue(plan.pictureHeightDp >= DRIVE_MIN_PICTURE_HEIGHT_PORTRAIT_DP)

        // Every pad button >= 56 dp high and wide.
        assertTrue(plan.padKeyFaceHeightDp >= 56f)
        assertTrue(plan.padKeyTotalHeightDp >= 56f)
        assertTrue(plan.padKeyMinWidthDp >= 56f)

        // E-STOP meets the portrait minimum (>= 88 dp).
        assertTrue(plan.estopHeightDp >= 88f)
        assertFalse(plan.estopCompact)

        val totalUsed = plan.headerHeightDp +
            plan.bodyPaddingVDp * 2f +
            plan.pictureSlabHeightDp +
            plan.sectionGapDp +
            plan.modeRowHeightDp +
            plan.sectionGapDp +
            plan.padSlotHeightDp +
            plan.estopTopGapDp +
            plan.estopHeightDp +
            plan.estopBottomGapDp
        assertTrue("Expected $totalUsed <= 762.9", totalUsed <= 762.9f)
    }

    @Test
    fun portrait1080x2340TightCutoutStillFitsWithoutScrolling() {
        // Conservative tall cutout + 3-button nav bar leaving 748 dp usable height.
        val plan = computeDriveLayout(baseInput(widthDp = 392f, heightDp = 748f))

        assertFalse(plan.scrollRequired)
        assertEquals(4f / 3f, plan.pictureWidthDp / plan.pictureHeightDp, 0.01f)
        assertTrue(plan.pictureHeightDp >= DRIVE_MIN_PICTURE_HEIGHT_PORTRAIT_DP)
        assertTrue(plan.pictureSlabWidthDp <= 392f - plan.outerPaddingHDp * 2f + 0.01f)
    }

    @Test
    fun landscapeFitsWithoutScrollingWithSideBySidePicturePadAndSeparateEstop() {
        // 2340x1080 px at 440 dpi minus ~28 dp status and 48 dp side nav bar = 803 x 365 dp.
        val plan = computeDriveLayout(baseInput(widthDp = 803f, heightDp = 365f))

        assertEquals(DriveOrientation.LANDSCAPE, plan.orientation)
        assertFalse("Landscape manual must fit without scrolling", plan.scrollRequired)
        assertEquals(PicturePlacement.LEFT, plan.picturePlacement)
        assertEquals(PadPlacement.RIGHT, plan.padPlacement)
        assertEquals(EstopPlacement.BOTTOM_LEFT, plan.estopPlacement)
        assertEquals(PadSlotContent.DRIVE_PAD, plan.padSlot)

        // Full 4:3 picture on the left.
        assertEquals(4f / 3f, plan.pictureWidthDp / plan.pictureHeightDp, 0.01f)
        assertTrue(plan.pictureHeightDp >= DRIVE_MIN_PICTURE_HEIGHT_LANDSCAPE_DP)

        // E-STOP >= 72 dp high and >= 160 dp wide, strictly below picture and left of pad.
        assertTrue(plan.estopCompact)
        assertTrue(plan.estopHeightDp >= 72f)
        assertTrue(plan.estopWidthDp >= 160f)

        val leftUsed = plan.bodyPaddingVDp +
            plan.pictureSlabHeightDp +
            plan.estopTopGapDp +
            plan.estopHeightDp +
            plan.estopBottomGapDp
        assertTrue("Left column $leftUsed must fit body ${plan.bodyHeightDp}", leftUsed <= plan.bodyHeightDp)

        val rightUsed = plan.bodyPaddingVDp * 2f +
            plan.modeRowHeightDp +
            plan.sectionGapDp +
            plan.padSlotHeightDp
        assertTrue("Right column $rightUsed must fit body ${plan.bodyHeightDp}", rightUsed <= plan.bodyHeightDp)

        val totalWidthUsed = plan.outerPaddingHDp * 2f +
            plan.leftColumnWidthDp +
            plan.columnGapDp +
            plan.rightColumnWidthDp
        assertTrue("Width $totalWidthUsed must fit 803 dp", totalWidthUsed <= 803.01f)
        assertTrue(plan.padKeyFaceHeightDp >= 56f)
        assertTrue(plan.padKeyMinWidthDp >= 56f)
    }

    @Test
    fun landscapeTightCutoutStillFitsWithoutScrolling() {
        // 851 dp minus 48 dp nav bar and 36 dp cutout = 767 dp wide; 360 dp usable height.
        val plan = computeDriveLayout(baseInput(widthDp = 767f, heightDp = 360f))

        assertEquals(DriveOrientation.LANDSCAPE, plan.orientation)
        assertFalse(plan.scrollRequired)
        assertEquals(4f / 3f, plan.pictureWidthDp / plan.pictureHeightDp, 0.01f)
        assertTrue(plan.estopHeightDp >= 72f)
        assertTrue(plan.estopWidthDp >= 160f)
    }

    @Test
    fun smallScreen360x640AllowsScrollingAndKeepsEstopAndFourByThree() {
        // 360x640 dp minus ~36 dp status + 48 dp nav bar = 360 x 556 dp.
        val plan = computeDriveLayout(baseInput(widthDp = 360f, heightDp = 556f))

        assertEquals(DriveOrientation.PORTRAIT, plan.orientation)
        assertTrue("Small 360x640 screen should allow scrolling", plan.scrollRequired)
        assertEquals(4f / 3f, plan.pictureWidthDp / plan.pictureHeightDp, 0.01f)
        assertTrue(plan.pictureHeightDp >= DRIVE_MIN_PICTURE_HEIGHT_PORTRAIT_DP)
        assertTrue(plan.estopHeightDp >= 88f)
        assertTrue(plan.padKeyFaceHeightDp >= 56f)
        assertTrue(plan.padKeyMinWidthDp >= 56f)
    }

    @Test
    fun fontScale15AllowsScrollingInPortraitAndLandscapeAndGrowsControls() {
        val portrait = computeDriveLayout(baseInput(widthDp = 392.7f, heightDp = 762.9f, fontScale = 1.5f))
        val landscape = computeDriveLayout(baseInput(widthDp = 803f, heightDp = 365f, fontScale = 1.5f))

        assertTrue(portrait.scrollRequired)
        assertTrue(landscape.scrollRequired)
        assertTrue(portrait.padKeyFaceHeightDp >= 64f)
        assertTrue(landscape.padKeyFaceHeightDp >= 64f)
        assertTrue(portrait.headerHeightDp > 56f)
        assertTrue(landscape.headerHeightDp > 52f)
        assertTrue(portrait.estopHeightDp >= 88f)
        assertTrue(landscape.estopHeightDp >= 72f)
        assertTrue(landscape.estopWidthDp >= 160f)
    }

    @Test
    fun stoppedShowsClearStopStrictlyBelowForwardButtonZone() {
        val portrait = computeDriveLayout(baseInput(widthDp = 392.7f, heightDp = 762.9f, isStopped = true))
        val landscape = computeDriveLayout(baseInput(widthDp = 803f, heightDp = 365f, isStopped = true))
        val largeFont = computeDriveLayout(baseInput(widthDp = 392.7f, heightDp = 762.9f, fontScale = 1.5f, isStopped = true))

        for (plan in listOf(portrait, landscape, largeFont)) {
            assertEquals(PadSlotContent.CLEAR_STOP, plan.padSlot)
            assertTrue(
                "Clear button top ${plan.clearButtonTopDp} must be below Forward bottom ${plan.forwardButtonBottomDp}",
                plan.clearButtonTopDp >= plan.forwardButtonBottomDp + 16f,
            )
        }
        assertFalse(portrait.scrollRequired)
        assertFalse(landscape.scrollRequired)
    }

    @Test
    fun estopPendingShowsClearStopEvenBeforeFreshStoppedStatus() {
        val whileDisconnected = computeDriveLayout(
            baseInput(widthDp = 392.7f, heightDp = 762.9f, linkConnected = false, statusFresh = false, estopPending = true),
        )
        val whileAuto = computeDriveLayout(
            baseInput(widthDp = 392.7f, heightDp = 762.9f, isAutonomous = true, estopPending = true),
        )

        assertEquals(PadSlotContent.CLEAR_STOP, whileDisconnected.padSlot)
        assertEquals(PadSlotContent.CLEAR_STOP, whileAuto.padSlot)
    }

    @Test
    fun autonomousShowsStateWordsInPadSlot() {
        val portrait = computeDriveLayout(baseInput(widthDp = 392.7f, heightDp = 762.9f, isAutonomous = true))
        val landscape = computeDriveLayout(baseInput(widthDp = 803f, heightDp = 365f, isAutonomous = true))

        assertEquals(PadSlotContent.STATE_WORDS, portrait.padSlot)
        assertEquals(PadSlotContent.STATE_WORDS, landscape.padSlot)
        assertFalse(portrait.scrollRequired)
        assertFalse(landscape.scrollRequired)
    }

    @Test
    fun noLinkAndStaleStatusShowStateWordsInPadSlot() {
        val noLink = computeDriveLayout(baseInput(widthDp = 392.7f, heightDp = 762.9f, linkConnected = false))
        val stale = computeDriveLayout(baseInput(widthDp = 392.7f, heightDp = 762.9f, statusFresh = false))

        assertEquals(PadSlotContent.STATE_WORDS, noLink.padSlot)
        assertEquals(PadSlotContent.STATE_WORDS, stale.padSlot)
    }
}
