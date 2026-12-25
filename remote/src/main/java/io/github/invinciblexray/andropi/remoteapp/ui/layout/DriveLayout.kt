package io.github.invinciblexray.andropi.remoteapp.ui.layout

/**
 * Pure Kotlin layout planner for the drive screen and persistent E-STOP slot.
 * Contains zero Android or Compose dependencies so every breakpoint and safety
 * geometry rule can be unit-tested directly on the JVM.
 */

const val DRIVE_LANDSCAPE_MIN_WIDTH_DP = 560f
const val DRIVE_PICTURE_ASPECT_RATIO = 4f / 3f
const val DRIVE_MIN_PAD_KEY_SIZE_DP = 56f
const val DRIVE_MIN_PORTRAIT_ESTOP_HEIGHT_DP = 88f
const val DRIVE_MIN_LANDSCAPE_ESTOP_HEIGHT_DP = 76f
const val DRIVE_MIN_LANDSCAPE_ESTOP_WIDTH_DP = 160f
const val DRIVE_MIN_PICTURE_HEIGHT_PORTRAIT_DP = 150f
const val DRIVE_MIN_PICTURE_HEIGHT_LANDSCAPE_DP = 150f
const val DRIVE_LARGE_FONT_SCALE_THRESHOLD = 1.25f

private const val LANDSCAPE_MIN_RIGHT_COLUMN_DP = 220f

enum class DriveOrientation {
    PORTRAIT,
    LANDSCAPE,
}

enum class PicturePlacement {
    TOP,
    LEFT,
}

enum class PadPlacement {
    BELOW_MODE,
    RIGHT,
}

enum class EstopPlacement {
    BOTTOM_FULL,
    BOTTOM_LEFT,
}

enum class PadSlotContent {
    DRIVE_PAD,
    CLEAR_STOP,
    STATE_WORDS,
}

data class DriveLayoutInput(
    val viewportWidthDp: Float,
    val viewportHeightDp: Float,
    val fontScale: Float = 1.0f,
    val linkConnected: Boolean,
    val statusFresh: Boolean,
    val isStopped: Boolean,
    val estopPending: Boolean,
    val isAutonomous: Boolean,
)

data class DriveLayoutPlan(
    val orientation: DriveOrientation,
    val scrollRequired: Boolean,
    val picturePlacement: PicturePlacement,
    val padPlacement: PadPlacement,
    val estopPlacement: EstopPlacement,
    val padSlot: PadSlotContent,
    val outerPaddingHDp: Float,
    val bodyPaddingVDp: Float,
    val sectionGapDp: Float,
    val columnGapDp: Float,
    val headerHeightDp: Float,
    val estopWidthDp: Float,
    val estopHeightDp: Float,
    val estopTopGapDp: Float,
    val estopBottomGapDp: Float,
    val estopCompact: Boolean,
    val leftColumnWidthDp: Float,
    val rightColumnWidthDp: Float,
    val bodyHeightDp: Float,
    val pictureSlabWidthDp: Float,
    val pictureSlabHeightDp: Float,
    val pictureWidthDp: Float,
    val pictureHeightDp: Float,
    val pictureChromeHDp: Float,
    val pictureChromeVDp: Float,
    val pictureEdgeHeightDp: Float,
    val modeRowHeightDp: Float,
    val modeButtonMinHeightDp: Float,
    val modeButtonEdgeHeightDp: Float,
    val padSlotHeightDp: Float,
    val padSlabEdgeHeightDp: Float,
    val padPaddingHDp: Float,
    val padPaddingVDp: Float,
    val padChipRowHeightDp: Float,
    val padRowGapDp: Float,
    val padKeyFaceHeightDp: Float,
    val padKeyEdgeHeightDp: Float,
    val padKeyTotalHeightDp: Float,
    val padKeyMinWidthDp: Float,
    val forwardButtonTopDp: Float,
    val forwardButtonBottomDp: Float,
    val clearButtonTopDp: Float,
)

fun resolvePadSlot(input: DriveLayoutInput): PadSlotContent = when {
    input.estopPending -> PadSlotContent.CLEAR_STOP
    !input.linkConnected -> PadSlotContent.STATE_WORDS
    !input.statusFresh -> PadSlotContent.STATE_WORDS
    input.isStopped -> PadSlotContent.CLEAR_STOP
    input.isAutonomous -> PadSlotContent.STATE_WORDS
    else -> PadSlotContent.DRIVE_PAD
}

fun computeDriveLayout(input: DriveLayoutInput): DriveLayoutPlan {
    val safeW = input.viewportWidthDp.coerceAtLeast(240f)
    val safeH = input.viewportHeightDp.coerceAtLeast(240f)
    val largeFont = input.fontScale > DRIVE_LARGE_FONT_SCALE_THRESHOLD
    val isLandscape = safeW > safeH && safeW >= DRIVE_LANDSCAPE_MIN_WIDTH_DP
    val padSlot = resolvePadSlot(input)

    // Pad geometry keeps every key face >= 56 dp high (and total height >= 62 dp) and >= 56 dp wide.
    val padSlabEdge = 6f
    val padPadH = 10f
    val padPadV = 5f
    val padChipRowH = if (largeFont) 28f else 22f
    val padRowGap = 5f
    val padKeyEdge = 6f
    val padKeyFace = if (largeFont) 64f else DRIVE_MIN_PAD_KEY_SIZE_DP
    val padKeyTotal = padKeyFace + padKeyEdge
    val padSlotHeight = padPadV * 2f + padSlabEdge + padChipRowH + padRowGap +
        padKeyTotal * 3f + padRowGap * 2f

    // Vertical bounds inside the pad slab so the Start/Clear button never sits where Forward was.
    val forwardTop = padPadV + padChipRowH + padRowGap
    val forwardBottom = forwardTop + padKeyTotal
    val clearButtonTop = padSlotHeight - padSlabEdge - padPadV - padKeyTotal

    val modeButtonMinH = if (largeFont) 56f else 48f
    val modeButtonEdge = 4f
    val modeRowH = modeButtonMinH + modeButtonEdge

    return if (isLandscape) {
        val outerH = 12f
        val bodyPadV = 3f
        val sectionGap = 5f
        val columnGap = 10f
        val headerH = if (largeFont) 64f else 52f
        val estopH = DRIVE_MIN_LANDSCAPE_ESTOP_HEIGHT_DP
        val estopTopGap = 4f
        val estopBottomGap = 6f
        val estopSlotTotal = estopH + estopTopGap + estopBottomGap
        val bodyH = (safeH - headerH).coerceAtLeast(120f)

        val picPadH = 6f
        val picPadV = 6f
        val picEdge = 6f
        val picChromeH = picPadH * 2f
        val picChromeV = picPadV * 2f + picEdge

        val usableContentW = (safeW - outerH * 2f - columnGap).coerceAtLeast(360f)
        val maxLeftColW = (usableContentW - LANDSCAPE_MIN_RIGHT_COLUMN_DP)
            .coerceAtLeast(DRIVE_MIN_LANDSCAPE_ESTOP_WIDTH_DP)
        val availablePicInnerH = bodyH - bodyPadV - estopSlotTotal - picChromeV
        val picHFromHeight = availablePicInnerH.coerceAtLeast(DRIVE_MIN_PICTURE_HEIGHT_LANDSCAPE_DP)
        val picHFromMaxW = (maxLeftColW - picChromeH).coerceAtLeast(120f) / DRIVE_PICTURE_ASPECT_RATIO
        val picH = picHFromHeight.coerceAtMost(picHFromMaxW)
        val picW = picH * DRIVE_PICTURE_ASPECT_RATIO
        val picSlabW = picW + picChromeH
        val picSlabH = picH + picChromeV

        val leftColW = picSlabW
            .coerceAtLeast(DRIVE_MIN_LANDSCAPE_ESTOP_WIDTH_DP)
            .coerceAtMost(maxLeftColW)
        val rightColW = (usableContentW - leftColW).coerceAtLeast(LANDSCAPE_MIN_RIGHT_COLUMN_DP)
        val rightRequiredH = bodyPadV * 2f + modeRowH + sectionGap + padSlotHeight
        val scrollRequired = largeFont ||
            availablePicInnerH < DRIVE_MIN_PICTURE_HEIGHT_LANDSCAPE_DP ||
            bodyH < rightRequiredH

        DriveLayoutPlan(
            orientation = DriveOrientation.LANDSCAPE,
            scrollRequired = scrollRequired,
            picturePlacement = PicturePlacement.LEFT,
            padPlacement = PadPlacement.RIGHT,
            estopPlacement = EstopPlacement.BOTTOM_LEFT,
            padSlot = padSlot,
            outerPaddingHDp = outerH,
            bodyPaddingVDp = bodyPadV,
            sectionGapDp = sectionGap,
            columnGapDp = columnGap,
            headerHeightDp = headerH,
            estopWidthDp = leftColW,
            estopHeightDp = estopH,
            estopTopGapDp = estopTopGap,
            estopBottomGapDp = estopBottomGap,
            estopCompact = true,
            leftColumnWidthDp = leftColW,
            rightColumnWidthDp = rightColW,
            bodyHeightDp = bodyH,
            pictureSlabWidthDp = picSlabW,
            pictureSlabHeightDp = picSlabH,
            pictureWidthDp = picW,
            pictureHeightDp = picH,
            pictureChromeHDp = picChromeH,
            pictureChromeVDp = picChromeV,
            pictureEdgeHeightDp = picEdge,
            modeRowHeightDp = modeRowH,
            modeButtonMinHeightDp = modeButtonMinH,
            modeButtonEdgeHeightDp = modeButtonEdge,
            padSlotHeightDp = padSlotHeight,
            padSlabEdgeHeightDp = padSlabEdge,
            padPaddingHDp = padPadH,
            padPaddingVDp = padPadV,
            padChipRowHeightDp = padChipRowH,
            padRowGapDp = padRowGap,
            padKeyFaceHeightDp = padKeyFace,
            padKeyEdgeHeightDp = padKeyEdge,
            padKeyTotalHeightDp = padKeyTotal,
            padKeyMinWidthDp = DRIVE_MIN_PAD_KEY_SIZE_DP,
            forwardButtonTopDp = forwardTop,
            forwardButtonBottomDp = forwardBottom,
            clearButtonTopDp = clearButtonTop,
        )
    } else {
        val outerH = 12f
        val bodyPadV = 4f
        val sectionGap = 8f
        val headerH = if (largeFont) 72f else 56f
        val estopH = DRIVE_MIN_PORTRAIT_ESTOP_HEIGHT_DP
        val estopTopGap = 4f
        val estopBottomGap = 8f
        val estopSlotTotal = estopH + estopTopGap + estopBottomGap
        val contentW = (safeW - outerH * 2f).coerceAtLeast(200f)
        val bodyH = (safeH - headerH - estopSlotTotal).coerceAtLeast(120f)

        val picPadH = 8f
        val picPadV = 6f
        val picEdge = 6f
        val picChromeH = picPadH * 2f
        val picChromeV = picPadV * 2f + picEdge

        val maxPicW = (contentW - picChromeH).coerceAtLeast(120f)
        val maxPicHByW = maxPicW / DRIVE_PICTURE_ASPECT_RATIO
        val fixedBelowPic = bodyPadV * 2f + sectionGap * 2f + modeRowH + padSlotHeight
        val availablePicInnerH = bodyH - fixedBelowPic - picChromeV
        val fitsWithoutScroll = !largeFont && availablePicInnerH >= DRIVE_MIN_PICTURE_HEIGHT_PORTRAIT_DP

        val picH = if (fitsWithoutScroll) {
            availablePicInnerH.coerceAtMost(maxPicHByW)
        } else {
            maxPicHByW
        }
        val picW = picH * DRIVE_PICTURE_ASPECT_RATIO
        val picSlabW = picW + picChromeH
        val picSlabH = picH + picChromeV

        DriveLayoutPlan(
            orientation = DriveOrientation.PORTRAIT,
            scrollRequired = !fitsWithoutScroll,
            picturePlacement = PicturePlacement.TOP,
            padPlacement = PadPlacement.BELOW_MODE,
            estopPlacement = EstopPlacement.BOTTOM_FULL,
            padSlot = padSlot,
            outerPaddingHDp = outerH,
            bodyPaddingVDp = bodyPadV,
            sectionGapDp = sectionGap,
            columnGapDp = 0f,
            headerHeightDp = headerH,
            estopWidthDp = contentW,
            estopHeightDp = estopH,
            estopTopGapDp = estopTopGap,
            estopBottomGapDp = estopBottomGap,
            estopCompact = false,
            leftColumnWidthDp = contentW,
            rightColumnWidthDp = contentW,
            bodyHeightDp = bodyH,
            pictureSlabWidthDp = picSlabW,
            pictureSlabHeightDp = picSlabH,
            pictureWidthDp = picW,
            pictureHeightDp = picH,
            pictureChromeHDp = picChromeH,
            pictureChromeVDp = picChromeV,
            pictureEdgeHeightDp = picEdge,
            modeRowHeightDp = modeRowH,
            modeButtonMinHeightDp = modeButtonMinH,
            modeButtonEdgeHeightDp = modeButtonEdge,
            padSlotHeightDp = padSlotHeight,
            padSlabEdgeHeightDp = padSlabEdge,
            padPaddingHDp = padPadH,
            padPaddingVDp = padPadV,
            padChipRowHeightDp = padChipRowH,
            padRowGapDp = padRowGap,
            padKeyFaceHeightDp = padKeyFace,
            padKeyEdgeHeightDp = padKeyEdge,
            padKeyTotalHeightDp = padKeyTotal,
            padKeyMinWidthDp = DRIVE_MIN_PAD_KEY_SIZE_DP,
            forwardButtonTopDp = forwardTop,
            forwardButtonBottomDp = forwardBottom,
            clearButtonTopDp = clearButtonTop,
        )
    }
}
