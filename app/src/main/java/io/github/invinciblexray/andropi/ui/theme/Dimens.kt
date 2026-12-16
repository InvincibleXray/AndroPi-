package io.github.invinciblexray.andropi.ui.theme

import androidx.compose.foundation.shape.RoundedCornerShape
import androidx.compose.ui.unit.dp

/** Spacing, radius and touch-target tokens. */
object Dimens {
    val SpaceXs = 4.dp
    val SpaceS = 8.dp
    val SpaceM = 12.dp
    val SpaceL = 16.dp
    val SpaceXl = 24.dp

    val RadiusS = 8.dp
    val RadiusM = 12.dp

    /** Minimum touch target (Material / WCAG). */
    val TouchMin = 48.dp
    /** Large drive buttons (D-pad). */
    val TouchLarge = 64.dp
}

object Shapes {
    val Small = RoundedCornerShape(Dimens.RadiusS)
    val Medium = RoundedCornerShape(Dimens.RadiusM)
}
