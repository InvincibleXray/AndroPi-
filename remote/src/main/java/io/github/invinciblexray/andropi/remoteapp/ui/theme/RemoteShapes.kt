package io.github.invinciblexray.andropi.remoteapp.ui.theme

import androidx.compose.foundation.shape.RoundedCornerShape
import androidx.compose.material3.Shapes
import androidx.compose.ui.unit.dp

object RemoteRadii {
    val Slab = 32.dp
    val SlabLarge = 38.dp
    val Inlay = 22.dp
    val Chip = 20.dp
    val BigButton = 34.dp
    val PadButton = 28.dp
    val Input = 18.dp
    val Pill = 99.dp
}

val RemoteShapes: Shapes = Shapes(
    extraSmall = RoundedCornerShape(12.dp),
    small = RoundedCornerShape(RemoteRadii.Input),
    medium = RoundedCornerShape(RemoteRadii.Chip),
    large = RoundedCornerShape(RemoteRadii.Slab),
    extraLarge = RoundedCornerShape(RemoteRadii.SlabLarge),
)
