package io.github.invinciblexray.andropi.remoteapp.ui.components

import androidx.compose.animation.core.animateFloatAsState
import androidx.compose.animation.core.snap
import androidx.compose.animation.core.tween
import androidx.compose.foundation.interaction.MutableInteractionSource
import androidx.compose.foundation.interaction.collectIsPressedAsState
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Box
import androidx.compose.foundation.layout.BoxScope
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.defaultMinSize
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.shape.RoundedCornerShape
import androidx.compose.material3.LocalContentColor
import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.Text
import androidx.compose.runtime.Composable
import androidx.compose.runtime.CompositionLocalProvider
import androidx.compose.runtime.getValue
import androidx.compose.runtime.remember
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.draw.clip
import androidx.compose.ui.draw.drawBehind
import androidx.compose.ui.geometry.CornerRadius
import androidx.compose.ui.geometry.Offset
import androidx.compose.ui.geometry.Size
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.graphics.graphicsLayer
import androidx.compose.ui.semantics.Role
import androidx.compose.ui.semantics.role
import androidx.compose.ui.semantics.semantics
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.text.style.TextOverflow
import androidx.compose.ui.unit.Dp
import androidx.compose.ui.unit.dp
import androidx.compose.foundation.clickable
import io.github.invinciblexray.andropi.remoteapp.ui.theme.RemoteRadii
import io.github.invinciblexray.andropi.remoteapp.ui.theme.RemoteThemeTokens
import io.github.invinciblexray.andropi.remoteapp.ui.theme.TabularNumberStyle

/**
 * Thick matte clay slab with a solid lower edge and soft warm drop shadow.
 */
@Composable
fun ClaySlab(
    modifier: Modifier = Modifier,
    cornerRadius: Dp = RemoteRadii.Slab,
    edgeHeight: Dp = 10.dp,
    containerColor: Color = RemoteThemeTokens.palette.slab,
    edgeColor: Color = RemoteThemeTokens.palette.slabEdge,
    shadowColor: Color = RemoteThemeTokens.palette.shadow,
    content: @Composable BoxScope.() -> Unit,
) {
    Box(
        modifier = modifier
            .drawBehind {
                val radiusPx = cornerRadius.toPx()
                val edgePx = edgeHeight.toPx()
                val faceHeight = (size.height - edgePx).coerceAtLeast(0f)
                val cr = CornerRadius(radiusPx, radiusPx)
                // Soft warm shadow beneath the solid edge.
                drawRoundRect(
                    color = shadowColor.copy(alpha = shadowColor.alpha * 0.45f),
                    topLeft = Offset(0f, edgePx + 7.dp.toPx()),
                    size = Size(size.width, faceHeight),
                    cornerRadius = cr,
                )
                drawRoundRect(
                    color = shadowColor.copy(alpha = shadowColor.alpha * 0.72f),
                    topLeft = Offset(0f, edgePx + 3.dp.toPx()),
                    size = Size(size.width, faceHeight),
                    cornerRadius = cr,
                )
                // Solid lower edge.
                drawRoundRect(
                    color = edgeColor,
                    topLeft = Offset(0f, edgePx),
                    size = Size(size.width, faceHeight),
                    cornerRadius = cr,
                )
                // Top slab face.
                drawRoundRect(
                    color = containerColor,
                    topLeft = Offset.Zero,
                    size = Size(size.width, faceHeight),
                    cornerRadius = cr,
                )
            }
            .padding(bottom = edgeHeight),
        content = content,
    )
}

/**
 * Non-red clay slab button (ink on white/slate, or inverted when [selected] is true).
 * Red is strictly reserved for E-STOP.
 */
@Composable
fun ClaySlabButton(
    onClick: () -> Unit,
    modifier: Modifier = Modifier,
    enabled: Boolean = true,
    selected: Boolean = false,
    cornerRadius: Dp = RemoteRadii.Chip,
    edgeHeight: Dp = 8.dp,
    minHeight: Dp = 52.dp,
    contentColorOverride: Color? = null,
    containerColorOverride: Color? = null,
    edgeColorOverride: Color? = null,
    content: @Composable BoxScope.() -> Unit,
) {
    val palette = RemoteThemeTokens.palette
    val reducedMotion = RemoteThemeTokens.reducedMotion
    val interactionSource = remember { MutableInteractionSource() }
    val pressed by interactionSource.collectIsPressedAsState()

    val pressFraction = animateFloatAsState(
        targetValue = if (pressed && enabled) 1f else 0f,
        animationSpec = if (reducedMotion) snap() else tween(durationMillis = 120),
        label = "clayButtonPress",
    )

    val faceColor = when {
        containerColorOverride != null -> containerColorOverride
        selected -> palette.ink
        else -> palette.slab
    }
    val edgeColor = when {
        edgeColorOverride != null -> edgeColorOverride
        selected && palette.isDark -> Color(0xFFB5C4E0)
        selected -> Color(0xFF2D313D)
        else -> palette.slabEdge
    }
    val contentColor = when {
        contentColorOverride != null -> contentColorOverride
        !enabled -> palette.mute
        selected -> palette.slab
        else -> palette.ink
    }
    val shadowColor = palette.shadow
    val sinkRange = (edgeHeight - 2.dp).coerceAtLeast(0.dp)

    Box(
        modifier = modifier
            .defaultMinSize(minWidth = 48.dp, minHeight = minHeight + edgeHeight)
            .semantics { role = Role.Button }
            .drawBehind {
                val p = pressFraction.value
                val radiusPx = cornerRadius.toPx()
                val baseEdgePx = edgeHeight.toPx()
                val sinkPx = sinkRange.toPx() * p
                val faceHeight = (size.height - baseEdgePx).coerceAtLeast(0f)
                val cr = CornerRadius(radiusPx, radiusPx)
                val currentEdgeBottom = baseEdgePx
                val faceTop = sinkPx

                if (enabled) {
                    val shadowAlpha = 0.55f * (1f - 0.55f * p)
                    drawRoundRect(
                        color = shadowColor.copy(alpha = shadowColor.alpha * shadowAlpha),
                        topLeft = Offset(0f, currentEdgeBottom + (4.dp.toPx() * (1f - p))),
                        size = Size(size.width, faceHeight),
                        cornerRadius = cr,
                    )
                }
                // Solid lower edge shrinking visually from edgeHeight to 2.dp as face sinks.
                drawRoundRect(
                    color = if (enabled) edgeColor else palette.slabEdge,
                    topLeft = Offset(0f, currentEdgeBottom),
                    size = Size(size.width, faceHeight),
                    cornerRadius = cr,
                )
                drawRoundRect(
                    color = if (enabled) faceColor else palette.inlay,
                    topLeft = Offset(0f, faceTop),
                    size = Size(size.width, faceHeight),
                    cornerRadius = cr,
                )
            }
            .clip(RoundedCornerShape(cornerRadius))
            .clickable(
                enabled = enabled,
                interactionSource = interactionSource,
                indication = null,
                onClick = onClick,
            )
            .graphicsLayer {
                translationY = sinkRange.toPx() * pressFraction.value
            }
            .padding(bottom = edgeHeight),
        contentAlignment = Alignment.Center,
    ) {
        CompositionLocalProvider(LocalContentColor provides contentColor) {
            Box(content = content)
        }
    }
}

enum class ChipTone {
    OK,
    WARN,
    DANGER,
    NEUTRAL,
    SELECTED,
}

@Composable
fun ClayChip(
    text: String,
    tone: ChipTone,
    modifier: Modifier = Modifier,
    compact: Boolean = false,
    tabular: Boolean = false,
    leading: (@Composable () -> Unit)? = null,
) {
    val palette = RemoteThemeTokens.palette
    val (bg, fg) = when (tone) {
        ChipTone.OK -> palette.okBg to palette.okFg
        ChipTone.WARN -> palette.warnBg to palette.warnFg
        ChipTone.DANGER -> palette.dangerBg to palette.dangerFg
        ChipTone.NEUTRAL -> palette.neutralBg to palette.neutralFg
        ChipTone.SELECTED -> palette.ink to palette.slab
    }
    val textStyle = if (tabular) {
        TabularNumberStyle.copy(
            fontSize = MaterialTheme.typography.labelSmall.fontSize,
            lineHeight = MaterialTheme.typography.labelSmall.lineHeight,
            fontWeight = FontWeight.Bold,
        )
    } else {
        MaterialTheme.typography.labelSmall.copy(fontWeight = FontWeight.Bold)
    }
    Row(
        modifier = modifier
            .clip(RoundedCornerShape(RemoteRadii.Pill))
            .drawBehind {
                drawRoundRect(
                    color = bg,
                    cornerRadius = CornerRadius(RemoteRadii.Pill.toPx(), RemoteRadii.Pill.toPx()),
                )
            }
            .padding(
                horizontal = if (compact) 8.dp else 12.dp,
                vertical = if (compact) 3.dp else 6.dp,
            ),
        verticalAlignment = Alignment.CenterVertically,
        horizontalArrangement = Arrangement.spacedBy(if (compact) 4.dp else 6.dp),
    ) {
        if (leading != null) {
            CompositionLocalProvider(LocalContentColor provides fg) {
                leading()
            }
        }
        Text(
            text = text,
            color = fg,
            style = textStyle,
            maxLines = 1,
            overflow = TextOverflow.Ellipsis,
        )
    }
}
