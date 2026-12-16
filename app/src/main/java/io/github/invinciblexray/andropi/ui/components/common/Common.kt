package io.github.invinciblexray.andropi.ui.components.common

import androidx.compose.foundation.BorderStroke
import androidx.compose.foundation.background
import androidx.compose.foundation.border
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Box
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.ColumnScope
import androidx.compose.foundation.layout.PaddingValues
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.RowScope
import androidx.compose.foundation.layout.defaultMinSize
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.height
import androidx.compose.foundation.layout.heightIn
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.layout.size
import androidx.compose.foundation.selection.selectable
import androidx.compose.foundation.selection.selectableGroup
import androidx.compose.foundation.shape.CircleShape
import androidx.compose.material.icons.Icons
import androidx.compose.material.icons.filled.CheckCircle
import androidx.compose.material.icons.filled.Error
import androidx.compose.material.icons.filled.Info
import androidx.compose.material.icons.filled.RadioButtonUnchecked
import androidx.compose.material.icons.filled.Warning
import androidx.compose.material3.Button
import androidx.compose.material3.ButtonDefaults
import androidx.compose.material3.Icon
import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.OutlinedButton
import androidx.compose.material3.OutlinedTextFieldDefaults
import androidx.compose.material3.Switch
import androidx.compose.material3.SwitchDefaults
import androidx.compose.material3.Text
import androidx.compose.runtime.Composable
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.draw.clip
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.graphics.vector.ImageVector
import androidx.compose.ui.semantics.Role
import androidx.compose.ui.semantics.contentDescription
import androidx.compose.ui.semantics.semantics
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.text.style.TextOverflow
import androidx.compose.ui.unit.dp
import io.github.invinciblexray.andropi.ui.theme.AppDanger
import io.github.invinciblexray.andropi.ui.theme.AppDangerContainer
import io.github.invinciblexray.andropi.ui.theme.AppOnDanger
import io.github.invinciblexray.andropi.ui.theme.AppOnPrimary
import io.github.invinciblexray.andropi.ui.theme.AppOutline
import io.github.invinciblexray.andropi.ui.theme.AppPrimary
import io.github.invinciblexray.andropi.ui.theme.AppSuccess
import io.github.invinciblexray.andropi.ui.theme.AppSurface
import io.github.invinciblexray.andropi.ui.theme.AppSurfaceHigh
import io.github.invinciblexray.andropi.ui.theme.AppType
import io.github.invinciblexray.andropi.ui.theme.AppWarning
import io.github.invinciblexray.andropi.ui.theme.Dimens
import io.github.invinciblexray.andropi.ui.theme.Shapes
import io.github.invinciblexray.andropi.ui.theme.TextMuted
import io.github.invinciblexray.andropi.ui.theme.TextPrimary
import io.github.invinciblexray.andropi.ui.theme.TextSecondary

// ---------------------------------------------------------------------------
// Status tone: one place that maps a semantic state to color + icon, so status
// is never conveyed by color alone.
// ---------------------------------------------------------------------------

enum class Tone { OK, WARN, DANGER, INFO, NEUTRAL }

fun Tone.color(): Color = when (this) {
    Tone.OK -> AppSuccess
    Tone.WARN -> AppWarning
    Tone.DANGER -> AppDanger
    Tone.INFO -> AppPrimary
    Tone.NEUTRAL -> TextMuted
}

fun Tone.icon(): ImageVector = when (this) {
    Tone.OK -> Icons.Filled.CheckCircle
    Tone.WARN -> Icons.Filled.Warning
    Tone.DANGER -> Icons.Filled.Error
    Tone.INFO -> Icons.Filled.Info
    Tone.NEUTRAL -> Icons.Filled.RadioButtonUnchecked
}

// ---------------------------------------------------------------------------
// Containers
// ---------------------------------------------------------------------------

@Composable
fun AppCard(
    modifier: Modifier = Modifier,
    title: String? = null,
    trailing: (@Composable RowScope.() -> Unit)? = null,
    borderColor: Color = AppSurfaceHigh,
    content: @Composable ColumnScope.() -> Unit,
) {
    Column(
        modifier = modifier
            .fillMaxWidth()
            .clip(Shapes.Medium)
            .background(AppSurface)
            .border(1.dp, borderColor, Shapes.Medium)
            .padding(Dimens.SpaceL),
        verticalArrangement = Arrangement.spacedBy(Dimens.SpaceM),
    ) {
        if (title != null || trailing != null) {
            Row(
                modifier = Modifier.fillMaxWidth(),
                verticalAlignment = Alignment.CenterVertically,
                horizontalArrangement = Arrangement.spacedBy(Dimens.SpaceS),
            ) {
                if (title != null) {
                    Text(
                        text = title,
                        style = MaterialTheme.typography.titleSmall,
                        color = TextPrimary,
                        modifier = Modifier.weight(1f),
                        maxLines = 1,
                        overflow = TextOverflow.Ellipsis,
                    )
                }
                trailing?.invoke(this)
            }
        }
        content()
    }
}

@Composable
fun SectionHeader(text: String, modifier: Modifier = Modifier) {
    Text(
        text = text,
        style = MaterialTheme.typography.labelLarge,
        color = TextMuted,
        modifier = modifier.padding(top = Dimens.SpaceS, bottom = Dimens.SpaceXs),
    )
}

// ---------------------------------------------------------------------------
// Status
// ---------------------------------------------------------------------------

/** Compact chip: icon + text, tinted by [tone]. */
@Composable
fun StatusChip(
    label: String,
    tone: Tone,
    modifier: Modifier = Modifier,
    filled: Boolean = false,
) {
    val c = tone.color()
    val bg = if (filled) c else c.copy(alpha = 0.14f)
    val fg = if (filled) (if (tone == Tone.WARN) Color.Black else AppOnDanger) else c
    Row(
        modifier = modifier
            .clip(CircleShape)
            .background(bg)
            .padding(horizontal = 10.dp, vertical = 5.dp),
        verticalAlignment = Alignment.CenterVertically,
        horizontalArrangement = Arrangement.spacedBy(6.dp),
    ) {
        Icon(tone.icon(), contentDescription = null, tint = fg, modifier = Modifier.size(14.dp))
        Text(
            text = label,
            style = MaterialTheme.typography.labelSmall,
            fontWeight = FontWeight.SemiBold,
            color = fg,
            maxLines = 1,
        )
    }
}

/** Small colored dot for dense lists. Always pair it with text. */
@Composable
fun StatusDot(tone: Tone, modifier: Modifier = Modifier) {
    Box(
        modifier
            .size(8.dp)
            .clip(CircleShape)
            .background(tone.color())
    )
}

/** Label on the left, monospace value on the right. */
@Composable
fun MetricRow(
    label: String,
    value: String,
    modifier: Modifier = Modifier,
    valueColor: Color = TextPrimary,
) {
    Row(
        modifier = modifier.fillMaxWidth(),
        verticalAlignment = Alignment.CenterVertically,
        horizontalArrangement = Arrangement.spacedBy(Dimens.SpaceS),
    ) {
        Text(
            text = label,
            style = MaterialTheme.typography.bodyMedium,
            color = TextMuted,
            modifier = Modifier.weight(1f),
            maxLines = 1,
            overflow = TextOverflow.Ellipsis,
        )
        Text(text = value, style = AppType.Numeric, color = valueColor, maxLines = 1)
    }
}

/** Stacked metric: small label over a large value. */
@Composable
fun MetricTile(
    label: String,
    value: String,
    modifier: Modifier = Modifier,
    valueColor: Color = TextPrimary,
    caption: String? = null,
) {
    Column(
        modifier = modifier
            .clip(Shapes.Small)
            .background(AppSurfaceHigh)
            .padding(horizontal = Dimens.SpaceM, vertical = Dimens.SpaceS),
        verticalArrangement = Arrangement.spacedBy(2.dp),
    ) {
        Text(label, style = MaterialTheme.typography.labelSmall, color = TextMuted, maxLines = 1)
        Text(value, style = AppType.Numeric, color = valueColor, maxLines = 1, overflow = TextOverflow.Ellipsis)
        if (caption != null) {
            Text(caption, style = MaterialTheme.typography.labelSmall, color = TextMuted, maxLines = 1, overflow = TextOverflow.Ellipsis)
        }
    }
}

/** Inline banner for warnings / errors with optional action. */
@Composable
fun Banner(
    text: String,
    tone: Tone,
    modifier: Modifier = Modifier,
    title: String? = null,
    action: (@Composable () -> Unit)? = null,
) {
    val c = tone.color()
    Row(
        modifier = modifier
            .fillMaxWidth()
            .clip(Shapes.Small)
            .background(c.copy(alpha = 0.12f))
            .border(1.dp, c.copy(alpha = 0.5f), Shapes.Small)
            .padding(Dimens.SpaceM),
        verticalAlignment = Alignment.CenterVertically,
        horizontalArrangement = Arrangement.spacedBy(Dimens.SpaceM),
    ) {
        Icon(tone.icon(), contentDescription = null, tint = c, modifier = Modifier.size(20.dp))
        Column(Modifier.weight(1f), verticalArrangement = Arrangement.spacedBy(2.dp)) {
            if (title != null) Text(title, style = MaterialTheme.typography.titleSmall, color = c)
            Text(text, style = MaterialTheme.typography.bodySmall, color = TextSecondary)
        }
        action?.invoke()
    }
}

@Composable
fun EmptyState(text: String, modifier: Modifier = Modifier) {
    Box(
        modifier
            .fillMaxWidth()
            .padding(Dimens.SpaceXl),
        contentAlignment = Alignment.Center,
    ) {
        Text(text, style = MaterialTheme.typography.bodyMedium, color = TextMuted)
    }
}

// ---------------------------------------------------------------------------
// Buttons (all >= 48dp tall)
// ---------------------------------------------------------------------------

private val ButtonPadding = PaddingValues(horizontal = Dimens.SpaceL, vertical = Dimens.SpaceS)

@Composable
fun PrimaryButton(
    text: String,
    onClick: () -> Unit,
    modifier: Modifier = Modifier,
    enabled: Boolean = true,
    icon: ImageVector? = null,
    containerColor: Color = AppPrimary,
    contentColor: Color = AppOnPrimary,
) {
    Button(
        onClick = onClick,
        enabled = enabled,
        modifier = modifier.defaultMinSize(minHeight = Dimens.TouchMin),
        shape = Shapes.Small,
        contentPadding = ButtonPadding,
        colors = ButtonDefaults.buttonColors(
            containerColor = containerColor,
            contentColor = contentColor,
            disabledContainerColor = AppSurfaceHigh,
            disabledContentColor = TextMuted,
        ),
    ) { ButtonContent(text, icon) }
}

@Composable
fun SecondaryButton(
    text: String,
    onClick: () -> Unit,
    modifier: Modifier = Modifier,
    enabled: Boolean = true,
    icon: ImageVector? = null,
    contentColor: Color = TextPrimary,
) {
    OutlinedButton(
        onClick = onClick,
        enabled = enabled,
        modifier = modifier.defaultMinSize(minHeight = Dimens.TouchMin),
        shape = Shapes.Small,
        contentPadding = ButtonPadding,
        border = BorderStroke(1.dp, AppOutline),
        colors = ButtonDefaults.outlinedButtonColors(
            contentColor = contentColor,
            disabledContentColor = TextMuted,
        ),
    ) { ButtonContent(text, icon) }
}

@Composable
fun DangerButton(
    text: String,
    onClick: () -> Unit,
    modifier: Modifier = Modifier,
    enabled: Boolean = true,
    icon: ImageVector? = null,
) = PrimaryButton(
    text = text,
    onClick = onClick,
    modifier = modifier,
    enabled = enabled,
    icon = icon,
    containerColor = AppDanger,
    contentColor = AppOnDanger,
)

@Composable
private fun ButtonContent(text: String, icon: ImageVector?) {
    if (icon != null) {
        Icon(icon, contentDescription = null, modifier = Modifier.size(18.dp))
        androidx.compose.foundation.layout.Spacer(Modifier.size(Dimens.SpaceS))
    }
    Text(text, style = MaterialTheme.typography.labelLarge, maxLines = 1, overflow = TextOverflow.Ellipsis)
}

/**
 * Emergency stop. Big, red, always labelled. When latched it turns into a
 * "Clear E-STOP" control so the operator always knows the current state.
 */
@Composable
fun EStopButton(
    latched: Boolean,
    onStop: () -> Unit,
    onClear: () -> Unit,
    modifier: Modifier = Modifier,
) {
    if (latched) {
        Button(
            onClick = onClear,
            modifier = modifier
                .heightIn(min = Dimens.TouchMin)
                .semantics { contentDescription = "Emergency stop is active. Tap to clear." },
            shape = Shapes.Small,
            contentPadding = ButtonPadding,
            border = BorderStroke(2.dp, AppDanger),
            colors = ButtonDefaults.buttonColors(containerColor = AppDangerContainer, contentColor = AppOnDanger),
        ) {
            Text("E-STOP ON · Clear", style = MaterialTheme.typography.labelLarge, fontWeight = FontWeight.Bold, maxLines = 1)
        }
    } else {
        Button(
            onClick = onStop,
            modifier = modifier
                .heightIn(min = Dimens.TouchMin)
                .semantics { contentDescription = "Emergency stop" },
            shape = Shapes.Small,
            contentPadding = ButtonPadding,
            colors = ButtonDefaults.buttonColors(containerColor = AppDanger, contentColor = AppOnDanger),
        ) {
            Icon(Icons.Filled.Error, contentDescription = null, modifier = Modifier.size(20.dp))
            androidx.compose.foundation.layout.Spacer(Modifier.size(Dimens.SpaceS))
            Text("E-STOP", style = MaterialTheme.typography.labelLarge, fontWeight = FontWeight.Bold, maxLines = 1)
        }
    }
}

// ---------------------------------------------------------------------------
// Selection controls
// ---------------------------------------------------------------------------

/** Single-choice segmented control (e.g. drive mode, speed). */
@Composable
fun <T> SegmentedControl(
    options: List<Pair<T, String>>,
    selected: T,
    onSelect: (T) -> Unit,
    modifier: Modifier = Modifier,
) {
    Row(
        modifier = modifier
            .fillMaxWidth()
            .clip(Shapes.Small)
            .background(AppSurfaceHigh)
            .padding(4.dp)
            .selectableGroup(),
        horizontalArrangement = Arrangement.spacedBy(4.dp),
    ) {
        options.forEach { (value, label) ->
            val isSel = value == selected
            Box(
                modifier = Modifier
                    .weight(1f)
                    .height(Dimens.TouchMin - 8.dp)
                    .clip(RoundedSmall)
                    .background(if (isSel) AppPrimary else Color.Transparent)
                    .selectable(selected = isSel, role = Role.RadioButton, onClick = { onSelect(value) }),
                contentAlignment = Alignment.Center,
            ) {
                Text(
                    text = label,
                    style = MaterialTheme.typography.labelLarge,
                    color = if (isSel) AppOnPrimary else TextSecondary,
                    maxLines = 1,
                    overflow = TextOverflow.Ellipsis,
                )
            }
        }
    }
}

private val RoundedSmall = androidx.compose.foundation.shape.RoundedCornerShape(6.dp)

/** Full-width row with title, optional description and a switch (whole row toggles). */
@Composable
fun SwitchRow(
    title: String,
    checked: Boolean,
    onCheckedChange: (Boolean) -> Unit,
    modifier: Modifier = Modifier,
    description: String? = null,
    enabled: Boolean = true,
) {
    Row(
        modifier = modifier
            .fillMaxWidth()
            .heightIn(min = 56.dp)
            .clip(Shapes.Small)
            .selectable(selected = checked, enabled = enabled, role = Role.Switch, onClick = { onCheckedChange(!checked) })
            .padding(vertical = Dimens.SpaceXs),
        verticalAlignment = Alignment.CenterVertically,
        horizontalArrangement = Arrangement.spacedBy(Dimens.SpaceM),
    ) {
        Column(Modifier.weight(1f), verticalArrangement = Arrangement.spacedBy(2.dp)) {
            Text(title, style = MaterialTheme.typography.bodyLarge, color = if (enabled) TextPrimary else TextMuted)
            if (description != null) {
                Text(description, style = MaterialTheme.typography.bodySmall, color = TextMuted)
            }
        }
        Switch(
            checked = checked,
            onCheckedChange = null,
            enabled = enabled,
            colors = SwitchDefaults.colors(
                checkedThumbColor = AppOnPrimary,
                checkedTrackColor = AppPrimary,
                uncheckedThumbColor = TextMuted,
                uncheckedTrackColor = AppSurfaceHigh,
                uncheckedBorderColor = AppOutline,
            ),
        )
    }
}

/** Shared text-field colors. */
@Composable
fun appTextFieldColors() = OutlinedTextFieldDefaults.colors(
    focusedBorderColor = AppPrimary,
    unfocusedBorderColor = AppOutline,
    focusedLabelColor = AppPrimary,
    unfocusedLabelColor = TextMuted,
    focusedTextColor = TextPrimary,
    unfocusedTextColor = TextPrimary,
    cursorColor = AppPrimary,
    focusedContainerColor = AppSurface,
    unfocusedContainerColor = AppSurface,
)
