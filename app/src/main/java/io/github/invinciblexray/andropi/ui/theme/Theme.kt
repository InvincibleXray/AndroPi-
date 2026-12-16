package io.github.invinciblexray.andropi.ui.theme

import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.darkColorScheme
import androidx.compose.runtime.Composable

private val DarkColorScheme = darkColorScheme(
    primary = AppPrimary,
    onPrimary = AppOnPrimary,
    primaryContainer = AppPrimaryContainer,
    onPrimaryContainer = TextPrimary,
    secondary = AppInfo,
    onSecondary = AppBackground,
    secondaryContainer = AppSurfaceHigh,
    onSecondaryContainer = TextPrimary,
    tertiary = AppAccent,
    onTertiary = AppBackground,
    background = AppBackground,
    onBackground = TextPrimary,
    surface = AppSurface,
    onSurface = TextPrimary,
    surfaceVariant = AppSurfaceHigh,
    onSurfaceVariant = TextSecondary,
    surfaceContainerLowest = AppBackground,
    surfaceContainerLow = AppSurface,
    surfaceContainer = AppSurface,
    surfaceContainerHigh = AppSurfaceHigh,
    surfaceContainerHighest = AppSurfaceHigh,
    outline = AppOutline,
    outlineVariant = AppSurfaceHigh,
    error = AppDanger,
    onError = AppOnDanger,
    errorContainer = AppDangerContainer,
    onErrorContainer = TextPrimary,
)

@Composable
fun AndroPiTheme(content: @Composable () -> Unit) {
    MaterialTheme(
        colorScheme = DarkColorScheme,
        typography = Typography,
        content = content,
    )
}
