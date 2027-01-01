package com.digitaltwin.armremote.ui.theme

import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.darkColorScheme
import androidx.compose.runtime.Composable

private val GraphiteColorScheme = darkColorScheme(
    primary = AccentBlue,
    onPrimary = TextPrimary,
    primaryContainer = AccentBlueSoft,
    onPrimaryContainer = AccentBlueText,
    secondary = TextSecondary,
    onSecondary = BgApp,
    background = BgApp,
    onBackground = TextPrimary,
    surface = BgSurface,
    onSurface = TextPrimary,
    surfaceVariant = BgRaised,
    onSurfaceVariant = TextSecondary,
    outline = BorderHairline,
    outlineVariant = BorderStrong,
    error = EStopRed,
    onError = TextPrimary,
)

@Composable
fun ArmRemoteTheme(
    content: @Composable () -> Unit,
) {
    MaterialTheme(
        colorScheme = GraphiteColorScheme,
        typography = AppTypography,
        content = content,
    )
}
