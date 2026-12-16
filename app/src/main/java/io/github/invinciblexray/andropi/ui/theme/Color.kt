package io.github.invinciblexray.andropi.ui.theme

import androidx.compose.ui.graphics.Color

// ---------------------------------------------------------------------------
// AndroPi design tokens (dark, high-contrast operator console).
// Components must use these names, never raw hex values.
// ---------------------------------------------------------------------------

// Surfaces (slate scale)
val AppBackground = Color(0xFF020617)
val AppSurface = Color(0xFF0F172A)
val AppSurfaceHigh = Color(0xFF1E293B)
val AppOutline = Color(0xFF334155)
val AppOutlineStrong = Color(0xFF475569)

// Brand + semantic status
val AppPrimary = Color(0xFF22D3EE)
val AppOnPrimary = Color(0xFF042F2E)
val AppPrimaryContainer = Color(0xFF164E63)
val AppSuccess = Color(0xFF22C55E)
val AppWarning = Color(0xFFF59E0B)
val AppDanger = Color(0xFFEF4444)
val AppOnDanger = Color(0xFFFFFFFF)
val AppDangerContainer = Color(0xFF7F1D1D)
val AppInfo = Color(0xFF60A5FA)
val AppAccent = Color(0xFFC084FC)

// Text (all pass 4.5:1 on AppSurface)
val TextPrimary = Color(0xFFF8FAFC)
val TextSecondary = Color(0xFFCBD5E1)
val TextMuted = Color(0xFF94A3B8)

// Local map rendering colors (canvas only)
val MapFreeColor = Color(0xFF10B981)
val MapOccupiedColor = Color(0xFFEF4444)
val MapUncertainColor = Color(0xFF1E293B)
val MapLandmarkColor = Color(0xFFFBBF24)
val MapRoverColor = Color(0xFF22D3EE)
val MapGridLineColor = Color(0x2238BDF8)
val MapAxisColor = Color(0x5594A3B8)
val MapBgColor = Color(0xFF060A10)

// Radar / overlay canvas colors
val RadarGridColor = Color(0x3322D3EE)
val RadarGridText = TextMuted
val RadarSweepColor = Color(0x3322D3EE)
