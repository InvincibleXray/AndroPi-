package io.github.invinciblexray.andropi.core

import io.github.invinciblexray.andropi.core.config.PerformanceProfile
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Test
import kotlin.math.atan
import kotlin.math.tan

/**
 * F3 / F11: new NodeSettings fields, their defaults, camera geometry resolution and the
 * performance profile mapping.
 */
class NodeSettingsGeometryTest {

    @Test
    fun newSettings_haveSafeDefaults() {
        val s = NodeSettings()
        assertEquals(0.20f, s.cameraHeightM, 1e-6f)
        assertFalse("height must start uncalibrated", s.cameraHeightCalibrated)
        assertEquals(0f, s.cameraMountPitchDeg, 1e-6f)
        assertEquals(0f, s.cameraHfovOverrideDeg, 1e-6f)
        assertEquals(0f, s.cameraVfovOverrideDeg, 1e-6f)
        assertEquals(0.20f, s.trackWidthM, 1e-6f) // current firmware ROVER_TRACK_WIDTH_M
        assertEquals(100, s.pivotMinPwm)
        assertEquals(45, s.driveMinPwm)
        assertEquals(45, NodeSettings.sanitizeDriveMinPwm(0))
        assertEquals(110, NodeSettings.sanitizeDriveMinPwm(255))
        assertEquals(PerformanceProfile.BALANCED, s.performanceProfile)
    }

    @Test
    fun geometry_withoutAutoFov_usesLegacyFallbackFov_andSettingsHeight() {
        val g = NodeSettings().cameraGeometry(autoHfovDeg = null)
        assertEquals(0.20f, g.heightM, 1e-6f)
        assertEquals(68f, g.hfovDeg, 1e-6f)
        assertEquals(52f, g.vfovDeg, 1e-6f)
        assertFalse(g.isCalibrated)
        // No trace of the old 0.95 m mine-site mount height.
        assertTrue(g.heightM < 0.5f)
    }

    @Test
    fun geometry_withAutoHfov_derivesVfovFromFrameAspect() {
        val s = NodeSettings(cameraResolution = CameraResolution.VGA) // 640 x 480
        val g = s.cameraGeometry(autoHfovDeg = 77f)
        assertEquals(77f, g.hfovDeg, 1e-6f)
        val expectedV = Math.toDegrees(2.0 * atan(tan(Math.toRadians(38.5)) * 480.0 / 640.0)).toFloat()
        assertEquals(expectedV, g.vfovDeg, 1e-3f)
    }

    @Test
    fun geometry_overridesWin_andImplausibleAutoIsIgnored() {
        val s = NodeSettings(
            cameraHeightM = 0.15f,
            cameraHeightCalibrated = true,
            cameraMountPitchDeg = 12f,
            cameraHfovOverrideDeg = 70f,
            cameraVfovOverrideDeg = 45f,
        )
        val g = s.cameraGeometry(autoHfovDeg = 80f)
        assertEquals(0.15f, g.heightM, 1e-6f)
        assertEquals(12f, g.mountPitchDeg, 1e-6f)
        assertEquals(70f, g.hfovDeg, 1e-6f)
        assertEquals(45f, g.vfovDeg, 1e-6f)
        assertTrue(g.isCalibrated)

        val implausible = NodeSettings().cameraGeometry(autoHfovDeg = 200f)
        assertEquals(68f, implausible.hfovDeg, 1e-6f)
        assertEquals(52f, implausible.vfovDeg, 1e-6f)
    }

    @Test
    fun sanitizers_clampOutOfRangeValues() {
        assertEquals(NodeSettings.MAX_CAMERA_HEIGHT_M, NodeSettings.sanitizeCameraHeightM(9f), 1e-6f)
        assertEquals(NodeSettings.MIN_CAMERA_HEIGHT_M, NodeSettings.sanitizeCameraHeightM(-1f), 1e-6f)
        assertEquals(NodeSettings.DEFAULT_CAMERA_HEIGHT_M, NodeSettings.sanitizeCameraHeightM(Float.NaN), 1e-6f)
        assertEquals(0f, NodeSettings.sanitizeFovOverrideDeg(5f), 1e-6f)
        assertEquals(60f, NodeSettings.sanitizeFovOverrideDeg(60f), 1e-6f)
        assertEquals(255, NodeSettings.sanitizePivotMinPwm(400))
        assertEquals(NodeSettings.MIN_TRACK_WIDTH_M, NodeSettings.sanitizeTrackWidthM(0f), 1e-6f)
        // A garbage height in settings never reaches the geometry unclamped.
        assertEquals(NodeSettings.MAX_CAMERA_HEIGHT_M, NodeSettings(cameraHeightM = 50f).cameraGeometry().heightM, 1e-6f)
    }

    @Test
    fun performanceProfile_mapsToPerceptionRate() {
        assertEquals("Lite", PerformanceProfile.LOW_END.label)
        assertEquals(2f, PerformanceProfile.LOW_END.maxPerceptionHz, 1e-6f)
        assertEquals("Balanced", PerformanceProfile.BALANCED.label)
        assertEquals(4f, PerformanceProfile.BALANCED.maxPerceptionHz, 1e-6f) // = previous CameraController default
        assertEquals("Power", PerformanceProfile.HIGH_PERFORMANCE.label)
        assertEquals(10f, PerformanceProfile.HIGH_PERFORMANCE.maxPerceptionHz, 1e-6f)
        assertEquals(PerformanceProfile.BALANCED, PerformanceProfile.fromName(null))
        assertEquals(PerformanceProfile.BALANCED, PerformanceProfile.fromName("garbage"))
        assertEquals(PerformanceProfile.HIGH_PERFORMANCE, PerformanceProfile.fromName("HIGH_PERFORMANCE"))
    }
}
