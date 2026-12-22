package io.github.invinciblexray.andropi.core.model

import kotlin.math.tan

/**
 * Physical mounting geometry of the phone camera on the rover.
 *
 * All values come from operator settings (calibration), never from hardcoded guesses.
 * [isCalibrated] is false while the operator has not confirmed the mount height; consumers
 * that need metric scale (ground-plane odometry, ground-plane distance) must lower their
 * confidence when it is false.
 *
 * Image convention (matches the existing vision pipeline): x grows to the right, y grows
 * downwards, principal point at the image centre.
 */
data class CameraGeometry(
    /** Optical centre height above the floor, metres. */
    val heightM: Float,
    /** Static downward tilt of the camera mount, degrees (positive = looking down). */
    val mountPitchDeg: Float,
    /** Horizontal field of view of the analysed frame, degrees. */
    val hfovDeg: Float,
    /** Vertical field of view of the analysed frame, degrees. */
    val vfovDeg: Float,
    /** True once the operator has entered/confirmed the mount height. */
    val isCalibrated: Boolean,
    /** Lens ahead of the point the rover turns around, metres. Without it, everything seen stands that much off in the map. */
    val aheadM: Float = DEFAULT_AHEAD_M,
    /** Added to every tilt, wherever it comes from: what the floor said while driving (TiltLearner). */
    val tiltTrimDeg: Float = 0f,
) {
    /** Focal length in pixels along x for an image of [imageWidth] pixels. */
    fun focalPxX(imageWidth: Int): Float =
        (imageWidth / 2f) / tan(Math.toRadians(hfovDeg / 2.0)).toFloat()

    /** Focal length in pixels along y for an image of [imageHeight] pixels. */
    fun focalPxY(imageHeight: Int): Float =
        (imageHeight / 2f) / tan(Math.toRadians(vfovDeg / 2.0)).toFloat()

    companion object {
        /** At the front edge of the rover. */
        const val DEFAULT_AHEAD_M = 0.11f

        /** Conservative placeholder used until the operator calibrates. Marked uncalibrated. */
        val UNCALIBRATED_DEFAULT = CameraGeometry(
            heightM = 0.20f,
            mountPitchDeg = 0f,
            hfovDeg = 68f,
            vfovDeg = 52f,
            isCalibrated = false,
        )
    }
}

/**
 * The motion command that was actually transmitted to the ESP32 (after the safety gate).
 *
 * This is the operator/planner INTENT, not a measurement. It must never be integrated as
 * measured displacement; it may only be used as context (e.g. "motors were commanded to
 * stop, so a zero-velocity update is plausible").
 */
data class CommandedMotion(
    val linearMps: Float,
    val angularRadS: Float,
    val emergencyStop: Boolean,
    val sentAtMs: Long,
) {
    val isStopCommand: Boolean
        get() = emergencyStop || (kotlin.math.abs(linearMps) < 0.01f && kotlin.math.abs(angularRadS) < 0.01f)
}
