package io.github.invinciblexray.andropi.core.model

import kotlin.math.abs
import kotlin.math.roundToInt

/**
 * Deterministic mapping of operator manual teleoperation speed settings
 * to linear velocities (in meters/second) calibrated to produce exact target
 * PWM duty cycles on the rover's TB6612FNG dual H-bridge motor driver.
 *
 * ESP32 Hardware & Motor Driver Constraints:
 * - Resolution: 8 bits (0 .. 255)
 * - Reference Max Speed: MAX_LINEAR_VELOCITY = 1.0 m/s (maps to 255 PWM)
 * - Deadband Threshold: PWM_MIN_THRESHOLD = 45 (minimum duty to overcome static friction)
 *
 * Target Mapping Specification:
 * - SLOW:   64/255 duty (25% relative target)  -> linearVelocityMps = 64f / 255f (~0.251 m/s)
 * - NORMAL: 128/255 duty (50% relative target) -> linearVelocityMps = 128f / 255f (~0.502 m/s)
 * - FAST:   255/255 duty (100% relative target)-> linearVelocityMps = 1.0f m/s
 */
enum class ManualSpeedSetting(
    val tier: Int,
    val label: String,
    val targetPwm: Int,
    val linearVelocityMps: Float,
) {
    SLOW(tier = 0, label = "SLOW", targetPwm = 64, linearVelocityMps = 64f / 255f),
    NORMAL(tier = 1, label = "NORM", targetPwm = 128, linearVelocityMps = 128f / 255f),
    FAST(tier = 2, label = "FAST", targetPwm = 255, linearVelocityMps = 1.0f);

    val relativeTargetPercent: Int get() = (targetPwm * 100) / 255

    companion object {
        const val MAX_LINEAR_VELOCITY = 1.0f
        const val PWM_MAX = 255
        const val PWM_MIN_THRESHOLD = 45

        fun fromTier(tier: Int): ManualSpeedSetting = when (tier) {
            0 -> SLOW
            2 -> FAST
            else -> NORMAL
        }

        /**
         * Simulates the ESP32 differential drive velocity-to-PWM conversion with nearest-integer rounding.
         */
        fun computePwm(velocityMps: Float, maxVelocityMps: Float = MAX_LINEAR_VELOCITY, pwmMax: Int = PWM_MAX): Int {
            val mag = abs(velocityMps)
            return ((mag / maxVelocityMps) * pwmMax).roundToInt().coerceIn(0, pwmMax)
        }
    }
}
