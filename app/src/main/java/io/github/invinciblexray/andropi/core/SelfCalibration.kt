package io.github.invinciblexray.andropi.core

import io.github.invinciblexray.andropi.core.model.CameraGeometry
import io.github.invinciblexray.andropi.localization.DistanceScaleLearner
import io.github.invinciblexray.andropi.localization.GyroLearner
import io.github.invinciblexray.andropi.localization.GyroLearner.Companion.bounded
import io.github.invinciblexray.andropi.localization.TiltLearner
import io.github.invinciblexray.andropi.nav.control.MotorStartLearner
import kotlin.math.abs

/** What the rover found out about itself while driving. The defaults change nothing. */
data class LearnedCorrections(
    /** Degrees the camera looks further down than settings and phone sensor say. */
    val tiltDeg: Float = 0f,
    /** True distance divided by the distance measured with the height from the settings. */
    val distanceScale: Float = 1f,
    /** Duty that starts the motors; 0 = the one from the settings does. */
    val driveMinPwm: Int = 0,
    /** How much too far the gyro says a turn went (0.01 = 1 %), and how fast it turns while nothing does. */
    val gyroScale: Float = 0f,
    val gyroDegPerS: Float = 0f,
) {
    val gyro: GyroLearner.Correction get() = GyroLearner.Correction(gyroScale.toDouble(), gyroDegPerS.toDouble())

    val isEmpty: Boolean get() = this == NONE

    fun applyTo(g: CameraGeometry): CameraGeometry =
        if (tiltDeg == 0f && distanceScale == 1f) g else g.copy(heightM = g.heightM * distanceScale, tiltTrimDeg = g.tiltTrimDeg + tiltDeg)

    /** Whatever was stored: never more than a small correction of what the operator measured. */
    fun bounded() = LearnedCorrections(
        tiltDeg = if (tiltDeg.isFinite()) tiltDeg.coerceIn(-MAX_TILT_DEG, MAX_TILT_DEG) else 0f,
        distanceScale = if (distanceScale.isFinite()) distanceScale.coerceIn(MIN_SCALE, MAX_SCALE) else 1f,
        driveMinPwm = if (driveMinPwm == 0) 0 else NodeSettings.sanitizeDriveMinPwm(driveMinPwm),
        gyroScale = gyro.bounded().scale.toFloat(),
        gyroDegPerS = gyro.bounded().degPerS.toFloat(),
    )

    companion object {
        val NONE = LearnedCorrections()
        const val MAX_TILT_DEG = 5f
        const val MIN_SCALE = 0.8f
        const val MAX_SCALE = 1.25f
    }
}

/**
 * Turns what the learners measured during one drive into corrections for the next one. Limits,
 * stopping distances and the safety gate are never learned.
 */
class SelfCalibration(
    private val tilt: TiltLearner,
    private val motors: MotorStartLearner,
    val distance: DistanceScaleLearner = DistanceScaleLearner(),
    private val gyro: GyroLearner = GyroLearner(),
) {
    /** Call when a drive ended. Returns the corrections to use from now on, or null when nothing changes. */
    fun onDriveEnd(current: LearnedCorrections): LearnedCorrections? {
        var next = current.copy(driveMinPwm = motors.learned ?: current.driveMinPwm)
        gyro.learned()?.let {
            val isNews = abs(it.scale - current.gyroScale) >= MIN_GYRO_SCALE_CHANGE || abs(it.degPerS - current.gyroDegPerS) >= MIN_GYRO_DRIFT_CHANGE
            if (isNews) next = next.copy(gyroScale = it.scale.toFloat(), gyroDegPerS = it.degPerS.toFloat())
        }
        val tiltError = tilt.tiltErrorDeg
        val scale = distance.scale
        if (tiltError != null && abs(tiltError) >= tilt.noticeableDeg) {
            next = next.copy(tiltDeg = current.tiltDeg + STEP * tiltError)
        } else if (tiltError != null && scale != null && abs(scale - 1f) >= MIN_SCALE_CHANGE) {
            // Only with a tilt known to be right: a wrong one changes the distances as well.
            next = next.copy(distanceScale = current.distanceScale * (1f + STEP * (scale - 1f)))
        }
        // Shorter drives add up until there is enough to go by. The gyro learns on: it goes by what the gyro said itself.
        if (next.tiltDeg != current.tiltDeg || next.distanceScale != current.distanceScale) forgetCamera()
        return next.bounded().takeIf { it != current }
    }

    /** What was measured belongs to other corrections, another rover or another camera position. */
    fun forgetDrive() {
        forgetCamera()
        gyro.clear()
    }

    private fun forgetCamera() {
        tilt.clear()
        distance.clear()
    }

    companion object {
        /** Not the whole way at once: a single odd drive must not spoil the next one. */
        private const val STEP = 0.7f
        const val MIN_SCALE_CHANGE = 0.03f
        /** A third of a degree in a full turn, one in eight minutes. */
        private const val MIN_GYRO_SCALE_CHANGE = 0.001
        private const val MIN_GYRO_DRIFT_CHANGE = 0.002
    }
}
