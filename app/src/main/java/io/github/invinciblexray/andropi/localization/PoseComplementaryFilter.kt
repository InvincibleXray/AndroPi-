package io.github.invinciblexray.andropi.localization

import io.github.invinciblexray.andropi.rust.NativeBrain
import io.github.invinciblexray.andropi.core.ImuReading
import io.github.invinciblexray.andropi.core.model.CommandedMotion
import kotlin.math.abs
import kotlin.math.sqrt
import kotlin.math.cos
import kotlin.math.hypot
import kotlin.math.sin

/**
 * Lightweight 2D complementary filter fusing visual relative motion with phone IMU
 * gyroscope angular rates, zero-velocity detection, and pose-jump protection.
 *
 * Zero-velocity update (ZUPT) policy: accelerometers cannot observe constant velocity, so a quiet
 * IMU alone never zeroes translation (that froze the pose during steady straight driving). ZUPT is
 * applied only when the last transmitted command is a stop that was sent at least
 * [zuptStopSettleMs] ago (motors certainly stopped) AND either vision agrees (measured step below
 * [zuptMaxVisualStepM]) or the IMU is quiet. Unknown command (null) → no ZUPT.
 * The commanded motion is used only as context, never integrated as displacement.
 */
class PoseComplementaryFilter(
    private val alphaVisualYaw: Float = 0.08f,
    private val maxStepTranslationM: Float = 0.35f,
    private val maxStepRotationDeg: Float = 30.0f,
    private val zuptAccelThresholdMps2: Float = 0.15f,
    private val zuptGyroThresholdDps: Float = 2.0f,
    /** Minimum time since a stop command was sent before the rover is assumed to be at rest. */
    private val zuptStopSettleMs: Long = 300L,
    /** Visual per-frame step (m) at or below which vision "agrees" the rover is not moving. */
    private val zuptMaxVisualStepM: Float = 0.005f,
) {

    /**
     * Integrates one visual-inertial step from the previous pose.
     */
    fun update(
        prevPose: LocalPose,
        visualMotion: VisualRelativeMotion,
        imu: ImuReading?,
        isFreshImu: Boolean,
        dtSec: Float,
        timestampNs: Long,
        /** Last command actually sent to the ESP32 (intent only), or null when unknown. */
        commandedMotion: CommandedMotion? = null,
        /** Wall-clock now, same clock as [CommandedMotion.sentAtMs] (System.currentTimeMillis()). */
        nowMs: Long = System.currentTimeMillis(),
        /** Turn since the previous picture from all gyro samples (rad, left positive), null = unknown. */
        gyroTurnRad: Float? = null,
    ): LocalPose {
        val dt = dtSec.coerceIn(0.01f, 0.5f)

        // 1. Gyroscope and Accelerometer ingestion
        val hasUsableImu = imu != null && imu.isAvailable && isFreshImu
        val isStopSettled = commandedMotion != null &&
                commandedMotion.isStopCommand &&
                (nowMs - commandedMotion.sentAtMs) >= zuptStopSettleMs
        inRust(prevPose, visualMotion, imu.takeIf { hasUsableImu }, dtSec, timestampNs, gyroTurnRad, isStopSettled)?.let { return it }
        val gyroZdegPerSec = if (hasUsableImu) imu.yawRateDps else 0.0f
        val deltaGyroYawRad = Math.toRadians((gyroZdegPerSec * dt).toDouble()).toFloat()

        // 2. Zero Velocity Detection (ZUPT)
        // IMU quiet: low yaw rate and low linear acceleration on ALL axes (in landscape mount the
        // rover's forward axis is phone Z, so az must be included). Quiet IMU is NOT proof of
        // standstill (constant velocity is invisible to an accelerometer) — it is only supporting
        // evidence once a stop has been commanded.
        val isImuQuiet = hasUsableImu &&
                abs(gyroZdegPerSec) < zuptGyroThresholdDps &&
                sqrt(imu.axG * imu.axG + imu.ayG * imu.ayG + imu.azG * imu.azG) < (zuptAccelThresholdMps2 / 9.81f)
        val visualStepM = hypot(visualMotion.deltaXM.toDouble(), visualMotion.deltaYM.toDouble()).toFloat()
        val visualSaysStationary = visualMotion.isValid &&
                visualMotion.translationConfidence > 0.0f &&
                visualStepM <= zuptMaxVisualStepM
        val applyZupt = isStopSettled && (visualSaysStationary || isImuQuiet)

        // 3. Fused Delta Yaw calculation
        val deltaYawRad: Float
        val rotConf: Float

        if (hasUsableImu && gyroTurnRad != null) {
            // Every gyro sample is in: the picture-to-picture guess of vision can only add error.
            deltaYawRad = gyroTurnRad
            rotConf = if (visualMotion.isValid) 0.95f else 0.65f
        } else if (hasUsableImu && visualMotion.isValid) {
            // Nominal fusion: Gyro provides responsive short-term rate, vision eliminates long-term drift
            deltaYawRad = (1.0f - alphaVisualYaw) * deltaGyroYawRad + alphaVisualYaw * visualMotion.deltaYawRad
            rotConf = (0.7f * 0.95f + 0.3f * visualMotion.rotationConfidence).coerceIn(0.1f, 1.0f)
        } else if (hasUsableImu) {
            // Visual tracking degraded: rely solely on gyro
            deltaYawRad = deltaGyroYawRad
            rotConf = 0.65f
        } else if (visualMotion.isValid) {
            // IMU unavailable: rely purely on visual rotation
            deltaYawRad = visualMotion.deltaYawRad
            rotConf = (visualMotion.rotationConfidence * 0.70f).coerceIn(0.1f, 0.85f)
        } else {
            // Neither sensor reliable
            deltaYawRad = 0.0f
            rotConf = 0.0f
        }

        // Clamp delta yaw to protect against wild rotational spikes
        // (an integrated gyro turn is measured, so only its rate must be possible at all).
        val maxRotRad = Math.toRadians(
            if (hasUsableImu && gyroTurnRad != null) maxOf(maxStepRotationDeg, MAX_TURN_RATE_DPS * dtSec).toDouble()
            else maxStepRotationDeg.toDouble()
        ).toFloat()
        val clampedDeltaYawRad = deltaYawRad.coerceIn(-maxRotRad, maxRotRad)

        // 4. Update Heading
        val currentYawRad = Math.toRadians(prevPose.yawDeg.toDouble()).toFloat()
        val newYawRad = normalizeRad(currentYawRad + clampedDeltaYawRad)
        val newYawDeg = Math.toDegrees(newYawRad.toDouble()).toFloat()

        // 5. Body translation integration & jump protection
        var bodyDx = visualMotion.deltaXM
        var bodyDy = visualMotion.deltaYM
        var transConf = visualMotion.translationConfidence

        if (applyZupt) {
            bodyDx = 0f
            bodyDy = 0f
            transConf = 0.95f
        } else if (!visualMotion.isValid) {
            // Tracking lost: halt translation integration to prevent runaway dead-reckoning drift
            bodyDx = 0f
            bodyDy = 0f
            transConf = 0.0f
        }

        // Clamp translation magnitude
        val transStep = hypot(bodyDx.toDouble(), bodyDy.toDouble()).toFloat()
        var wasClamped = false
        if (transStep > maxStepTranslationM) {
            val scale = maxStepTranslationM / transStep
            bodyDx *= scale
            bodyDy *= scale
            wasClamped = true
        }

        // 6. Transform body translation into world coordinates using the mid-point heading
        val midYawRad = (currentYawRad + clampedDeltaYawRad / 2f).toDouble()
        val cosH = cos(midYawRad).toFloat()
        val sinH = sin(midYawRad).toFloat()
        val worldDx = bodyDx * cosH - bodyDy * sinH
        val worldDy = bodyDx * sinH + bodyDy * cosH

        val newXM = prevPose.xM + worldDx
        val newYM = prevPose.yM + worldDy

        // 7. Confidence & Tracking Quality determination
        val visualConf = if (visualMotion.isValid) visualMotion.overallConfidence else 0.0f
        val imuConf = if (hasUsableImu) 0.95f else 0.20f
        var overallConf = (visualConf * 0.5f + imuConf * 0.3f + rotConf * 0.2f).coerceIn(0.0f, 1.0f)
        if (wasClamped) {
            overallConf *= 0.70f
        }

        val trackingState = when {
            !visualMotion.isValid && !hasUsableImu -> TrackingQuality.LOST
            !visualMotion.isValid -> TrackingQuality.DEGRADED
            visualConf < 0.35f || wasClamped -> TrackingQuality.DEGRADED
            else -> TrackingQuality.TRACKING
        }

        return LocalPose(
            timestampNs = timestampNs,
            xM = newXM,
            yM = newYM,
            yawDeg = newYawDeg,
            confidence = overallConf,
            visualConfidence = visualConf,
            imuConfidence = imuConf,
            scaleConfidence = visualMotion.translationConfidence,
            scaleState = visualMotion.scaleState,
            trackingState = trackingState,
        )
    }

    /** The same step in Rust, or null when it has to be done here. */
    private fun inRust(
        prevPose: LocalPose, seen: VisualRelativeMotion, imu: ImuReading?, dtSec: Float, timestampNs: Long, gyroTurnRad: Float?, isStopSettled: Boolean,
    ): LocalPose? {
        fun flag(b: Boolean) = if (b) 1.0 else 0.0
        val r = NativeBrain.nextPose(
            doubleArrayOf(
                alphaVisualYaw.toDouble(), maxStepTranslationM.toDouble(), maxStepRotationDeg.toDouble(),
                zuptAccelThresholdMps2.toDouble(), zuptGyroThresholdDps.toDouble(), zuptMaxVisualStepM.toDouble(),
                prevPose.xM.toDouble(), prevPose.yM.toDouble(), prevPose.yawDeg.toDouble(),
                seen.deltaXM.toDouble(), seen.deltaYM.toDouble(), seen.deltaYawRad.toDouble(),
                seen.translationConfidence.toDouble(), seen.rotationConfidence.toDouble(), seen.overallConfidence.toDouble(), flag(seen.isValid),
                flag(imu != null), (imu?.yawRateDps ?: 0f).toDouble(), (imu?.axG ?: 0f).toDouble(), (imu?.ayG ?: 0f).toDouble(), (imu?.azG ?: 0f).toDouble(),
                flag(gyroTurnRad != null), (gyroTurnRad ?: 0f).toDouble(), dtSec.toDouble(), flag(isStopSettled),
            ),
        ) ?: return null
        return LocalPose(
            timestampNs = timestampNs,
            xM = r[0].toFloat(),
            yM = r[1].toFloat(),
            yawDeg = r[2].toFloat(),
            confidence = r[3].toFloat(),
            visualConfidence = r[4].toFloat(),
            imuConfidence = r[5].toFloat(),
            scaleConfidence = seen.translationConfidence,
            scaleState = seen.scaleState,
            trackingState = when (r[6].toInt()) {
                0 -> TrackingQuality.TRACKING
                1 -> TrackingQuality.DEGRADED
                else -> TrackingQuality.LOST
            },
        )
    }

    private companion object {
        /** Faster than any turn of this rover (and the simulator's 225 deg/s). */
        const val MAX_TURN_RATE_DPS = 500f
    }

    private fun normalizeRad(rad: Float): Float {
        var a = rad
        while (a > Math.PI.toFloat()) a -= (2.0 * Math.PI).toFloat()
        while (a < -Math.PI.toFloat()) a += (2.0 * Math.PI).toFloat()
        return a
    }
}

