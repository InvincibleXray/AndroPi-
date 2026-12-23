package io.github.invinciblexray.andropi.nav.model

import io.github.invinciblexray.andropi.core.model.RoverSize
import io.github.invinciblexray.andropi.localization.LocalPose
import io.github.invinciblexray.andropi.localization.TrackingQuality
import io.github.invinciblexray.andropi.mapping.LocalMapState
import io.github.invinciblexray.andropi.mapping.LocalSpatialMap
import io.github.invinciblexray.andropi.vision.GeometryTrustLevel
import io.github.invinciblexray.andropi.vision.MotionState
import io.github.invinciblexray.andropi.vision.RecommendedCorridor
import io.github.invinciblexray.andropi.vision.RegionalTtcResult

/**
 * Aggregated navigation world model capturing spatial, perceptual, and kinematic state.
 *
 * Planners and motion controllers consume this interpreted world model rather than
 * raw camera frames or raw IMU streams.
 */
data class NavigationWorldModel(
    val pose: LocalPose = LocalPose.ORIGIN,
    val spatialMap: LocalSpatialMap,
    val mapSummary: LocalMapState = LocalMapState(),
    val geometryTrust: GeometryTrustLevel = GeometryTrustLevel.UNTRUSTED,
    val motionState: MotionState = MotionState.UNKNOWN,
    val recommendedCorridor: RecommendedCorridor = RecommendedCorridor.CENTER,
    val ttcResult: RegionalTtcResult? = null,
    val visualConfidence: Float = 0.0f,
    val timestampMs: Long = System.currentTimeMillis(),
    val roverSize: RoverSize = RoverSize(),
    val safetyMarginM: Float = 0.15f,
    val semanticObjects: List<WorldObject> = emptyList(),
    /** Operator text when the camera pictures cannot be used at all. */
    val visionProblem: String? = null,
    /** The way straight ahead is closed only by a thing whose place was measured, and the picture is good. */
    val isKnownThingAhead: Boolean = false,
    /** This picture says nothing about the way ahead: no speed was measured, and nothing hints at a thing there. */
    val isWayAheadUnmeasured: Boolean = false,
    /** Taken standing still: that the way ahead is free is an allowance for the first centimetres, not a measurement. */
    val isStandingAllowance: Boolean = false,
    /** The geometry is untrusted only because there is hardly a point to follow; the heading comes from the gyro and is good. */
    val isNothingToFollow: Boolean = false,
    /** Where upright things near it meet the floor, from the middle of the rover. Only to choose where to go; it opens nothing. */
    val wallFeet: io.github.invinciblexray.andropi.vision.WallFoot.Seen? = null,
    /** Where the rover was when that picture was taken; [pose] is already turned on to now. */
    val wallFeetPose: LocalPose? = null,
    /** Operator text when something else than the picture itself closed the way ahead. */
    val wayClosedBy: String? = null,
) {
    /** Combined collision radius for footprint inflation. */
    val inflationRadiusM: Float
        get() = (maxOf(roverSize.widthM, roverSize.lengthM) / 2.0f) + safetyMarginM

    /** True if localization is tracking normally or safely degraded with sufficient confidence. */
    val isLocalizationValid: Boolean
        get() = pose.trackingState == TrackingQuality.TRACKING ||
                (pose.trackingState == TrackingQuality.DEGRADED && pose.confidence >= 0.40f)

    /** Checks whether the world model observations are too stale to navigate safely. */
    fun isStale(nowMs: Long = System.currentTimeMillis(), maxAgeMs: Long = 1000L): Boolean {
        return (nowMs - timestampMs) > maxAgeMs
    }

    /** True if the rover can safely proceed with autonomous navigation. */
    val isNavigable: Boolean
        get() = isLocalizationValid &&
                geometryTrust != GeometryTrustLevel.UNTRUSTED &&
                !isStale()
}

