package io.github.invinciblexray.andropi.nav.safety

import io.github.invinciblexray.andropi.core.model.Esp32SensorState
import io.github.invinciblexray.andropi.core.model.PhoneSensorState
import io.github.invinciblexray.andropi.localization.TrackingQuality
import io.github.invinciblexray.andropi.nav.model.NavigationWorldModel
import io.github.invinciblexray.andropi.vision.GeometryTrustLevel

/**
 * What the safety chain (SafetyController, CommandArbiter, NavigationSafetyGate) looks at.
 *
 * The phone's camera and tilt describe the rover only while the phone is mounted on it. In
 * Simulator mode the phone is in the operator's hand, so the caller passes the simulated rover's
 * camera and tilt instead. Those exist only while the simulator's page is open, so manual driving
 * there must not depend on them: [select] then uses the simulated rover's own telemetry. The safety chain itself is the same in both modes: E-STOP, link loss, stale
 * telemetry, range sensors and the rover's own tilt still stop it.
 */
data class RoverSafetyInputs(
    val worldModel: NavigationWorldModel,
    val phone: PhoneSensorState?,
    val visibilityScore: Float?,
) {
    companion object {
        /**
         * @param simulatorMode true only while the transport refuses every peer that is not a simulator.
         * @param hasGoal autonomous driving steers by the camera, so it always keeps every camera check.
         */
        fun select(
            simulatorMode: Boolean,
            hasGoal: Boolean,
            worldModel: NavigationWorldModel,
            phone: PhoneSensorState?,
            visibilityScore: Float?,
            rover: Esp32SensorState?,
        ): RoverSafetyInputs {
            if (!simulatorMode || hasGoal) return RoverSafetyInputs(worldModel, phone, visibilityScore)
            return RoverSafetyInputs(
                worldModel = worldModel.copy(
                    pose = worldModel.pose.copy(trackingState = TrackingQuality.DEGRADED),
                    geometryTrust = GeometryTrustLevel.DEGRADED,
                    // Age of the simulated rover's telemetry: if it stops, the staleness check trips.
                    timestampMs = rover?.timestampMs ?: 0L,
                    semanticObjects = emptyList(),
                ),
                phone = null,
                visibilityScore = null,
            )
        }
    }
}
