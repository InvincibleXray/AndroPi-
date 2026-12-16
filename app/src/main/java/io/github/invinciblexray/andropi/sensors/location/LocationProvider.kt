package io.github.invinciblexray.andropi.sensors.location

import io.github.invinciblexray.andropi.core.LocationReading
import io.github.invinciblexray.andropi.sensors.base.SensorProvider

/**
 * Interface for GNSS / location providers.
 */
interface LocationProvider : SensorProvider<LocationReading> {
    /** Checks whether location permissions are granted. */
    fun hasPermission(): Boolean
}

