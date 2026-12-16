package io.github.invinciblexray.andropi.perception

import io.github.invinciblexray.andropi.core.ImuReading
import io.github.invinciblexray.andropi.core.RawDetectedObject
import io.github.invinciblexray.andropi.core.TrackedObject

/**
 * Supported object tracker implementations in AndroPi.
 */
enum class TrackerType(val label: String) {
    BYTE_TRACK("ByteTrack (IMU-CMC)"),
}

/**
 * Interface for multi-object tracking in the perception pipeline.
 */
interface Tracker {
    val trackerType: TrackerType

    fun update(
        detections: List<RawDetectedObject>,
        cameraHfovDeg: Float,
        cameraVfovDeg: Float,
        cameraHeightM: Float,
        imuPitchDeg: Float,
        imuReading: ImuReading = ImuReading(),
        nowMs: Long = System.currentTimeMillis(),
    ): List<TrackedObject>

    fun reset()
}

