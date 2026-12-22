package io.github.invinciblexray.andropi.flight

import io.github.invinciblexray.andropi.core.ImuReading
import io.github.invinciblexray.andropi.core.model.CameraFrame
import io.github.invinciblexray.andropi.core.model.CameraGeometry
import io.github.invinciblexray.andropi.core.model.CommandedMotion
import io.github.invinciblexray.andropi.localization.LocalPose
import io.github.invinciblexray.andropi.vision.CameraTurn
import io.github.invinciblexray.andropi.vision.GeometricVisionResult

/**
 * Sits between the vision and its sources and remembers what it was given for the picture in hand.
 * All calls come from the thread that runs the vision.
 */
class FlightTap(private val recorder: FlightRecorder, private val nowMs: () -> Long = System::currentTimeMillis) {
    private val turns = ArrayList<FlightTurn>()
    private var camera: CameraGeometry? = null
    private var command: FlightCommand? = null

    fun begin() {
        turns.clear()
        camera = null
        command = null
    }

    fun turn(fromNs: Long, toNs: Long, turn: CameraTurn?): CameraTurn? =
        turn.also { turns.add(FlightTurn(fromNs, toNs, it?.yawRad, it?.pitchRad ?: 0.0, it?.rollRad ?: 0.0)) }

    fun camera(geometry: CameraGeometry?): CameraGeometry? = geometry.also { camera = it }

    fun command(motion: CommandedMotion?): CommandedMotion? = motion.also { command = it?.let { c -> FlightCommand.of(c, nowMs()) } }

    /** [jpegIsSource]: the vision worked on that JPEG itself, not on a better picture it was made from. */
    fun end(picture: CameraFrame, jpegIsSource: Boolean, imu: ImuReading?, result: GeometricVisionResult?, pose: LocalPose, speedMps: Float?) {
        if (!recorder.isRecording) return
        recorder.frame(
            FlightFrame(
                seq = picture.sequenceNumber, tNs = picture.timestampNs, w = picture.width, h = picture.height, rotation = picture.rotationDegrees,
                imu = imu?.let(FlightImu::of), turns = turns.toList(), camera = camera?.let(FlightCamera::of), command = command,
                result = result?.let { result(it, pose, speedMps) },
            ),
            jpeg = picture.jpegData.takeIf { jpegIsSource },
            luma = if (jpegIsSource) null else picture.luma,
        )
    }

    companion object {
        fun result(r: GeometricVisionResult, pose: LocalPose, speedMps: Float?) = FlightResult(
            x = pose.xM, y = pose.yM, yawDeg = pose.yawDeg, tracking = pose.trackingState.name, motion = r.motionState.name, trust = r.geometryTrust.name,
            inliers = r.inlierCount, speedMps = speedMps, corridor = r.recommendedCorridor.name, ttcSec = r.ttcResult.minTtcSec, ms = r.processingTimeMs,
        )
    }
}
