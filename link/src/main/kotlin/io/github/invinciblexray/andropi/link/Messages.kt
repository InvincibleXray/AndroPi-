package io.github.invinciblexray.andropi.link

import kotlinx.serialization.SerialName
import kotlinx.serialization.Serializable
import kotlinx.serialization.SerializationException
import kotlinx.serialization.json.Json

object LinkLimits {
    const val MAX_FRAME_BYTES = 16 * 1024
    const val NONCE_BYTES = 32
    const val MAC_BYTES = 32
    const val SESSION_ID_BYTES = 16
    const val MAX_REMOTE_ID_LENGTH = 64
    const val MAX_TEXT_LENGTH = 512
    const val MAX_REASON_LENGTH = 256
    const val MAX_SPEED_ABS = 10.0
    const val MAX_VIDEO_DIMENSION = 4096
    const val MAX_VIDEO_FRAME_BYTES = 2 * 1024 * 1024
}

@Serializable
enum class ControlMode {
    MANUAL,
    AUTONOMOUS,
}

@Serializable
sealed class RemoteMessage {
    abstract fun validationError(): String?

    val isValid: Boolean
        get() = validationError() == null

    @Serializable
    @SerialName("hello")
    data class Hello(
        val remoteId: String,
        val clientNonce: String,
    ) : RemoteMessage() {
        override fun validationError(): String? {
            if (!isValidRemoteId(remoteId)) return "Invalid remoteId"
            if (Crypto.decodeHexOrNull(clientNonce, LinkLimits.NONCE_BYTES) == null) return "Invalid clientNonce"
            return null
        }
    }

    @Serializable
    @SerialName("drive")
    data class Drive(
        val linear: Double,
        val angular: Double,
    ) : RemoteMessage() {
        override fun validationError(): String? {
            if (!linear.isFinite() || linear < -1.0 || linear > 1.0) return "linear out of range"
            if (!angular.isFinite() || angular < -1.0 || angular > 1.0) return "angular out of range"
            return null
        }
    }

    @Serializable
    @SerialName("emergency_stop")
    data object EmergencyStop : RemoteMessage() {
        override fun validationError(): String? = null
    }

    @Serializable
    @SerialName("clear_emergency_stop")
    data class ClearEmergencyStop(
        val stopId: Long,
    ) : RemoteMessage() {
        override fun validationError(): String? =
            if (stopId < 1L) "stopId must be positive" else null
    }

    @Serializable
    @SerialName("set_mode")
    data class SetMode(
        val mode: ControlMode,
    ) : RemoteMessage() {
        override fun validationError(): String? = null
    }

    @Serializable
    @SerialName("watch_video")
    data class WatchVideo(
        val on: Boolean,
    ) : RemoteMessage() {
        override fun validationError(): String? = null
    }

    @Serializable
    @SerialName("alive")
    data object Alive : RemoteMessage() {
        override fun validationError(): String? = null
    }
}

@Serializable
sealed class RoverMessage {
    abstract fun validationError(): String?

    val isValid: Boolean
        get() = validationError() == null

    @Serializable
    @SerialName("challenge")
    data class Challenge(
        val serverNonce: String,
        val serverProof: String,
    ) : RoverMessage() {
        override fun validationError(): String? {
            if (Crypto.decodeHexOrNull(serverNonce, LinkLimits.NONCE_BYTES) == null) return "Invalid serverNonce"
            if (Crypto.decodeHexOrNull(serverProof, LinkLimits.MAC_BYTES) == null) return "Invalid serverProof"
            return null
        }
    }

    @Serializable
    @SerialName("welcome")
    data class Welcome(
        val remoteId: String,
        val canDrive: Boolean,
        val sessionId: String,
    ) : RoverMessage() {
        override fun validationError(): String? {
            if (!isValidRemoteId(remoteId)) return "Invalid remoteId"
            if (Crypto.decodeHexOrNull(sessionId, LinkLimits.SESSION_ID_BYTES) == null) return "Invalid sessionId"
            return null
        }
    }

    @Serializable
    @SerialName("refused")
    data class Refused(
        val reason: String,
    ) : RoverMessage() {
        override fun validationError(): String? =
            if (reason.isEmpty() || reason.length > LinkLimits.MAX_REASON_LENGTH) "Invalid reason" else null
    }

    @Serializable
    @SerialName("status")
    data class Status(
        val mode: ControlMode,
        val isStopped: Boolean,
        val stopId: Long,
        val battery: Int? = null,
        val speed: Double,
        val text: String,
        val hasGoal: Boolean,
    ) : RoverMessage() {
        override fun validationError(): String? {
            if (stopId < 0L) return "Invalid stopId"
            if (battery != null && (battery < 0 || battery > 100)) return "battery out of range"
            if (!speed.isFinite() || speed < -LinkLimits.MAX_SPEED_ABS || speed > LinkLimits.MAX_SPEED_ABS) {
                return "speed out of range"
            }
            if (text.length > LinkLimits.MAX_TEXT_LENGTH) return "text too long"
            return null
        }
    }

    @Serializable
    @SerialName("video_frame")
    data class VideoFrame(
        val frameId: Long,
        val timestampMs: Long,
        val width: Int,
        val height: Int,
        val sizeBytes: Int,
        val format: String = "jpeg",
        val sha256: String = "",
    ) : RoverMessage() {
        override fun validationError(): String? {
            if (frameId < 0L) return "Invalid frameId"
            if (timestampMs < 0L) return "Invalid timestampMs"
            if (width !in 1..LinkLimits.MAX_VIDEO_DIMENSION) return "Invalid width"
            if (height !in 1..LinkLimits.MAX_VIDEO_DIMENSION) return "Invalid height"
            if (sizeBytes !in 1..LinkLimits.MAX_VIDEO_FRAME_BYTES) return "Invalid sizeBytes"
            if (format.isEmpty() || format.length > 16 || !format.all { it in 'a'..'z' || it in '0'..'9' }) {
                return "Invalid format"
            }
            if (sha256.isNotEmpty() && Crypto.decodeHexOrNull(sha256, LinkLimits.MAC_BYTES) == null) {
                return "Invalid sha256"
            }
            return null
        }
    }
}

object LinkJson {
    internal val json: Json = Json {
        ignoreUnknownKeys = false
        isLenient = false
        allowSpecialFloatingPointValues = false
        allowStructuredMapKeys = false
        encodeDefaults = true
        coerceInputValues = false
    }

    fun encodeRemote(message: RemoteMessage): String {
        val error = message.validationError()
        if (error != null) throw IllegalArgumentException(error)
        return json.encodeToString(RemoteMessage.serializer(), message)
    }

    fun encodeRover(message: RoverMessage): String {
        val error = message.validationError()
        if (error != null) throw IllegalArgumentException(error)
        return json.encodeToString(RoverMessage.serializer(), message)
    }

    fun decodeRemoteOrNull(raw: String): RemoteMessage? {
        if (raw.length > LinkLimits.MAX_FRAME_BYTES) return null
        val decoded = try {
            json.decodeFromString(RemoteMessage.serializer(), raw)
        } catch (_: SerializationException) {
            return null
        } catch (_: IllegalArgumentException) {
            return null
        }
        return if (decoded.isValid) decoded else null
    }

    fun decodeRoverOrNull(raw: String): RoverMessage? {
        if (raw.length > LinkLimits.MAX_FRAME_BYTES) return null
        val decoded = try {
            json.decodeFromString(RoverMessage.serializer(), raw)
        } catch (_: SerializationException) {
            return null
        } catch (_: IllegalArgumentException) {
            return null
        }
        return if (decoded.isValid) decoded else null
    }
}

internal fun isValidRemoteId(id: String): Boolean {
    if (id.isEmpty() || id.length > LinkLimits.MAX_REMOTE_ID_LENGTH) return false
    return id.all { c ->
        c in 'A'..'Z' || c in 'a'..'z' || c in '0'..'9' || c == '.' || c == '_' || c == ':' || c == '-'
    }
}
