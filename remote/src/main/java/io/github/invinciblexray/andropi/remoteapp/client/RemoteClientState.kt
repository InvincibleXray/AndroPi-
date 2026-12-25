package io.github.invinciblexray.andropi.remoteapp.client

import io.github.invinciblexray.andropi.link.ControlMode
import io.github.invinciblexray.andropi.link.LinkLimits
import io.github.invinciblexray.andropi.link.RoverMessage

const val DEFAULT_CONTROL_PORT = 8095
const val DEFAULT_VIDEO_PORT = 8096
const val STATUS_STALE_MS = 1_000L
const val STATUS_LINK_TIMEOUT_MS = 3_000L
const val VIDEO_LATE_MS = 500L
const val VIDEO_STALE_MS = 1_000L
const val ALIVE_INTERVAL_MS = 250L
const val DRIVE_INTERVAL_MS = 100L
const val ESTOP_REPEAT_MS = 100L
const val ESTOP_NO_ANSWER_MS = 1_000L
const val PENDING_TIMEOUT_MS = 3_000L

private const val PAIRING_CODE_LENGTH = 16
private const val PAIRING_BASE32 = "ABCDEFGHIJKLMNOPQRSTUVWXYZ234567"

enum class LinkPhase {
    DISCONNECTED,
    CONNECTING,
    CONNECTED,
    REFUSED,
}

enum class EstopDelivery {
    NONE,
    ASKED,
    NOT_SENT_NO_LINK,
    CONFIRMED_STOPPED,
}

enum class HoldReleaseReason {
    FINGER_UP,
    TOUCH_CANCELLED,
    SECOND_FINGER,
    LEFT_SCREEN,
    BACKGROUND,
    WINDOW_UNFOCUSED,
    DIALOG_OPENED,
    ROTATION,
    MODE_CHANGED,
    STOPPED,
    STATUS_STALE,
    LINK_LOST,
    LOST_DRIVE_RIGHT,
}

data class PendingModeRequest(
    val mode: ControlMode,
    val requestedAtMs: Long,
    val timedOut: Boolean = false,
)

data class PendingClearRequest(
    val stopId: Long,
    val requestedAtMs: Long,
    val timedOut: Boolean = false,
)

class VideoFrameData(
    val frameId: Long,
    val width: Int,
    val height: Int,
    val jpeg: ByteArray,
    val arrivedAtMs: Long,
    val localSeq: Long = 0L,
) {
    override fun equals(other: Any?): Boolean {
        if (this === other) return true
        if (other !is VideoFrameData) return false
        return localSeq == other.localSeq &&
            frameId == other.frameId &&
            width == other.width &&
            height == other.height &&
            arrivedAtMs == other.arrivedAtMs &&
            jpeg.size == other.jpeg.size
    }

    override fun hashCode(): Int {
        var result = localSeq.hashCode()
        result = 31 * result + frameId.hashCode()
        result = 31 * result + width
        result = 31 * result + height
        result = 31 * result + arrivedAtMs.hashCode()
        result = 31 * result + jpeg.size
        return result
    }

    override fun toString(): String =
        "VideoFrameData(localSeq=$localSeq, frameId=$frameId, width=$width, height=$height, bytes=${jpeg.size}, arrivedAtMs=$arrivedAtMs)"
}

data class RoverStatusRecord(
    val status: RoverMessage.Status,
    val arrivedAtMs: Long,
)

data class RemoteClientSnapshot(
    val linkPhase: LinkPhase = LinkPhase.DISCONNECTED,
    val linkDetail: String = "Disconnected",
    val videoPhase: LinkPhase = LinkPhase.DISCONNECTED,
    val videoDetail: String = "No video",
    val canDrive: Boolean = false,
    val sessionId: String? = null,
    val latestStatus: RoverStatusRecord? = null,
    val latestVideo: VideoFrameData? = null,
    val droppedVideoFrames: Long = 0L,
    val estopDelivery: EstopDelivery = EstopDelivery.NONE,
    val estopMessage: String? = null,
    val estopPending: Boolean = false,
    val pendingMode: PendingModeRequest? = null,
    val pendingClear: PendingClearRequest? = null,
    val driveHeld: Boolean = false,
    val heldLinear: Double = 0.0,
    val heldAngular: Double = 0.0,
    val mustLiftBeforeDrive: Boolean = false,
    val lastReleaseReason: HoldReleaseReason? = null,
    val lastSentAtMs: Long? = null,
)

fun RemoteClientSnapshot.statusAgeMs(nowMs: Long): Long? =
    latestStatus?.let { clampAgeMs(nowMs, it.arrivedAtMs) }

fun RemoteClientSnapshot.isStatusFresh(nowMs: Long): Boolean {
    val age = statusAgeMs(nowMs) ?: return false
    return age <= STATUS_STALE_MS
}

fun RemoteClientSnapshot.videoAgeMs(nowMs: Long): Long? =
    latestVideo?.let { clampAgeMs(nowMs, it.arrivedAtMs) }

fun RemoteClientSnapshot.isVideoLate(nowMs: Long): Boolean {
    val age = videoAgeMs(nowMs) ?: return false
    return age > VIDEO_LATE_MS
}

fun RemoteClientSnapshot.isVideoStale(nowMs: Long): Boolean {
    val age = videoAgeMs(nowMs) ?: return false
    return age > VIDEO_STALE_MS
}

fun RemoteClientSnapshot.canDriveNow(nowMs: Long): Boolean =
    driveBlockReason(nowMs) == null

fun RemoteClientSnapshot.driveBlockReason(nowMs: Long): String? {
    if (linkPhase != LinkPhase.CONNECTED) return "No link"
    if (!canDrive) return "View only"
    val record = latestStatus ?: return "No fresh status"
    if (clampAgeMs(nowMs, record.arrivedAtMs) > STATUS_STALE_MS) return "No fresh status"
    if (estopPending) return "Stop asked"
    if (record.status.isStopped) return "Stopped"
    if (record.status.mode != ControlMode.MANUAL) return "Autonomous mode"
    if (mustLiftBeforeDrive) return "Lift finger first"
    return null
}

data class AddressValidation(
    val host: String,
    val isValid: Boolean,
    val error: String? = null,
)

data class CodeValidation(
    val normalized: String,
    val grouped: String,
    val invalidChars: String,
    val isComplete: Boolean,
    val isValid: Boolean,
    val error: String? = null,
) {
    override fun toString(): String =
        "CodeValidation(length=${normalized.length}, invalidCount=${invalidChars.length}, isComplete=$isComplete, isValid=$isValid, hasError=${error != null})"
}

fun validatePairingAddress(raw: String): AddressValidation {
    val trimmed = raw.trim()
    if (trimmed.isEmpty()) {
        return AddressValidation("", isValid = false, error = "Enter the rover address")
    }
    if (trimmed.any { it.code < 0x20 || it.code == 0x7F }) {
        return AddressValidation("", isValid = false, error = "Address has invalid characters")
    }
    if (trimmed.any { it.isWhitespace() }) {
        return AddressValidation("", isValid = false, error = "Address cannot contain spaces")
    }
    if (trimmed.contains("://")) {
        return AddressValidation("", isValid = false, error = "Enter only the IP or hostname, without http://")
    }
    if (trimmed.any { it == '/' || it == '?' || it == '#' || it == '@' }) {
        return AddressValidation("", isValid = false, error = "Enter only the IP or hostname")
    }
    if (trimmed.length > 253) {
        return AddressValidation("", isValid = false, error = "Address is too long")
    }

    if (trimmed.startsWith('[')) {
        val closeIdx = trimmed.indexOf(']')
        if (closeIdx < 0) {
            return AddressValidation("", isValid = false, error = "Missing closing bracket in IPv6 address")
        }
        if (closeIdx != trimmed.lastIndex) {
            val rest = trimmed.substring(closeIdx + 1)
            val msg = if (rest.startsWith(':')) "Do not include a port number" else "Invalid IPv6 address"
            return AddressValidation("", isValid = false, error = msg)
        }
        val inner = trimmed.substring(1, closeIdx)
        return if (isValidIpv6(inner)) {
            AddressValidation(inner, isValid = true)
        } else {
            AddressValidation("", isValid = false, error = "Invalid IPv6 address")
        }
    }

    if (trimmed.contains('[') || trimmed.contains(']')) {
        return AddressValidation("", isValid = false, error = "Invalid brackets in address")
    }

    val colonCount = trimmed.count { it == ':' }
    if (colonCount == 1) {
        return AddressValidation("", isValid = false, error = "Do not include a port number")
    }
    if (colonCount > 1) {
        return if (isValidIpv6(trimmed)) {
            AddressValidation(trimmed, isValid = true)
        } else {
            AddressValidation("", isValid = false, error = "Invalid IPv6 address")
        }
    }

    if (trimmed.all { it in '0'..'9' || it == '.' }) {
        return if (isValidIpv4(trimmed)) {
            AddressValidation(trimmed, isValid = true)
        } else {
            AddressValidation("", isValid = false, error = "Invalid IPv4 address")
        }
    }

    return if (isValidHostname(trimmed)) {
        AddressValidation(trimmed, isValid = true)
    } else {
        AddressValidation("", isValid = false, error = "Invalid hostname")
    }
}

fun validatePairingCodeInput(raw: String): CodeValidation {
    val stripped = stripAndUppercaseCode(raw)
    val invalidBuilder = StringBuilder()
    for (c in stripped) {
        if (PAIRING_BASE32.indexOf(c) < 0 && invalidBuilder.indexOf(c) < 0) {
            invalidBuilder.append(c)
        }
    }
    val invalidChars = invalidBuilder.toString()
    val grouped = groupEveryFour(stripped.take(PAIRING_CODE_LENGTH))
    val isComplete = stripped.length == PAIRING_CODE_LENGTH
    val isValid = isComplete && invalidChars.isEmpty()

    val error = when {
        invalidChars.isNotEmpty() -> {
            val safeChars = invalidChars
                .map { if (it.code < 0x20 || it.code == 0x7F) '?' else it }
                .joinToString(" ")
            "Invalid character(s): $safeChars (use A-Z and 2-7)"
        }
        stripped.length > PAIRING_CODE_LENGTH -> "Code must be 16 characters (${stripped.length} entered)"
        stripped.isEmpty() -> "Enter the 16-character code from the rover"
        !isComplete -> "${stripped.length}/16 characters"
        else -> null
    }

    return CodeValidation(
        normalized = stripped,
        grouped = grouped,
        invalidChars = invalidChars,
        isComplete = isComplete,
        isValid = isValid,
        error = error,
    )
}

fun formatCodeGrouped(raw: String): String {
    val stripped = stripAndUppercaseCode(raw).take(PAIRING_CODE_LENGTH)
    return groupEveryFour(stripped)
}

fun sanitizeRemoteId(raw: String): String {
    val out = StringBuilder(LinkLimits.MAX_REMOTE_ID_LENGTH)
    for (c in raw.trim()) {
        if (out.length >= LinkLimits.MAX_REMOTE_ID_LENGTH) break
        val valid = isValidRemoteIdChar(c)
        out.append(if (valid) c else '-')
    }
    return out.toString().trim('-').ifEmpty { "remote" }
}

internal fun isValidRemoteIdStrict(id: String): Boolean {
    if (id.isEmpty() || id.length > LinkLimits.MAX_REMOTE_ID_LENGTH) return false
    return id.all(::isValidRemoteIdChar)
}

internal fun clampAgeMs(nowMs: Long, thenMs: Long): Long {
    if (nowMs <= thenMs) return 0L
    val diff = nowMs - thenMs
    return if (diff < 0L) Long.MAX_VALUE else diff
}

internal fun saturatingAddMs(a: Long, b: Long): Long {
    val sum = a + b
    return if (((a xor sum) and (b xor sum)) < 0L) {
        if (a < 0L) Long.MIN_VALUE else Long.MAX_VALUE
    } else {
        sum
    }
}

private fun isValidRemoteIdChar(c: Char): Boolean =
    c in 'A'..'Z' || c in 'a'..'z' || c in '0'..'9' ||
        c == '.' || c == '_' || c == ':' || c == '-'

private fun stripAndUppercaseCode(raw: String): String {
    val out = StringBuilder(raw.length)
    for (c in raw) {
        if (c == ' ' || c == '-') continue
        out.append(if (c in 'a'..'z') c - ('a' - 'A') else c)
    }
    return out.toString()
}

private fun groupEveryFour(chars: String): String {
    if (chars.isEmpty()) return ""
    val out = StringBuilder(chars.length + (chars.length - 1) / 4)
    for (i in chars.indices) {
        if (i > 0 && i % 4 == 0) out.append('-')
        out.append(chars[i])
    }
    return out.toString()
}

private fun isValidIpv4(value: String): Boolean {
    if (value.isEmpty() || value.startsWith('.') || value.endsWith('.')) return false
    val parts = value.split('.')
    if (parts.size != 4) return false
    for (part in parts) {
        if (part.isEmpty() || part.length > 3) return false
        if (part.length > 1 && part[0] == '0') return false
        if (!part.all { it in '0'..'9' }) return false
        val num = part.toIntOrNull() ?: return false
        if (num !in 0..255) return false
    }
    return true
}

private fun isValidIpv6(value: String): Boolean {
    if (value.isEmpty() || value.contains(":::")) return false
    val doubleColonParts = value.split("::")
    if (doubleColonParts.size > 2) return false
    val hasCompression = doubleColonParts.size == 2

    val left = if (doubleColonParts[0].isEmpty()) emptyList() else doubleColonParts[0].split(':')
    val right = if (!hasCompression || doubleColonParts[1].isEmpty()) {
        emptyList()
    } else {
        doubleColonParts[1].split(':')
    }

    var totalHextets = 0
    for (part in left) {
        if (!isValidIpv6Group(part)) return false
        totalHextets += 1
    }
    for (i in right.indices) {
        val part = right[i]
        if (i == right.lastIndex && part.contains('.')) {
            if (!isValidIpv4(part)) return false
            totalHextets += 2
        } else {
            if (!isValidIpv6Group(part)) return false
            totalHextets += 1
        }
    }
    if (!hasCompression && left.isNotEmpty() && left.last().contains('.')) {
        return false
    }
    return if (hasCompression) totalHextets < 8 else totalHextets == 8
}

private fun isValidIpv6Group(group: String): Boolean {
    if (group.isEmpty() || group.length > 4) return false
    return group.all { it in '0'..'9' || it in 'a'..'f' || it in 'A'..'F' }
}

private fun isValidHostname(value: String): Boolean {
    if (value.isEmpty() || value.startsWith('.') || value.endsWith('.')) return false
    val labels = value.split('.')
    for (label in labels) {
        if (label.isEmpty() || label.length > 63) return false
        if (label.startsWith('-') || label.endsWith('-')) return false
        if (!label.all { it in 'A'..'Z' || it in 'a'..'z' || it in '0'..'9' || it == '-' }) return false
    }
    if (labels.last().all { it in '0'..'9' }) return false
    return true
}
