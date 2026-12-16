package io.github.invinciblexray.andropi.robot.sensors

import io.github.invinciblexray.andropi.bridge.RoverCapabilities
import io.github.invinciblexray.andropi.core.model.Esp32SensorState
import java.util.Locale
import kotlinx.coroutines.flow.MutableStateFlow
import kotlinx.coroutines.flow.StateFlow
import kotlinx.coroutines.flow.asStateFlow
import kotlinx.coroutines.flow.update

/** Effective status of one sensor as shown to the operator. */
enum class SensorHealth {
    /** Detected, ON, and delivering readings. */
    ONLINE,
    /** Detected but turned OFF by the operator (no readings are sent / used). */
    DISABLED,
    /** Not detected by the firmware. */
    ABSENT,
    /** Detected but misbehaving (e.g. encoder noise / interrupt storm). */
    FAULT,
    /** ON and online, but readings stopped arriving. */
    STALE,
    /** Cannot be verified yet (wheel encoder before the wheels have moved). */
    UNVERIFIED,
    /** Hardware found, but the firmware was built without its driver library. */
    NO_DRIVER,
    /** Link down / no capability report yet. */
    UNKNOWN,
}

data class SensorEntry(
    val id: String,
    /** ULTRASONIC, TOF, WHEEL_ENCODER, IMU, PHONE_IMU. */
    val kind: String,
    val label: String,
    val mount: String,
    /** Raw status string from the firmware (null for phone-side sensors). */
    val firmwareStatus: String?,
    /** Operator ON/OFF as last confirmed by the firmware. */
    val enabled: Boolean,
    /** True while an ON/OFF request is in flight (until the next CAPS confirms it). */
    val pending: Boolean = false,
    /** False for sensors that cannot be switched (the phone IMU is the always-on safety default). */
    val switchable: Boolean = true,
    val health: SensorHealth,
    val valueText: String? = null,
    val lastValueAtMs: Long? = null,
)

data class SensorPanelState(
    /** True while a rover link is up. */
    val roverConnected: Boolean = false,
    val firmwareVersion: String? = null,
    val protocolVersion: String? = null,
    val reflexStopM: Float? = null,
    val capsReceivedAtMs: Long? = null,
    val sensors: List<SensorEntry> = emptyList(),
) {
    /** True when the connected firmware never answered GET_CAPS (pre-1.2 firmware). */
    val firmwareWithoutAutoDetect: Boolean get() = roverConnected && capsReceivedAtMs == null
}

/**
 * Single source of truth for the optional rover sensors (protocol 1.2 CAPS) plus the phone IMU.
 *
 * - The firmware decides what is attached (auto-detect) and stores the operator ON/OFF (NVS);
 *   this registry only mirrors it and tracks live values / freshness for the UI.
 * - Unknown is never shown as good: no CAPS -> UNKNOWN, ON but no readings -> STALE.
 * - Pure Kotlin (no Android types) so it is unit-testable.
 */
class SensorRegistry(
    private val staleAfterMs: Long = DEFAULT_STALE_AFTER_MS,
) {
    // Declared before _state: its initializer calls phoneImuEntry(), which reads lastValues.
    private val pendingRequests = mutableMapOf<String, Boolean>()
    private var caps: RoverCapabilities? = null
    private val lastValues = mutableMapOf<String, Pair<String, Long>>()
    private var phoneImuUsable: Boolean? = null
    private var connected = false
    private var capsAtMs: Long? = null

    private val _state = MutableStateFlow(SensorPanelState(sensors = listOf(phoneImuEntry(null, 0L))))
    val state: StateFlow<SensorPanelState> = _state.asStateFlow()

    @Synchronized
    fun onConnected(connected: Boolean, nowMs: Long) {
        if (this.connected == connected) return
        this.connected = connected
        if (!connected) {
            caps = null
            capsAtMs = null
            pendingRequests.clear()
            lastValues.clear()
        }
        publish(nowMs)
    }

    @Synchronized
    fun onCaps(capabilities: RoverCapabilities, nowMs: Long) {
        caps = capabilities
        capsAtMs = nowMs
        connected = true
        // A CAPS line confirms the firmware's ON/OFF: any matching request is settled.
        capabilities.sensors.forEach { cap ->
            if (pendingRequests[cap.id] == cap.enabled) pendingRequests.remove(cap.id)
        }
        publish(nowMs)
    }

    /** Operator flipped a switch; the UI shows "pending" until a CAPS line confirms it. */
    @Synchronized
    fun onEnableRequested(id: String, on: Boolean, nowMs: Long) {
        pendingRequests[id] = on
        publish(nowMs)
    }

    @Synchronized
    fun onTelemetry(state: Esp32SensorState, nowMs: Long) {
        state.ultrasonicFrontM?.let { lastValues[ID_US_FRONT] = fmtM(it) to nowMs }
        state.tofFrontM?.let { lastValues[ID_TOF_FRONT] = fmtM(it) to nowMs }
        if (state.wheelTicksLeft != null && state.wheelTicksRight != null) {
            lastValues[ID_ENC] = "L ${state.wheelTicksLeft} / R ${state.wheelTicksRight} ticks" to nowMs
        }
        if (state.chassisImuPitchDeg != null && state.chassisImuRollDeg != null) {
            lastValues[ID_IMU_EXT] = String.format(
                Locale.US, "pitch %.1f° roll %.1f°", state.chassisImuPitchDeg, state.chassisImuRollDeg,
            ) to nowMs
        }
        publish(nowMs)
    }

    @Synchronized
    fun onPhoneImu(usable: Boolean, pitchDeg: Float?, rollDeg: Float?, nowMs: Long) {
        phoneImuUsable = usable
        if (usable && pitchDeg != null && rollDeg != null) {
            lastValues[ID_PHONE_IMU] =
                String.format(Locale.US, "pitch %.1f° roll %.1f°", pitchDeg, rollDeg) to nowMs
        }
        publish(nowMs)
    }

    /** Re-evaluates staleness without new data (call periodically, e.g. from the UI tick). */
    @Synchronized
    fun refresh(nowMs: Long) = publish(nowMs)

    private fun publish(nowMs: Long) {
        val rover = caps?.sensors.orEmpty().map { cap ->
            val pending = pendingRequests[cap.id]
            val value = lastValues[cap.id]
            val fresh = value != null && nowMs - value.second <= staleAfterMs
            val health = when {
                !connected -> SensorHealth.UNKNOWN
                else -> healthOf(cap.id, cap.status, cap.enabled, fresh)
            }
            SensorEntry(
                id = cap.id,
                kind = cap.kind,
                label = labelOf(cap.id, cap.kind),
                mount = mountOf(cap.id),
                firmwareStatus = cap.status,
                enabled = cap.enabled,
                pending = pending != null && pending != cap.enabled,
                health = health,
                valueText = when {
                    health == SensorHealth.ONLINE && fresh -> value?.first
                    health == SensorHealth.ONLINE && isRange(cap.id) -> "no echo in range"
                    else -> null
                },
                lastValueAtMs = value?.second,
            )
        }
        _state.value = SensorPanelState(
            roverConnected = connected,
            firmwareVersion = caps?.firmwareVersion,
            protocolVersion = caps?.protocolVersion,
            reflexStopM = caps?.reflexStopM,
            capsReceivedAtMs = capsAtMs,
            sensors = listOf(phoneImuEntry(phoneImuUsable, nowMs)) + rover,
        )
    }

    private fun healthOf(id: String, status: String, enabled: Boolean, fresh: Boolean): SensorHealth {
        val fw = when (status.uppercase(Locale.US)) {
            "ONLINE" -> SensorHealth.ONLINE
            "ABSENT" -> SensorHealth.ABSENT
            "FAULT" -> SensorHealth.FAULT
            "UNVERIFIED" -> SensorHealth.UNVERIFIED
            "NO_DRIVER" -> SensorHealth.NO_DRIVER
            else -> SensorHealth.UNKNOWN
        }
        if (fw == SensorHealth.ABSENT || fw == SensorHealth.FAULT || fw == SensorHealth.NO_DRIVER) return fw
        if (!enabled) return SensorHealth.DISABLED
        if (fw == SensorHealth.ONLINE && !fresh && !isRange(id)) return SensorHealth.STALE
        return fw
    }

    private fun phoneImuEntry(usable: Boolean?, nowMs: Long): SensorEntry {
        val value = lastValues[ID_PHONE_IMU]
        val fresh = value != null && nowMs - value.second <= staleAfterMs
        return SensorEntry(
            id = ID_PHONE_IMU,
            kind = "PHONE_IMU",
            label = "Phone IMU (default tilt source)",
            mount = "phone",
            firmwareStatus = null,
            enabled = true,
            switchable = false,
            health = when (usable) {
                null -> SensorHealth.UNKNOWN
                true -> if (fresh) SensorHealth.ONLINE else SensorHealth.STALE
                false -> SensorHealth.STALE
            },
            valueText = if (usable == true && fresh) value?.first else null,
            lastValueAtMs = value?.second,
        )
    }

    companion object {
        const val DEFAULT_STALE_AFTER_MS = 1_000L
        const val ID_PHONE_IMU = "phone_imu"
        const val ID_US_FRONT = "us_front"
        const val ID_TOF_FRONT = "tof_front"
        const val ID_ENC = "enc"
        const val ID_IMU_EXT = "imu_ext"

        private fun isRange(id: String) = id == ID_US_FRONT || id == ID_TOF_FRONT

        private fun fmtM(m: Float) = String.format(Locale.US, "%.2f m", m)

        fun labelOf(id: String, kind: String): String = when (id) {
            ID_US_FRONT -> "Ultrasonic (HC-SR04)"
            ID_TOF_FRONT -> "ToF laser (VL53L0X)"
            ID_ENC -> "Wheel encoders"
            ID_IMU_EXT -> "External IMU (MPU6050)"
            else -> kind
        }

        fun mountOf(id: String): String = when (id) {
            ID_US_FRONT, ID_TOF_FRONT -> "front"
            ID_ENC -> "wheels"
            ID_IMU_EXT -> "chassis"
            else -> "—"
        }
    }
}
