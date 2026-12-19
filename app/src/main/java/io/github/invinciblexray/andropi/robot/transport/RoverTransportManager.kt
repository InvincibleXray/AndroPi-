package io.github.invinciblexray.andropi.robot.transport

import io.github.invinciblexray.andropi.bridge.BridgeCodec
import io.github.invinciblexray.andropi.core.model.Esp32SensorState
import io.github.invinciblexray.andropi.core.model.MotionCommand
import kotlinx.coroutines.CoroutineScope
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.SupervisorJob
import kotlinx.coroutines.flow.Flow
import kotlinx.coroutines.flow.MutableSharedFlow
import kotlinx.coroutines.flow.MutableStateFlow
import kotlinx.coroutines.flow.StateFlow
import kotlinx.coroutines.flow.asSharedFlow
import kotlinx.coroutines.flow.asStateFlow
import kotlinx.coroutines.launch

/**
 * Observable state of the active rover transport link.
 */
enum class ActiveTransportState {
    DISCONNECTED,
    USB_ACTIVE,
    WIFI_ACTIVE,
}

/**
 * Unified rover transport coordinator implementing [RobotTransport].
 *
 * Enforces deterministic failover and single-source-of-truth transport semantics:
 * 1. USB ([usbTransport]) is always preferred when connected and healthy.
 * 2. Wi-Fi ([wifiTransport]) is selected as fallback only when USB is disconnected/unavailable.
 * 3. When neither transport is connected, enters [ActiveTransportState.DISCONNECTED] / [TransportStatus.Disconnected].
 * 4. Only the currently active transport may transmit commands or forward telemetry.
 * 5. In simulator mode ([setSimulatorMode]) USB is never opened, used or written to.
 */
class RoverTransportManager(
    val usbTransport: RobotTransport,
    val wifiTransport: RobotTransport? = null,
    private val scope: CoroutineScope = CoroutineScope(SupervisorJob() + Dispatchers.Default),
) : RobotTransport {

    private val _activeTransport = MutableStateFlow<RobotTransport?>(null)
    val activeTransport: StateFlow<RobotTransport?> = _activeTransport.asStateFlow()

    private val _activeState = MutableStateFlow(ActiveTransportState.DISCONNECTED)
    val activeState: StateFlow<ActiveTransportState> = _activeState.asStateFlow()

    private val _status = MutableStateFlow<TransportStatus>(TransportStatus.Disconnected)
    override val status: StateFlow<TransportStatus> = _status.asStateFlow()

    private val _rawLines = MutableSharedFlow<String>(extraBufferCapacity = 64)
    override val rawLines: Flow<String> = _rawLines.asSharedFlow()

    private val _telemetry = MutableSharedFlow<Esp32SensorState>(replay = 1, extraBufferCapacity = 64)
    override val telemetry: Flow<Esp32SensorState> = _telemetry.asSharedFlow()

    @Volatile
    var latestTelemetry: Esp32SensorState? = null
        private set

    @Volatile
    var simulatorMode: Boolean = false
        private set

    /**
     * Switches between the real rover and the PC simulator. The old link gets a STOP and is closed
     * before [configureWifi] points the Wi-Fi transport at its new peer.
     */
    suspend fun setSimulatorMode(enabled: Boolean, configureWifi: () -> Unit) {
        val stopJson = BridgeCodec.encodeCommand("STOP", 0.0f)
        for (link in listOfNotNull(usbTransport, wifiTransport)) {
            if (link.status.value.isConnected) runCatching { link.sendRaw(stopJson) }
        }
        // Entering: block USB first. Leaving: unblock it only once the simulator link is gone.
        if (enabled) simulatorMode = true
        usbTransport.close()
        wifiTransport?.close()
        configureWifi()
        simulatorMode = enabled
        reconcileActiveTransport()
    }

    override val name: String
        get() = _activeTransport.value?.name ?: usbTransport.name

    override val type: TransportType
        get() = if (simulatorMode) TransportType.MOCK else _activeTransport.value?.type ?: usbTransport.type

    init {
        // Observe USB transport status
        scope.launch {
            usbTransport.status.collect {
                reconcileActiveTransport()
            }
        }

        // Observe Wi-Fi fallback transport status
        if (wifiTransport != null) {
            scope.launch {
                wifiTransport.status.collect {
                    reconcileActiveTransport()
                }
            }
        }

        // Forward raw lines only when emitted by the currently active transport
        scope.launch {
            usbTransport.rawLines.collect { line ->
                reconcileActiveTransport()
                if (_activeTransport.value === usbTransport) {
                    _rawLines.emit(line)
                }
            }
        }
        if (wifiTransport != null) {
            scope.launch {
                wifiTransport.rawLines.collect { line ->
                    reconcileActiveTransport()
                    if (_activeTransport.value === wifiTransport) {
                        _rawLines.emit(line)
                    }
                }
            }
        }

        // Forward parsed domain telemetry only when emitted by the currently active transport
        scope.launch {
            usbTransport.telemetry.collect { state ->
                reconcileActiveTransport()
                if (_activeTransport.value === usbTransport) {
                    latestTelemetry = state
                    _telemetry.emit(state)
                }
            }
        }
        if (wifiTransport != null) {
            scope.launch {
                wifiTransport.telemetry.collect { state ->
                    reconcileActiveTransport()
                    if (_activeTransport.value === wifiTransport) {
                        latestTelemetry = state
                        _telemetry.emit(state)
                    }
                }
            }
        }

        reconcileActiveTransport()
    }

    /**
     * Evaluates transport health and updates the authoritative active transport.
     */
    @Synchronized
    fun reconcileActiveTransport() {
        val usbStatus = usbTransport.status.value
        val wifiStatus = wifiTransport?.status?.value
        val previousTransport = _activeTransport.value

        val newActive: RobotTransport?
        val newState: ActiveTransportState
        val newStatus: TransportStatus

        when {
            !simulatorMode && usbStatus.isConnected -> {
                newActive = usbTransport
                newState = ActiveTransportState.USB_ACTIVE
                newStatus = usbStatus
            }
            wifiTransport != null && wifiStatus?.isConnected == true -> {
                newActive = wifiTransport
                newState = ActiveTransportState.WIFI_ACTIVE
                newStatus = wifiStatus
            }
            else -> {
                newActive = null
                newState = ActiveTransportState.DISCONNECTED
                newStatus = when {
                    !simulatorMode && usbStatus is TransportStatus.Connecting -> usbStatus
                    wifiStatus is TransportStatus.Connecting -> wifiStatus
                    !simulatorMode && usbStatus is TransportStatus.Error -> usbStatus
                    wifiStatus is TransportStatus.Error -> wifiStatus
                    else -> TransportStatus.Disconnected
                }
            }
        }

        _activeTransport.value = newActive
        _activeState.value = newState
        _status.value = newStatus

        if (newActive == null || previousTransport !== newActive) {
            latestTelemetry = null
        }

        // Safety invariant on active transport change: issue STOP to prevent stale motion carry-over
        if (previousTransport != null && previousTransport !== newActive) {
            val stopJson = BridgeCodec.encodeCommand("STOP", 0.0f)
            scope.launch {
                if (previousTransport.status.value.isConnected) {
                    runCatching { previousTransport.sendRaw(stopJson) }
                }
                if (newActive != null && newActive.status.value.isConnected) {
                    runCatching { newActive.sendRaw(stopJson) }
                }
            }
        }
    }

    override suspend fun open(): Boolean {
        val usbOpened = !simulatorMode && usbTransport.open()
        if (usbOpened && !simulatorMode && usbTransport.status.value.isConnected) {
            reconcileActiveTransport()
            return true
        }
        val wifiOpened = wifiTransport?.open() ?: false
        reconcileActiveTransport()
        return usbOpened || wifiOpened
    }

    override suspend fun sendCommand(command: MotionCommand): Boolean {
        reconcileActiveTransport()
        val current = _activeTransport.value ?: return false
        if (!current.status.value.isConnected) return false
        return current.sendCommand(command)
    }

    override suspend fun sendRaw(line: String): Boolean {
        reconcileActiveTransport()
        val current = _activeTransport.value ?: return false
        if (!current.status.value.isConnected) return false
        return current.sendRaw(line)
    }

    override fun close() {
        usbTransport.close()
        wifiTransport?.close()
        reconcileActiveTransport()
    }
}

