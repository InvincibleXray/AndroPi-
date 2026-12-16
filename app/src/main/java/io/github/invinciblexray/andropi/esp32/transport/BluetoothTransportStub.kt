package io.github.invinciblexray.andropi.esp32.transport

import io.github.invinciblexray.andropi.core.model.Esp32SensorState
import io.github.invinciblexray.andropi.core.model.MotionCommand
import io.github.invinciblexray.andropi.robot.transport.RobotTransport
import io.github.invinciblexray.andropi.robot.transport.TransportStatus
import io.github.invinciblexray.andropi.robot.transport.TransportType
import kotlinx.coroutines.flow.Flow
import kotlinx.coroutines.flow.MutableSharedFlow
import kotlinx.coroutines.flow.MutableStateFlow
import kotlinx.coroutines.flow.StateFlow
import kotlinx.coroutines.flow.asSharedFlow
import kotlinx.coroutines.flow.asStateFlow

/**
 * Extension point for future Bluetooth Classic SPP / Bluetooth Low Energy (BLE) link.
 */
class BluetoothTransportStub(
    val deviceAddress: String? = null,
) : RobotTransport {

    override val name: String = "ESP32 over Bluetooth"
    override val type: TransportType = TransportType.BLUETOOTH

    private val _status = MutableStateFlow<TransportStatus>(TransportStatus.Disconnected)
    override val status: StateFlow<TransportStatus> = _status.asStateFlow()

    private val _rawLines = MutableSharedFlow<String>()
    override val rawLines: Flow<String> = _rawLines.asSharedFlow()

    private val _telemetry = MutableSharedFlow<Esp32SensorState>()
    override val telemetry: Flow<Esp32SensorState> = _telemetry.asSharedFlow()

    override suspend fun open(): Boolean {
        _status.value = TransportStatus.Error("Bluetooth transport not configured (Phase 2 extension point)")
        return false
    }

    override suspend fun sendCommand(command: MotionCommand): Boolean = false

    override suspend fun sendRaw(line: String): Boolean = false

    override fun close() {
        _status.value = TransportStatus.Disconnected
    }
}

