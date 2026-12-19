package io.github.invinciblexray.andropi.esp32.transport

import io.github.invinciblexray.andropi.bridge.BridgeCodec
import io.github.invinciblexray.andropi.bridge.BridgeParse
import io.github.invinciblexray.andropi.bridge.toSensorState
import io.github.invinciblexray.andropi.core.model.Esp32SensorState
import io.github.invinciblexray.andropi.core.model.MotionCommand
import io.github.invinciblexray.andropi.robot.transport.RobotTransport
import io.github.invinciblexray.andropi.robot.transport.TransportStatus
import io.github.invinciblexray.andropi.robot.transport.TransportType
import java.io.BufferedReader
import java.io.BufferedWriter
import java.io.InputStreamReader
import java.io.OutputStreamWriter
import java.net.InetSocketAddress
import java.net.Socket
import java.net.SocketTimeoutException
import kotlinx.coroutines.CoroutineScope
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.Job
import kotlinx.coroutines.SupervisorJob
import kotlinx.coroutines.async
import kotlinx.coroutines.flow.Flow
import kotlinx.coroutines.flow.MutableSharedFlow
import kotlinx.coroutines.flow.MutableStateFlow
import kotlinx.coroutines.flow.StateFlow
import kotlinx.coroutines.flow.asSharedFlow
import kotlinx.coroutines.flow.asStateFlow
import kotlinx.coroutines.isActive
import kotlinx.coroutines.launch
import kotlinx.coroutines.withContext

/**
 * Production Wi-Fi TCP Stream transport implementing [RobotTransport].
 *
 * A peer is either the real rover or the PC simulator, never "whichever answers": see
 * [configureSimulator]. The operator must never believe they drive a simulation while a real
 * rover is moving, or the other way round.
 *
 * Connects to the ESP32 Wi-Fi SoftAP / network endpoint over TCP (default 192.168.4.1:8080)
 * exchanging newline-delimited JSON (NDJSON) frames identical to the verified USB serial protocol.
 */
class WifiTransport(
    val host: String = DEFAULT_HOST,
    val port: Int = DEFAULT_PORT,
    val connectTimeoutMs: Int = DEFAULT_CONNECT_TIMEOUT_MS,
    val readTimeoutMs: Int = DEFAULT_READ_TIMEOUT_MS,
    val enableSubnetDiscovery: Boolean = false,
    private val onLog: ((String) -> Unit)? = null,
    private val scope: CoroutineScope = CoroutineScope(SupervisorJob() + Dispatchers.IO),
    private val socketFactory: () -> Socket = { Socket() },
) : RobotTransport {

    companion object {
        const val DEFAULT_HOST = "10.150.137.178"
        const val LEGACY_SOFTAP_HOST = "192.168.4.1"
        const val DEFAULT_PORT = 8080
        const val DEFAULT_CONNECT_TIMEOUT_MS = 1_000
        const val DEFAULT_READ_TIMEOUT_MS = 3_000 // 3s telemetry/heartbeat silence = link break

        @Volatile
        var cachedHost: String? = null
    }

    override val name: String = "ESP32 over Wi-Fi"
    override val type: TransportType = TransportType.WIFI

    @Volatile
    var activeHost: String = host
        private set

    private val _status = MutableStateFlow<TransportStatus>(TransportStatus.Disconnected)
    override val status: StateFlow<TransportStatus> = _status.asStateFlow()

    private val _rawLines = MutableSharedFlow<String>(extraBufferCapacity = 64)
    override val rawLines: Flow<String> = _rawLines.asSharedFlow()

    private val _telemetry = MutableSharedFlow<Esp32SensorState>(replay = 1, extraBufferCapacity = 64)
    override val telemetry: Flow<Esp32SensorState> = _telemetry.asSharedFlow()

    @Volatile
    private var socket: Socket? = null
    @Volatile
    private var reader: BufferedReader? = null
    @Volatile
    private var writer: BufferedWriter? = null
    private var readJob: Job? = null
    private val writeLock = Any()
    @Volatile
    private var loggedFirstTelemetry = false

    /** True = talk ONLY to a simulator at [simulatorHost]; false = talk ONLY to a real rover. */
    @Volatile
    var simulatorMode: Boolean = false
        private set
    @Volatile
    var simulatorHost: String = ""
        private set

    /** Guards peer-mode changes against an open() that is still in flight. */
    private val modeLock = Any()
    private var modeGeneration = 0

    /** Switches between real rover and simulator. Always drops the current connection. */
    fun configureSimulator(enabled: Boolean, host: String) {
        synchronized(modeLock) {
            modeGeneration++
            simulatorMode = enabled
            simulatorHost = host.trim()
            cleanup()
            _status.value = TransportStatus.Disconnected
        }
        emitLog("[WIFI] Peer mode: ${if (enabled) "SIMULATOR" else "REAL ROVER"}")
    }

    private fun currentGeneration(): Int = synchronized(modeLock) { modeGeneration }

    @Volatile
    var lastSuccessfulHost: String? = null
        private set

    data class SubnetInfo(
        val prefix: String,
        val isWifi: Boolean,
        val interfaceName: String,
    )

    fun getActiveLocalSubnets(): List<SubnetInfo> {
        val subnets = mutableListOf<SubnetInfo>()
        val interfaces = runCatching { java.net.NetworkInterface.getNetworkInterfaces()?.toList() }.getOrNull().orEmpty()
        for (iface in interfaces) {
            val isUp = runCatching { iface.isUp }.getOrDefault(true)
            val isLoopback = runCatching { iface.isLoopback }.getOrDefault(false)
            if (!isUp || isLoopback) continue
            val name = iface.name.lowercase()
            val isWifi = name.startsWith("wlan") || name.startsWith("ap") || name.contains("wifi")
            val addrs = runCatching { iface.inetAddresses.toList() }.getOrNull().orEmpty()
            for (addr in addrs) {
                if (addr is java.net.Inet4Address && !addr.isLoopbackAddress) {
                    val ip = addr.hostAddress ?: continue
                    val parts = ip.split(".")
                    if (parts.size == 4) {
                        subnets.add(SubnetInfo(
                            prefix = "${parts[0]}.${parts[1]}.${parts[2]}",
                            isWifi = isWifi,
                            interfaceName = iface.name,
                        ))
                    }
                }
            }
        }
        val wifiSubnets = subnets.filter { it.isWifi }
        return if (wifiSubnets.isNotEmpty()) {
            wifiSubnets
        } else {
            subnets.filterNot { it.interfaceName.lowercase().startsWith("rndis") }
        }
    }

    private fun isIpInSubnets(ip: String, subnets: List<SubnetInfo>): Boolean {
        val parts = ip.split(".")
        if (parts.size != 4) return false
        val prefix = "${parts[0]}.${parts[1]}.${parts[2]}"
        return subnets.any { it.prefix == prefix }
    }

    private fun emitLog(msg: String) {
        onLog?.invoke(msg)
    }

    override suspend fun open(): Boolean = withContext(Dispatchers.IO) {
        close()
        _status.value = TransportStatus.Connecting

        // Simulator mode: only the operator-entered PC address. No cached host, no .178, no scan.
        if (simulatorMode) {
            val simHost = simulatorHost
            if (simHost.isNotEmpty() && tryConnectToHost(simHost)) return@withContext true
            cleanup()
            _status.value = TransportStatus.Error(
                if (simHost.isEmpty()) "Simulator address is not set" else "Simulator at $simHost:$port not reachable",
            )
            return@withContext false
        }

        val activeSubnets = getActiveLocalSubnets()

        // 1. Viable candidates: hosts matching active local subnet (tested first without delay)
        val viableCandidates = mutableListOf<String>()
        val lastHost = lastSuccessfulHost ?: cachedHost
        if (lastHost != null && isIpInSubnets(lastHost, activeSubnets) && lastHost !in viableCandidates) {
            viableCandidates.add(lastHost)
        }
        for (subnet in activeSubnets) {
            val candidate = "${subnet.prefix}.178"
            if (candidate !in viableCandidates) {
                viableCandidates.add(candidate)
            }
        }
        if (isIpInSubnets(activeHost, activeSubnets) && activeHost !in viableCandidates) {
            viableCandidates.add(activeHost)
        }
        if (isIpInSubnets(host, activeSubnets) && host !in viableCandidates) {
            viableCandidates.add(host)
        }

        for (candidateHost in viableCandidates) {
            if (tryConnectToHost(candidateHost)) {
                return@withContext true
            }
        }

        // 2. Active subnet discovery (searches active Wi-Fi subnet immediately)
        if (enableSubnetDiscovery && activeSubnets.isNotEmpty()) {
            val prefixes = activeSubnets.map { it.prefix }.distinct()
            val discoveredHost = discoverEsp32OnLocalSubnet(port, prefixes)
            if (discoveredHost != null && tryConnectToHost(discoveredHost)) {
                return@withContext true
            }
        }

        // 3. Fallback candidates (out-of-subnet or legacy SoftAP, tried only if active subnet discovery failed)
        val fallbackCandidates = mutableListOf<String>()
        val lastHostFallback = lastSuccessfulHost ?: cachedHost
        if (lastHostFallback != null && lastHostFallback !in viableCandidates && lastHostFallback !in fallbackCandidates) {
            fallbackCandidates.add(lastHostFallback)
        }
        if (activeHost !in viableCandidates && activeHost !in fallbackCandidates) fallbackCandidates.add(activeHost)
        if (host !in viableCandidates && host !in fallbackCandidates) fallbackCandidates.add(host)
        if (enableSubnetDiscovery) {
            if (DEFAULT_HOST !in viableCandidates && DEFAULT_HOST !in fallbackCandidates) fallbackCandidates.add(DEFAULT_HOST)
            if (LEGACY_SOFTAP_HOST !in viableCandidates && LEGACY_SOFTAP_HOST !in fallbackCandidates) fallbackCandidates.add(LEGACY_SOFTAP_HOST)
        }

        for (candidateHost in fallbackCandidates) {
            if (tryConnectToHost(candidateHost, timeoutMs = 500)) {
                return@withContext true
            }
        }

        cleanup()
        _status.value = TransportStatus.Error("Wi-Fi connection to $activeHost:$port failed")
        false
    }

    private suspend fun tryConnectToHost(
        targetHost: String,
        timeoutMs: Int = connectTimeoutMs,
    ): Boolean = withContext(Dispatchers.IO) {
        val generation = currentGeneration()
        // Mode changed while open() was walking its candidate list: those hosts are no longer valid.
        if (simulatorMode && targetHost != simulatorHost) return@withContext false
        return@withContext try {
            emitLog("[WIFI] Connecting to $targetHost:$port")
            val sock = socketFactory()
            sock.tcpNoDelay = true
            sock.keepAlive = true
            sock.soTimeout = readTimeoutMs
            sock.connect(InetSocketAddress(targetHost, port), timeoutMs)

            socket = sock
            activeHost = targetHost
            val inStream = sock.getInputStream()
            val outStream = sock.getOutputStream()
            val bufferedReader = BufferedReader(InputStreamReader(inStream, Charsets.UTF_8))
            val bufferedWriter = BufferedWriter(OutputStreamWriter(outStream, Charsets.UTF_8))
            reader = bufferedReader
            writer = bufferedWriter

            emitLog("[WIFI] TCP connected ($targetHost:$port), awaiting telemetry handshake...")
            _status.value = TransportStatus.Connecting

            val handshakeDeferred = kotlinx.coroutines.CompletableDeferred<Boolean>()
            startReadLoop(sock, bufferedReader, targetHost, handshakeDeferred)

            val handshakeSuccess = kotlinx.coroutines.withTimeoutOrNull(2_000L) {
                handshakeDeferred.await()
            } ?: false

            // The mode check and the Connected transition are one atomic step.
            val accepted = handshakeSuccess && synchronized(modeLock) {
                (generation == modeGeneration && !sock.isClosed).also { ok ->
                    if (ok) _status.value = TransportStatus.Connected("$targetHost:$port")
                }
            }
            if (accepted) {
                if (!simulatorMode) {
                    lastSuccessfulHost = targetHost
                    cachedHost = targetHost
                }
                emitLog("[WIFI] TransportStatus = Connected ($targetHost:$port)")
                true
            } else {
                emitLog("[WIFI] Protocol confirmation timeout on $targetHost:$port")
                cleanup()
                false
            }
        } catch (e: Exception) {
            cleanup()
            false
        }
    }

    private suspend fun discoverEsp32OnLocalSubnet(
        targetPort: Int,
        subnetPrefixes: List<String>,
    ): String? = withContext(Dispatchers.IO) {
        try {
            val prefixes = subnetPrefixes.ifEmpty { listOf("10.125.54", "10.150.137") }
            for (prefix in prefixes) {
                for (batchStart in 1..254 step 32) {
                    val batchEnd = (batchStart + 31).coerceAtMost(254)
                    val deferreds = (batchStart..batchEnd).map { lastOctet ->
                        val candidate = "$prefix.$lastOctet"
                        async(Dispatchers.IO) {
                            try {
                                Socket().use { probe ->
                                    probe.soTimeout = 300
                                    probe.connect(InetSocketAddress(candidate, targetPort), 200)
                                    val line = BufferedReader(InputStreamReader(probe.getInputStream(), Charsets.UTF_8)).readLine()
                                    val telemetry = (line?.let { BridgeCodec.parse(it, 0L) } as? BridgeParse.Ok)?.telemetry
                                    if (telemetry?.uptimeMs != null && !telemetry.simulated) candidate else null
                                }
                            } catch (_: Exception) {
                                null
                            }
                        }
                    }
                    val found: String? = deferreds.mapNotNull { it.await() }.firstOrNull()
                    if (found != null) {
                        emitLog("[WIFI] Discovered ESP32 on local subnet at $found:$targetPort")
                        return@withContext found
                    }
                }
            }
            null
        } catch (_: Exception) {
            null
        }
    }

    private fun startReadLoop(
        sock: Socket,
        bufferedReader: BufferedReader,
        targetHost: String = activeHost,
        handshakeDeferred: kotlinx.coroutines.CompletableDeferred<Boolean>? = null,
    ) {
        readJob?.cancel()
        readJob = scope.launch(Dispatchers.IO) {
            try {
                while (isActive && !sock.isClosed) {
                    val line = try {
                        bufferedReader.readLine()
                    } catch (e: SocketTimeoutException) {
                        handshakeDeferred?.complete(false)
                        // Watchdog: no telemetry received within readTimeoutMs
                        handleDisconnect("Wi-Fi telemetry timeout (> ${readTimeoutMs}ms silence)")
                        break
                    } catch (e: Exception) {
                        handshakeDeferred?.complete(false)
                        handleDisconnect("Wi-Fi socket read error: ${e.message}")
                        break
                    }

                    if (line == null) {
                        handshakeDeferred?.complete(false)
                        // Clean remote disconnect / EOF
                        handleDisconnect("Remote ESP32 closed Wi-Fi TCP connection")
                        break
                    }

                    val trimmed = line.trim()
                    if (trimmed.isEmpty()) continue

                    val now = System.currentTimeMillis()
                    val parse = BridgeCodec.parse(trimmed, now)
                    if (parse is BridgeParse.Ok && parse.telemetry.simulated != simulatorMode) {
                        handshakeDeferred?.complete(false)
                        handleDisconnect(
                            if (simulatorMode) "$targetHost is NOT a simulator: refused in Simulator mode"
                            else "$targetHost is a simulator: refused, Simulator mode is off",
                        )
                        break
                    }

                    _rawLines.emit(trimmed)

                    when (parse) {
                        is BridgeParse.Ok -> {
                            handshakeDeferred?.complete(true)
                            if (!loggedFirstTelemetry) {
                                loggedFirstTelemetry = true
                                emitLog("[WIFI] ESP32 telemetry received (uptime=${parse.telemetry.uptimeMs}ms)")
                            }
                            _telemetry.tryEmit(parse.telemetry.toSensorState(now))
                        }
                        is BridgeParse.Notice, is BridgeParse.Rejected -> {
                            // Diagnostics preserved in rawLines; does not crash transport
                        }
                    }
                }
            } catch (e: Exception) {
                handshakeDeferred?.complete(false)
                handleDisconnect("Wi-Fi read loop terminated: ${e.message}")
            }
        }
    }

    private fun handleDisconnect(reason: String) {
        emitLog("[WIFI] Disconnected: $reason")
        cleanup()
        _status.value = TransportStatus.Disconnected
    }

    private fun cleanup() {
        runCatching { readJob?.cancel() }
        readJob = null
        synchronized(writeLock) {
            runCatching { writer?.close() }
            writer = null
            runCatching { reader?.close() }
            reader = null
            runCatching { socket?.close() }
            socket = null
        }
    }

    override suspend fun sendCommand(command: MotionCommand): Boolean {
        if (!_status.value.isConnected) return false
        val line = if (command.emergencyStop) {
            BridgeCodec.encodeCommand("EMERGENCY_STOP", 1.0f)
        } else if (command.linearVelocityMps == 0.0f && command.angularVelocityRadS == 0.0f) {
            BridgeCodec.encodeCommand("STOP", 0.0f)
        } else {
            val speedLine = BridgeCodec.encodeCommand("SET_SPEED", Math.abs(command.linearVelocityMps))
            sendRaw(speedLine)
            val dirCmd = when {
                command.linearVelocityMps > 0.05f && Math.abs(command.angularVelocityRadS) <= 0.20f -> "MOVE_FORWARD"
                command.linearVelocityMps < -0.05f && Math.abs(command.angularVelocityRadS) <= 0.20f -> "MOVE_BACKWARD"
                command.angularVelocityRadS > 0.20f -> "TURN_LEFT"
                command.angularVelocityRadS < -0.20f -> "TURN_RIGHT"
                command.linearVelocityMps > 0f -> "MOVE_FORWARD"
                else -> "STOP"
            }
            BridgeCodec.encodeCommand(dirCmd, command.linearVelocityMps)
        }
        return sendRaw(line)
    }

    override suspend fun sendRaw(line: String): Boolean = withContext(Dispatchers.IO) {
        if (!_status.value.isConnected) return@withContext false
        synchronized(writeLock) {
            val w = writer ?: return@withContext false
            try {
                val formatted = if (line.endsWith("\n")) line else "$line\n"
                w.write(formatted)
                w.flush()
                true
            } catch (e: Exception) {
                handleDisconnect("Wi-Fi write failed: ${e.message}")
                false
            }
        }
    }

    override fun close() {
        cleanup()
        _status.value = TransportStatus.Disconnected
    }
}

