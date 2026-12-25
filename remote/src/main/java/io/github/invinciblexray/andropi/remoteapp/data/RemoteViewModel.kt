package io.github.invinciblexray.andropi.remoteapp.data

import android.app.Application
import android.graphics.BitmapFactory
import android.os.SystemClock
import android.provider.Settings
import androidx.compose.runtime.Immutable
import androidx.compose.ui.graphics.ImageBitmap
import androidx.compose.ui.graphics.asImageBitmap
import androidx.lifecycle.AndroidViewModel
import androidx.lifecycle.viewModelScope
import io.github.invinciblexray.andropi.link.ControlMode
import io.github.invinciblexray.andropi.link.Pairing
import io.github.invinciblexray.andropi.link.PairingCode
import io.github.invinciblexray.andropi.link.PairingKey
import io.github.invinciblexray.andropi.remoteapp.client.DEFAULT_CONTROL_PORT
import io.github.invinciblexray.andropi.remoteapp.client.DEFAULT_VIDEO_PORT
import io.github.invinciblexray.andropi.remoteapp.client.EstopDelivery
import io.github.invinciblexray.andropi.remoteapp.client.HoldReleaseReason
import io.github.invinciblexray.andropi.remoteapp.client.LinkPhase
import io.github.invinciblexray.andropi.remoteapp.client.RemoteClient
import io.github.invinciblexray.andropi.remoteapp.client.RemoteClientSnapshot
import io.github.invinciblexray.andropi.remoteapp.client.VIDEO_LATE_MS
import io.github.invinciblexray.andropi.remoteapp.client.VideoFrameData
import io.github.invinciblexray.andropi.remoteapp.client.validatePairingAddress
import io.github.invinciblexray.andropi.remoteapp.client.validatePairingCodeInput
import java.util.concurrent.Executors
import java.util.concurrent.atomic.AtomicBoolean
import java.util.concurrent.atomic.AtomicLong
import java.util.concurrent.atomic.AtomicReference
import kotlinx.coroutines.Job
import kotlinx.coroutines.delay
import kotlinx.coroutines.flow.MutableStateFlow
import kotlinx.coroutines.flow.StateFlow
import kotlinx.coroutines.flow.asStateFlow
import kotlinx.coroutines.flow.update
import kotlinx.coroutines.isActive
import kotlinx.coroutines.launch

enum class RemoteDestination {
    PAIRING,
    DRIVE,
    SETTINGS,
}

@Immutable
data class RemoteUiState(
    val destination: RemoteDestination,
    val roverAddress: String,
    val controlPort: Int,
    val videoPort: Int,
    val hasSavedPairing: Boolean,
    val darkMode: Boolean,
    val videoEnabled: Boolean,
    val reducedMotion: Boolean,
    val pairingError: String?,
    val nowMs: Long,
    val snapshot: RemoteClientSnapshot,
    val videoLocalSeq: Long = 0L,
    val videoFrameId: Long = -1L,
    val videoShownAtMs: Long? = null,
    val videoBitmap: ImageBitmap? = null,
    val dialogOpen: Boolean = false,
) {
    val motionPaused: Boolean
        get() = reducedMotion || (shownVideoAgeMs(nowMs)?.let { it > VIDEO_LATE_MS } ?: false)

    fun shownVideoAgeMs(atNowMs: Long = nowMs): Long? {
        val shownAt = videoShownAtMs ?: return null
        if (atNowMs <= shownAt) return 0L
        val diff = atNowMs - shownAt
        return if (diff < 0L) Long.MAX_VALUE else diff
    }
}

class RemoteViewModel(application: Application) : AndroidViewModel(application) {
    private data class PendingVideoDecode(
        val frame: VideoFrameData,
        val clearGen: Long,
    )

    private val keyStore = RemoteKeyStore(application)
    private val prefsStore = RemotePrefsStore(application)

    // Single FIFO worker for all Keystore, prefs, connect, disconnect, and video-toggle I/O.
    // sendEmergencyStop() never waits on this executor.
    private val ioExecutor = Executors.newSingleThreadExecutor { runnable ->
        Thread(runnable, "andropi-remote-io").apply { isDaemon = true }
    }
    private val cleared = AtomicBoolean(false)
    private val pairingOpGen = AtomicLong(0L)
    private var prefs: RemotePrefs? = null // Owned exclusively by ioExecutor.

    private val decodeExecutor = Executors.newSingleThreadExecutor { runnable ->
        Thread(runnable, "andropi-video-decode").apply { isDaemon = true }
    }
    private val pendingFrame = AtomicReference<PendingVideoDecode?>(null)
    private val decoderBusy = AtomicBoolean(false)
    private val lastSubmittedVideoSeq = AtomicLong(0L)
    private val videoClearGen = AtomicLong(0L)
    private var tickerJob: Job? = null

    // Created once on ioExecutor; read lock-free on UI thread so E-STOP never waits.
    @Volatile private var client: RemoteClient? = null

    private val _uiState: MutableStateFlow<RemoteUiState>
    val uiState: StateFlow<RemoteUiState>

    init {
        val initialNow = SystemClock.elapsedRealtime()
        _uiState = MutableStateFlow(
            RemoteUiState(
                destination = RemoteDestination.PAIRING,
                roverAddress = "",
                controlPort = DEFAULT_CONTROL_PORT,
                videoPort = DEFAULT_VIDEO_PORT,
                hasSavedPairing = false,
                darkMode = false,
                videoEnabled = true,
                reducedMotion = false,
                pairingError = null,
                nowMs = initialNow,
                snapshot = RemoteClientSnapshot(),
            ),
        )
        uiState = _uiState.asStateFlow()

        val initGen = pairingOpGen.get()
        enqueueIo {
            val loadedPrefs = prefsStore.load()
            prefs = loadedPrefs
            val reduced = readSystemReducedMotion()
            val hasSavedFile = keyStore.hasPairingKey()
            val hasSaved = hasSavedFile && loadedPrefs.roverAddress.isNotBlank()
            val activeClient = ensureClientOnWorker(loadedPrefs.remoteId)

            if (pairingOpGen.get() != initGen) {
                _uiState.update { it.copy(reducedMotion = reduced) }
                return@enqueueIo
            }

            if (!hasSaved) {
                _uiState.update {
                    it.copy(
                        destination = RemoteDestination.PAIRING,
                        roverAddress = loadedPrefs.roverAddress,
                        controlPort = loadedPrefs.controlPort,
                        videoPort = loadedPrefs.videoPort,
                        hasSavedPairing = hasSavedFile,
                        darkMode = loadedPrefs.darkMode,
                        videoEnabled = loadedPrefs.videoEnabled,
                        reducedMotion = reduced,
                        nowMs = SystemClock.elapsedRealtime(),
                        snapshot = activeClient.snapshot(),
                    )
                }
                return@enqueueIo
            }

            val savedKey = keyStore.loadPairingKey()
            if (cleared.get() || pairingOpGen.get() != initGen) {
                savedKey?.clear()
                return@enqueueIo
            }
            if (savedKey != null) {
                _uiState.update {
                    it.copy(
                        destination = RemoteDestination.DRIVE,
                        roverAddress = loadedPrefs.roverAddress,
                        controlPort = loadedPrefs.controlPort,
                        videoPort = loadedPrefs.videoPort,
                        hasSavedPairing = true,
                        darkMode = loadedPrefs.darkMode,
                        videoEnabled = loadedPrefs.videoEnabled,
                        reducedMotion = reduced,
                        pairingError = null,
                        nowMs = SystemClock.elapsedRealtime(),
                        snapshot = activeClient.snapshot(),
                    )
                }
                activeClient.connect(
                    host = loadedPrefs.roverAddress,
                    pairingKey = savedKey,
                    controlPort = loadedPrefs.controlPort,
                    videoPort = loadedPrefs.videoPort,
                    wantVideo = loadedPrefs.videoEnabled,
                )
            } else {
                _uiState.update {
                    it.copy(
                        destination = RemoteDestination.PAIRING,
                        roverAddress = loadedPrefs.roverAddress,
                        controlPort = loadedPrefs.controlPort,
                        videoPort = loadedPrefs.videoPort,
                        hasSavedPairing = false,
                        darkMode = loadedPrefs.darkMode,
                        videoEnabled = loadedPrefs.videoEnabled,
                        reducedMotion = reduced,
                        pairingError = "Saved pairing code could not be unlocked. Enter it again.",
                        nowMs = SystemClock.elapsedRealtime(),
                        snapshot = activeClient.snapshot(),
                    )
                }
            }
        }
        startTicker()
    }

    /**
     * Sends E-STOP synchronously from the UI thread without waiting for Keystore, prefs,
     * connect, disconnect, or thread joins.
     */
    fun onEstopPressedFromUi(): Boolean {
        val active = client
        if (active != null) {
            return active.sendEmergencyStop()
        }
        _uiState.update { state ->
            state.copy(
                nowMs = SystemClock.elapsedRealtime(),
                snapshot = state.snapshot.copy(
                    estopPending = true,
                    estopDelivery = EstopDelivery.NOT_SENT_NO_LINK,
                    estopMessage = "NOT SENT: no link",
                ),
            )
        }
        return false
    }

    fun beginDrive(linear: Double, angular: Double): Boolean =
        client?.beginDrive(linear, angular) ?: false

    fun updateDrive(linear: Double, angular: Double): Boolean =
        client?.updateDrive(linear, angular) ?: false

    fun releaseDrive(reason: HoldReleaseReason, fingerLifted: Boolean) {
        client?.releaseDrive(reason, fingerLifted)
    }

    fun requestMode(mode: ControlMode): Boolean =
        client?.requestMode(mode) ?: false

    fun requestClearStop(stopId: Long): Boolean =
        client?.requestClearEmergencyStop(stopId) ?: false

    fun clearPairingError() {
        _uiState.update { it.copy(pairingError = null) }
    }

    fun saveAndConnectPairing(
        addressRaw: String,
        codeRaw: String,
        controlPortRaw: String,
        videoPortRaw: String,
    ): Boolean {
        val addrResult = validatePairingAddress(addressRaw)
        if (!addrResult.isValid) {
            _uiState.update { it.copy(pairingError = addrResult.error ?: "Enter a valid rover address.") }
            return false
        }
        val codeResult = validatePairingCodeInput(codeRaw)
        if (!codeResult.isValid) {
            _uiState.update { it.copy(pairingError = codeResult.error ?: "Enter the 16-character pairing code.") }
            return false
        }
        val controlPort = parsePortInput(controlPortRaw, DEFAULT_CONTROL_PORT)
        if (controlPort == null) {
            _uiState.update { it.copy(pairingError = "Control port must be between 1 and 65535.") }
            return false
        }
        val videoPort = parsePortInput(videoPortRaw, DEFAULT_VIDEO_PORT)
        if (videoPort == null) {
            _uiState.update { it.copy(pairingError = "Video port must be between 1 and 65535.") }
            return false
        }

        val pairingCode = PairingCode.parseOrNull(codeResult.normalized)
        if (pairingCode == null) {
            _uiState.update { it.copy(pairingError = "Pairing code must be 16 characters using A-Z and 2-7.") }
            return false
        }

        val reqGen = pairingOpGen.incrementAndGet()
        clearDecodedVideo()
        _uiState.update {
            it.copy(
                destination = RemoteDestination.DRIVE,
                roverAddress = addrResult.host,
                controlPort = controlPort,
                videoPort = videoPort,
                pairingError = null,
                nowMs = SystemClock.elapsedRealtime(),
            )
        }

        val enqueued = enqueueIo {
            if (pairingOpGen.get() != reqGen) {
                pairingCode.clear()
                return@enqueueIo
            }
            val stored: Boolean
            val derivedKey: PairingKey?
            try {
                stored = keyStore.storePairingCode(pairingCode)
                derivedKey = if (stored) Pairing.deriveKey(pairingCode) else null
            } finally {
                pairingCode.clear()
            }
            if (!stored || derivedKey == null) {
                derivedKey?.clear()
                if (pairingOpGen.get() == reqGen) {
                    val hasSaved = keyStore.hasPairingKey()
                    _uiState.update {
                        it.copy(
                            destination = RemoteDestination.PAIRING,
                            hasSavedPairing = hasSaved,
                            pairingError = "Could not store pairing code securely on this device.",
                        )
                    }
                }
                return@enqueueIo
            }
            if (cleared.get() || pairingOpGen.get() != reqGen) {
                derivedKey.clear()
                return@enqueueIo
            }

            val currentPrefs = prefs ?: prefsStore.load()
            val updatedPrefs = currentPrefs.copy(
                roverAddress = addrResult.host,
                controlPort = controlPort,
                videoPort = videoPort,
            )
            prefs = updatedPrefs
            runCatching { prefsStore.save(updatedPrefs) }

            val activeClient = ensureClientOnWorker(updatedPrefs.remoteId)
            clearDecodedVideo()
            activeClient.connect(
                host = updatedPrefs.roverAddress,
                pairingKey = derivedKey,
                controlPort = updatedPrefs.controlPort,
                videoPort = updatedPrefs.videoPort,
                wantVideo = updatedPrefs.videoEnabled,
            )
            _uiState.update {
                it.copy(
                    roverAddress = updatedPrefs.roverAddress,
                    controlPort = updatedPrefs.controlPort,
                    videoPort = updatedPrefs.videoPort,
                    hasSavedPairing = true,
                    pairingError = null,
                    nowMs = SystemClock.elapsedRealtime(),
                    snapshot = activeClient.snapshot(),
                )
            }
        }
        if (!enqueued) {
            pairingCode.clear()
            return false
        }
        return true
    }

    fun forgetPairing() {
        pairingOpGen.incrementAndGet()
        client?.releaseDrive(HoldReleaseReason.LEFT_SCREEN, fingerLifted = false)
        clearDecodedVideo()
        _uiState.update {
            it.copy(
                destination = RemoteDestination.PAIRING,
                roverAddress = "",
                hasSavedPairing = false,
                pairingError = null,
                nowMs = SystemClock.elapsedRealtime(),
            )
        }
        enqueueIo {
            val activeClient = client
            activeClient?.disconnect()
            keyStore.clear()
            val currentPrefs = prefs ?: prefsStore.load()
            val updatedPrefs = currentPrefs.copy(roverAddress = "")
            prefs = updatedPrefs
            runCatching { prefsStore.save(updatedPrefs) }
            clearDecodedVideo()
            _uiState.update {
                it.copy(
                    nowMs = SystemClock.elapsedRealtime(),
                    snapshot = activeClient?.snapshot() ?: RemoteClientSnapshot(),
                )
            }
        }
    }

    fun toggleTheme() {
        enqueueIo {
            val currentPrefs = prefs ?: prefsStore.load()
            val updatedPrefs = currentPrefs.copy(darkMode = !currentPrefs.darkMode)
            prefs = updatedPrefs
            runCatching { prefsStore.save(updatedPrefs) }
            _uiState.update { it.copy(darkMode = updatedPrefs.darkMode) }
        }
    }

    fun setVideoEnabled(enabled: Boolean) {
        if (!enabled) {
            clearDecodedVideo()
        }
        _uiState.update { it.copy(videoEnabled = enabled) }
        enqueueIo {
            val currentPrefs = prefs ?: prefsStore.load()
            val updatedPrefs = currentPrefs.copy(videoEnabled = enabled)
            prefs = updatedPrefs
            runCatching { prefsStore.save(updatedPrefs) }
            val activeClient = client
            activeClient?.setVideoWanted(enabled)
            if (!enabled) {
                clearDecodedVideo()
            }
            _uiState.update {
                it.copy(
                    videoEnabled = enabled,
                    nowMs = SystemClock.elapsedRealtime(),
                    snapshot = activeClient?.snapshot() ?: RemoteClientSnapshot(),
                )
            }
        }
    }

    fun navigate(target: RemoteDestination) {
        val current = _uiState.value.destination
        val active = client
        if (current == RemoteDestination.DRIVE && target != RemoteDestination.DRIVE) {
            active?.releaseDrive(HoldReleaseReason.LEFT_SCREEN, fingerLifted = false)
        }
        _uiState.update {
            it.copy(
                destination = target,
                pairingError = if (target == RemoteDestination.PAIRING) it.pairingError else null,
                nowMs = SystemClock.elapsedRealtime(),
                snapshot = active?.snapshot() ?: it.snapshot,
            )
        }
    }

    fun setDialogOpen(open: Boolean) {
        if (open) {
            client?.releaseDrive(HoldReleaseReason.DIALOG_OPENED, fingerLifted = false)
        }
        _uiState.update { it.copy(dialogOpen = open) }
    }

    fun onAppForeground() {
        val active = client
        active?.refreshTimers()
        _uiState.update {
            it.copy(
                nowMs = SystemClock.elapsedRealtime(),
                snapshot = active?.snapshot() ?: it.snapshot,
            )
        }
        enqueueIo {
            val reduced = readSystemReducedMotion()
            _uiState.update { it.copy(reducedMotion = reduced) }
        }
        startTicker()
    }

    fun onAppBackground() {
        val active = client
        active?.releaseDrive(HoldReleaseReason.BACKGROUND, fingerLifted = false)
        stopTicker()
        _uiState.update {
            it.copy(
                nowMs = SystemClock.elapsedRealtime(),
                snapshot = active?.snapshot() ?: it.snapshot,
            )
        }
    }

    fun onWindowFocusLost() {
        client?.releaseDrive(HoldReleaseReason.WINDOW_UNFOCUSED, fingerLifted = false)
    }

    fun onRotation() {
        client?.releaseDrive(HoldReleaseReason.ROTATION, fingerLifted = false)
    }

    private fun startTicker() {
        if (tickerJob?.isActive == true) return
        tickerJob = viewModelScope.launch {
            while (isActive) {
                delay(TICK_INTERVAL_MS)
                val active = client
                active?.refreshTimers()
                val now = SystemClock.elapsedRealtime()
                _uiState.update { state ->
                    state.copy(nowMs = now, snapshot = active?.snapshot() ?: state.snapshot)
                }
            }
        }
    }

    private fun stopTicker() {
        tickerJob?.cancel()
        tickerJob = null
    }

    private fun handleClientSnapshot(snapshot: RemoteClientSnapshot) {
        if (cleared.get()) return
        val now = SystemClock.elapsedRealtime()
        val video = snapshot.latestVideo
        if (video != null && _uiState.value.videoEnabled && video.localSeq > lastSubmittedVideoSeq.get()) {
            scheduleVideoDecode(video)
        }
        _uiState.update { current ->
            current.copy(
                nowMs = now,
                snapshot = snapshot,
            )
        }
    }

    private fun scheduleVideoDecode(frame: VideoFrameData) {
        lastSubmittedVideoSeq.set(frame.localSeq)
        pendingFrame.set(PendingVideoDecode(frame = frame, clearGen = videoClearGen.get()))
        if (!decoderBusy.compareAndSet(false, true)) return
        runCatching {
            decodeExecutor.execute { drainVideoDecodeQueue() }
        }.onFailure {
            decoderBusy.set(false)
        }
    }

    private fun drainVideoDecodeQueue() {
        try {
            while (true) {
                val pending = pendingFrame.getAndSet(null) ?: break
                if (pending.clearGen != videoClearGen.get()) continue
                val frame = pending.frame
                val decoded = runCatching {
                    val options = BitmapFactory.Options().apply {
                        inMutable = false
                    }
                    BitmapFactory.decodeByteArray(frame.jpeg, 0, frame.jpeg.size, options)
                }.getOrNull() ?: continue
                val imageBitmap = decoded.asImageBitmap()
                // Do not call decoded.recycle(): Compose may still draw the previous frame on the render thread.
                _uiState.update { state ->
                    if (pending.clearGen == videoClearGen.get() &&
                        state.videoEnabled &&
                        frame.localSeq > state.videoLocalSeq
                    ) {
                        state.copy(
                            videoLocalSeq = frame.localSeq,
                            videoFrameId = frame.frameId,
                            videoShownAtMs = frame.arrivedAtMs,
                            videoBitmap = imageBitmap,
                        )
                    } else {
                        state
                    }
                }
            }
        } finally {
            decoderBusy.set(false)
            if (pendingFrame.get() != null && decoderBusy.compareAndSet(false, true)) {
                runCatching {
                    decodeExecutor.execute { drainVideoDecodeQueue() }
                }.onFailure {
                    decoderBusy.set(false)
                }
            }
        }
    }

    private fun clearDecodedVideo() {
        videoClearGen.incrementAndGet()
        pendingFrame.set(null)
        _uiState.update {
            it.copy(
                videoFrameId = -1L,
                videoShownAtMs = null,
                videoBitmap = null,
            )
        }
    }

    private fun ensureClientOnWorker(remoteId: String): RemoteClient {
        client?.let { return it }
        return RemoteClient(
            remoteId = remoteId,
            clockMs = { SystemClock.elapsedRealtime() },
            onSnapshot = ::handleClientSnapshot,
        ).also { client = it }
    }

    private fun enqueueIo(block: () -> Unit): Boolean {
        if (cleared.get()) return false
        return runCatching {
            ioExecutor.execute {
                if (!cleared.get()) {
                    block()
                }
            }
            true
        }.getOrDefault(false)
    }

    private fun parsePortInput(raw: String, fallback: Int): Int? {
        val trimmed = raw.trim()
        if (trimmed.isEmpty()) return fallback
        val parsed = trimmed.toIntOrNull() ?: return null
        return if (parsed in 1..65535) parsed else null
    }

    private fun readSystemReducedMotion(): Boolean = runCatching {
        Settings.Global.getFloat(
            getApplication<Application>().contentResolver,
            Settings.Global.ANIMATOR_DURATION_SCALE,
            1f,
        ) == 0f
    }.getOrDefault(false)

    override fun onCleared() {
        cleared.set(true)
        stopTicker()
        client?.releaseDrive(HoldReleaseReason.LEFT_SCREEN, fingerLifted = false)
        runCatching {
            ioExecutor.execute {
                val active = client
                client = null
                active?.close()
            }
        }
        ioExecutor.shutdown()
        decodeExecutor.shutdownNow()
        super.onCleared()
    }

    private companion object {
        const val TICK_INTERVAL_MS = 100L
    }
}

/**
 * Helper to avoid showing raw internal details for [EstopDelivery] or [LinkPhase] when idle.
 */
internal fun LinkPhase.plainLabel(): String = when (this) {
    LinkPhase.DISCONNECTED -> "Disconnected"
    LinkPhase.CONNECTING -> "Connecting"
    LinkPhase.CONNECTED -> "Connected"
    LinkPhase.REFUSED -> "Refused"
}

internal fun EstopDelivery.isStopConfirmed(): Boolean = this == EstopDelivery.CONFIRMED_STOPPED
