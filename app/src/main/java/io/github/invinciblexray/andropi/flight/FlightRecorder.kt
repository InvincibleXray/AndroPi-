package io.github.invinciblexray.andropi.flight

import java.io.BufferedOutputStream
import java.io.File
import java.io.FileOutputStream
import java.io.OutputStream
import java.util.concurrent.ExecutorService
import java.util.concurrent.Executors
import java.util.concurrent.atomic.AtomicInteger
import kotlinx.coroutines.flow.MutableStateFlow
import kotlinx.coroutines.flow.StateFlow
import kotlinx.coroutines.flow.asStateFlow

data class FlightRecorderState(
    val recording: Boolean = false,
    val file: File? = null,
    val startedMs: Long = 0L,
    val frames: Int = 0,
    val dropped: Int = 0,
    val bytes: Long = 0L,
    /** Why the last recording ended by itself, or could not start. */
    val problem: String? = null,
)

/**
 * Writes pictures, sensors and decisions of a drive into one file, to look at and to run again on a PC.
 * Files are written on their own thread. When that falls behind, pictures are left out (and counted):
 * recording never makes the rover wait.
 */
class FlightRecorder(
    private val dir: File,
    private val encodeLuma: (luma: ByteArray, width: Int, height: Int) -> ByteArray?,
    private val freeBytes: () -> Long = { dir.usableSpace },
    private val nowMs: () -> Long = System::currentTimeMillis,
    private val maxMs: Long = MAX_MS,
    private val onLog: (String) -> Unit = {},
) {
    private val _state = MutableStateFlow(FlightRecorderState())
    val state: StateFlow<FlightRecorderState> = _state.asStateFlow()

    private inner class Session(val file: File, val out: OutputStream, val worker: ExecutorService, val startedMs: Long) {
        val waiting = AtomicInteger()
        var frames = 0
        var dropped = 0
        var bytes = 0L
    }

    @Volatile private var session: Session? = null
    val isRecording: Boolean get() = session != null

    @Synchronized
    fun start(app: String, phone: String, simulated: Boolean): Boolean {
        if (session != null) return true
        val now = nowMs()
        val result = runCatching {
            dir.mkdirs()
            if (freeBytes() < MIN_FREE_BYTES) throw java.io.IOException("Not enough free storage")
            val stamp = java.text.SimpleDateFormat("yyyyMMdd_HHmmss", java.util.Locale.US).format(java.util.Date(now))
            val file = File(dir, "drive_$stamp${FlightFormat.EXTENSION}")
            Session(file, BufferedOutputStream(FileOutputStream(file), 1 shl 17), Executors.newSingleThreadExecutor { Thread(it, "andropi-flight") }, now)
        }
        val s = result.getOrElse {
            _state.value = FlightRecorderState(problem = "Recording could not start: ${it.message}")
            return false
        }
        session = s
        _state.value = FlightRecorderState(recording = true, file = s.file, startedMs = now)
        write(s, FlightEntry(FlightEntry.START, version = FlightEntry.VERSION, app = app, phone = phone, simulated = simulated, startedMs = now))
        return true
    }

    /** [jpeg] is the picture as it came, or null: then [luma] is packed on the writing thread. */
    @Synchronized
    fun frame(frame: FlightFrame, jpeg: ByteArray?, luma: ByteArray?) {
        val s = session ?: return
        if (nowMs() - s.startedMs > maxMs) return finish("Recording stopped after ${maxMs / 60_000} minutes")
        if (jpeg == null && luma == null) return
        if (s.waiting.get() >= MAX_WAITING) {
            s.dropped++
            _state.value = _state.value.copy(dropped = s.dropped)
            return
        }
        s.waiting.incrementAndGet()
        s.worker.execute {
            try {
                val picture = jpeg ?: encodeLuma(luma!!, frame.w, frame.h)
                if (picture == null) s.dropped++ else if (put(s, FlightEntry(FlightEntry.FRAME, frame = frame), picture)) {
                    s.frames++
                    s.bytes += picture.size
                    if (session === s) _state.value = _state.value.copy(frames = s.frames, dropped = s.dropped, bytes = s.bytes)
                    if (s.frames % SPACE_CHECK_FRAMES == 0 && freeBytes() < MIN_FREE_BYTES) stopFromWorker(s, "Recording stopped: storage is almost full")
                }
            } finally {
                s.waiting.decrementAndGet()
            }
        }
    }

    @Synchronized
    fun tick(tick: FlightTick) {
        session?.let { write(it, FlightEntry(FlightEntry.TICK, tick = tick)) }
    }

    @Synchronized
    fun reset(reason: String) {
        session?.let { write(it, FlightEntry(FlightEntry.RESET, reason = reason)) }
    }

    /** Ends the recording; the file is complete when the returned wait is over. */
    @Synchronized
    fun stop() = finish(null)

    private fun finish(problem: String?) {
        val s = session ?: return
        session = null
        _state.value = _state.value.copy(recording = false, problem = problem)
        s.worker.execute {
            put(s, FlightEntry(FlightEntry.END, frames = s.frames, dropped = s.dropped))
            runCatching { s.out.close() }
            onLog("Recording saved: ${s.file.name}, ${s.frames} pictures, ${s.dropped} left out")
        }
        s.worker.shutdown()
        lastWorker = s.worker
    }

    private var lastWorker: ExecutorService? = null

    /** Waits until the last stopped recording is on the disk. */
    fun awaitSaved(timeoutMs: Long = 5_000L): Boolean =
        lastWorker?.awaitTermination(timeoutMs, java.util.concurrent.TimeUnit.MILLISECONDS) ?: true

    private fun write(s: Session, entry: FlightEntry) = s.worker.execute { put(s, entry) }

    private fun put(s: Session, entry: FlightEntry, jpeg: ByteArray? = null): Boolean =
        runCatching { FlightFormat.write(s.out, entry, jpeg) }
            .onFailure { stopFromWorker(s, "Recording stopped: ${it.message}") }.isSuccess

    @Synchronized
    private fun stopFromWorker(s: Session, problem: String) {
        if (session !== s) return
        onLog(problem)
        finish(problem)
    }

    fun recordings(): List<File> =
        dir.listFiles { f -> f.name.endsWith(FlightFormat.EXTENSION) }.orEmpty().sortedByDescending { it.name }

    fun delete(file: File): Boolean =
        file.parentFile == dir && file.name.endsWith(FlightFormat.EXTENSION) && file != _state.value.file.takeIf { isRecording } && file.delete()

    companion object {
        const val MAX_MS = 10 * 60_000L
        const val MIN_FREE_BYTES = 500L * 1024 * 1024
        private const val MAX_WAITING = 6
        private const val SPACE_CHECK_FRAMES = 60
    }
}
