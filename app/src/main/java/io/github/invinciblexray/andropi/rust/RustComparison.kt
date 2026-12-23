package io.github.invinciblexray.andropi.rust

import kotlin.concurrent.thread

/**
 * Compares the Rust versions with the Kotlin ones once, before Rust is used. This takes a second or more, so it
 * runs on a thread of its own: whoever asks first may be the loop that watches the sensors and stops the
 * rover, and must never wait for it. Until the comparison has passed, the Kotlin versions do the work.
 */
internal class RustComparison(private val tag: String, private val compare: () -> Pair<Boolean, String>) {
    @Volatile
    private var isSame = false

    @Volatile
    private var worker: Thread? = null

    /** What the comparison said, with the time both versions took; empty until it is done. */
    @Volatile
    var report: String = ""
        private set

    /** True once every result was equal. Starts the comparison when first asked; never waits. */
    fun hasPassed(): Boolean {
        if (worker == null) start()
        return isSame
    }

    /** For tests and replays only: waits for the comparison. */
    fun await(): Boolean {
        start().join()
        return isSame
    }

    private fun start(): Thread = synchronized(this) {
        worker ?: thread(start = false, isDaemon = true, name = "$tag-check", priority = Thread.MIN_PRIORITY) {
            val result = runCatching(compare)
            report = result.getOrNull()?.second ?: "Rust not used, the comparison failed: ${result.exceptionOrNull()}"
            isSame = result.getOrNull()?.first == true
            android.util.Log.i(tag, report)
        }.also {
            worker = it
            it.start()
        }
    }
}
