package io.github.invinciblexray.andropi.remoteapp.client

class BackoffSchedule(
    private val initialMs: Long = 500L,
    private val maxMs: Long = 5_000L,
    private val factor: Long = 2L,
) {
    init {
        require(initialMs > 0L) { "initialMs must be positive" }
        require(maxMs >= initialMs) { "maxMs must be >= initialMs" }
        require(factor >= 1L) { "factor must be >= 1" }
    }

    private var nextMs: Long = initialMs

    @Synchronized
    fun nextDelayMs(): Long {
        val current = nextMs
        nextMs = when {
            current >= maxMs -> maxMs
            current > Long.MAX_VALUE / factor -> maxMs
            else -> (current * factor).coerceAtMost(maxMs)
        }
        return current
    }

    @Synchronized
    fun reset() {
        nextMs = initialMs
    }
}
