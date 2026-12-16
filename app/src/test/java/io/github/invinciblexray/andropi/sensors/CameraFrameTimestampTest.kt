package io.github.invinciblexray.andropi.sensors

import org.junit.Assert.assertEquals
import org.junit.Test

/** F8 — camera frame timestamp selection (exposure time vs. analysis-time fallback). */
class CameraFrameTimestampTest {

    private val now = 50_000_000_000L // 50 s of elapsedRealtimeNanos

    @Test
    fun usesSensorTimestamp_whenOnElapsedRealtimeBase() {
        val exposure = now - 35_000_000L // exposed 35 ms before analysis
        assertEquals(exposure, CameraFrameTimestamp.select(exposure, now))
    }

    @Test
    fun fallsBackToAnalysisTime_whenTimestampOnDifferentBase() {
        val uptimeBased = now - 5_000_000_000L // e.g. uptime base after 5 s of deep sleep
        assertEquals(now, CameraFrameTimestamp.select(uptimeBased, now))
        val farFuture = now + 2_000_000_000L
        assertEquals(now, CameraFrameTimestamp.select(farFuture, now))
    }

    @Test
    fun fallsBackToAnalysisTime_whenTimestampMissing() {
        assertEquals(now, CameraFrameTimestamp.select(0L, now))
        assertEquals(now, CameraFrameTimestamp.select(-1L, now))
    }

    @Test
    fun boundaryIsOneSecond() {
        assertEquals(now - 1_000_000_000L, CameraFrameTimestamp.select(now - 1_000_000_000L, now))
        assertEquals(now, CameraFrameTimestamp.select(now - 1_000_000_001L, now))
    }
}
