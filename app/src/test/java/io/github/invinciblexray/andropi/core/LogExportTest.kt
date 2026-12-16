package io.github.invinciblexray.andropi.core

import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Test

/** F7: Logbook history size and the pure log-export text format. */
class LogExportTest {

    @Test
    fun logbook_keepsEnoughHistoryForExport() {
        assertEquals(2000, Logbook.CAPACITY)
    }

    @Test
    fun snapshotChronological_isOldestFirst_andRespectsCapacity() {
        val book = Logbook(capacity = 3)
        (1..5).forEach { book.info("MOTION", "m$it") }
        val snap = book.snapshotChronological()
        assertEquals(listOf("m3", "m4", "m5"), snap.map { it.message })
        assertEquals(2, book.droppedCount.value)
        // UI flow stays newest-first
        assertEquals("m5", book.log.value.first().message)
    }

    @Test
    fun formatter_writesHeader_andAllTags_oldestFirst() {
        val entries = listOf(
            LogEntry(1, 1_000L, LogLevel.INFO, "WIFI", "connected"),
            LogEntry(2, 2_000L, LogLevel.WARNING, "MOTION", "DECISION gate=STOP\nsecond line"),
        )
        val text = LogExportFormatter.format(
            header = listOf("app" to "io.github.invinciblexray.andropi 1.0", "camera_height_m" to "0.2 (NOT calibrated)"),
            entries = entries,
            droppedCount = 4,
            generatedAtMs = 3_000L,
        )
        assertTrue(text.contains("app: io.github.invinciblexray.andropi 1.0"))
        assertTrue(text.contains("camera_height_m: 0.2 (NOT calibrated)"))
        assertTrue(text.contains("log_entries: 2"))
        assertTrue(text.contains("log_dropped_since_clear: 4"))
        assertTrue(text.indexOf("[WIFI] connected") in 0 until text.indexOf("[MOTION]"))
        // Multi-line messages are flattened so one entry = one line
        assertTrue(text.contains("[MOTION] DECISION gate=STOP second line"))
    }
}
