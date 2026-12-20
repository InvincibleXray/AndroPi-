package io.github.invinciblexray.andropi.flight

import java.io.File
import java.util.Base64
import java.util.Locale
import kotlinx.serialization.json.Json
import org.junit.Assume.assumeTrue
import org.junit.Test

/** Not a check: runs a recording from a phone again and writes a page about it. See tools/replay-flight.ps1. */
class FlightReplayTool {
    private fun f(v: Number?, digits: Int = 3) = if (v == null) "null" else String.format(Locale.US, "%.${digits}f", v.toDouble())

    @Test
    fun replay() {
        val path = System.getenv("ANDROPI_FLIGHT").orEmpty()
        assumeTrue(path.isNotEmpty())
        val file = File(path)
        val r = file.inputStream().buffered().use { FlightReplay().run(it) }
        val d = r.difference()
        val last = r.rows.lastOrNull()
        val summary = buildString {
            val s = r.start
            appendLine("Recording: ${file.name} (${s?.phone}, app ${s?.app}, ${if (s?.simulated == true) "simulator" else "phone camera"})")
            appendLine("Pictures: ${r.rows.size} compared, ${r.withoutResult} without a result, ${r.end?.dropped ?: "?"} left out while recording${if (r.end == null) " (recording was cut off)" else ""}")
            if (last != null) {
                val a = r.since(r.rows[0].phone, last.phone)
                val b = r.since(r.rows[0].pc, last.pc)
                appendLine("End of drive, phone: forward ${f(a.first)} m, left ${f(a.second)} m, turned ${f(a.third, 1)} deg")
                appendLine("End of drive, PC:    forward ${f(b.first)} m, left ${f(b.second)} m, turned ${f(b.third, 1)} deg")
                appendLine("Largest difference: ${f(d.positionM)} m, ${f(d.yawDeg, 2)} deg, ${d.inliers} points; same trust ${f(d.sameTrust * 100, 1)} %, same corridor ${f(d.sameCorridor * 100, 1)} %")
                appendLine("Vision time on the phone: median ${r.rows.map { it.phone.ms }.sorted()[r.rows.size / 2]} ms")
            }
        }
        File("$path.txt").writeText(summary)
        File("$path.html").writeText(page(file.name, summary, r))
    }

    private fun page(name: String, summary: String, r: FlightReplay): String {
        val json = Json { allowSpecialFloatingPointValues = true }
        val first = r.rows.firstOrNull()
        val every = maxOf(1, (r.rows.size + MAX_PICTURES - 1) / MAX_PICTURES)
        val firstMs = (r.ticks.firstOrNull()?.ms ?: 0L)
        // Pictures carry the sensor clock and decisions the wall clock: both start with the recording.
        val rows = r.rows.withIndex().joinToString(",") { (i, row) ->
            val a = r.since(first!!.phone, row.phone)
            val b = r.since(first.pc, row.pc)
            "[${(row.tNs - first.tNs) / 1_000_000},${f(a.first)},${f(a.second)},${f(b.first)},${f(b.second)},${row.phone.inliers},\"${row.phone.trust}\",\"${row.phone.motion}\",\"${row.phone.corridor}\",${f(row.phone.speedMps)},${f(row.phone.ttcSec)},${row.rotation},${i / every}]"
        }
        val pictures = r.rows.withIndex().filter { it.index % every == 0 }.joinToString(",") { "\"" + Base64.getEncoder().encodeToString(it.value.jpeg) + "\"" }
        val ticks = r.ticks.joinToString(",") { json.encodeToString(FlightTick.serializer(), it.copy(ms = it.ms - firstMs)) }
        return javaClass.getResource("/flight-page.html")!!.readText()
            .replace("%NAME%", name).replace("%SUMMARY%", summary.replace("&", "&amp;").replace("<", "&lt;"))
            .replace("/*ROWS*/", rows).replace("/*PICTURES*/", pictures).replace("/*TICKS*/", ticks.replace("</", "<\\/"))
    }

    private companion object {
        const val MAX_PICTURES = 400
    }
}
