package io.github.invinciblexray.andropi.flight

import java.io.File
import org.junit.Assume.assumeTrue
import org.junit.Test

/** Not a check: ANDROPI_KNOWN=<file with a recording in every line>, ANDROPI_KNOWN_OUT=<folder>: writes down what the app's own map knew at each picture of a drive. */
class KnownThingsTool {
    @Test
    fun known() {
        val list = System.getenv("ANDROPI_KNOWN").orEmpty()
        assumeTrue(list.isNotEmpty())
        val part = System.getenv("ANDROPI_KNOWN_PART").orEmpty().ifEmpty { "0/1" }.split('/').map { it.toInt() }
        for (path in File(list).readLines().filter { it.isNotBlank() }.filterIndexed { i, _ -> i % part[1] == part[0] }) {
            File(System.getenv("ANDROPI_KNOWN_OUT"), File(path).name + ".known.txt").bufferedWriter().use { out ->
                val replay = FlightReplay()
                replay.onTick = { _, _, mapper ->
                    val last = replay.rows.lastOrNull()
                    if (last != null) synchronized(mapper.spatialMap) {
                        fun text(points: List<Pair<Float, Float>>) = points.joinToString(" ") { (x, y) -> "%.2f,%.2f".format(java.util.Locale.US, x, y) }
                        out.write("${last.tNs}|${last.pc.x},${last.pc.y},${last.pc.yawDeg}|${text(mapper.spatialMap.obstaclePoints)}|${text(mapper.spatialMap.hiddenPoints)}\n")
                    }
                }
                File(path).inputStream().buffered().use { replay.run(it) }
            }
            println("KNOWN ${File(path).name}")
        }
    }
}
