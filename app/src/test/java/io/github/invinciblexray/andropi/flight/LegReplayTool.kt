package io.github.invinciblexray.andropi.flight

import io.github.invinciblexray.andropi.core.model.CameraFrame
import io.github.invinciblexray.andropi.perception.DistanceEstimator
import io.github.invinciblexray.andropi.sim.desktopLuma
import io.github.invinciblexray.andropi.vision.LegFinder
import java.io.File
import java.nio.ByteBuffer
import java.util.Locale
import java.util.TreeMap
import kotlin.math.abs
import kotlin.math.atan2
import kotlin.math.cos
import kotlin.math.hypot
import kotlin.math.max
import kotlin.math.sin
import kotlinx.serialization.json.Json
import kotlinx.serialization.json.double
import kotlinx.serialization.json.jsonArray
import kotlinx.serialization.json.jsonObject
import kotlinx.serialization.json.jsonPrimitive
import org.junit.Assume.assumeTrue
import org.junit.Test

/** Not a check: ANDROPI_SIM_LEGS=<file with a recording in every line>: how many real legs [LegFinder] finds in recorded drives, and what it finds where nothing stands. */
class LegReplayTool {
    private class Thing(val round: Boolean, val x: Double, val y: Double, val a: Double, val b: Double, val h: Double) {
        fun from(px: Double, py: Double) = if (round) hypot(px - x, py - y) - a else hypot(max(abs(px - x) - a / 2, 0.0), max(abs(py - y) - b / 2, 0.0))
    }

    @Test
    fun legs() {
        val list = System.getenv("ANDROPI_SIM_LEGS").orEmpty()
        assumeTrue(list.isNotEmpty())
        val seen = TreeMap<String, IntArray>()
        var pictures = 0
        var nanos = 0L
        val aside = ArrayList<Double>()
        for (path in File(list).readLines()) {
            val world = Json.parseToJsonElement(File("$path.world.json").readText()).jsonObject
            val things = world["obstacles"]!!.jsonArray.map { it.jsonObject }.map { o ->
                fun d(k: String) = o[k]?.jsonPrimitive?.double ?: 0.0
                val round = o["kind"]!!.jsonPrimitive.content == "cylinder"
                Thing(round, d("x"), d("y"), if (round) d("r") else d("w"), d("d"), d("h"))
            }
            val room = world["room"]?.jsonPrimitive?.content ?: "?"
            var before: FlightTick? = null
            var held: Pair<FlightFrame, ByteArray>? = null
            var n = 0
            File(path).inputStream().buffered().use { input ->
                FlightFormat.read(input) { entry, jpeg ->
                    if (entry.type == FlightEntry.FRAME && ++n % 3 == 0) held = entry.frame!! to jpeg!!
                    val t = entry.tick ?: return@read
                    val last = before
                    before = t
                    val (f, picture) = held ?: return@read
                    held = null
                    // The truth is known only at the ticks around the picture: not in a turn.
                    if (last == null || abs(Math.IEEEremainder((t.yawDeg - last.yawDeg).toDouble(), 360.0)) > 0.7) return@read
                    val x = (t.x + last.x) / 2.0; val y = (t.y + last.y) / 2.0; val yaw = Math.toRadians(t.yawDeg.toDouble())
                    val g = f.camera?.toGeometry() ?: return@read
                    val buf = ByteBuffer.allocateDirect(f.w * f.h)
                    if (!desktopLuma.decode(picture, f.w, f.h, buf)) return@read
                    buf.rewind()
                    val from = System.nanoTime()
                    val found = LegFinder.find(CameraFrame(f.seq, f.tNs, f.w, f.h, yBuffer = buf), g, DistanceEstimator.cameraPitchDeg(g, f.imu?.toReading()), 1.2f)
                    nanos += System.nanoTime() - from
                    pictures++
                    val places = found.map { l -> Pair(x + l.foot.xM * cos(yaw) - l.foot.yM * sin(yaw), y + l.foot.xM * sin(yaw) + l.foot.yM * cos(yaw)) }
                    for (o in things.filter { it.round && it.a <= 0.04 && it.h > 0.25 }) {
                        val dx = o.x - x; val dy = o.y - y
                        val ahead = dx * cos(yaw) + dy * sin(yaw) - g.aheadM; val left = -dx * sin(yaw) + dy * cos(yaw)
                        if (ahead !in 0.3..1.1 || abs(Math.toDegrees(atan2(left, ahead))) > 30) continue
                        val c = seen.getOrPut("leg at ${(ahead * 5).toInt() * 2} dm") { IntArray(2) }
                        val near = places.minOfOrNull { (px, py) -> o.from(px, py) }
                        c[0]++
                        if (near != null && near < 0.08) { c[1]++; aside += near }
                    }
                    for (p in places) {
                        val gap = things.minOf { it.from(p.first, p.second) }
                        val c = seen.getOrPut("found in $room") { IntArray(2) }
                        c[0]++
                        if (gap > 0.10) { c[1]++; if (System.getenv("ANDROPI_SIM_LEGS_SHOW") != null) println("OPEN $path seq ${f.seq} ${found[places.indexOf(p)]} gap ${String.format(Locale.US, "%.2f", gap)}") }
                    }
                }
            }
        }
        for ((k, c) in seen) println("LEGS $k: ${c[0]}, ${if (k.startsWith("leg")) "found" else "in the open"} ${c[1]}")
        println("LEGS pictures $pictures, ${nanos / max(1, pictures) / 1000} us each; off by ${String.format(Locale.US, "%.3f", aside.average())} m")
    }
}
