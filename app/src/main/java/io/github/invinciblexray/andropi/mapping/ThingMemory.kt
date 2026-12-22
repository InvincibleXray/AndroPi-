package io.github.invinciblexray.andropi.mapping

import io.github.invinciblexray.andropi.core.PerceptionObjectType
import io.github.invinciblexray.andropi.nav.model.WorldObject
import kotlin.math.hypot

/**
 * Remembers recognised things (a chair, a bag) where they were seen, also when they are out of view.
 *
 * Their distance is judged from the size in the picture, so a place here is a hint, not a measurement:
 * ways lead around it as long as there is another one, and it never makes anything free. People and
 * other things that move on their own are not remembered.
 *
 * Thread-safe. Positions are in the map frame of the localizer.
 */
class ThingMemory {
    data class Thing(val label: String, val xM: Float, val yM: Float, val widthM: Float, val seenMs: Long)

    private class Entry(var label: String, var x: Float, var y: Float, var width: Float, var times: Int, var seenMs: Long)

    private val entries = ArrayList<Entry>()

    @Synchronized
    fun add(objects: List<WorldObject>) {
        for (o in objects) {
            val x = o.mapXM ?: continue
            val y = o.mapYM ?: continue
            val distance = o.roverDistanceM ?: continue
            if (!x.isFinite() || !y.isFinite() || distance > MAX_DISTANCE_M || o.isCoasting) continue
            if (o.objectType == PerceptionObjectType.PERSON || o.label.lowercase() in MOVES) continue
            val width = (o.widthM ?: 0f).let { if (it.isFinite()) it.coerceIn(0f, MAX_WIDTH_M) else 0f }
            val e = entries.filter { it.label == o.label }.minByOrNull { hypot(it.x - x, it.y - y) }?.takeIf { hypot(it.x - x, it.y - y) <= SAME_M }
            if (e == null) {
                entries.add(Entry(o.label, x, y, width, 1, o.timestampMs))
                if (entries.size > MAX_THINGS) entries.remove(entries.minByOrNull { it.seenMs })
            } else if (o.timestampMs > e.seenMs) {
                // One picture counts once; the loop runs faster than the detector.
                e.times++
                val share = maxOf(1f / e.times, MIN_SHARE)
                e.x += (x - e.x) * share
                e.y += (y - e.y) * share
                e.width += (width - e.width) * share
                e.seenMs = o.timestampMs
            }
        }
    }

    @Synchronized
    fun things(nowMs: Long): List<Thing> {
        entries.removeAll { nowMs - it.seenMs > (if (it.times >= MIN_TIMES) FORGET_MS else UNSURE_MS) }
        return entries.filter { it.times >= MIN_TIMES }.map { Thing(it.label, it.x, it.y, it.width, it.seenMs) }
    }

    /** Points of the map the planner should rather go around: the middle of each thing and its sides. */
    fun hints(nowMs: Long): List<Pair<Float, Float>> = things(nowMs).flatMap { t ->
        val r = t.widthM / 2 - 0.05f
        if (r < 0.10f) listOf(Pair(t.xM, t.yM))
        else listOf(Pair(t.xM, t.yM), Pair(t.xM + r, t.yM), Pair(t.xM - r, t.yM), Pair(t.xM, t.yM + r), Pair(t.xM, t.yM - r))
    }

    @Synchronized
    fun clear() = entries.clear()

    private companion object {
        val MOVES = setOf("person", "cat", "dog", "bird")
        /** Further off, the distance judged from the picture is too rough. */
        const val MAX_DISTANCE_M = 2.5f
        const val MAX_WIDTH_M = 1.0f
        const val SAME_M = 0.5f
        const val MIN_TIMES = 5
        const val MIN_SHARE = 0.15f
        const val UNSURE_MS = 5_000L
        const val FORGET_MS = 600_000L
        const val MAX_THINGS = 40
    }
}
