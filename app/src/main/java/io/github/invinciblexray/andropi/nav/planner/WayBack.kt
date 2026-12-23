package io.github.invinciblexray.andropi.nav.planner

import kotlin.math.ceil
import kotlin.math.floor
import kotlin.math.sqrt

/** Steering target along a route, with progress index and distance off route in metres. */
data class Ahead(val x: Float, val y: Float, val isLast: Boolean, val passedIndex: Int, val offM: Float)

/** Plans routes over driven pose-graph nodes so a robot with a short-lived local grid can get back. */
class WayBack(private val linkM: Float = 0.45f) {

    /**
     * Shortest route from [from] to [to] over [nodes], or null if invalid or disconnected.
     * Consecutive nodes link up to 0.8 m (longer gaps are jumps); others link when nearer than [linkM].
     */
    fun route(nodes: List<Pair<Float, Float>>, from: Pair<Float, Float>, to: Pair<Float, Float>, isBlocked: (Int, Int) -> Boolean = { _, _ -> false }): List<Pair<Float, Float>>? {
        if (!isFinite(from) || !isFinite(to) || nodes.isEmpty()) return null
        val n = nodes.size
        val xs = FloatArray(n); val ys = FloatArray(n)
        val dist = DoubleArray(n) { INF }; val prev = IntArray(n) { -1 }
        val heapNode = IntArray(n); val heapPos = IntArray(n) { -1 } // -1 unvisited, >=0 heap idx, -2 settled
        var heapSize = 0; var validCount = 0; var hasGoal = false
        val fx = from.first.toDouble(); val fy = from.second.toDouble()
        val tx = to.first.toDouble(); val ty = to.second.toDouble()
        val attachSq = ATTACH_MAX_M.toDouble() * ATTACH_MAX_M.toDouble()
        for (i in 0 until n) {
            val p = nodes[i]
            if (!isFinite(p)) { xs[i] = Float.NaN; continue }
            xs[i] = p.first; ys[i] = p.second; validCount++
            val ds = distSq(fx, fy, p.first.toDouble(), p.second.toDouble())
            if (ds <= attachSq) {
                dist[i] = sqrt(ds); heapNode[heapSize] = i; heapPos[i] = heapSize++
                siftUp(heapSize - 1, heapNode, heapPos, dist)
            }
            if (distSq(tx, ty, p.first.toDouble(), p.second.toDouble()) <= attachSq) hasGoal = true
        }
        if (heapSize == 0 || !hasGoal) return null

        val cell = if (linkM.isFinite() && linkM > 0f) linkM.toDouble() else 0.0
        val linkSq = cell * cell
        val consecSq = CONSECUTIVE_MAX_M.toDouble() * CONSECUTIVE_MAX_M.toDouble()
        // Grid cells match linkM to minimize neighbour checks; attach scans run once linearly above.
        val grid = if (cell > 0.0) Grid(xs, ys, validCount, cell) else null
        fun relax(u: Int, v: Int, du: Double, dSq: Double) {
            val nd = du + sqrt(dSq)
            if (nd >= dist[v] || isBlocked(u, v) || isBlocked(v, u)) return
            dist[v] = nd; prev[v] = u
            val pos = heapPos[v]
            if (pos == -1) { heapNode[heapSize] = v; heapPos[v] = heapSize++; siftUp(heapSize - 1, heapNode, heapPos, dist) }
            else siftUp(pos, heapNode, heapPos, dist)
        }

        var bestEnd = -1; var bestTotal = INF
        while (heapSize > 0) {
            val u = heapNode[0]; val du = dist[u]
            if (du >= bestTotal) break
            heapPos[u] = SETTLED
            if (--heapSize > 0) { heapNode[0] = heapNode[heapSize]; heapPos[heapNode[0]] = 0; siftDown(0, heapSize, heapNode, heapPos, dist) }
            val ux = xs[u].toDouble(); val uy = ys[u].toDouble()
            val gdSq = distSq(ux, uy, tx, ty)
            if (gdSq <= attachSq) { val t = du + sqrt(gdSq); if (t < bestTotal) { bestTotal = t; bestEnd = u } }
            var step = -1
            while (step <= 1) {
                val v = u + step
                if (v in 0 until n && heapPos[v] != SETTLED && xs[v].isFinite()) {
                    val ds = distSq(ux, uy, xs[v].toDouble(), ys[v].toDouble())
                    if (ds <= consecSq) relax(u, v, du, ds)
                }
                step += 2
            }
            if (grid != null) {
                val cx = cellOf(xs[u], cell); val cy = cellOf(ys[u], cell)
                for (ox in -1L..1L) for (oy in -1L..1L) {
                    var v = grid.head(cx + ox, cy + oy)
                    while (v != -1) {
                        if (v != u && v != u - 1 && v != u + 1 && heapPos[v] != SETTLED) {
                            val ds = distSq(ux, uy, xs[v].toDouble(), ys[v].toDouble())
                            if (ds < linkSq) relax(u, v, du, ds)
                        }
                        v = grid.next[v]
                    }
                }
            }
        }
        if (bestEnd == -1) return null

        val raw = ArrayList<Pair<Float, Float>>(); raw.add(to); var cur = bestEnd
        while (cur != -1) { raw.add(Pair(xs[cur], ys[cur])); cur = prev[cur] }
        raw.add(from); raw.reverse(); return thin(raw)
    }

    /**
     * Target [lookM] ahead of the nearest point within 1.5 m forward of [passedIndex].
     * Bounding the search prevents self-crossing routes from cutting ahead across the loop.
     */
    fun ahead(route: List<Pair<Float, Float>>, at: Pair<Float, Float>, lookM: Float = 1.2f, passedIndex: Int = 0): Ahead {
        val atOk = isFinite(at)
        if (route.isEmpty()) return Ahead(if (atOk) at.first else 0f, if (atOk) at.second else 0f, true, 0, 0f)
        val startIdx = passedIndex.coerceIn(0, route.lastIndex)
        val first = nextFinite(route, startIdx)
        if (first == -1) {
            val back = prevFinite(route, startIdx - 1)
            if (back == -1) return Ahead(0f, 0f, true, 0, 0f)
            val p = route[back]
            val off = if (atOk) sqrt(distSq(at.first.toDouble(), at.second.toDouble(), p.first.toDouble(), p.second.toDouble())).toFloat() else 0f
            return Ahead(p.first, p.second, true, back, off)
        }
        if (!atOk) return Ahead(route[first].first, route[first].second, true, first, 0f)
        val lastValid = prevFinite(route, route.lastIndex)
        val ax = at.first.toDouble(); val ay = at.second.toDouble()
        var bestS = first; var bestE = -1; var bestT = 0.0; var bestPassed = first; var bestSq = INF
        var rem = SEARCH_MAX_M.toDouble(); var curr = first
        while (rem > 0.0) {
            val next = nextFinite(route, curr + 1); if (next == -1) break
            val sx = route[curr].first.toDouble(); val sy = route[curr].second.toDouble()
            val dx = route[next].first.toDouble() - sx; val dy = route[next].second.toDouble() - sy
            val lenSq = dx * dx + dy * dy; val segLen = sqrt(lenSq)
            val tMax = if (segLen <= rem) 1.0 else rem / segLen
            val t = if (lenSq == 0.0) 0.0 else (((ax - sx) * dx + (ay - sy) * dy) / lenSq).coerceIn(0.0, tMax)
            val dSq = distSq(ax, ay, sx + t * dx, sy + t * dy)
            if (dSq < bestSq) { bestSq = dSq; bestS = curr; bestE = next; bestT = t; bestPassed = if (t >= 1.0) next else curr }
            rem -= segLen; curr = next
        }
        if (bestE == -1) return Ahead(route[first].first, route[first].second, true, first, sqrt(distSq(ax, ay, route[first].first.toDouble(), route[first].second.toDouble())).toFloat())
        val offM = sqrt(bestSq).toFloat()
        var look = if (lookM.isFinite() && lookM > 0f) lookM.toDouble() else 0.0
        var s = bestS; var e = bestE; var tStart = bestT
        while (e != -1) {
            val sx = route[s].first.toDouble(); val sy = route[s].second.toDouble()
            val dx = route[e].first.toDouble() - sx; val dy = route[e].second.toDouble() - sy
            val segLen = sqrt(dx * dx + dy * dy); val left = (1.0 - tStart) * segLen
            if (look < left) { val t = tStart + look / segLen; return Ahead((sx + t * dx).toFloat(), (sy + t * dy).toFloat(), false, bestPassed, offM) }
            if (e == lastValid) break
            look -= left; s = e; e = nextFinite(route, s + 1); tStart = 0.0
        }
        return Ahead(route[lastValid].first, route[lastValid].second, true, bestPassed, offM)
    }

    private fun thin(raw: List<Pair<Float, Float>>): List<Pair<Float, Float>> {
        val out = ArrayList<Pair<Float, Float>>(raw.size); out.add(raw[0])
        val tolSq = THIN_TOL_M.toDouble() * THIN_TOL_M.toDouble()
        val maxStep = MAX_STEP_M.toDouble(); val maxStepSq = maxStep * maxStep
        val breakSq = (maxStep + THIN_TOL_M.toDouble()).let { it * it }
        var a = 0
        while (a < raw.lastIndex) {
            val ax = raw[a].first.toDouble(); val ay = raw[a].second.toDouble(); var best = a
            for (b in a + 1..raw.lastIndex) {
                val bx = raw[b].first.toDouble(); val by = raw[b].second.toDouble()
                val dSq = distSq(ax, ay, bx, by)
                if (dSq > breakSq) break; if (dSq > maxStepSq) continue
                if ((a + 1 until b).all { k -> pointToSegDistSq(raw[k].first.toDouble(), raw[k].second.toDouble(), ax, ay, bx, by) <= tolSq }) best = b
            }
            if (best == a) { // Only reachable when linkM > MAX_STEP_M; split long hops to keep spacing bounded.
                val bx = raw[a + 1].first.toDouble(); val by = raw[a + 1].second.toDouble()
                val steps = ceil(sqrt(distSq(ax, ay, bx, by)) / maxStep).toInt().coerceAtLeast(2)
                for (i in 1 until steps) { val t = i.toDouble() / steps; out.add(Pair((ax + (bx - ax) * t).toFloat(), (ay + (by - ay) * t).toFloat())) }
                best = a + 1
            }
            out.add(raw[best]); a = best
        }
        return out
    }

    private class Grid(xs: FloatArray, ys: FloatArray, count: Int, cell: Double) {
        val mask: Int; val keyX: LongArray; val keyY: LongArray; val heads: IntArray; val next = IntArray(xs.size) { -1 }
        init {
            var cap = 16; val target = count.coerceAtMost(Int.MAX_VALUE / 4) * 2
            while (cap < target) cap = cap shl 1
            mask = cap - 1; keyX = LongArray(cap); keyY = LongArray(cap); heads = IntArray(cap) { -1 }
            for (i in xs.indices) {
                if (!xs[i].isFinite()) continue
                val cx = cellOf(xs[i], cell); val cy = cellOf(ys[i], cell); var slot = cellHash(cx, cy) and mask
                while (heads[slot] != -1 && (keyX[slot] != cx || keyY[slot] != cy)) slot = (slot + 1) and mask
                if (heads[slot] == -1) { keyX[slot] = cx; keyY[slot] = cy }
                next[i] = heads[slot]; heads[slot] = i
            }
        }
        fun head(cx: Long, cy: Long): Int { var slot = cellHash(cx, cy) and mask; while (heads[slot] != -1) { if (keyX[slot] == cx && keyY[slot] == cy) return heads[slot]; slot = (slot + 1) and mask }; return -1 }
    }

    private companion object {
        const val CONSECUTIVE_MAX_M = 0.8f; const val ATTACH_MAX_M = 0.8f
        const val THIN_TOL_M = 0.06f; const val MAX_STEP_M = 1.2f; const val SEARCH_MAX_M = 1.5f
        const val SETTLED = -2; const val INF = Double.POSITIVE_INFINITY

        fun siftUp(start: Int, hn: IntArray, hp: IntArray, d: DoubleArray) {
            var i = start; val node = hn[i]; val dv = d[node]
            while (i > 0) { val p = (i - 1) ushr 1; if (dv >= d[hn[p]]) break; hn[i] = hn[p]; hp[hn[i]] = i; i = p }
            hn[i] = node; hp[node] = i
        }
        fun siftDown(start: Int, size: Int, hn: IntArray, hp: IntArray, d: DoubleArray) {
            var i = start; val node = hn[i]; val dv = d[node]
            while (true) {
                val l = (i shl 1) + 1; if (l >= size) break
                val r = l + 1; val s = if (r < size && d[hn[r]] < d[hn[l]]) r else l
                if (dv <= d[hn[s]]) break
                hn[i] = hn[s]; hp[hn[i]] = i; i = s
            }
            hn[i] = node; hp[node] = i
        }
        fun pointToSegDistSq(px: Double, py: Double, ax: Double, ay: Double, bx: Double, by: Double): Double {
            val abx = bx - ax; val aby = by - ay; val lenSq = abx * abx + aby * aby
            if (lenSq == 0.0) return distSq(px, py, ax, ay)
            return (((px - ax) * abx + (py - ay) * aby) / lenSq).coerceIn(0.0, 1.0).let { t -> distSq(px, py, ax + t * abx, ay + t * aby) }
        }
        fun nextFinite(r: List<Pair<Float, Float>>, i: Int): Int { var k = i; while (k < r.size) { if (isFinite(r[k])) return k; k++ }; return -1 }
        fun prevFinite(r: List<Pair<Float, Float>>, i: Int): Int { var k = i; while (k >= 0) { if (isFinite(r[k])) return k; k-- }; return -1 }
        fun cellOf(v: Float, cell: Double): Long = floor(v.toDouble() / cell).toLong()
        fun cellHash(cx: Long, cy: Long): Int { var h = ((cx xor (cx ushr 32)).toInt() * 73856093) xor ((cy xor (cy ushr 32)).toInt() * 19349663); h = (h xor (h ushr 16)) * 0x45d9f3b; return h xor (h ushr 16) }
        fun distSq(ax: Double, ay: Double, bx: Double, by: Double): Double = (bx - ax).let { dx -> (by - ay).let { dy -> dx * dx + dy * dy } }
        fun isFinite(p: Pair<Float, Float>): Boolean = p.first.isFinite() && p.second.isFinite()
    }
}
