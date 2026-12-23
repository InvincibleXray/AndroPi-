package io.github.invinciblexray.andropi.nav.planner

import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Test
import kotlin.math.abs
import kotlin.math.sqrt

class WayBackTest {
    private val planner = WayBack()

    @Test
    fun straightBack() {
        val nodes = (0..10).map { it * 0.3f to 0f }
        val from = 3.0f to 0f
        val to = 0f to 0f
        val r = planner.route(nodes, from, to)
        assertNotNull(r)
        r!!
        assertEquals(from, r.first())
        assertEquals(to, r.last())
        assertEquals(3.0, pathLength(r).toDouble(), 1e-3)
        assertTrue(maxStep(r) <= 1.2001f)
        for (i in 1 until r.size) assertTrue(r[i].first < r[i - 1].first)
    }

    @Test
    fun loopClosedByNearnessIsCutShortTheRightWayRound() {
        val nodes = ArrayList<Pair<Float, Float>>()
        for (i in 0..4) nodes.add(0f to (-1.2f + i * 0.3f)) // entry spur up to (0, 0)
        for (i in 1..10) nodes.add((i * 0.3f) to 0f) // east to (3.0, 0)
        for (i in 1..5) nodes.add(3.0f to (i * 0.3f)) // north to (3.0, 1.5)
        for (i in 1..10) nodes.add((3.0f - i * 0.3f) to 1.5f) // west to (0, 1.5)
        for (i in 1..4) nodes.add(0f to (1.5f - i * 0.3f)) // south to (0, 0.3), near (0, 0)
        for (i in 1..4) nodes.add((-i * 0.3f) to 0.3f) // exit spur west to (-1.2, 0.3)

        val entry = 0f to -1.2f
        val exit = -1.2f to 0.3f
        val fwd = planner.route(nodes, entry, exit)
        assertNotNull(fwd)
        fwd!!
        assertEquals(entry, fwd.first())
        assertEquals(exit, fwd.last())
        assertTrue(pathLength(fwd) < 3.0f)
        assertTrue(fwd.all { it.first <= 0.05f && it.second <= 0.35f })

        val rev = planner.route(nodes, exit, entry)
        assertNotNull(rev)
        rev!!
        assertEquals(exit, rev.first())
        assertEquals(entry, rev.last())
        assertTrue(pathLength(rev) < 3.0f)
        assertTrue(rev.all { it.first <= 0.05f && it.second <= 0.35f })
    }

    @Test
    fun crossingItself() {
        val s = 0.35f // diagonal sqrt(2)*0.35 > 0.45 so only the crossing itself links
        val nodes = ArrayList<Pair<Float, Float>>()
        for (i in 0..8) nodes.add((-4 * s + i * s) to 0f) // index 4 at (0, 0)
        for (i in 1..4) nodes.add((4 * s) to (i * s))
        for (i in 1..4) nodes.add((4 * s - i * s) to (4 * s))
        for (i in 1..8) nodes.add(0f to (4 * s - i * s)) // index 20 at (0, 0)

        val from = (-4 * s) to 0f
        val to = 0f to (-4 * s)
        val r = planner.route(nodes, from, to)
        assertNotNull(r)
        r!!
        assertEquals(from, r.first())
        assertEquals(to, r.last())
        assertEquals((8 * s).toDouble(), pathLength(r).toDouble(), 1e-3)
        assertTrue(r.all { it.first <= 1e-4f && it.second <= 1e-4f })
    }

    @Test
    fun jumpBreaksConsecutiveLink() {
        val jumped = listOf(0f to 0f, 0.5f to 0f, 1.5f to 0f, 2.0f to 0f)
        assertNull(planner.route(jumped, 0f to 0f, 2.0f to 0f))

        val tight = listOf(0f to 0f, 0.75f to 0f, 1.5f to 0f)
        val r = planner.route(tight, 0f to 0f, 1.5f to 0f)
        assertNotNull(r)
        assertEquals(1.5, pathLength(r!!).toDouble(), 1e-3)
    }

    @Test
    fun blockedLinkLeadsOtherWayRound() {
        val s = 0.35f
        val nodes = ArrayList<Pair<Float, Float>>()
        for (i in 0..6) nodes.add((i * s) to 0f) // bottom 0..6: x = 0..2.10
        for (i in 1..4) nodes.add((6 * s) to (i * s)) // right 7..10: y = 0.35..1.40
        for (i in 1..6) nodes.add((6 * s - i * s) to (4 * s)) // top 11..16: x = 1.75..0
        for (i in 1..3) nodes.add(0f to (4 * s - i * s)) // left 17..19: y = 1.05..0.35

        val left = 0f to 0f
        val right = (6 * s) to 0f
        val direct = planner.route(nodes, left, right)
        assertNotNull(direct)
        assertEquals((6 * s).toDouble(), pathLength(direct!!).toDouble(), 1e-3)

        val blocked = { a: Int, b: Int -> a == 2 && b == 3 }
        val fwd = planner.route(nodes, left, right, blocked)
        assertNotNull(fwd)
        assertEquals((14 * s).toDouble(), pathLength(fwd!!).toDouble(), 1e-2)
        assertTrue(fwd.any { it.second > 1.3f })

        val rev = planner.route(nodes, right, left, blocked)
        assertNotNull(rev)
        assertEquals((14 * s).toDouble(), pathLength(rev!!).toDouble(), 1e-2)
        assertTrue(rev.any { it.second > 1.3f })
    }

    @Test
    fun thinningKeepsCorners() {
        val s = 0.35f
        val nodes = ArrayList<Pair<Float, Float>>()
        for (i in 0..4) nodes.add((i * s) to 0f)
        for (i in 1..4) nodes.add((4 * s) to (i * s))
        val r = planner.route(nodes, 0f to 0f, (4 * s) to (4 * s))
        assertNotNull(r)
        r!!
        assertEquals(5, r.size)
        assertTrue(r.any { abs(it.first - 4 * s) < 1e-4f && abs(it.second) < 1e-4f })
        assertTrue(maxStep(r) <= 1.2001f)

        val wobble = listOf(0f to 0f, 0.55f to 0.04f, 1.10f to 0f)
        val thin = planner.route(wobble, 0f to 0f, 1.10f to 0f)
        assertNotNull(thin)
        assertEquals(2, thin!!.size)
    }

    @Test
    fun aheadDoesNotJumpOverAtCrossing() {
        val route = listOf(
            0f to 0f, 1f to 0f, 2f to 0f, 2f to 1f,
            3f to 1f, 3f to 0f, 2f to 0f, 2f to -1f,
        )
        val firstPass = planner.ahead(route, at = 2.05f to 0.05f, lookM = 1.2f, passedIndex = 1)
        assertFalse(firstPass.isLast)
        assertEquals(2, firstPass.passedIndex)
        assertEquals(2.25, firstPass.x.toDouble(), 1e-3)
        assertEquals(1.0, firstPass.y.toDouble(), 1e-3)
        assertEquals(0.05, firstPass.offM.toDouble(), 1e-3)

        val secondPass = planner.ahead(route, at = 2f to -0.05f, lookM = 0.8f, passedIndex = 6)
        assertFalse(secondPass.isLast)
        assertEquals(6, secondPass.passedIndex)
        assertEquals(2.0, secondPass.x.toDouble(), 1e-3)
        assertEquals(-0.85, secondPass.y.toDouble(), 1e-3)
        assertEquals(0.0, secondPass.offM.toDouble(), 1e-3)

        val finish = planner.ahead(route, at = 2f to -0.5f, lookM = 1.2f, passedIndex = 6)
        assertTrue(finish.isLast)
        assertEquals(2.0, finish.x.toDouble(), 1e-3)
        assertEquals(-1.0, finish.y.toDouble(), 1e-3)
    }

    @Test
    fun fiveThousandNodesInTime() {
        val rows = 50
        val cols = 100
        val nodes = ArrayList<Pair<Float, Float>>(rows * cols)
        for (y in 0 until rows) {
            for (x in 0 until cols) {
                val col = if (y % 2 == 0) x else (cols - 1 - x)
                nodes.add((col * 0.3f) to (y * 0.35f))
            }
        }
        val from = 0f to 0f
        val to = ((cols - 1) * 0.3f) to ((rows - 1) * 0.35f)
        planner.route(nodes.subList(0, 50), from, 10 * 0.3f to 0f) // warm up JVM classes

        val t0 = System.nanoTime()
        val r = planner.route(nodes, from, to)
        val ms = (System.nanoTime() - t0) / 1e6

        assertNotNull(r)
        assertEquals(from, r!!.first())
        assertEquals(to, r.last())
        assertTrue(maxStep(r) <= 1.2001f)
        assertTrue("Expected < 200 ms, took $ms ms", ms < 200.0)
    }

    @Test
    fun emptyAndNonFinite() {
        assertNull(planner.route(emptyList(), 0f to 0f, 1f to 0f))
        assertNull(planner.route(listOf(0f to 0f, 0.3f to 0f), Float.NaN to 0f, 0.3f to 0f))
        assertNull(planner.route(listOf(0f to 0f, 0.3f to 0f), 0f to 0f, 0.3f to Float.POSITIVE_INFINITY))
        assertNull(planner.route(listOf(Float.NaN to 0f, 0f to Float.NEGATIVE_INFINITY), 0f to 0f, 0f to 0f))
        assertNull(planner.route(listOf(0f to 0f), 2f to 0f, 0f to 0f))

        // NaN breaks consecutive linking and keeps original indices for isBlocked.
        val withGap = listOf(0f to 0f, 0.4f to 0f, Float.NaN to 0f, 1.0f to 0f, 1.4f to 0f)
        assertNull(planner.route(withGap, 0f to 0f, 1.4f to 0f))

        val leadingNan = listOf(Float.NaN to 0f, 0f to 0f, 0.5f to 0f, 1.0f to 0f, 1.5f to 0f)
        assertNotNull(planner.route(leadingNan, 0f to 0f, 1.5f to 0f))
        assertNull(planner.route(leadingNan, 0f to 0f, 1.5f to 0f) { a, b -> a == 2 && b == 3 })

        val emptyAhead = planner.ahead(emptyList(), 1f to 2f)
        assertTrue(emptyAhead.isLast)
        assertTrue(emptyAhead.x.isFinite() && emptyAhead.y.isFinite() && emptyAhead.offM.isFinite())

        val nanAt = planner.ahead(listOf(0f to 0f, 1f to 0f), Float.NaN to 0f)
        assertTrue(nanAt.isLast)
        assertTrue(nanAt.x.isFinite() && nanAt.y.isFinite() && nanAt.offM.isFinite())

        val nanRoute = planner.ahead(listOf(0f to 0f, Float.NaN to 0f, 1f to 0f, 2f to 0f), 0.5f to 0f, lookM = 1.0f)
        assertFalse(nanRoute.isLast)
        assertEquals(0, nanRoute.passedIndex)
        assertEquals(1.5, nanRoute.x.toDouble(), 1e-3)
        assertEquals(0.0, nanRoute.y.toDouble(), 1e-3)
        assertEquals(0.0, nanRoute.offM.toDouble(), 1e-3)

        val allNan = planner.ahead(listOf(Float.NaN to 0f, 0f to Float.POSITIVE_INFINITY), 0f to 0f)
        assertTrue(allNan.isLast)
        assertEquals(0.0, allNan.x.toDouble(), 1e-6)
        assertEquals(0.0, allNan.y.toDouble(), 1e-6)
        assertEquals(0.0, allNan.offM.toDouble(), 1e-6)
    }

    private fun pathLength(pts: List<Pair<Float, Float>>): Float {
        var sum = 0.0
        for (i in 1 until pts.size) {
            val dx = pts[i].first.toDouble() - pts[i - 1].first.toDouble()
            val dy = pts[i].second.toDouble() - pts[i - 1].second.toDouble()
            sum += sqrt(dx * dx + dy * dy)
        }
        return sum.toFloat()
    }

    private fun maxStep(pts: List<Pair<Float, Float>>): Float {
        var best = 0.0
        for (i in 1 until pts.size) {
            val dx = pts[i].first.toDouble() - pts[i - 1].first.toDouble()
            val dy = pts[i].second.toDouble() - pts[i - 1].second.toDouble()
            best = maxOf(best, sqrt(dx * dx + dy * dy))
        }
        return best.toFloat()
    }
}
