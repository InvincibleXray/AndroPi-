package io.github.invinciblexray.andropi.rust

import java.util.concurrent.CountDownLatch
import java.util.concurrent.atomic.AtomicInteger
import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Test

class RustComparisonTest {
    @Test(timeout = 60_000)
    fun whoAsks_neverWaits_andGetsKotlinUntilItHasPassed() {
        val mayEnd = CountDownLatch(1)
        val runs = AtomicInteger()
        val c = RustComparison("test") { runs.incrementAndGet(); mayEnd.await(); true to "same" }
        // Would hang here if the comparison ran on the thread that asks.
        repeat(100) { assertFalse(c.hasPassed()) }
        mayEnd.countDown()
        assertTrue(c.await())
        assertTrue(c.hasPassed())
        assertTrue(runs.get() == 1)
    }

    @Test(timeout = 60_000)
    fun anotherResult_orAFailure_keepsKotlin() {
        val different = RustComparison("test") { false to "different" }
        assertFalse(different.await())
        assertFalse(different.hasPassed())
        val broken = RustComparison("test") { error("broken") }
        assertFalse(broken.await())
        assertTrue(broken.report, "broken" in broken.report)
    }
}
