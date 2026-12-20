package io.github.invinciblexray.andropi.sensors

import org.junit.Assert.assertEquals
import org.junit.Assert.assertNull
import org.junit.Test

class GyroYawTrackTest {
  private val ms = 1_000_000L

  /** 200 Hz samples of a 90 deg/s turn that lasts from [fromMs] to [toMs]. */
  private fun track(fromMs: Long, toMs: Long, endMs: Long = 1_000) = GyroYawTrack().apply {
    for (t in 0L..endMs step 5L) add(t * ms, if (t in fromMs..toMs) Math.toRadians(90.0) else 0.0)
  }

  private fun GyroYawTrack.deg(from: Long, to: Long) = turnBetween(from * ms, to * ms)?.let { Math.toDegrees(it) }

  @Test
  fun aShortTurnBetweenTwoPicturesIsNotLost() {
    val t = track(420, 480)
    assertEquals(5.85, t.deg(400, 500)!!, 0.3) // both pictures were taken while standing still
    assertEquals(0.0, t.deg(500, 600)!!, 1e-6)
    assertEquals(-5.85, t.deg(500, 400)!!, 0.3)
  }

  @Test
  fun pictureTimesBetweenSamplesAreInterpolated() {
    assertEquals(0.18, track(0, 1_000).deg(501, 503)!!, 0.01)
  }

  @Test
  fun unknownTimesGiveNoAnswer() {
    val t = track(0, 1_000)
    assertEquals(90.0 * 0.13, t.deg(900, 1_030)!!, 0.1) // a little ahead of the last sample
    assertNull(t.deg(900, 1_100))
    assertNull(GyroYawTrack().deg(0, 10))
    t.add(1_400 * ms, 0.0) // samples missing
    t.add(1_405 * ms, 0.0)
    assertNull("turn across the gap is unknown", t.deg(900, 1_402))
    assertEquals(0.0, t.deg(1_400, 1_405)!!, 1e-9)
    t.clear()
    assertNull(t.deg(1_400, 1_405))
  }

  @Test
  fun oldSamplesAreForgottenNotGuessed() {
    val t = track(0, 10_000, endMs = 10_000)
    assertNull(t.deg(1_000, 9_900))
    assertEquals(90.0, t.deg(8_900, 9_900)!!, 0.5)
  }
}
