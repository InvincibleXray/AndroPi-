package io.github.invinciblexray.andropi.sensors

import kotlin.math.PI
import kotlin.math.abs
import kotlin.math.sin
import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Test

class TiltFilterTest {
  private val stepNs = 20_000_000L

  @Test
  fun shakingOfTheAccelerometer_isNotATilt() {
    val filter = TiltFilter()
    filter.update(1L, 0f, 0f) // standing still before the motors start
    var worst = 0f
    for (i in 1..250) {
      // 1 m/s2 of shaking at 9 Hz reads as almost 6 degrees; the phone does not tilt.
      val tilt = filter.update(i * stepNs, (5.8 * sin(2 * PI * 9 * i * 0.02)).toFloat(), 0f)
      worst = maxOf(worst, abs(tilt))
    }
    assertTrue("worst $worst", worst < 0.6f)
  }

  @Test
  fun aRealTilt_isSeenAtOnce_andStays() {
    val filter = TiltFilter()
    repeat(50) { filter.update((it + 1) * stepNs, 0f, 0f) }
    var tilt = 0f
    for (i in 1..10) tilt = filter.update((50 + i) * stepNs, 3f * i, 3f) // tips over 30 degrees in 0.2 s
    assertEquals(30f, tilt, 0.5f)
    for (i in 1..100) tilt = filter.update((60 + i) * stepNs, 30f, 0f)
    assertEquals(30f, tilt, 0.1f)
  }

  @Test
  fun aWrongStartOrDrift_isTakenAwayByTheAccelerometer() {
    val filter = TiltFilter()
    filter.update(stepNs, 10f, 0f)
    var tilt = 0f
    for (i in 2..200) tilt = filter.update(i * stepNs, 2f, 0.01f)
    assertEquals(2f, tilt, 0.5f)
  }

  @Test
  fun withoutAGyro_orPutDownAnotherWay_theMeasuredTiltCounts() {
    val filter = TiltFilter()
    filter.update(stepNs, 0f, 0f)
    assertEquals(12f, filter.update(2 * stepNs, 12f, null), 0f)
    assertEquals(80f, filter.update(3 * stepNs, 80f, 0f), 0f)
  }
}
