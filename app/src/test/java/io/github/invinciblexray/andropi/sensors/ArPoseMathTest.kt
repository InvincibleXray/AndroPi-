package io.github.invinciblexray.andropi.sensors

import org.junit.Assert.assertEquals
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertNull
import org.junit.Test
import kotlin.math.abs
import kotlin.math.cos
import kotlin.math.sin

class ArPoseMathTest {
    private data class Quat(val x: Float, val y: Float, val z: Float, val w: Float) {
        operator fun times(b: Quat): Quat = Quat(
            x = w * b.x + x * b.w + y * b.z - z * b.y,
            y = w * b.y - x * b.z + y * b.w + z * b.x,
            z = w * b.z + x * b.y - y * b.x + z * b.w,
            w = w * b.w - x * b.x - y * b.y - z * b.z,
        )
    }

    private fun axisAngle(ax: Double, ay: Double, az: Double, deg: Double): Quat {
        val half = Math.toRadians(deg) / 2.0
        val s = sin(half)
        val c = cos(half)
        return Quat((ax * s).toFloat(), (ay * s).toFloat(), (az * s).toFloat(), c.toFloat())
    }

    /**
     * Composes roll around optical axis +Z, then pitch down around local +X, then yaw left
     * around gravity-aligned world +Y.
     */
    private fun cameraQuat(yawLeftDeg: Double, pitchDownDeg: Double = 0.0, rollDeg: Double = 0.0): Quat =
        axisAngle(0.0, 1.0, 0.0, yawLeftDeg) *
            axisAngle(1.0, 0.0, 0.0, -pitchDownDeg) *
            axisAngle(0.0, 0.0, 1.0, rollDeg)

    private fun originAt(tx: Float, ty: Float, tz: Float, q: Quat): ArPoseMath.Origin {
        val origin = ArPoseMath.originFrom(tx, ty, tz, q.x, q.y, q.z, q.w)
        assertNotNull(origin)
        return origin!!
    }

    private fun localAt(origin: ArPoseMath.Origin, tx: Float, ty: Float, tz: Float, q: Quat): ArPoseMath.LocalPose {
        val local = ArPoseMath.toLocal(origin, tx, ty, tz, q.x, q.y, q.z, q.w)
        assertNotNull(local)
        return local!!
    }

    @Test
    fun straightAheadMatchesNegativeZ() {
        val q = cameraQuat(yawLeftDeg = 0.0)
        val origin = originAt(0f, 0.2f, 0f, q)

        val start = localAt(origin, 0f, 0.2f, 0f, q)
        assertEquals(0f, start.xM, POS_EPS)
        assertEquals(0f, start.yM, POS_EPS)
        assertEquals(0f, start.yawDeg, DEG_EPS)

        val moved = localAt(origin, 0f, 0.2f, -1.5f, q)
        assertEquals(1.5f, moved.xM, POS_EPS)
        assertEquals(0f, moved.yM, POS_EPS)
        assertEquals(0f, moved.yawDeg, DEG_EPS)
    }

    @Test
    fun leftIsNegativeXAndPositiveY() {
        val q = cameraQuat(yawLeftDeg = 0.0)
        val origin = originAt(0f, 0f, 0f, q)

        val left = localAt(origin, -0.75f, 0f, 0f, q)
        assertEquals(0f, left.xM, POS_EPS)
        assertEquals(0.75f, left.yM, POS_EPS)
        assertEquals(0f, left.yawDeg, DEG_EPS)

        val right = localAt(origin, 0.4f, 0f, 0f, q)
        assertEquals(0f, right.xM, POS_EPS)
        assertEquals(-0.4f, right.yM, POS_EPS)
        assertEquals(0f, right.yawDeg, DEG_EPS)
    }

    @Test
    fun turningLeftOnSpotIsPositiveYaw() {
        val origin = originAt(0f, 0f, 0f, cameraQuat(yawLeftDeg = 0.0))

        val left35 = localAt(origin, 0f, 0f, 0f, cameraQuat(yawLeftDeg = 35.0))
        assertEquals(0f, left35.xM, POS_EPS)
        assertEquals(0f, left35.yM, POS_EPS)
        assertEquals(35f, left35.yawDeg, DEG_EPS)

        val left90 = localAt(origin, 0f, 0f, 0f, cameraQuat(yawLeftDeg = 90.0))
        assertEquals(90f, left90.yawDeg, DEG_EPS)

        val right90 = localAt(origin, 0f, 0f, 0f, cameraQuat(yawLeftDeg = -90.0))
        assertEquals(-90f, right90.yawDeg, DEG_EPS)

        val behind = localAt(origin, 0f, 0f, 0f, cameraQuat(yawLeftDeg = 180.0))
        assertEquals(180f, abs(behind.yawDeg), DEG_EPS)

        val wrapNeg = localAt(origin, 0f, 0f, 0f, cameraQuat(yawLeftDeg = -179.0))
        assertEquals(-179f, wrapNeg.yawDeg, DEG_EPS)
    }

    @Test
    fun portraitAndLandscapeRollKeepSameHeading() {
        val landscapeOrigin = originAt(0f, 0f, 0f, cameraQuat(yawLeftDeg = 0.0, rollDeg = 0.0))

        for (roll in listOf(0.0, 90.0, -90.0, 180.0)) {
            val pose = localAt(landscapeOrigin, 0f, 0f, -1.0f, cameraQuat(yawLeftDeg = 0.0, rollDeg = roll))
            assertEquals(1.0f, pose.xM, POS_EPS)
            assertEquals(0f, pose.yM, POS_EPS)
            assertEquals(0f, pose.yawDeg, DEG_EPS)
        }

        val portraitOrigin = originAt(0f, 0f, 0f, cameraQuat(yawLeftDeg = 0.0, rollDeg = 90.0))
        val portraitTurn = localAt(portraitOrigin, 0f, 0f, 0f, cameraQuat(yawLeftDeg = 42.0, rollDeg = 90.0))
        assertEquals(0f, portraitTurn.xM, POS_EPS)
        assertEquals(0f, portraitTurn.yM, POS_EPS)
        assertEquals(42f, portraitTurn.yawDeg, DEG_EPS)
    }

    @Test
    fun pitchedDown20And60DegreesStayAccurate() {
        val origin20 = originAt(0f, 0.25f, 0f, cameraQuat(yawLeftDeg = 0.0, pitchDownDeg = 20.0))
        val moved20 = localAt(
            origin20,
            0f,
            0.75f,
            -1.2f,
            cameraQuat(yawLeftDeg = 25.0, pitchDownDeg = 20.0),
        )
        assertEquals(1.2f, moved20.xM, POS_EPS)
        assertEquals(0f, moved20.yM, POS_EPS)
        assertEquals(25f, moved20.yawDeg, DEG_EPS)

        // Changing pitch between start and current frame must not induce yaw drift.
        val repitched = localAt(
            origin20,
            0f,
            0.25f,
            -2.0f,
            cameraQuat(yawLeftDeg = 30.0, pitchDownDeg = 45.0, rollDeg = 90.0),
        )
        assertEquals(2.0f, repitched.xM, POS_EPS)
        assertEquals(0f, repitched.yM, POS_EPS)
        assertEquals(30f, repitched.yawDeg, DEG_EPS)

        val origin60 = originAt(0f, 0.3f, 0f, cameraQuat(yawLeftDeg = 0.0, pitchDownDeg = 60.0))
        val moved60 = localAt(
            origin60,
            -0.3f,
            0.1f,
            -0.8f,
            cameraQuat(yawLeftDeg = -40.0, pitchDownDeg = 60.0, rollDeg = -90.0),
        )
        assertEquals(0.8f, moved60.xM, POS_EPS)
        assertEquals(0.3f, moved60.yM, POS_EPS)
        assertEquals(-40f, moved60.yawDeg, DEG_EPS)
    }

    @Test
    fun arbitraryStartYawPortraitAndPitchWrapCleanly() {
        val startYaw = 137.0
        val startX = 2.0
        val startZ = -1.0
        val startQ = cameraQuat(yawLeftDeg = startYaw, pitchDownDeg = 20.0, rollDeg = 90.0)
        val origin = originAt(startX.toFloat(), 0.3f, startZ.toFloat(), startQ)

        val start = localAt(origin, startX.toFloat(), 0.3f, startZ.toFloat(), startQ)
        assertEquals(0f, start.xM, POS_EPS)
        assertEquals(0f, start.yM, POS_EPS)
        assertEquals(0f, start.yawDeg, DEG_EPS)

        val rad = Math.toRadians(startYaw)
        val fwdX = -sin(rad)
        val fwdZ = -cos(rad)
        val leftX = fwdZ
        val leftZ = -fwdX

        val ahead = 1.5
        val left = 0.6
        val tx = (startX + ahead * fwdX + left * leftX).toFloat()
        val tz = (startZ + ahead * fwdZ + left * leftZ).toFloat()

        // 137 + 60 = 197 deg crosses the +/-180 deg boundary in ARCore world space.
        val turnedLeft = localAt(origin, tx, 0.4f, tz, cameraQuat(yawLeftDeg = startYaw + 60.0, pitchDownDeg = 20.0, rollDeg = 90.0))
        assertEquals(1.5f, turnedLeft.xM, POS_EPS)
        assertEquals(0.6f, turnedLeft.yM, POS_EPS)
        assertEquals(60f, turnedLeft.yawDeg, DEG_EPS)

        val turnedRight = localAt(origin, tx, 0.4f, tz, cameraQuat(yawLeftDeg = startYaw - 20.0, pitchDownDeg = 20.0, rollDeg = 0.0))
        assertEquals(1.5f, turnedRight.xM, POS_EPS)
        assertEquals(0.6f, turnedRight.yM, POS_EPS)
        assertEquals(-20f, turnedRight.yawDeg, DEG_EPS)
    }

    @Test
    fun verticalAndInvalidPosesReturnNull() {
        val straightDown = cameraQuat(yawLeftDeg = 0.0, pitchDownDeg = 90.0)
        assertNull(ArPoseMath.originFrom(0f, 0f, 0f, straightDown.x, straightDown.y, straightDown.z, straightDown.w))

        val straightUp = cameraQuat(yawLeftDeg = 0.0, pitchDownDeg = -90.0)
        assertNull(ArPoseMath.originFrom(0f, 0f, 0f, straightUp.x, straightUp.y, straightUp.z, straightUp.w))

        assertNull(ArPoseMath.originFrom(0f, 0f, 0f, 0f, 0f, 0f, 0f))
        assertNull(ArPoseMath.originFrom(Float.NaN, 0f, 0f, 0f, 0f, 0f, 1f))

        val validOrigin = originAt(0f, 0f, 0f, cameraQuat(yawLeftDeg = 0.0))
        assertNull(ArPoseMath.toLocal(validOrigin, 0f, 0f, 0f, straightDown.x, straightDown.y, straightDown.z, straightDown.w))
        assertNull(ArPoseMath.toLocal(validOrigin, 0f, 0f, 0f, 0f, 0f, Float.NaN, 1f))

        val unnormalized = localAt(validOrigin, 0f, 0f, -0.5f, Quat(0f, 0f, 0f, 5f))
        assertEquals(0.5f, unnormalized.xM, POS_EPS)
        assertEquals(0f, unnormalized.yM, POS_EPS)
        assertEquals(0f, unnormalized.yawDeg, DEG_EPS)
    }

    private companion object {
        const val POS_EPS = 1e-4f
        const val DEG_EPS = 1e-3f
    }
}
