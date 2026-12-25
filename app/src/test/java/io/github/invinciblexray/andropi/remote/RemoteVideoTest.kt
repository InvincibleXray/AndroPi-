package io.github.invinciblexray.andropi.remote

import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertTrue
import org.junit.Assert.fail
import org.junit.Test
import java.io.ByteArrayInputStream
import java.io.ByteArrayOutputStream

class RemoteVideoTest {

    @Test
    fun rateCapsAtTenFpsAndDropsWhileInFlight() {
        val gate = RemoteVideoGate()
        assertFalse(gate.tryAccept(0L, hasWatchers = false))

        assertTrue(gate.tryAccept(1_000L, hasWatchers = true))
        // In flight -> dropped without queueing.
        assertFalse(gate.tryAccept(1_200L, hasWatchers = true))

        gate.release()
        assertFalse(gate.tryAccept(1_050L, hasWatchers = true))
        assertFalse(gate.tryAccept(1_099L, hasWatchers = true))
        assertTrue(gate.tryAccept(1_100L, hasWatchers = true))
        gate.release()
    }

    @Test
    fun buildPacketResizesOver640AndBindsHashToResizedBytes() {
        val gate = RemoteVideoGate()
        val resizedBytes = byteArrayOf(10, 20, 30, 40)
        val packet = gate.buildPacket(
            frameId = 7L,
            timestampMs = 5_000L,
            width = 1280,
            height = 720,
            jpeg = byteArrayOf(1, 2, 3),
            resizer = JpegResizer { _, _, _, maxWidth ->
                assertEquals(640, maxWidth)
                ResizedJpeg(resizedBytes, 640, 360)
            },
        )
        assertNotNull(packet)
        assertEquals(640, packet!!.header.width)
        assertEquals(360, packet.header.height)
        assertEquals(resizedBytes.size, packet.header.sizeBytes)
        assertEquals(FrameCodec.sha256Hex(resizedBytes), packet.header.sha256)
    }

    @Test
    fun frameCodecRejectsInvalidLengthsAndRoundTripsValidFrame() {
        val out = ByteArrayOutputStream()
        FrameCodec.writeFrame(out, byteArrayOf(1, 2, 3, 4), maxBytes = 16)
        val roundTrip = FrameCodec.readFrame(ByteArrayInputStream(out.toByteArray()), maxBytes = 16)
        assertEquals(4, roundTrip.size)

        val badLengths = listOf(
            byteArrayOf(0, 0, 0, 0),
            byteArrayOf(0xFF.toByte(), 0xFF.toByte(), 0xFF.toByte(), 0xFF.toByte()),
            byteArrayOf(0, 0, 0, 17),
        )
        for (bad in badLengths) {
            try {
                FrameCodec.readFrame(ByteArrayInputStream(bad), maxBytes = 16)
                fail("Expected FrameFormatException")
            } catch (_: FrameFormatException) {
            }
        }
    }
}
