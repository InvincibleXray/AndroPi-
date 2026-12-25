package io.github.invinciblexray.andropi.link

import org.junit.Assert.assertEquals
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Assert.fail
import org.junit.Test

class MessagesTest {

    private val nonceHex = "0123456789abcdef0123456789abcdef0123456789abcdef0123456789abcdef"
    private val proofHex = "fedcba9876543210fedcba9876543210fedcba9876543210fedcba9876543210"
    private val sessionIdHex = "00112233445566778899aabbccddeeff"

    @Test
    fun remoteMessagesRoundTripThroughJson() {
        val messages = listOf(
            RemoteMessage.Hello("remote-1", nonceHex),
            RemoteMessage.Drive(-1.0, 1.0),
            RemoteMessage.Drive(0.0, 0.0),
            RemoteMessage.EmergencyStop,
            RemoteMessage.ClearEmergencyStop(7L),
            RemoteMessage.SetMode(ControlMode.MANUAL),
            RemoteMessage.SetMode(ControlMode.AUTONOMOUS),
            RemoteMessage.WatchVideo(true),
            RemoteMessage.WatchVideo(false),
            RemoteMessage.Alive,
        )

        for (message in messages) {
            val encoded = LinkJson.encodeRemote(message)
            val decoded = LinkJson.decodeRemoteOrNull(encoded)
            assertEquals("Round-trip failed for $message", message, decoded)
        }
    }

    @Test
    fun roverMessagesRoundTripThroughJson() {
        val messages = listOf(
            RoverMessage.Challenge(nonceHex, proofHex),
            RoverMessage.Welcome("remote-1", true, sessionIdHex),
            RoverMessage.Refused("bad_auth"),
            RoverMessage.Status(
                mode = ControlMode.MANUAL,
                isStopped = true,
                stopId = 3L,
                battery = 82,
                speed = 0.0,
                text = "Stopped by operator",
                hasGoal = false,
            ),
            RoverMessage.Status(
                mode = ControlMode.AUTONOMOUS,
                isStopped = false,
                stopId = 0L,
                battery = null,
                speed = 0.25,
                text = "Driving",
                hasGoal = true,
            ),
            RoverMessage.VideoFrame(
                frameId = 42L,
                timestampMs = 123456L,
                width = 640,
                height = 480,
                sizeBytes = 12000,
                format = "jpeg",
            ),
        )

        for (message in messages) {
            val encoded = LinkJson.encodeRover(message)
            val decoded = LinkJson.decodeRoverOrNull(encoded)
            assertEquals("Round-trip failed for $message", message, decoded)
        }
    }

    @Test
    fun driveRejectsNonFiniteAndOutOfRangeValuesWithoutClamping() {
        val badDrives = listOf(
            RemoteMessage.Drive(Double.NaN, 0.0),
            RemoteMessage.Drive(0.0, Double.NaN),
            RemoteMessage.Drive(Double.POSITIVE_INFINITY, 0.0),
            RemoteMessage.Drive(Double.NEGATIVE_INFINITY, 0.0),
            RemoteMessage.Drive(0.0, Double.POSITIVE_INFINITY),
            RemoteMessage.Drive(1.0001, 0.0),
            RemoteMessage.Drive(-1.0001, 0.0),
            RemoteMessage.Drive(0.0, 1.5),
            RemoteMessage.Drive(0.0, -1.5),
        )

        for (bad in badDrives) {
            assertNotNull("Expected validation error for $bad", bad.validationError())
            try {
                LinkJson.encodeRemote(bad)
                fail("encodeRemote should refuse $bad")
            } catch (_: IllegalArgumentException) {
            }
        }
    }

    @Test
    fun decodeRemoteRefusesOutOfRangeSpecialFloatAndUnknownFields() {
        val badJson = listOf(
            """{"type":"drive","linear":1.2,"angular":0.0}""",
            """{"type":"drive","linear":0.0,"angular":-1.01}""",
            """{"type":"drive","linear":NaN,"angular":0.0}""",
            """{"type":"drive","linear":Infinity,"angular":0.0}""",
            """{"type":"drive","linear":1e309,"angular":0.0}""",
            """{"type":"drive","linear":0.5,"angular":0.0,"extra":1}""",
            """{"type":"clear_emergency_stop","stopId":0}""",
            """{"type":"clear_emergency_stop","stopId":-3}""",
            """{"type":"hello","remoteId":"","clientNonce":"$nonceHex"}""",
            """{"type":"hello","remoteId":"bad id!","clientNonce":"$nonceHex"}""",
            """{"type":"hello","remoteId":"remote-1","clientNonce":"${nonceHex.uppercase()}"}""",
            """{"type":"hello","remoteId":"remote-1","clientNonce":"abcd"}""",
            """{"type":"unknown"}""",
            """not-json""",
        )

        for (raw in badJson) {
            assertNull("Expected refusal for JSON: $raw", LinkJson.decodeRemoteOrNull(raw))
        }
    }

    @Test
    fun decodeRoverRefusesInvalidStatusAndVideoFrameValues() {
        val badStatus = listOf(
            RoverMessage.Status(ControlMode.MANUAL, false, -1L, 50, 0.0, "", false),
            RoverMessage.Status(ControlMode.MANUAL, false, 0L, -1, 0.0, "", false),
            RoverMessage.Status(ControlMode.MANUAL, false, 0L, 101, 0.0, "", false),
            RoverMessage.Status(ControlMode.MANUAL, false, 0L, 50, Double.NaN, "", false),
            RoverMessage.Status(ControlMode.MANUAL, false, 0L, 50, Double.POSITIVE_INFINITY, "", false),
            RoverMessage.Status(ControlMode.MANUAL, false, 0L, 50, 10.1, "", false),
            RoverMessage.Status(ControlMode.MANUAL, false, 0L, 50, 0.0, "x".repeat(513), false),
        )
        for (status in badStatus) {
            assertNotNull("Expected error for $status", status.validationError())
            try {
                LinkJson.encodeRover(status)
                fail("encodeRover should refuse $status")
            } catch (_: IllegalArgumentException) {
            }
        }

        val badFrames = listOf(
            RoverMessage.VideoFrame(-1L, 0L, 320, 240, 100, "jpeg"),
            RoverMessage.VideoFrame(0L, -1L, 320, 240, 100, "jpeg"),
            RoverMessage.VideoFrame(0L, 0L, 0, 240, 100, "jpeg"),
            RoverMessage.VideoFrame(0L, 0L, 4097, 240, 100, "jpeg"),
            RoverMessage.VideoFrame(0L, 0L, 320, 0, 100, "jpeg"),
            RoverMessage.VideoFrame(0L, 0L, 320, 240, 0, "jpeg"),
            RoverMessage.VideoFrame(0L, 0L, 320, 240, LinkLimits.MAX_VIDEO_FRAME_BYTES + 1, "jpeg"),
            RoverMessage.VideoFrame(0L, 0L, 320, 240, 100, ""),
            RoverMessage.VideoFrame(0L, 0L, 320, 240, 100, "JPEG"),
        )
        for (frame in badFrames) {
            assertNotNull("Expected error for $frame", frame.validationError())
            try {
                LinkJson.encodeRover(frame)
                fail("encodeRover should refuse $frame")
            } catch (_: IllegalArgumentException) {
            }
        }

        assertNull(LinkJson.decodeRoverOrNull("""{"type":"status","mode":"MANUAL","isStopped":false,"stopId":0,"battery":120,"speed":0.0,"text":"","hasGoal":false}"""))
        assertNull(LinkJson.decodeRoverOrNull("""{"type":"refused","reason":""}"""))
        assertTrue(RoverMessage.Status(ControlMode.MANUAL, false, 0L, 0, -0.5, "rev", false).isValid)
    }
}
