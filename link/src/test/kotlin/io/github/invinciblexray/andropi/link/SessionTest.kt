package io.github.invinciblexray.andropi.link

import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNotEquals
import org.junit.Assert.assertTrue
import org.junit.Test
import java.security.SecureRandom

class SessionTest {

    private class DeterministicRandom(private var seed: Int) : SecureRandom() {
        override fun nextBytes(bytes: ByteArray) {
            for (i in bytes.indices) {
                seed = seed * 1103515245 + 12345
                bytes[i] = ((seed ushr 16) and 0xFF).toByte()
            }
        }
    }

    private data class Pair(val remote: RemoteSession, val rover: RoverSession)

    private fun pairedKey(code: String = "MFRGGZDFMZTWQ2LK"): PairingKey =
        Pairing.deriveKey(PairingCode.parse(code))

    private fun establishPair(
        key: PairingKey = pairedKey(),
        remoteId: String = "remote-1",
        canDrive: Boolean = true,
        clientSeed: Int = 1,
        serverSeed: Int = 2,
    ): Pair {
        val remote = RemoteSession(remoteId, key, DeterministicRandom(clientSeed))
        val rover = RoverSession(key, DeterministicRandom(serverSeed))

        val hello = remote.startHandshake()
        val challengeResult = rover.receive(hello) as ServerReceiveResult.ChallengeIssued
        assertEquals(remoteId, challengeResult.remoteId)

        val authResult = remote.receive(challengeResult.frame) as ClientReceiveResult.HandshakeResponse
        val authed = rover.receive(authResult.frame) as ServerReceiveResult.Authenticated
        assertEquals(remoteId, authed.remoteId)

        val welcomeFrame = rover.encodeWelcome(canDrive)
        val welcomeResult = remote.receive(welcomeFrame) as ClientReceiveResult.Message
        assertEquals(RoverMessage.Welcome(remoteId, canDrive, authed.sessionId), welcomeResult.message)
        assertEquals(RemoteSession.State.ESTABLISHED, remote.state)
        assertEquals(RoverSession.State.ESTABLISHED, rover.state)
        return Pair(remote, rover)
    }

    @Test
    fun handshakeUsesFreshRandomNoncesFromBothSidesAndNeverExposesSecrets() {
        val key = pairedKey()
        val remoteA = RemoteSession("remote-1", key, DeterministicRandom(10))
        val remoteB = RemoteSession("remote-1", key, DeterministicRandom(20))
        val roverA = RoverSession(key, DeterministicRandom(30))
        val roverB = RoverSession(key, DeterministicRandom(40))

        val helloA = remoteA.startHandshake()
        val helloB = remoteB.startHandshake()
        assertNotEquals(helloA, helloB)

        val chalA = roverA.receive(helloA) as ServerReceiveResult.ChallengeIssued
        val chalB = roverB.receive(helloB) as ServerReceiveResult.ChallengeIssued
        assertNotEquals(chalA.frame, chalB.frame)

        // Pairing code must never travel in handshake frames.
        assertFalse(helloA.contains("MFRGGZDFMZTWQ2LK"))
        assertFalse(chalA.frame.contains("MFRGGZDFMZTWQ2LK"))
        assertFalse(remoteA.toString().contains("MFRGGZDFMZTWQ2LK"))
        assertFalse(roverA.toString().contains("MFRGGZDFMZTWQ2LK"))

        // Replaying helloA to roverB gives a different server nonce, so auth from session A fails on roverB.
        val authFromA = remoteA.receive(chalA.frame) as ClientReceiveResult.HandshakeResponse
        val roverC = RoverSession(key, DeterministicRandom(50))
        val replayOnB = roverC.receive(helloA) as ServerReceiveResult.ChallengeIssued
        assertNotEquals(chalA.frame, replayOnB.frame)
        val rejected = roverC.receive(authFromA.frame) as ServerReceiveResult.Rejected
        assertEquals(SessionRejectReason.BAD_SIGNATURE, rejected.reason)
        assertEquals(RoverSession.State.CLOSED, roverC.state)
    }

    @Test
    fun wrongPairingKeyFailsHandshakeOnBothSides() {
        val remote = RemoteSession("remote-1", pairedKey("MFRGGZDFMZTWQ2LK"), DeterministicRandom(1))
        val rover = RoverSession(pairedKey("MFRGGZDFMZTWQ2LL"), DeterministicRandom(2))

        val hello = remote.startHandshake()
        val challenge = rover.receive(hello) as ServerReceiveResult.ChallengeIssued

        val rejected = remote.receive(challenge.frame) as ClientReceiveResult.Rejected
        assertEquals(SessionRejectReason.BAD_SIGNATURE, rejected.reason)
        assertEquals(RemoteSession.State.CLOSED, remote.state)
    }

    @Test
    fun authenticatedMessagesWorkBothWaysWithGrowingNumbers() {
        val (remote, rover) = establishPair()

        val drive1 = remote.encode(RemoteMessage.Drive(0.4, -0.1))
        val drive2 = remote.encode(RemoteMessage.Drive(0.5, 0.0))
        val got1 = rover.receive(drive1) as ServerReceiveResult.Message
        val got2 = rover.receive(drive2) as ServerReceiveResult.Message
        assertEquals(RemoteMessage.Drive(0.4, -0.1), got1.message)
        assertEquals(RemoteMessage.Drive(0.5, 0.0), got2.message)

        val status = RoverMessage.Status(ControlMode.MANUAL, false, 0L, 77, 0.4, "ok", false)
        val statusFrame = rover.encode(status)
        val gotStatus = remote.receive(statusFrame) as ClientReceiveResult.Message
        assertEquals(status, gotStatus.message)
    }

    @Test
    fun repeatedAndOldMessagesAreRefused() {
        val (remote, rover) = establishPair()

        val first = remote.encode(RemoteMessage.Drive(0.2, 0.0))
        val second = remote.encode(RemoteMessage.Drive(0.6, 0.0))

        assertTrue(rover.receive(second) is ServerReceiveResult.Message)

        val repeated = rover.receive(second) as ServerReceiveResult.Rejected
        assertEquals(SessionRejectReason.REPLAY_OR_OLD, repeated.reason)

        val old = rover.receive(first) as ServerReceiveResult.Rejected
        assertEquals(SessionRejectReason.REPLAY_OR_OLD, old.reason)

        // A later valid message still works.
        val third = remote.encode(RemoteMessage.Alive)
        assertEquals(RemoteMessage.Alive, (rover.receive(third) as ServerReceiveResult.Message).message)
    }

    @Test
    fun changedBodySequenceOrSignatureIsRefusedAndDoesNotAdvanceSequence() {
        val (remote, rover) = establishPair()

        val validDrive = remote.encode(RemoteMessage.Drive(0.2, 0.0))
        val tamperedBody = validDrive.replace("0.2", "0.9")
        assertNotEquals(validDrive, tamperedBody)
        val bodyRejected = rover.receive(tamperedBody) as ServerReceiveResult.Rejected
        assertEquals(SessionRejectReason.BAD_SIGNATURE, bodyRejected.reason)

        val tamperedSeq = validDrive.replace("\"seq\":2", "\"seq\":999")
        assertNotEquals(validDrive, tamperedSeq)
        val seqRejected = rover.receive(tamperedSeq) as ServerReceiveResult.Rejected
        assertEquals(SessionRejectReason.BAD_SIGNATURE, seqRejected.reason)

        // Forged huge seq must not have poisoned lastAcceptedSeq, so the original seq=2 still passes.
        val originalResult = rover.receive(validDrive) as ServerReceiveResult.Message
        assertEquals(RemoteMessage.Drive(0.2, 0.0), originalResult.message)

        val next = remote.encode(RemoteMessage.Alive)
        val badMac = next.replace(Regex("\"mac\":\"[0-9a-f]{64}\""), "\"mac\":\"${"0".repeat(64)}\"")
        val macRejected = rover.receive(badMac) as ServerReceiveResult.Rejected
        assertEquals(SessionRejectReason.BAD_SIGNATURE, macRejected.reason)
    }

    @Test
    fun otherDirectionReflectedMessageIsRefused() {
        val (remote, rover) = establishPair()

        // Rover message reflected back to rover.
        val roverStatus = rover.encode(RoverMessage.Status(ControlMode.MANUAL, false, 0L, 50, 0.0, "ok", false))
        val reflectedToRover = rover.receive(roverStatus) as ServerReceiveResult.Rejected
        assertEquals(SessionRejectReason.WRONG_DIRECTION, reflectedToRover.reason)

        // Same message with direction field rewritten still fails HMAC.
        val rewrittenDir = roverStatus.replace("ROVER_TO_REMOTE", "REMOTE_TO_ROVER")
        val forgedDir = rover.receive(rewrittenDir) as ServerReceiveResult.Rejected
        assertEquals(SessionRejectReason.BAD_SIGNATURE, forgedDir.reason)

        // Remote message reflected back to remote.
        val remoteAlive = remote.encode(RemoteMessage.Alive)
        val reflectedToRemote = remote.receive(remoteAlive) as ClientReceiveResult.Rejected
        assertEquals(SessionRejectReason.WRONG_DIRECTION, reflectedToRemote.reason)
    }

    @Test
    fun oversizedFrameIsRefusedBeforeParsing() {
        val (remote, rover) = establishPair()
        val tooLongAscii = "a".repeat(LinkLimits.MAX_FRAME_BYTES + 1)
        val roverRejected = rover.receive(tooLongAscii) as ServerReceiveResult.Rejected
        assertEquals(SessionRejectReason.TOO_LARGE, roverRejected.reason)

        val remoteRejected = remote.receive(tooLongAscii) as ClientReceiveResult.Rejected
        assertEquals(SessionRejectReason.TOO_LARGE, remoteRejected.reason)

        // Fewer than 16384 UTF-16 chars, but more than 16384 UTF-8 bytes (3 bytes per char).
        val tooManyUtf8Bytes = "\u20AC".repeat(6000)
        assertTrue(tooManyUtf8Bytes.length < LinkLimits.MAX_FRAME_BYTES)
        val utf8Rejected = rover.receive(tooManyUtf8Bytes) as ServerReceiveResult.Rejected
        assertEquals(SessionRejectReason.TOO_LARGE, utf8Rejected.reason)

        // ByteArray overload rejects oversized raw input too.
        val rawRejected = rover.receive(ByteArray(LinkLimits.MAX_FRAME_BYTES + 1)) as ServerReceiveResult.Rejected
        assertEquals(SessionRejectReason.TOO_LARGE, rawRejected.reason)
    }

    @Test
    fun helloAndUnsignedRefusedAreRejectedInsideEstablishedSession() {
        val (remote, rover) = establishPair()

        val forgedHello = """{"dir":"REMOTE_TO_ROVER","seq":0,"body":"{\"type\":\"hello\",\"remoteId\":\"remote-1\",\"clientNonce\":\"${"a".repeat(64)}\"}","mac":""}"""
        val helloRejected = rover.receive(forgedHello) as ServerReceiveResult.Rejected
        assertEquals(SessionRejectReason.BAD_SEQUENCE, helloRejected.reason)

        val unsignedRefused = """{"dir":"ROVER_TO_REMOTE","seq":0,"body":"{\"type\":\"refused\",\"reason\":\"spoof\"}","mac":""}"""
        val refusedRejected = remote.receive(unsignedRefused) as ClientReceiveResult.Rejected
        assertEquals(SessionRejectReason.BAD_SEQUENCE, refusedRejected.reason)
    }

    @Test
    fun exactMaxFrameBytesAcceptedAndOneByteOverRefused() {
        val (remote, rover) = establishPair()

        val baseString = remote.encode(RemoteMessage.Alive)
        val exactFrame = baseString + " ".repeat(LinkLimits.MAX_FRAME_BYTES - baseString.toByteArray(Charsets.UTF_8).size)
        assertEquals(LinkLimits.MAX_FRAME_BYTES, exactFrame.toByteArray(Charsets.UTF_8).size)
        assertEquals(RemoteMessage.Alive, (rover.receive(exactFrame) as ServerReceiveResult.Message).message)

        val baseBytes = remote.encode(RemoteMessage.Alive)
        val exactBytes = (baseBytes + " ".repeat(LinkLimits.MAX_FRAME_BYTES - baseBytes.toByteArray(Charsets.UTF_8).size))
            .toByteArray(Charsets.UTF_8)
        assertEquals(LinkLimits.MAX_FRAME_BYTES, exactBytes.size)
        assertEquals(RemoteMessage.Alive, (rover.receive(exactBytes) as ServerReceiveResult.Message).message)

        val baseOver = remote.encode(RemoteMessage.Alive)
        val overFrame = baseOver + " ".repeat(LinkLimits.MAX_FRAME_BYTES - baseOver.toByteArray(Charsets.UTF_8).size + 1)
        assertEquals(LinkLimits.MAX_FRAME_BYTES + 1, overFrame.toByteArray(Charsets.UTF_8).size)
        assertEquals(SessionRejectReason.TOO_LARGE, (rover.receive(overFrame) as ServerReceiveResult.Rejected).reason)
        assertEquals(
            SessionRejectReason.TOO_LARGE,
            (rover.receive(overFrame.toByteArray(Charsets.UTF_8)) as ServerReceiveResult.Rejected).reason,
        )
    }

    @Test
    fun validlySignedInvalidDriveIsRejectedAndDoesNotAdvanceSequence() {
        val key = pairedKey()
        val remoteId = "remote-1"
        val remote = RemoteSession(remoteId, key, DeterministicRandom(1))
        val rover = RoverSession(key, DeterministicRandom(2))

        val helloFrame = remote.startHandshake()
        val helloEnv = LinkJson.json.decodeFromString(WireEnvelope.serializer(), helloFrame)
        val helloMsg = LinkJson.decodeRemoteOrNull(helloEnv.body) as RemoteMessage.Hello
        val clientNonce = Crypto.decodeHexOrNull(helloMsg.clientNonce, LinkLimits.NONCE_BYTES)!!

        val challengeResult = rover.receive(helloFrame) as ServerReceiveResult.ChallengeIssued
        val challengeEnv = LinkJson.json.decodeFromString(WireEnvelope.serializer(), challengeResult.frame)
        val challengeMsg = LinkJson.decodeRoverOrNull(challengeEnv.body) as RoverMessage.Challenge
        val serverNonce = Crypto.decodeHexOrNull(challengeMsg.serverNonce, LinkLimits.NONCE_BYTES)!!

        val authResult = remote.receive(challengeResult.frame) as ClientReceiveResult.HandshakeResponse
        assertTrue(rover.receive(authResult.frame) is ServerReceiveResult.Authenticated)
        assertTrue(remote.receive(rover.encodeWelcome(true)) is ClientReceiveResult.Message)

        val sessionKey = key.hmac(
            Crypto.lengthPrefixed(
                "andropi-link-session-v1".toByteArray(Charsets.UTF_8),
                clientNonce,
                serverNonce,
                remoteId.toByteArray(Charsets.UTF_8),
            ),
        )
        val invalidBody = """{"type":"drive","linear":1.5,"angular":0.0}"""
        val mac = Crypto.encodeHex(
            Crypto.hmacSha256(
                sessionKey,
                Crypto.lengthPrefixed(
                    "andropi-link-msg-v1".toByteArray(Charsets.UTF_8),
                    LinkDirection.REMOTE_TO_ROVER.name.toByteArray(Charsets.UTF_8),
                    Crypto.longToBytes(2L),
                    invalidBody.toByteArray(Charsets.UTF_8),
                ),
            ),
        )
        val signedInvalid = LinkJson.json.encodeToString(
            WireEnvelope.serializer(),
            WireEnvelope(LinkDirection.REMOTE_TO_ROVER, 2L, invalidBody, mac),
        )

        val rejected = rover.receive(signedInvalid) as ServerReceiveResult.Rejected
        assertEquals(SessionRejectReason.INVALID_MESSAGE, rejected.reason)

        // lastAcceptedSeq must not have advanced past 1, so the remote's real seq=2 frame still succeeds.
        val validNext = remote.encode(RemoteMessage.Alive)
        assertEquals(RemoteMessage.Alive, (rover.receive(validNext) as ServerReceiveResult.Message).message)
    }
}
