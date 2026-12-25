package io.github.invinciblexray.andropi.link

import kotlinx.serialization.Serializable
import kotlinx.serialization.SerializationException
import java.nio.ByteBuffer
import java.nio.charset.CharacterCodingException
import java.nio.charset.CodingErrorAction
import java.security.SecureRandom

@Serializable
enum class LinkDirection {
    REMOTE_TO_ROVER,
    ROVER_TO_REMOTE,
}

enum class SessionRejectReason {
    TOO_LARGE,
    MALFORMED,
    WRONG_DIRECTION,
    BAD_SEQUENCE,
    REPLAY_OR_OLD,
    BAD_SIGNATURE,
    INVALID_MESSAGE,
    INVALID_PHASE,
    INVALID_STATE,
    REFUSED,
}

sealed class ClientReceiveResult {
    data class HandshakeResponse(val frame: String) : ClientReceiveResult()
    data class Message(val message: RoverMessage) : ClientReceiveResult()
    data class Rejected(val reason: SessionRejectReason, val detail: String) : ClientReceiveResult()
}

sealed class ServerReceiveResult {
    data class ChallengeIssued(val frame: String, val remoteId: String) : ServerReceiveResult()
    data class Authenticated(val remoteId: String, val sessionId: String) : ServerReceiveResult()
    data class Message(val remoteId: String, val message: RemoteMessage) : ServerReceiveResult()
    data class Rejected(
        val reason: SessionRejectReason,
        val detail: String,
        val refusedFrame: String? = null,
    ) : ServerReceiveResult()
}

@Serializable
internal data class WireEnvelope(
    val dir: LinkDirection,
    val seq: Long,
    val body: String,
    val mac: String = "",
)

private object SessionProtocol {
    val MSG_LABEL = "andropi-link-msg-v1".toByteArray(Charsets.UTF_8)
    val SESSION_LABEL = "andropi-link-session-v1".toByteArray(Charsets.UTF_8)
    val CHALLENGE_LABEL = "andropi-link-challenge-v1".toByteArray(Charsets.UTF_8)
    val SESSION_ID_LABEL = "andropi-link-id-v1".toByteArray(Charsets.UTF_8)

    fun deriveSessionKey(
        pairingKey: PairingKey,
        clientNonce: ByteArray,
        serverNonce: ByteArray,
        remoteId: String,
    ): ByteArray {
        val idBytes = remoteId.toByteArray(Charsets.UTF_8)
        return pairingKey.hmac(Crypto.lengthPrefixed(SESSION_LABEL, clientNonce, serverNonce, idBytes))
    }

    fun serverProof(
        sessionKey: ByteArray,
        remoteId: String,
        clientNonce: ByteArray,
        serverNonce: ByteArray,
    ): ByteArray {
        val idBytes = remoteId.toByteArray(Charsets.UTF_8)
        return Crypto.hmacSha256(sessionKey, Crypto.lengthPrefixed(CHALLENGE_LABEL, idBytes, clientNonce, serverNonce))
    }

    fun messageMac(sessionKey: ByteArray, dir: LinkDirection, seq: Long, body: String): ByteArray {
        val dirBytes = dir.name.toByteArray(Charsets.UTF_8)
        val seqBytes = Crypto.longToBytes(seq)
        val bodyBytes = body.toByteArray(Charsets.UTF_8)
        return Crypto.hmacSha256(sessionKey, Crypto.lengthPrefixed(MSG_LABEL, dirBytes, seqBytes, bodyBytes))
    }

    fun sessionId(sessionKey: ByteArray): String {
        val full = Crypto.hmacSha256(sessionKey, Crypto.lengthPrefixed(SESSION_ID_LABEL))
        return Crypto.encodeHex(full.copyOf(LinkLimits.SESSION_ID_BYTES))
    }

    fun decodeUtf8Bounded(rawBytes: ByteArray): String? {
        if (rawBytes.size > LinkLimits.MAX_FRAME_BYTES) return null
        val decoder = Charsets.UTF_8.newDecoder()
            .onMalformedInput(CodingErrorAction.REPORT)
            .onUnmappableCharacter(CodingErrorAction.REPORT)
        return try {
            decoder.decode(ByteBuffer.wrap(rawBytes)).toString()
        } catch (_: CharacterCodingException) {
            null
        }
    }

    fun isStringWithinLimit(rawFrame: String): Boolean {
        if (rawFrame.length > LinkLimits.MAX_FRAME_BYTES) return false
        return rawFrame.toByteArray(Charsets.UTF_8).size <= LinkLimits.MAX_FRAME_BYTES
    }

    fun parseEnvelope(rawFrame: String): WireEnvelope? {
        return try {
            LinkJson.json.decodeFromString(WireEnvelope.serializer(), rawFrame)
        } catch (_: SerializationException) {
            null
        } catch (_: IllegalArgumentException) {
            null
        }
    }

    fun encodeEnvelope(dir: LinkDirection, seq: Long, body: String, macHex: String): String {
        return LinkJson.json.encodeToString(WireEnvelope.serializer(), WireEnvelope(dir, seq, body, macHex))
    }

    fun encodeUnsignedRemote(message: RemoteMessage): String {
        return encodeEnvelope(LinkDirection.REMOTE_TO_ROVER, 0L, LinkJson.encodeRemote(message), "")
    }

    fun encodeUnsignedRover(message: RoverMessage): String {
        return encodeEnvelope(LinkDirection.ROVER_TO_REMOTE, 0L, LinkJson.encodeRover(message), "")
    }
}

private class SessionCipher(sessionKey: ByteArray) {
    private val key = sessionKey.copyOf()
    private var cleared = false

    fun sign(dir: LinkDirection, seq: Long, body: String): String {
        check(!cleared) { "Session key was cleared" }
        return Crypto.encodeHex(SessionProtocol.messageMac(key, dir, seq, body))
    }

    fun verify(dir: LinkDirection, seq: Long, body: String, macHex: String): Boolean {
        check(!cleared) { "Session key was cleared" }
        val provided = Crypto.decodeHexOrNull(macHex, LinkLimits.MAC_BYTES) ?: return false
        val expected = SessionProtocol.messageMac(key, dir, seq, body)
        return Crypto.constantTimeEquals(provided, expected)
    }

    fun clear() {
        key.fill(0)
        cleared = true
    }

    override fun toString(): String = "SessionCipher(redacted)"
}

class RemoteSession(
    val remoteId: String,
    private val pairingKey: PairingKey,
    private val random: SecureRandom = SecureRandom(),
) {
    enum class State {
        NEW,
        AWAITING_CHALLENGE,
        AWAITING_WELCOME,
        ESTABLISHED,
        CLOSED,
    }

    init {
        require(isValidRemoteId(remoteId)) { "Invalid remoteId" }
    }

    var state: State = State.NEW
        private set

    var sessionId: String? = null
        private set

    private var clientNonce: ByteArray? = null
    private var cipher: SessionCipher? = null
    private var nextSendSeq: Long = 1L
    private var lastAcceptedSeq: Long = 0L

    fun startHandshake(): String {
        check(state == State.NEW) { "Handshake already started" }
        val nonce = Crypto.randomBytes(LinkLimits.NONCE_BYTES, random)
        clientNonce = nonce
        state = State.AWAITING_CHALLENGE
        return SessionProtocol.encodeUnsignedRemote(
            RemoteMessage.Hello(remoteId, Crypto.encodeHex(nonce)),
        )
    }

    fun receive(rawBytes: ByteArray): ClientReceiveResult {
        if (rawBytes.size > LinkLimits.MAX_FRAME_BYTES) {
            return ClientReceiveResult.Rejected(SessionRejectReason.TOO_LARGE, "Frame too large")
        }
        val text = SessionProtocol.decodeUtf8Bounded(rawBytes)
            ?: return ClientReceiveResult.Rejected(SessionRejectReason.MALFORMED, "Invalid UTF-8")
        return receiveParsed(text)
    }

    fun receive(rawFrame: String): ClientReceiveResult {
        if (!SessionProtocol.isStringWithinLimit(rawFrame)) {
            return ClientReceiveResult.Rejected(SessionRejectReason.TOO_LARGE, "Frame too large")
        }
        return receiveParsed(rawFrame)
    }

    fun encode(message: RemoteMessage): String {
        check(state == State.ESTABLISHED) { "Session is not established" }
        require(message !is RemoteMessage.Hello) { "Hello is only allowed during handshake" }
        val body = LinkJson.encodeRemote(message)
        return encodeSigned(body)
    }

    fun close() {
        clientNonce?.fill(0)
        clientNonce = null
        cipher?.clear()
        cipher = null
        state = State.CLOSED
    }

    override fun toString(): String = "RemoteSession(remoteId=$remoteId, state=$state)"

    private fun receiveParsed(rawFrame: String): ClientReceiveResult {
        if (state == State.NEW || state == State.CLOSED) {
            return ClientReceiveResult.Rejected(SessionRejectReason.INVALID_STATE, "Session cannot receive")
        }
        val env = SessionProtocol.parseEnvelope(rawFrame)
            ?: return ClientReceiveResult.Rejected(SessionRejectReason.MALFORMED, "Malformed envelope")
        if (env.dir != LinkDirection.ROVER_TO_REMOTE) {
            return ClientReceiveResult.Rejected(SessionRejectReason.WRONG_DIRECTION, "Unexpected direction")
        }

        return when (state) {
            State.AWAITING_CHALLENGE -> handleChallenge(env)
            State.AWAITING_WELCOME -> handleWelcome(env)
            State.ESTABLISHED -> handleEstablished(env)
            State.NEW, State.CLOSED -> ClientReceiveResult.Rejected(SessionRejectReason.INVALID_STATE, "Session closed")
        }
    }

    private fun handleChallenge(env: WireEnvelope): ClientReceiveResult {
        if (env.seq != 0L || env.mac.isNotEmpty()) {
            close()
            return ClientReceiveResult.Rejected(SessionRejectReason.BAD_SEQUENCE, "Expected unsigned handshake frame")
        }
        val message = LinkJson.decodeRoverOrNull(env.body)
        if (message == null) {
            close()
            return ClientReceiveResult.Rejected(SessionRejectReason.INVALID_MESSAGE, "Invalid handshake message")
        }
        if (message is RoverMessage.Refused) {
            close()
            return ClientReceiveResult.Rejected(SessionRejectReason.REFUSED, message.reason)
        }
        if (message !is RoverMessage.Challenge) {
            close()
            return ClientReceiveResult.Rejected(SessionRejectReason.INVALID_PHASE, "Expected challenge")
        }

        val cNonce = clientNonce ?: run {
            close()
            return ClientReceiveResult.Rejected(SessionRejectReason.INVALID_STATE, "Missing client nonce")
        }
        val sNonce = Crypto.decodeHexOrNull(message.serverNonce, LinkLimits.NONCE_BYTES) ?: run {
            close()
            return ClientReceiveResult.Rejected(SessionRejectReason.INVALID_MESSAGE, "Invalid server nonce")
        }
        val providedProof = Crypto.decodeHexOrNull(message.serverProof, LinkLimits.MAC_BYTES) ?: run {
            close()
            return ClientReceiveResult.Rejected(SessionRejectReason.BAD_SIGNATURE, "Invalid server proof")
        }

        val derivedKey = SessionProtocol.deriveSessionKey(pairingKey, cNonce, sNonce, remoteId)
        try {
            val expectedProof = SessionProtocol.serverProof(derivedKey, remoteId, cNonce, sNonce)
            if (!Crypto.constantTimeEquals(providedProof, expectedProof)) {
                close()
                return ClientReceiveResult.Rejected(SessionRejectReason.BAD_SIGNATURE, "Challenge proof mismatch")
            }
            cipher = SessionCipher(derivedKey)
            sessionId = SessionProtocol.sessionId(derivedKey)
            cNonce.fill(0)
            clientNonce = null
            state = State.AWAITING_WELCOME
            val authFrame = encodeSigned(LinkJson.encodeRemote(RemoteMessage.Alive))
            return ClientReceiveResult.HandshakeResponse(authFrame)
        } finally {
            derivedKey.fill(0)
        }
    }

    private fun handleWelcome(env: WireEnvelope): ClientReceiveResult {
        if (env.seq == 0L && env.mac.isEmpty()) {
            val unsigned = LinkJson.decodeRoverOrNull(env.body)
            if (unsigned is RoverMessage.Refused) {
                close()
                return ClientReceiveResult.Rejected(SessionRejectReason.REFUSED, unsigned.reason)
            }
            return ClientReceiveResult.Rejected(SessionRejectReason.BAD_SEQUENCE, "Expected signed welcome")
        }
        val verified = verifyAndDecode(env)
        if (verified is ClientReceiveResult.Rejected) return verified
        val message = (verified as ClientReceiveResult.Message).message
        if (message !is RoverMessage.Welcome || message.remoteId != remoteId || message.sessionId != sessionId) {
            return ClientReceiveResult.Rejected(SessionRejectReason.INVALID_PHASE, "Expected matching welcome")
        }
        lastAcceptedSeq = env.seq
        state = State.ESTABLISHED
        return verified
    }

    private fun handleEstablished(env: WireEnvelope): ClientReceiveResult {
        val verified = verifyAndDecode(env)
        if (verified is ClientReceiveResult.Rejected) return verified
        val message = (verified as ClientReceiveResult.Message).message
        if (message is RoverMessage.Challenge || message is RoverMessage.Welcome) {
            return ClientReceiveResult.Rejected(SessionRejectReason.INVALID_PHASE, "Handshake message after connect")
        }
        lastAcceptedSeq = env.seq
        return verified
    }

    private fun verifyAndDecode(env: WireEnvelope): ClientReceiveResult {
        if (env.seq <= 0L) {
            return ClientReceiveResult.Rejected(SessionRejectReason.BAD_SEQUENCE, "Sequence must be positive")
        }
        if (env.seq <= lastAcceptedSeq) {
            return ClientReceiveResult.Rejected(SessionRejectReason.REPLAY_OR_OLD, "Old or repeated sequence")
        }
        val activeCipher = cipher
            ?: return ClientReceiveResult.Rejected(SessionRejectReason.INVALID_STATE, "Missing session cipher")
        if (!activeCipher.verify(env.dir, env.seq, env.body, env.mac)) {
            return ClientReceiveResult.Rejected(SessionRejectReason.BAD_SIGNATURE, "Signature mismatch")
        }
        val message = LinkJson.decodeRoverOrNull(env.body)
            ?: return ClientReceiveResult.Rejected(SessionRejectReason.INVALID_MESSAGE, "Invalid message body")
        return ClientReceiveResult.Message(message)
    }

    private fun encodeSigned(body: String): String {
        val activeCipher = cipher ?: error("Session cipher not initialized")
        check(nextSendSeq < Long.MAX_VALUE) { "Sequence space exhausted" }
        val seq = nextSendSeq++
        val mac = activeCipher.sign(LinkDirection.REMOTE_TO_ROVER, seq, body)
        return SessionProtocol.encodeEnvelope(LinkDirection.REMOTE_TO_ROVER, seq, body, mac)
    }
}

class RoverSession(
    private val pairingKey: PairingKey,
    private val random: SecureRandom = SecureRandom(),
) {
    enum class State {
        AWAITING_HELLO,
        AWAITING_AUTH,
        ESTABLISHED,
        CLOSED,
    }

    var state: State = State.AWAITING_HELLO
        private set

    var remoteId: String? = null
        private set

    var sessionId: String? = null
        private set

    private var cipher: SessionCipher? = null
    private var welcomeSent: Boolean = false
    private var nextSendSeq: Long = 1L
    private var lastAcceptedSeq: Long = 0L

    fun receive(rawBytes: ByteArray): ServerReceiveResult {
        if (rawBytes.size > LinkLimits.MAX_FRAME_BYTES) {
            return ServerReceiveResult.Rejected(SessionRejectReason.TOO_LARGE, "Frame too large")
        }
        val text = SessionProtocol.decodeUtf8Bounded(rawBytes)
            ?: return ServerReceiveResult.Rejected(SessionRejectReason.MALFORMED, "Invalid UTF-8")
        return receiveParsed(text)
    }

    fun receive(rawFrame: String): ServerReceiveResult {
        if (!SessionProtocol.isStringWithinLimit(rawFrame)) {
            return ServerReceiveResult.Rejected(SessionRejectReason.TOO_LARGE, "Frame too large")
        }
        return receiveParsed(rawFrame)
    }

    fun encodeWelcome(canDrive: Boolean): String {
        check(state == State.ESTABLISHED && !welcomeSent) { "Welcome already sent or not established" }
        val id = remoteId ?: error("Missing remoteId")
        val sid = sessionId ?: error("Missing sessionId")
        val body = LinkJson.encodeRover(RoverMessage.Welcome(id, canDrive, sid))
        welcomeSent = true
        return encodeSigned(body)
    }

    fun encode(message: RoverMessage): String {
        check(state == State.ESTABLISHED && welcomeSent) { "Session is not ready" }
        require(message !is RoverMessage.Challenge && message !is RoverMessage.Welcome) {
            "Handshake message is only allowed during handshake"
        }
        val body = LinkJson.encodeRover(message)
        return encodeSigned(body)
    }

    fun close() {
        cipher?.clear()
        cipher = null
        state = State.CLOSED
    }

    override fun toString(): String = "RoverSession(remoteId=$remoteId, state=$state)"

    private fun receiveParsed(rawFrame: String): ServerReceiveResult {
        if (state == State.CLOSED) {
            return ServerReceiveResult.Rejected(SessionRejectReason.INVALID_STATE, "Session is closed")
        }
        val env = SessionProtocol.parseEnvelope(rawFrame)
            ?: return rejectHandshakeIfNeeded(SessionRejectReason.MALFORMED, "Malformed envelope", "bad_frame")
        if (env.dir != LinkDirection.REMOTE_TO_ROVER) {
            return rejectHandshakeIfNeeded(SessionRejectReason.WRONG_DIRECTION, "Unexpected direction", "bad_direction")
        }

        return when (state) {
            State.AWAITING_HELLO -> handleHello(env)
            State.AWAITING_AUTH -> handleAuth(env)
            State.ESTABLISHED -> handleEstablished(env)
            State.CLOSED -> ServerReceiveResult.Rejected(SessionRejectReason.INVALID_STATE, "Session is closed")
        }
    }

    private fun handleHello(env: WireEnvelope): ServerReceiveResult {
        if (env.seq != 0L || env.mac.isNotEmpty()) {
            return rejectHandshake(SessionRejectReason.BAD_SEQUENCE, "Expected unsigned hello", "bad_hello")
        }
        val message = LinkJson.decodeRemoteOrNull(env.body)
        if (message !is RemoteMessage.Hello) {
            return rejectHandshake(SessionRejectReason.INVALID_MESSAGE, "Expected valid hello", "bad_hello")
        }
        val clientNonce = Crypto.decodeHexOrNull(message.clientNonce, LinkLimits.NONCE_BYTES)
            ?: return rejectHandshake(SessionRejectReason.INVALID_MESSAGE, "Invalid client nonce", "bad_hello")
        val serverNonce = Crypto.randomBytes(LinkLimits.NONCE_BYTES, random)
        val derivedKey = SessionProtocol.deriveSessionKey(pairingKey, clientNonce, serverNonce, message.remoteId)
        try {
            val proof = SessionProtocol.serverProof(derivedKey, message.remoteId, clientNonce, serverNonce)
            cipher = SessionCipher(derivedKey)
            remoteId = message.remoteId
            sessionId = SessionProtocol.sessionId(derivedKey)
            state = State.AWAITING_AUTH
            val challengeFrame = SessionProtocol.encodeUnsignedRover(
                RoverMessage.Challenge(Crypto.encodeHex(serverNonce), Crypto.encodeHex(proof)),
            )
            return ServerReceiveResult.ChallengeIssued(challengeFrame, message.remoteId)
        } finally {
            derivedKey.fill(0)
        }
    }

    private fun handleAuth(env: WireEnvelope): ServerReceiveResult {
        if (env.seq != 1L) {
            return rejectHandshake(SessionRejectReason.BAD_SEQUENCE, "Auth response must use seq 1", "bad_auth")
        }
        val activeCipher = cipher
            ?: return rejectHandshake(SessionRejectReason.INVALID_STATE, "Missing session cipher", "bad_auth")
        if (!activeCipher.verify(env.dir, env.seq, env.body, env.mac)) {
            return rejectHandshake(SessionRejectReason.BAD_SIGNATURE, "Bad auth signature", "bad_auth")
        }
        val message = LinkJson.decodeRemoteOrNull(env.body)
        if (message !is RemoteMessage.Alive) {
            return rejectHandshake(SessionRejectReason.INVALID_PHASE, "Expected signed alive", "bad_auth")
        }
        lastAcceptedSeq = 1L
        state = State.ESTABLISHED
        return ServerReceiveResult.Authenticated(remoteId ?: error("Missing remoteId"), sessionId ?: error("Missing sessionId"))
    }

    private fun handleEstablished(env: WireEnvelope): ServerReceiveResult {
        if (env.seq <= 0L) {
            return ServerReceiveResult.Rejected(SessionRejectReason.BAD_SEQUENCE, "Sequence must be positive")
        }
        if (env.seq <= lastAcceptedSeq) {
            return ServerReceiveResult.Rejected(SessionRejectReason.REPLAY_OR_OLD, "Old or repeated sequence")
        }
        val activeCipher = cipher
            ?: return ServerReceiveResult.Rejected(SessionRejectReason.INVALID_STATE, "Missing session cipher")
        if (!activeCipher.verify(env.dir, env.seq, env.body, env.mac)) {
            return ServerReceiveResult.Rejected(SessionRejectReason.BAD_SIGNATURE, "Signature mismatch")
        }
        val message = LinkJson.decodeRemoteOrNull(env.body)
            ?: return ServerReceiveResult.Rejected(SessionRejectReason.INVALID_MESSAGE, "Invalid message body")
        if (message is RemoteMessage.Hello) {
            return ServerReceiveResult.Rejected(SessionRejectReason.INVALID_PHASE, "Hello after connect")
        }
        lastAcceptedSeq = env.seq
        return ServerReceiveResult.Message(remoteId ?: error("Missing remoteId"), message)
    }

    private fun rejectHandshakeIfNeeded(
        reason: SessionRejectReason,
        detail: String,
        wireReason: String,
    ): ServerReceiveResult.Rejected {
        return if (state == State.ESTABLISHED) {
            ServerReceiveResult.Rejected(reason, detail)
        } else {
            rejectHandshake(reason, detail, wireReason)
        }
    }

    private fun rejectHandshake(
        reason: SessionRejectReason,
        detail: String,
        wireReason: String,
    ): ServerReceiveResult.Rejected {
        close()
        return ServerReceiveResult.Rejected(
            reason = reason,
            detail = detail,
            refusedFrame = SessionProtocol.encodeUnsignedRover(RoverMessage.Refused(wireReason)),
        )
    }

    private fun encodeSigned(body: String): String {
        val activeCipher = cipher ?: error("Session cipher not initialized")
        check(nextSendSeq < Long.MAX_VALUE) { "Sequence space exhausted" }
        val seq = nextSendSeq++
        val mac = activeCipher.sign(LinkDirection.ROVER_TO_REMOTE, seq, body)
        return SessionProtocol.encodeEnvelope(LinkDirection.ROVER_TO_REMOTE, seq, body, mac)
    }
}
