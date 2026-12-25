package io.github.invinciblexray.andropi.link

import java.security.SecureRandom

class PairingCode private constructor(private val chars: CharArray) {
    private var cleared = false

    fun reveal(): String {
        check(!cleared) { "Pairing code was cleared" }
        return String(chars)
    }

    fun formatGrouped(): String {
        check(!cleared) { "Pairing code was cleared" }
        val out = CharArray(CODE_LENGTH + 3)
        var outIndex = 0
        for (i in chars.indices) {
            if (i > 0 && i % 4 == 0) {
                out[outIndex++] = '-'
            }
            out[outIndex++] = chars[i]
        }
        return String(out)
    }

    internal fun copyAsciiBytes(): ByteArray {
        check(!cleared) { "Pairing code was cleared" }
        return ByteArray(chars.size) { chars[it].code.toByte() }
    }

    fun clear() {
        chars.fill('\u0000')
        cleared = true
    }

    override fun toString(): String = "PairingCode(redacted)"

    override fun equals(other: Any?): Boolean {
        if (other !is PairingCode || cleared || other.cleared) return false
        val a = copyAsciiBytes()
        val b = other.copyAsciiBytes()
        return try {
            Crypto.constantTimeEquals(a, b)
        } finally {
            a.fill(0)
            b.fill(0)
        }
    }

    override fun hashCode(): Int = 0

    companion object {
        const val CODE_LENGTH = 16
        private const val ENTROPY_BYTES = 10
        private const val BASE32 = "ABCDEFGHIJKLMNOPQRSTUVWXYZ234567"

        // 10 random bytes = 80 bits, unpacked into sixteen 5-bit base32 symbols with no bias.
        fun generate(random: SecureRandom = SecureRandom()): PairingCode {
            val raw = Crypto.randomBytes(ENTROPY_BYTES, random)
            val chars = CharArray(CODE_LENGTH)
            try {
                var bitBuffer = 0
                var bitsInBuffer = 0
                var byteIndex = 0
                for (i in 0 until CODE_LENGTH) {
                    while (bitsInBuffer < 5) {
                        bitBuffer = (bitBuffer shl 8) or (raw[byteIndex++].toInt() and 0xFF)
                        bitsInBuffer += 8
                    }
                    bitsInBuffer -= 5
                    val symbol = (bitBuffer ushr bitsInBuffer) and 0x1F
                    chars[i] = BASE32[symbol]
                }
                return PairingCode(chars)
            } finally {
                raw.fill(0)
            }
        }

        fun parse(input: String): PairingCode {
            return parseOrNull(input) ?: throw IllegalArgumentException("Invalid pairing code")
        }

        fun parseOrNull(input: String): PairingCode? {
            val normalized = CharArray(CODE_LENGTH)
            var count = 0
            for (c in input) {
                if (c == ' ' || c == '-') continue
                if (count >= CODE_LENGTH) return null
                val upper = if (c in 'a'..'z') c - ('a' - 'A') else c
                if (BASE32.indexOf(upper) < 0) return null
                normalized[count++] = upper
            }
            if (count != CODE_LENGTH) return null
            return PairingCode(normalized)
        }
    }
}

class PairingKey internal constructor(keyBytes: ByteArray) {
    private val key = keyBytes.copyOf()
    private var cleared = false

    internal fun hmac(data: ByteArray): ByteArray {
        check(!cleared) { "Pairing key was cleared" }
        return Crypto.hmacSha256(key, data)
    }

    fun clear() {
        key.fill(0)
        cleared = true
    }

    override fun toString(): String = "PairingKey(redacted)"

    override fun equals(other: Any?): Boolean {
        if (other !is PairingKey || cleared || other.cleared) return false
        return Crypto.constantTimeEquals(key, other.key)
    }

    override fun hashCode(): Int = 0
}

object Pairing {
    private val PAIRING_SALT = "andropi-link-pairing-v1".toByteArray(Charsets.UTF_8)

    fun generateCode(random: SecureRandom = SecureRandom()): PairingCode =
        PairingCode.generate(random)

    fun deriveKey(code: PairingCode): PairingKey {
        val codeBytes = code.copyAsciiBytes()
        return try {
            val derived = Crypto.hmacSha256(PAIRING_SALT, codeBytes)
            try {
                PairingKey(derived)
            } finally {
                derived.fill(0)
            }
        } finally {
            codeBytes.fill(0)
        }
    }
}
