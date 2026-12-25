package io.github.invinciblexray.andropi.link

import java.security.SecureRandom
import javax.crypto.Mac
import javax.crypto.spec.SecretKeySpec

internal object Crypto {
    private const val HMAC_ALGORITHM = "HmacSHA256"
    private const val HEX_CHARS = "0123456789abcdef"

    fun hmacSha256(key: ByteArray, data: ByteArray): ByteArray {
        val mac = Mac.getInstance(HMAC_ALGORITHM)
        mac.init(SecretKeySpec(key, HMAC_ALGORITHM))
        return mac.doFinal(data)
    }

    fun constantTimeEquals(a: ByteArray, b: ByteArray): Boolean {
        if (a.size != b.size) return false
        var diff = 0
        for (i in a.indices) {
            diff = diff or (a[i].toInt() xor b[i].toInt())
        }
        return diff == 0
    }

    fun randomBytes(size: Int, random: SecureRandom): ByteArray {
        val out = ByteArray(size)
        random.nextBytes(out)
        return out
    }

    fun encodeHex(bytes: ByteArray): String {
        val chars = CharArray(bytes.size * 2)
        for (i in bytes.indices) {
            val v = bytes[i].toInt() and 0xFF
            chars[i * 2] = HEX_CHARS[v ushr 4]
            chars[i * 2 + 1] = HEX_CHARS[v and 0x0F]
        }
        return String(chars)
    }

    // Strict lowercase hex only so one byte sequence has one wire spelling.
    fun decodeHexOrNull(hex: String, expectedBytes: Int? = null): ByteArray? {
        if (hex.length % 2 != 0) return null
        val byteCount = hex.length / 2
        if (expectedBytes != null && byteCount != expectedBytes) return null
        val out = ByteArray(byteCount)
        for (i in 0 until byteCount) {
            val hi = hexDigit(hex[i * 2])
            val lo = hexDigit(hex[i * 2 + 1])
            if (hi < 0 || lo < 0) return null
            out[i] = ((hi shl 4) or lo).toByte()
        }
        return out
    }

    // Length prefixes avoid delimiter ambiguity between HMAC inputs.
    fun lengthPrefixed(vararg parts: ByteArray): ByteArray {
        var total = 0
        for (part in parts) {
            total += 4 + part.size
        }
        val out = ByteArray(total)
        var offset = 0
        for (part in parts) {
            writeInt(out, offset, part.size)
            offset += 4
            part.copyInto(out, offset)
            offset += part.size
        }
        return out
    }

    fun longToBytes(value: Long): ByteArray {
        val out = ByteArray(8)
        for (i in 0 until 8) {
            out[i] = (value ushr ((7 - i) * 8)).toByte()
        }
        return out
    }

    private fun writeInt(target: ByteArray, offset: Int, value: Int) {
        target[offset] = (value ushr 24).toByte()
        target[offset + 1] = (value ushr 16).toByte()
        target[offset + 2] = (value ushr 8).toByte()
        target[offset + 3] = value.toByte()
    }

    private fun hexDigit(c: Char): Int = when (c) {
        in '0'..'9' -> c - '0'
        in 'a'..'f' -> c - 'a' + 10
        else -> -1
    }
}
