package io.github.invinciblexray.andropi.link

import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNotEquals
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Assert.fail
import org.junit.Test
import java.security.SecureRandom

class PairingTest {

    private class FixedRandom(private val pattern: Byte) : SecureRandom() {
        override fun nextBytes(bytes: ByteArray) {
            bytes.fill(pattern)
        }
    }

    @Test
    fun generatedCodeHas16Base32CharsAnd80BitsFromSecureRandom() {
        var requestedBytes = 0
        val countingRandom = object : SecureRandom() {
            override fun nextBytes(bytes: ByteArray) {
                requestedBytes += bytes.size
                for (i in bytes.indices) {
                    bytes[i] = (i * 37 + 11).toByte()
                }
            }
        }

        val code = Pairing.generateCode(countingRandom)
        val raw = code.reveal()

        assertEquals(10, requestedBytes)
        assertEquals(16, raw.length)
        assertTrue("Non-base32 char in code: $raw", raw.all { it in "ABCDEFGHIJKLMNOPQRSTUVWXYZ234567" })
        assertEquals(19, code.formatGrouped().length)
        assertEquals(raw, code.formatGrouped().replace("-", ""))
    }

    @Test
    fun defaultGeneratorProducesDistinctCodes() {
        val first = Pairing.generateCode().reveal()
        val second = Pairing.generateCode().reveal()
        assertNotEquals(first, second)
    }

    @Test
    fun parseAcceptsLowercaseSpacesAndHyphensAndRejectsInvalidCodes() {
        val canonical = "ABCD2345EFGH67IJ"
        val parsed = PairingCode.parse("abcd-2345 efgh-67ij")
        assertEquals(canonical, parsed.reveal())

        assertNull(PairingCode.parseOrNull("ABCD2345EFGH67I"))
        assertNull(PairingCode.parseOrNull("ABCD2345EFGH67IJK"))
        assertNull(PairingCode.parseOrNull("ABCD0189EFGH67IJ"))
        assertNull(PairingCode.parseOrNull("ABCD2345EFGH67!@"))

        try {
            PairingCode.parse("SECRET0189BADXYZ")
            fail("Expected IllegalArgumentException")
        } catch (e: IllegalArgumentException) {
            assertFalse("Error message leaked input", (e.message ?: "").contains("SECRET"))
        }
    }

    @Test
    fun sameCodeDerivesSameKeyAndDifferentCodeDerivesDifferentKey() {
        val codeA1 = PairingCode.parse("MFRGGZDFMZTWQ2LK")
        val codeA2 = PairingCode.parse("mfrg-gzdf mztw-q2lk")
        val codeB = PairingCode.parse("MFRGGZDFMZTWQ2LL")

        val keyA1 = Pairing.deriveKey(codeA1)
        val keyA2 = Pairing.deriveKey(codeA2)
        val keyB = Pairing.deriveKey(codeB)

        assertEquals(keyA1, keyA2)
        assertNotEquals(keyA1, keyB)
    }

    @Test
    fun codeAndKeyAreNeverInToString() {
        val code = Pairing.generateCode(FixedRandom(0x5A))
        val raw = code.reveal()
        val key = Pairing.deriveKey(code)

        assertFalse(code.toString().contains(raw))
        assertFalse(code.toString().contains(raw.take(4)))
        assertEquals("PairingCode(redacted)", code.toString())
        assertEquals("PairingKey(redacted)", key.toString())
    }

    @Test
    fun clearedCodeAndKeyCannotBeUsed() {
        val code = PairingCode.parse("MFRGGZDFMZTWQ2LK")
        val key = Pairing.deriveKey(code)
        code.clear()
        key.clear()

        try {
            code.reveal()
            fail("Cleared code should not reveal")
        } catch (_: IllegalStateException) {
        }

        try {
            Pairing.deriveKey(code)
            fail("Cleared code should not derive key")
        } catch (_: IllegalStateException) {
        }

        try {
            key.hmac(byteArrayOf(1, 2, 3))
            fail("Cleared key should not compute HMAC")
        } catch (_: IllegalStateException) {
        }
    }
}
