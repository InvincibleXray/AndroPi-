package io.github.invinciblexray.andropi.remoteapp.client

import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Test

class PairingValidationTest {
    @Test
    fun validatePairingAddressAcceptsValidInputs() {
        val ipv4 = validatePairingAddress(" 192.168.1.42 ")
        assertTrue(ipv4.isValid)
        assertEquals("192.168.1.42", ipv4.host)
        assertNull(ipv4.error)

        val hostname = validatePairingAddress("rover-1.local")
        assertTrue(hostname.isValid)
        assertEquals("rover-1.local", hostname.host)

        val localhost = validatePairingAddress("localhost")
        assertTrue(localhost.isValid)
        assertEquals("localhost", localhost.host)

        val bareIpv6 = validatePairingAddress("fe80::1")
        assertTrue(bareIpv6.isValid)
        assertEquals("fe80::1", bareIpv6.host)

        val bracketedIpv6 = validatePairingAddress("[::1]")
        assertTrue(bracketedIpv6.isValid)
        assertEquals("::1", bracketedIpv6.host)
    }

    @Test
    fun validatePairingAddressRejectsBadInputs() {
        val invalidInputs = listOf(
            "",
            "   ",
            "192.168.1.2 3",
            "192.168\n1.2",
            "192.168\u0007.1.2",
            "http://192.168.1.2",
            "192.168.1.2:8095",
            "[::1]:8095",
            "192.168.1.2/status",
            "999.0.0.1",
            "192.168.01.1",
            "1.2.3",
            "-rover",
            "rover-",
            "rover..local",
            "rover_1",
            ":::1",
            "[::1",
        )
        for (input in invalidInputs) {
            val res = validatePairingAddress(input)
            assertFalse("Expected invalid address for '$input'", res.isValid)
        }
    }

    @Test
    fun validatePairingCodeInputNormalizesAndChecksRules() {
        val valid = validatePairingCodeInput("abcd efgh ijkl 2345")
        assertTrue(valid.isValid)
        assertTrue(valid.isComplete)
        assertEquals("ABCDEFGHIJKL2345", valid.normalized)
        assertEquals("ABCD-EFGH-IJKL-2345", valid.grouped)
        assertEquals("", valid.invalidChars)
        assertNull(valid.error)

        val partial = validatePairingCodeInput("ab-cd ef")
        assertFalse(partial.isValid)
        assertFalse(partial.isComplete)
        assertEquals("ABCDEF", partial.normalized)
        assertEquals("ABCD-EF", partial.grouped)

        val tooLong = validatePairingCodeInput("ABCD-EFGH-IJKL-2345-WXYZ")
        assertFalse(tooLong.isValid)
        assertFalse(tooLong.isComplete)

        val badChars = validatePairingCodeInput("ABCD0EFGH1IJKL89")
        assertFalse(badChars.isValid)
        assertEquals("0189", badChars.invalidChars)
        val err = badChars.error ?: ""
        assertFalse("Error must not echo valid code chars", err.contains("ABCD"))
        assertFalse("Error must not echo valid code chars", err.contains("EFGH"))
        assertTrue(err.contains("0"))
    }

    @Test
    fun codeValidationToStringRedactsSecretCode() {
        val secret = "QWER-TYUI-OPAS-2345"
        val res = validatePairingCodeInput(secret)
        val printed = res.toString()
        assertFalse(printed.contains("QWER"))
        assertFalse(printed.contains("TYUI"))
        assertFalse(printed.contains("2345"))

        val badSecret = "QWER-TYU0-OPAS-2345"
        val badRes = validatePairingCodeInput(badSecret)
        val badPrinted = badRes.toString()
        assertFalse(badPrinted.contains("QWER"))
        assertFalse(badPrinted.contains("0"))
    }

    @Test
    fun formatCodeGroupedHandlesTypingStates() {
        assertEquals("", formatCodeGrouped(""))
        assertEquals("ABC", formatCodeGrouped("abc"))
        assertEquals("ABCD-E", formatCodeGrouped("abcde"))
        assertEquals("ABCD-EFGH-IJKL-2345", formatCodeGrouped("abcd efgh-ijkl 2345 wxyz"))
    }

    @Test
    fun sanitizeRemoteIdProducesValidId() {
        assertEquals("phone_1.ok:2", sanitizeRemoteId("phone_1.ok:2"))
        assertEquals("Pixel-8-Pro", sanitizeRemoteId("Pixel 8 Pro!"))
        assertEquals("remote", sanitizeRemoteId(""))
        assertEquals("remote", sanitizeRemoteId("!!!"))
        assertEquals(64, sanitizeRemoteId("a".repeat(100)).length)
    }
}
