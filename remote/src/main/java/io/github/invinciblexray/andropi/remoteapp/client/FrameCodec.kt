package io.github.invinciblexray.andropi.remoteapp.client

import java.io.EOFException
import java.io.IOException
import java.io.InputStream
import java.io.OutputStream
import java.net.Socket
import java.net.SocketTimeoutException
import java.security.MessageDigest

class FrameFormatException(message: String) : IOException(message)

/**
 * Thrown when a read timeout occurs after at least one byte of a frame (or its header)
 * was already read. Extends [IOException] rather than [SocketTimeoutException] so callers
 * treating idle timeouts as "nothing came" close the stream instead of losing alignment.
 */
class PartialFrameTimeoutException(message: String, cause: Throwable? = null) : IOException(message, cause)

object FrameCodec {
    private const val HEADER_BYTES = 4
    private const val HEX_CHARS = "0123456789abcdef"

    fun readFrame(
        input: InputStream,
        maxBytes: Int,
        socket: Socket? = null,
        deadlineMs: Long? = null,
        clockMs: () -> Long = { System.nanoTime() / 1_000_000L },
    ): ByteArray {
        require(maxBytes > 0) { "maxBytes must be positive" }
        val header = ByteArray(HEADER_BYTES)
        readExact(input, header, HEADER_BYTES, socket, deadlineMs, clockMs, allowTimeoutBeforeFirstByte = true)
        val length = ((header[0].toInt() and 0xFF) shl 24) or
            ((header[1].toInt() and 0xFF) shl 16) or
            ((header[2].toInt() and 0xFF) shl 8) or
            (header[3].toInt() and 0xFF)
        if (length <= 0 || length > maxBytes) {
            throw FrameFormatException("Frame length $length out of bounds (1..$maxBytes)")
        }
        val body = ByteArray(length)
        readExact(input, body, length, socket, deadlineMs, clockMs, allowTimeoutBeforeFirstByte = false)
        return body
    }

    fun writeFrame(output: OutputStream, body: ByteArray, maxBytes: Int) {
        require(maxBytes > 0) { "maxBytes must be positive" }
        if (body.isEmpty() || body.size > maxBytes) {
            throw FrameFormatException("Frame length ${body.size} out of bounds (1..$maxBytes)")
        }
        val size = body.size
        val header = byteArrayOf(
            (size ushr 24).toByte(),
            (size ushr 16).toByte(),
            (size ushr 8).toByte(),
            size.toByte(),
        )
        output.write(header)
        output.write(body)
    }

    fun sha256Hex(bytes: ByteArray): String {
        val digest = MessageDigest.getInstance("SHA-256").digest(bytes)
        val chars = CharArray(digest.size * 2)
        for (i in digest.indices) {
            val v = digest[i].toInt() and 0xFF
            chars[i * 2] = HEX_CHARS[v ushr 4]
            chars[i * 2 + 1] = HEX_CHARS[v and 0x0F]
        }
        return String(chars)
    }

    private fun readExact(
        input: InputStream,
        target: ByteArray,
        count: Int,
        socket: Socket?,
        deadlineMs: Long?,
        clockMs: () -> Long,
        allowTimeoutBeforeFirstByte: Boolean,
    ) {
        var offset = 0
        while (offset < count) {
            if (deadlineMs != null && socket != null) {
                val remaining = deadlineMs - clockMs()
                if (remaining <= 0L) {
                    if (offset == 0 && allowTimeoutBeforeFirstByte) {
                        throw SocketTimeoutException("Handshake timed out")
                    }
                    throw PartialFrameTimeoutException("Timed out after $offset of $count bytes in frame")
                }
                socket.soTimeout = remaining.coerceAtMost(Int.MAX_VALUE.toLong()).toInt()
            }
            val read = try {
                input.read(target, offset, count - offset)
            } catch (e: SocketTimeoutException) {
                if (offset == 0 && allowTimeoutBeforeFirstByte) {
                    throw e
                }
                throw PartialFrameTimeoutException("Read timed out after $offset of $count bytes in frame", e)
            }
            if (read < 0) {
                throw EOFException("Stream ended after $offset of $count bytes")
            }
            offset += read
        }
    }
}
