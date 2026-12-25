package io.github.invinciblexray.andropi.remoteapp.client

import org.junit.Assert.assertArrayEquals
import org.junit.Assert.assertTrue
import org.junit.Assert.fail
import org.junit.Test
import java.io.BufferedInputStream
import java.net.InetAddress
import java.net.InetSocketAddress
import java.net.ServerSocket
import java.net.Socket
import java.net.SocketTimeoutException
import java.util.concurrent.CountDownLatch
import java.util.concurrent.TimeUnit

class FrameCodecTest {
    private fun encodeFrame(body: ByteArray): ByteArray {
        val len = body.size
        return byteArrayOf(
            (len ushr 24).toByte(),
            (len ushr 16).toByte(),
            (len ushr 8).toByte(),
            len.toByte(),
        ) + body
    }

    @Test
    fun timeoutBeforeAnyByteThrowsSocketTimeoutAndKeepsStreamInStep() {
        ServerSocket().use { server ->
            server.reuseAddress = true
            server.bind(InetSocketAddress(InetAddress.getLoopbackAddress(), 0))
            val sendNow = CountDownLatch(1)
            val payload = "hello".toByteArray(Charsets.UTF_8)

            val writer = Thread {
                server.accept().use { peer ->
                    sendNow.await(2, TimeUnit.SECONDS)
                    peer.getOutputStream().write(encodeFrame(payload))
                    peer.getOutputStream().flush()
                    Thread.sleep(200)
                }
            }.apply { isDaemon = true; start() }

            Socket().use { client ->
                client.connect(InetSocketAddress(InetAddress.getLoopbackAddress(), server.localPort), 1_000)
                client.soTimeout = 100
                val input = BufferedInputStream(client.getInputStream())

                try {
                    FrameCodec.readFrame(input, 1024)
                    fail("Expected SocketTimeoutException when no bytes arrive")
                } catch (_: SocketTimeoutException) {
                    // Expected: nothing came yet, stream is still aligned.
                }

                sendNow.countDown()
                client.soTimeout = 1_000
                assertArrayEquals(payload, FrameCodec.readFrame(input, 1024))
            }
            writer.join(1_000)
        }
    }

    @Test
    fun timeoutMidHeaderThrowsNonTimeoutIOException() {
        val full = encodeFrame("hello".toByteArray(Charsets.UTF_8))
        assertMidFrameTimeout(full.copyOfRange(0, 2), full.copyOfRange(2, full.size))
    }

    @Test
    fun timeoutBetweenHeaderAndBodyThrowsNonTimeoutIOException() {
        val full = encodeFrame("hello".toByteArray(Charsets.UTF_8))
        assertMidFrameTimeout(full.copyOfRange(0, 4), full.copyOfRange(4, full.size))
    }

    @Test
    fun timeoutMidBodyThrowsNonTimeoutIOException() {
        val full = encodeFrame("hello-world".toByteArray(Charsets.UTF_8))
        assertMidFrameTimeout(full.copyOfRange(0, 8), full.copyOfRange(8, full.size))
    }

    private fun assertMidFrameTimeout(firstPart: ByteArray, rest: ByteArray) {
        ServerSocket().use { server ->
            server.reuseAddress = true
            server.bind(InetSocketAddress(InetAddress.getLoopbackAddress(), 0))

            val writer = Thread {
                runCatching {
                    server.accept().use { peer ->
                        peer.tcpNoDelay = true
                        peer.getOutputStream().write(firstPart)
                        peer.getOutputStream().flush()
                        Thread.sleep(300)
                        peer.getOutputStream().write(rest)
                        peer.getOutputStream().flush()
                    }
                }
            }.apply { isDaemon = true; start() }

            Socket().use { client ->
                client.connect(InetSocketAddress(InetAddress.getLoopbackAddress(), server.localPort), 1_000)
                client.soTimeout = 100
                val input = BufferedInputStream(client.getInputStream())

                try {
                    FrameCodec.readFrame(input, 1024)
                    fail("Expected mid-frame timeout IOException")
                } catch (e: SocketTimeoutException) {
                    fail("Mid-frame timeout must NOT be SocketTimeoutException: $e")
                } catch (e: PartialFrameTimeoutException) {
                    assertTrue(e.message.orEmpty().contains("timed out", ignoreCase = true))
                }
            }
            writer.join(1_000)
        }
    }
}
