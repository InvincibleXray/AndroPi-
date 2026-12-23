package io.github.invinciblexray.andropi.net

import io.github.invinciblexray.andropi.core.Logbook
import kotlinx.coroutines.CoroutineScope
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.SupervisorJob
import kotlinx.coroutines.cancel
import okhttp3.OkHttpClient
import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Test

class VideoTransportTest {
    /** Decides whether every camera picture is made into a JPEG. */
    @Test
    fun wantsPictures_onlyWhileRunningWithAToken() {
        val scope = CoroutineScope(SupervisorJob() + Dispatchers.Default)
        try {
            val transport = VideoTransport(scope, OkHttpClient(), Logbook())
            assertFalse(transport.isSending)
            transport.start("http://127.0.0.1:1", null, "rover")
            assertFalse("no server login", transport.isSending)
            transport.updateToken("t")
            assertTrue(transport.isSending)
            transport.stop()
            assertFalse(transport.isSending)
        } finally {
            scope.cancel()
        }
    }
}
