package io.github.invinciblexray.andropi.remoteapp.data

import android.content.Context
import io.github.invinciblexray.andropi.remoteapp.client.DEFAULT_CONTROL_PORT
import io.github.invinciblexray.andropi.remoteapp.client.DEFAULT_VIDEO_PORT
import io.github.invinciblexray.andropi.remoteapp.client.sanitizeRemoteId
import java.io.File
import java.io.FileInputStream
import java.io.FileOutputStream
import java.security.SecureRandom
import java.util.Properties

/**
 * Non-secret remote preferences stored in `noBackupFilesDir` via atomic file writes.
 * Never store pairing codes or derived keys here.
 */
data class RemotePrefs(
    val roverAddress: String = "",
    val controlPort: Int = DEFAULT_CONTROL_PORT,
    val videoPort: Int = DEFAULT_VIDEO_PORT,
    val darkMode: Boolean = false,
    val videoEnabled: Boolean = true,
    val remoteId: String,
)

class RemotePrefsStore(context: Context) {
    private val file = File(context.noBackupFilesDir, FILE_NAME)
    private val tempFile = File(context.noBackupFilesDir, "$FILE_NAME.tmp")
    private val lock = Any()

    fun load(): RemotePrefs = synchronized(lock) {
        val props = Properties()
        if (file.isFile) {
            runCatching {
                FileInputStream(file).use { input ->
                    props.load(input)
                }
            }
        }
        val storedId = props.getProperty(KEY_REMOTE_ID).orEmpty()
        val remoteId = if (storedId.isBlank()) {
            val generated = generateRemoteId()
            props.setProperty(KEY_REMOTE_ID, generated)
            runCatching { persistLocked(props) }
            generated
        } else {
            sanitizeRemoteId(storedId)
        }
        RemotePrefs(
            roverAddress = props.getProperty(KEY_ROVER_ADDRESS).orEmpty().trim(),
            controlPort = parsePort(props.getProperty(KEY_CONTROL_PORT), DEFAULT_CONTROL_PORT),
            videoPort = parsePort(props.getProperty(KEY_VIDEO_PORT), DEFAULT_VIDEO_PORT),
            darkMode = props.getProperty(KEY_DARK_MODE)?.toBooleanStrictOrNull() ?: false,
            videoEnabled = props.getProperty(KEY_VIDEO_ENABLED)?.toBooleanStrictOrNull() ?: true,
            remoteId = remoteId,
        )
    }

    fun save(prefs: RemotePrefs) = synchronized(lock) {
        val props = Properties().apply {
            setProperty(KEY_ROVER_ADDRESS, prefs.roverAddress.trim())
            setProperty(KEY_CONTROL_PORT, clampPort(prefs.controlPort, DEFAULT_CONTROL_PORT).toString())
            setProperty(KEY_VIDEO_PORT, clampPort(prefs.videoPort, DEFAULT_VIDEO_PORT).toString())
            setProperty(KEY_DARK_MODE, prefs.darkMode.toString())
            setProperty(KEY_VIDEO_ENABLED, prefs.videoEnabled.toString())
            setProperty(KEY_REMOTE_ID, sanitizeRemoteId(prefs.remoteId))
        }
        persistLocked(props)
    }

    private fun persistLocked(props: Properties) {
        file.parentFile?.mkdirs()
        FileOutputStream(tempFile).use { out ->
            props.store(out, "AndroPi Remote non-secret preferences")
            out.fd.sync()
        }
        if (!tempFile.renameTo(file)) {
            file.delete()
            if (!tempFile.renameTo(file)) {
                tempFile.copyTo(file, overwrite = true)
                tempFile.delete()
            }
        }
    }

    private fun generateRemoteId(): String {
        val bytes = ByteArray(4)
        SecureRandom().nextBytes(bytes)
        val hex = buildString(8) {
            for (b in bytes) {
                val value = b.toInt() and 0xFF
                append(HEX_CHARS[value ushr 4])
                append(HEX_CHARS[value and 0x0F])
            }
        }
        return sanitizeRemoteId("remote-$hex")
    }

    private fun parsePort(raw: String?, fallback: Int): Int {
        val parsed = raw?.trim()?.toIntOrNull() ?: return fallback
        return clampPort(parsed, fallback)
    }

    private fun clampPort(port: Int, fallback: Int): Int =
        if (port in 1..65535) port else fallback

    private companion object {
        const val FILE_NAME = "remote_prefs.properties"
        const val KEY_ROVER_ADDRESS = "roverAddress"
        const val KEY_CONTROL_PORT = "controlPort"
        const val KEY_VIDEO_PORT = "videoPort"
        const val KEY_DARK_MODE = "darkMode"
        const val KEY_VIDEO_ENABLED = "videoEnabled"
        const val KEY_REMOTE_ID = "remoteId"
        const val HEX_CHARS = "0123456789abcdef"
    }
}
