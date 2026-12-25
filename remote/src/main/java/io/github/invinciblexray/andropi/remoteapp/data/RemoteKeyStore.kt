package io.github.invinciblexray.andropi.remoteapp.data

import android.content.Context
import android.security.keystore.KeyGenParameterSpec
import android.security.keystore.KeyProperties
import io.github.invinciblexray.andropi.link.Pairing
import io.github.invinciblexray.andropi.link.PairingCode
import io.github.invinciblexray.andropi.link.PairingKey
import java.io.File
import java.io.FileOutputStream
import java.security.KeyStore
import javax.crypto.Cipher
import javax.crypto.KeyGenerator
import javax.crypto.SecretKey
import javax.crypto.spec.GCMParameterSpec

/**
 * Stores the pairing code encrypted with an Android Keystore AES-256-GCM key inside
 * `noBackupFilesDir`, keeping it out of cloud/device backups and logs.
 */
class RemoteKeyStore(context: Context) {
    private val file = File(context.noBackupFilesDir, FILE_NAME)
    private val tempFile = File(context.noBackupFilesDir, "$FILE_NAME.tmp")
    private val lock = Any()

    fun hasPairingKey(): Boolean = synchronized(lock) { file.isFile && file.length() > HEADER_BYTES }

    fun loadPairingCode(): PairingCode? = synchronized(lock) {
        if (!file.isFile) return null
        val blob = runCatching { file.readBytes() }.getOrNull() ?: return null
        if (blob.size <= HEADER_BYTES || blob[0] != FORMAT_VERSION) {
            blob.fill(0)
            return null
        }
        val ivLen = blob[1].toInt() and 0xFF
        if (ivLen != GCM_IV_BYTES || blob.size <= 2 + ivLen + GCM_TAG_BYTES) {
            blob.fill(0)
            return null
        }

        val iv = blob.copyOfRange(2, 2 + ivLen)
        val ciphertext = blob.copyOfRange(2 + ivLen, blob.size)
        val key = existingKey()
        if (key == null) {
            iv.fill(0)
            ciphertext.fill(0)
            blob.fill(0)
            return null
        }
        var plain: ByteArray? = null
        return try {
            val cipher = Cipher.getInstance(CIPHER_TRANSFORM)
            cipher.init(Cipher.DECRYPT_MODE, key, GCMParameterSpec(GCM_TAG_BITS, iv))
            plain = cipher.doFinal(ciphertext)
            PairingCode.parseOrNull(String(plain, Charsets.US_ASCII))
        } catch (_: Exception) {
            null
        } finally {
            plain?.fill(0)
            iv.fill(0)
            ciphertext.fill(0)
            blob.fill(0)
        }
    }

    fun loadPairingKey(): PairingKey? {
        val code = loadPairingCode() ?: return null
        return try {
            Pairing.deriveKey(code)
        } finally {
            code.clear()
        }
    }

    fun storePairingCode(code: PairingCode): Boolean = synchronized(lock) {
        val raw = try {
            code.reveal().toByteArray(Charsets.US_ASCII)
        } catch (_: Exception) {
            return false
        }
        var iv: ByteArray? = null
        var ciphertext: ByteArray? = null
        var blob: ByteArray? = null
        return try {
            val key = getOrCreateKey()
            val cipher = Cipher.getInstance(CIPHER_TRANSFORM)
            cipher.init(Cipher.ENCRYPT_MODE, key)
            iv = cipher.iv
            ciphertext = cipher.doFinal(raw)
            blob = ByteArray(2 + iv.size + ciphertext.size)
            blob[0] = FORMAT_VERSION
            blob[1] = iv.size.toByte()
            iv.copyInto(blob, destinationOffset = 2)
            ciphertext.copyInto(blob, destinationOffset = 2 + iv.size)
            writeAtomically(blob)
            true
        } catch (_: Exception) {
            false
        } finally {
            raw.fill(0)
            iv?.fill(0)
            ciphertext?.fill(0)
            blob?.fill(0)
        }
    }

    fun clear() = synchronized(lock) {
        tempFile.delete()
        file.delete()
    }

    private fun existingKey(): SecretKey? = runCatching {
        val ks = KeyStore.getInstance(ANDROID_KEYSTORE).apply { load(null) }
        ks.getKey(KEY_ALIAS, null) as? SecretKey
    }.getOrNull()

    private fun getOrCreateKey(): SecretKey {
        existingKey()?.let { return it }
        val gen = KeyGenerator.getInstance(KeyProperties.KEY_ALGORITHM_AES, ANDROID_KEYSTORE)
        val spec = KeyGenParameterSpec.Builder(
            KEY_ALIAS,
            KeyProperties.PURPOSE_ENCRYPT or KeyProperties.PURPOSE_DECRYPT,
        )
            .setBlockModes(KeyProperties.BLOCK_MODE_GCM)
            .setEncryptionPaddings(KeyProperties.ENCRYPTION_PADDING_NONE)
            .setKeySize(256)
            .setRandomizedEncryptionRequired(true)
            .build()
        gen.init(spec)
        return gen.generateKey()
    }

    private fun writeAtomically(bytes: ByteArray) {
        file.parentFile?.mkdirs()
        FileOutputStream(tempFile).use { out ->
            out.write(bytes)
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

    private companion object {
        const val ANDROID_KEYSTORE = "AndroidKeyStore"
        const val KEY_ALIAS = "andropi_remote_app_pairing_key_v1"
        const val FILE_NAME = "remote_pairing.bin"
        const val CIPHER_TRANSFORM = "AES/GCM/NoPadding"
        const val FORMAT_VERSION: Byte = 1
        const val GCM_IV_BYTES = 12
        const val GCM_TAG_BYTES = 16
        const val GCM_TAG_BITS = 128
        const val HEADER_BYTES = 2 + GCM_IV_BYTES + GCM_TAG_BYTES
    }
}
