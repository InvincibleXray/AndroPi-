package io.github.invinciblexray.andropi.remoteapp.ui.screens

import android.view.WindowManager
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.rememberScrollState
import androidx.compose.foundation.shape.RoundedCornerShape
import androidx.compose.foundation.text.KeyboardOptions
import androidx.compose.foundation.verticalScroll
import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.OutlinedTextField
import androidx.compose.material3.OutlinedTextFieldDefaults
import androidx.compose.material3.Text
import androidx.compose.runtime.Composable
import androidx.compose.runtime.DisposableEffect
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.remember
import androidx.compose.runtime.setValue
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.platform.LocalContext
import androidx.compose.ui.text.AnnotatedString
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.text.input.KeyboardCapitalization
import androidx.compose.ui.text.input.KeyboardType
import androidx.compose.ui.text.input.OffsetMapping
import androidx.compose.ui.text.input.TransformedText
import androidx.compose.ui.text.input.VisualTransformation
import androidx.compose.ui.text.style.TextAlign
import androidx.compose.ui.unit.dp
import io.github.invinciblexray.andropi.remoteapp.client.LinkPhase
import io.github.invinciblexray.andropi.remoteapp.client.validatePairingAddress
import io.github.invinciblexray.andropi.remoteapp.client.validatePairingCodeInput
import io.github.invinciblexray.andropi.remoteapp.data.plainLabel
import io.github.invinciblexray.andropi.remoteapp.ui.components.ChipTone
import io.github.invinciblexray.andropi.remoteapp.ui.components.ClayChip
import io.github.invinciblexray.andropi.remoteapp.ui.components.ClaySlab
import io.github.invinciblexray.andropi.remoteapp.ui.components.ClaySlabButton
import io.github.invinciblexray.andropi.remoteapp.ui.components.RoverCharacter
import io.github.invinciblexray.andropi.remoteapp.ui.components.RoverMood
import io.github.invinciblexray.andropi.remoteapp.ui.theme.RemoteRadii
import io.github.invinciblexray.andropi.remoteapp.ui.theme.RemoteThemeTokens
import io.github.invinciblexray.andropi.remoteapp.ui.theme.TabularNumberStyle

/**
 * Pairing screen. Sets `FLAG_SECURE` on the Activity window while mounted so screen capture
 * and recents thumbnails cannot leak the pairing code.
 */
@Composable
fun PairingScreen(
    savedAddress: String,
    savedControlPort: Int,
    savedVideoPort: Int,
    hasSavedPairing: Boolean,
    linkPhase: LinkPhase,
    linkDetail: String,
    pairingError: String?,
    onClearError: () -> Unit,
    onSaveAndConnect: (String, String, String, String) -> Boolean,
    onForgetPairing: () -> Unit,
    onDialogOpenChange: (Boolean) -> Unit,
    onBackToDrive: () -> Unit,
) {
    val context = LocalContext.current
    DisposableEffect(context) {
        val window = context.findActivity()?.window
        window?.addFlags(WindowManager.LayoutParams.FLAG_SECURE)
        onDispose {
            window?.clearFlags(WindowManager.LayoutParams.FLAG_SECURE)
        }
    }

    val palette = RemoteThemeTokens.palette
    val scrollState = rememberScrollState()

    var addressInput by remember(savedAddress) { mutableStateOf(savedAddress) }
    // Keep pairing code strictly in memory (never rememberSaveable / Bundle).
    var codeInput by remember { mutableStateOf("") }
    var controlPortInput by remember(savedControlPort) { mutableStateOf(savedControlPort.toString()) }
    var videoPortInput by remember(savedVideoPort) { mutableStateOf(savedVideoPort.toString()) }
    var confirmingForget by remember { mutableStateOf(false) }

    DisposableEffect(Unit) {
        onDispose { onDialogOpenChange(false) }
    }

    val addressValidation = remember(addressInput) { validatePairingAddress(addressInput) }
    val codeValidation = remember(codeInput) { validatePairingCodeInput(codeInput) }
    val codeTransformation = remember { PairingCodeGroupedTransformation() }

    val textFieldColors = OutlinedTextFieldDefaults.colors(
        focusedContainerColor = palette.inlay,
        unfocusedContainerColor = palette.inlay,
        focusedBorderColor = palette.ink,
        unfocusedBorderColor = palette.line,
        focusedTextColor = palette.ink,
        unfocusedTextColor = palette.ink,
        cursorColor = palette.ink,
        focusedLabelColor = palette.ink,
        unfocusedLabelColor = palette.mute,
    )

    Column(
        modifier = Modifier
            .fillMaxSize()
            .verticalScroll(scrollState)
            .padding(horizontal = 16.dp, vertical = 8.dp),
        horizontalAlignment = Alignment.CenterHorizontally,
        verticalArrangement = Arrangement.spacedBy(12.dp),
    ) {
        RoverCharacter(
            mood = if (linkPhase == LinkPhase.CONNECTED) RoverMood.WAITING else RoverMood.DISCONNECTED,
            size = 104.dp,
        )

        ClaySlab(
            modifier = Modifier.fillMaxWidth(),
            cornerRadius = RemoteRadii.SlabLarge,
            edgeHeight = 12.dp,
        ) {
            if (confirmingForget) {
                Column(
                    modifier = Modifier
                        .fillMaxWidth()
                        .padding(20.dp),
                    verticalArrangement = Arrangement.spacedBy(14.dp),
                ) {
                    Text(
                        text = "Forget this rover?",
                        color = palette.ink,
                        style = MaterialTheme.typography.headlineSmall,
                    )
                    Text(
                        text = "This disconnects from the rover and deletes the encrypted pairing code from this device.",
                        color = palette.soft,
                        style = MaterialTheme.typography.bodyMedium,
                    )
                    Row(
                        modifier = Modifier.fillMaxWidth(),
                        horizontalArrangement = Arrangement.spacedBy(10.dp),
                    ) {
                        ClaySlabButton(
                            onClick = {
                                confirmingForget = false
                                onDialogOpenChange(false)
                                codeInput = ""
                                onForgetPairing()
                            },
                            selected = true,
                            cornerRadius = RemoteRadii.Chip,
                            minHeight = 52.dp,
                            modifier = Modifier.weight(1f),
                        ) {
                            Text("Yes", style = MaterialTheme.typography.labelLarge)
                        }
                        ClaySlabButton(
                            onClick = {
                                confirmingForget = false
                                onDialogOpenChange(false)
                            },
                            cornerRadius = RemoteRadii.Chip,
                            minHeight = 52.dp,
                            modifier = Modifier.weight(1f),
                        ) {
                            Text("No", style = MaterialTheme.typography.labelLarge)
                        }
                    }
                }
            } else {
                Column(
                    modifier = Modifier
                        .fillMaxWidth()
                        .padding(20.dp),
                    verticalArrangement = Arrangement.spacedBy(14.dp),
                ) {
                Row(
                    modifier = Modifier.fillMaxWidth(),
                    horizontalArrangement = Arrangement.SpaceBetween,
                    verticalAlignment = Alignment.CenterVertically,
                ) {
                    Text(
                        text = "Pair with your rover",
                        color = palette.ink,
                        style = MaterialTheme.typography.headlineSmall,
                        modifier = Modifier.weight(1f),
                    )
                    ClayChip(
                        text = linkPhase.plainLabel(),
                        tone = when (linkPhase) {
                            LinkPhase.CONNECTED -> ChipTone.OK
                            LinkPhase.CONNECTING -> ChipTone.WARN
                            LinkPhase.REFUSED -> ChipTone.DANGER
                            LinkPhase.DISCONNECTED -> ChipTone.NEUTRAL
                        },
                    )
                }

                if (linkDetail.isNotBlank() && linkPhase != LinkPhase.DISCONNECTED) {
                    Text(
                        text = linkDetail,
                        color = palette.soft,
                        style = MaterialTheme.typography.bodyMedium,
                    )
                }

                OutlinedTextField(
                    value = addressInput,
                    onValueChange = {
                        addressInput = it
                        onClearError()
                    },
                    label = { Text("Rover address (IP or host)") },
                    placeholder = { Text("192.168.43.1", color = palette.mute) },
                    singleLine = true,
                    shape = RoundedCornerShape(RemoteRadii.Input),
                    colors = textFieldColors,
                    keyboardOptions = KeyboardOptions(
                        autoCorrectEnabled = false,
                        keyboardType = KeyboardType.Uri,
                    ),
                    supportingText = {
                        if (addressInput.isNotBlank() && !addressValidation.isValid) {
                            Text(
                                text = addressValidation.error ?: "Enter a valid host or IP address",
                                color = palette.dangerFg,
                            )
                        }
                    },
                    modifier = Modifier.fillMaxWidth(),
                )

                Row(
                    modifier = Modifier.fillMaxWidth(),
                    horizontalArrangement = Arrangement.spacedBy(10.dp),
                ) {
                    OutlinedTextField(
                        value = controlPortInput,
                        onValueChange = { next ->
                            controlPortInput = next.filter { it.isDigit() }.take(5)
                            onClearError()
                        },
                        label = { Text("Control port") },
                        singleLine = true,
                        shape = RoundedCornerShape(RemoteRadii.Input),
                        colors = textFieldColors,
                        keyboardOptions = KeyboardOptions(
                            autoCorrectEnabled = false,
                            keyboardType = KeyboardType.Number,
                        ),
                        modifier = Modifier.weight(1f),
                    )
                    OutlinedTextField(
                        value = videoPortInput,
                        onValueChange = { next ->
                            videoPortInput = next.filter { it.isDigit() }.take(5)
                            onClearError()
                        },
                        label = { Text("Video port") },
                        singleLine = true,
                        shape = RoundedCornerShape(RemoteRadii.Input),
                        colors = textFieldColors,
                        keyboardOptions = KeyboardOptions(
                            autoCorrectEnabled = false,
                            keyboardType = KeyboardType.Number,
                        ),
                        modifier = Modifier.weight(1f),
                    )
                }

                OutlinedTextField(
                    value = codeInput,
                    onValueChange = { raw ->
                        val cleaned = buildString(raw.length) {
                            for (c in raw) {
                                if (c == '-' || c == ' ') continue
                                val upper = if (c in 'a'..'z') c - ('a' - 'A') else c
                                append(upper)
                            }
                        }.take(24)
                        codeInput = cleaned
                        onClearError()
                    },
                    label = { Text("16-character pairing code") },
                    placeholder = { Text("XXXX-XXXX-XXXX-XXXX", color = palette.mute) },
                    singleLine = true,
                    visualTransformation = codeTransformation,
                    shape = RoundedCornerShape(RemoteRadii.Input),
                    colors = textFieldColors,
                    textStyle = TabularNumberStyle.copy(color = palette.ink),
                    keyboardOptions = KeyboardOptions(
                        autoCorrectEnabled = false,
                        capitalization = KeyboardCapitalization.Characters,
                        keyboardType = KeyboardType.Ascii,
                    ),
                    supportingText = {
                        val countText = "${codeValidation.normalized.length} / 16"
                        val detail = when {
                            codeValidation.invalidChars.isNotEmpty() ->
                                "$countText - ${codeValidation.error ?: "use A-Z and 2-7"}"
                            codeInput.isNotBlank() && !codeValidation.isComplete ->
                                "$countText - keep typing"
                            codeValidation.isValid -> "$countText - ready"
                            else -> "$countText - shown grouped as you type"
                        }
                        Text(
                            text = detail,
                            color = if (codeValidation.invalidChars.isNotEmpty()) {
                                palette.dangerFg
                            } else {
                                palette.mute
                            },
                            style = MaterialTheme.typography.bodySmall.copy(fontWeight = FontWeight.Bold),
                        )
                    },
                    modifier = Modifier.fillMaxWidth(),
                )

                if (!pairingError.isNullOrBlank()) {
                    ClayChip(text = pairingError, tone = ChipTone.DANGER)
                }

                ClaySlabButton(
                    onClick = {
                        val ok = onSaveAndConnect(
                            addressInput,
                            codeInput,
                            controlPortInput,
                            videoPortInput,
                        )
                        if (ok) {
                            codeInput = ""
                        }
                    },
                    enabled = addressValidation.isValid && codeValidation.isValid,
                    selected = true,
                    cornerRadius = RemoteRadii.Chip,
                    minHeight = 54.dp,
                    modifier = Modifier.fillMaxWidth(),
                ) {
                    Text(
                        text = "Save & Connect",
                        style = MaterialTheme.typography.titleMedium.copy(fontWeight = FontWeight.ExtraBold),
                    )
                }

                if (hasSavedPairing) {
                    Row(
                        modifier = Modifier.fillMaxWidth(),
                        horizontalArrangement = Arrangement.spacedBy(10.dp),
                    ) {
                        ClaySlabButton(
                            onClick = onBackToDrive,
                            cornerRadius = RemoteRadii.Chip,
                            minHeight = 48.dp,
                            modifier = Modifier.weight(1f),
                        ) {
                            Text(
                                text = "Back to Drive",
                                style = MaterialTheme.typography.labelLarge,
                            )
                        }
                        ClaySlabButton(
                            onClick = {
                                confirmingForget = true
                                onDialogOpenChange(true)
                            },
                            cornerRadius = RemoteRadii.Chip,
                            minHeight = 48.dp,
                            modifier = Modifier.weight(1f),
                        ) {
                            Text(
                                text = "Forget saved code",
                                style = MaterialTheme.typography.labelMedium,
                                textAlign = TextAlign.Center,
                            )
                        }
                    }
                }

                Text(
                    text = "Stored encrypted with Android Keystore and excluded from backups. Screen capture is blocked on this page. Link-loss behavior: set on the rover.",
                    color = palette.mute,
                    style = MaterialTheme.typography.bodySmall,
                )
            }
            }
        }
    }
}

/**
 * Formats pairing code characters into groups of four (`XXXX-XXXX-XXXX-XXXX`)
 * with an exact, bounds-safe [OffsetMapping] for arbitrary input lengths.
 */
private class PairingCodeGroupedTransformation : VisualTransformation {
    override fun filter(text: AnnotatedString): TransformedText {
        val raw = text.text
        val n = raw.length
        val out = buildString(n + (if (n == 0) 0 else (n - 1) / 4)) {
            for (i in 0 until n) {
                if (i > 0 && i % 4 == 0) append('-')
                append(raw[i])
            }
        }
        val outLen = out.length
        val offsetMapping = object : OffsetMapping {
            override fun originalToTransformed(offset: Int): Int {
                val o = offset.coerceIn(0, n)
                val dashesBefore = if (o == 0) 0 else (o - 1) / 4
                return (o + dashesBefore).coerceIn(0, outLen)
            }

            override fun transformedToOriginal(offset: Int): Int {
                val t = offset.coerceIn(0, outLen)
                val dashesBefore = t / 5
                return (t - dashesBefore).coerceIn(0, n)
            }
        }
        return TransformedText(AnnotatedString(out), offsetMapping)
    }
}
