package io.github.invinciblexray.andropi.ui.screens

import androidx.compose.foundation.background
import androidx.compose.foundation.border
import androidx.compose.foundation.horizontalScroll
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.lazy.LazyColumn
import androidx.compose.foundation.lazy.items
import androidx.compose.foundation.rememberScrollState
import androidx.compose.foundation.verticalScroll
import androidx.compose.material.icons.Icons
import androidx.compose.material.icons.filled.Delete
import androidx.compose.material.icons.filled.FiberManualRecord
import androidx.compose.material.icons.filled.Search
import androidx.compose.material.icons.filled.Share
import androidx.compose.material.icons.filled.Stop
import androidx.compose.material3.AlertDialog
import androidx.compose.material3.FilterChip
import androidx.compose.material3.FilterChipDefaults
import androidx.compose.material3.Icon
import androidx.compose.material3.IconButton
import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.OutlinedTextField
import androidx.compose.material3.Text
import androidx.compose.material3.TextButton
import androidx.compose.runtime.Composable
import androidx.compose.runtime.LaunchedEffect
import androidx.lifecycle.compose.collectAsStateWithLifecycle
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.remember
import androidx.compose.runtime.setValue
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.text.SpanStyle
import androidx.compose.ui.text.buildAnnotatedString
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.text.withStyle
import androidx.compose.ui.unit.dp
import io.github.invinciblexray.andropi.ui.components.collectForDisplay
import io.github.invinciblexray.andropi.core.LogLevel
import io.github.invinciblexray.andropi.ui.AndroPiViewModel
import io.github.invinciblexray.andropi.ui.components.common.EmptyState
import io.github.invinciblexray.andropi.ui.components.common.PrimaryButton
import io.github.invinciblexray.andropi.ui.components.common.SwitchRow
import io.github.invinciblexray.andropi.ui.components.common.appTextFieldColors
import io.github.invinciblexray.andropi.ui.theme.AppBackground
import io.github.invinciblexray.andropi.ui.theme.AppDanger
import io.github.invinciblexray.andropi.ui.theme.AppOnPrimary
import io.github.invinciblexray.andropi.ui.theme.AppOutline
import io.github.invinciblexray.andropi.ui.theme.AppPrimary
import io.github.invinciblexray.andropi.ui.theme.AppSuccess
import io.github.invinciblexray.andropi.ui.theme.AppSurface
import io.github.invinciblexray.andropi.ui.theme.AppSurfaceHigh
import io.github.invinciblexray.andropi.ui.theme.AppType
import io.github.invinciblexray.andropi.ui.theme.AppWarning
import io.github.invinciblexray.andropi.ui.theme.Dimens
import io.github.invinciblexray.andropi.ui.theme.Shapes
import io.github.invinciblexray.andropi.ui.theme.TextMuted
import io.github.invinciblexray.andropi.ui.theme.TextPrimary
import io.github.invinciblexray.andropi.ui.theme.TextSecondary
import java.io.File

private val LogTags = listOf("GEO", "AI", "ESP32", "SAFETY", "NAV", "CAMERA", "MOTION", "WIFI")

@Composable
fun LogsScreen(viewModel: AndroPiViewModel) {
    val logs by viewModel.filteredLogs.collectAsStateWithLifecycle()
    val allLogs by viewModel.log.collectAsStateWithLifecycle()
    val droppedCount by viewModel.droppedLogCount.collectAsStateWithLifecycle()
    val filterLevel by viewModel.logFilterLevel.collectAsStateWithLifecycle()
    val filterTag by viewModel.logFilterTag.collectAsStateWithLifecycle()
    val suppressHttp by viewModel.suppressHttpErrors.collectAsStateWithLifecycle()
    val searchQuery by viewModel.logSearchQuery.collectAsStateWithLifecycle()
    val filtered = filterLevel != null || filterTag != null || suppressHttp || searchQuery.isNotBlank()

    Row(
        modifier = Modifier
            .fillMaxSize()
            .padding(Dimens.SpaceS),
        horizontalArrangement = Arrangement.spacedBy(Dimens.SpaceM),
    ) {
        // Filters
        Column(
            modifier = Modifier
                .weight(0.32f)
                .verticalScroll(rememberScrollState())
                .padding(Dimens.SpaceS),
            verticalArrangement = Arrangement.spacedBy(Dimens.SpaceS),
        ) {
            Text("Logs", style = MaterialTheme.typography.headlineSmall)
            Text(
                "${logs.size} shown · ${allLogs.size} total · $droppedCount dropped",
                style = MaterialTheme.typography.bodySmall,
                color = TextMuted,
            )
            RecorderCard(viewModel)
            PrimaryButton("Share logs", { viewModel.exportLogs() }, Modifier.fillMaxWidth(), icon = Icons.Filled.Share)
            OutlinedTextField(
                value = searchQuery,
                onValueChange = { viewModel.setLogSearchQuery(it) },
                placeholder = { Text("Search") },
                leadingIcon = { Icon(Icons.Filled.Search, contentDescription = null) },
                singleLine = true,
                modifier = Modifier.fillMaxWidth(),
                colors = appTextFieldColors(),
            )
            Text("Level", style = MaterialTheme.typography.labelLarge, color = TextMuted)
            Row(
                modifier = Modifier.horizontalScroll(rememberScrollState()),
                horizontalArrangement = Arrangement.spacedBy(Dimens.SpaceS),
            ) {
                listOf<Pair<String, LogLevel?>>(
                    "All" to null,
                    "Error" to LogLevel.ERROR,
                    "Warn" to LogLevel.WARNING,
                    "Info" to LogLevel.INFO,
                ).forEach { (label, lvl) -> LogChip(label, filterLevel == lvl) { viewModel.setLogFilterLevel(lvl) } }
            }
            Text("Source", style = MaterialTheme.typography.labelLarge, color = TextMuted)
            Row(
                modifier = Modifier.horizontalScroll(rememberScrollState()),
                horizontalArrangement = Arrangement.spacedBy(Dimens.SpaceS),
            ) {
                LogChip("All", filterTag == null) { viewModel.setLogFilterTag(null) }
                LogTags.forEach { tag -> LogChip(tag, filterTag == tag) { viewModel.setLogFilterTag(tag) } }
            }
            SwitchRow(
                title = "Hide repeated HTTP errors",
                checked = suppressHttp,
                onCheckedChange = { viewModel.toggleSuppressHttpErrors() },
            )
            if (filtered) {
                TextButton(onClick = { viewModel.clearLogFilters() }) { Text("Clear filters") }
            }
        }

        // Log output
        LazyColumn(
            modifier = Modifier
                .weight(0.68f)
                .fillMaxSize()
                .background(AppBackground, Shapes.Medium)
                .border(1.dp, AppSurfaceHigh, Shapes.Medium)
                .padding(Dimens.SpaceM),
            verticalArrangement = Arrangement.spacedBy(6.dp),
        ) {
            if (logs.isEmpty()) {
                item { EmptyState(if (filtered) "No log lines match the filters." else "No log lines yet.") }
            }
            items(logs) { entry ->
                val msgColor = when (entry.level) {
                    LogLevel.ERROR -> AppDanger
                    LogLevel.WARNING -> AppWarning
                    else -> TextPrimary
                }
                val tagColor = when (entry.tag) {
                    "SAFETY" -> AppDanger
                    "NAV" -> AppSuccess
                    "AI", "GEO" -> AppPrimary
                    "ESP32" -> AppWarning
                    else -> TextSecondary
                }
                Text(
                    text = buildAnnotatedString {
                        withStyle(SpanStyle(color = TextMuted)) { append(entry.clock); append("  ") }
                        withStyle(SpanStyle(color = tagColor, fontWeight = FontWeight.SemiBold)) { append(entry.tag); append("  ") }
                        withStyle(SpanStyle(color = msgColor)) { append(entry.message) }
                    },
                    style = AppType.NumericSmall,
                    modifier = Modifier.fillMaxWidth(),
                )
            }
        }
    }
}

/** Records pictures, sensors and decisions of a drive, to look at and run again on a PC. */
@Composable
private fun RecorderCard(viewModel: AndroPiViewModel) {
    val state by viewModel.recorder.collectAsStateWithLifecycle()
    val recordings by viewModel.recordings.collectAsStateWithLifecycle()
    val status by viewModel.status.collectForDisplay()
    var deleting by remember { mutableStateOf<File?>(null) }
    LaunchedEffect(state.recording) { viewModel.refreshRecordings() }

    Column(
        modifier = Modifier
            .fillMaxWidth()
            .background(AppSurface, Shapes.Medium)
            .border(1.dp, if (state.recording) AppDanger else AppOutline, Shapes.Medium)
            .padding(Dimens.SpaceM),
        verticalArrangement = Arrangement.spacedBy(Dimens.SpaceS),
    ) {
        Text("Flight recorder", style = MaterialTheme.typography.titleMedium)
        Text(
            when {
                state.recording -> "Recording: ${state.frames} pictures, ${megabytes(state.bytes)}" + if (state.dropped > 0) ", ${state.dropped} left out" else ""
                state.problem != null -> state.problem.orEmpty()
                !status.running -> "Press Start first. Nothing is recorded while the app stands by."
                else -> "Saves camera pictures, sensors and decisions on this phone only. Up to 10 minutes."
            },
            style = MaterialTheme.typography.bodySmall,
            color = if (state.problem != null && !state.recording) AppWarning else TextSecondary,
        )
        PrimaryButton(
            if (state.recording) "Stop recording" else "Record",
            { viewModel.toggleRecording() },
            Modifier.fillMaxWidth(),
            enabled = state.recording || status.running,
            icon = if (state.recording) Icons.Filled.Stop else Icons.Filled.FiberManualRecord,
        )
        recordings.filter { !(state.recording && it == state.file) }.take(SHOWN_RECORDINGS).forEach { file ->
            Row(verticalAlignment = Alignment.CenterVertically) {
                Column(Modifier.weight(1f)) {
                    Text(recordingTime(file), style = MaterialTheme.typography.bodyMedium)
                    Text(megabytes(file.length()), style = MaterialTheme.typography.bodySmall, color = TextMuted)
                }
                IconButton(onClick = { viewModel.shareRecording(file) }) {
                    Icon(Icons.Filled.Share, contentDescription = "Share recording ${recordingTime(file)}", tint = AppPrimary)
                }
                IconButton(onClick = { deleting = file }) {
                    Icon(Icons.Filled.Delete, contentDescription = "Delete recording ${recordingTime(file)}", tint = TextSecondary)
                }
            }
        }
        if (recordings.size > SHOWN_RECORDINGS) {
            Text("${recordings.size - SHOWN_RECORDINGS} older recordings are kept. Delete newer ones to reach them.", style = MaterialTheme.typography.bodySmall, color = TextMuted)
        }
    }

    deleting?.let { file ->
        AlertDialog(
            onDismissRequest = { deleting = null },
            title = { Text("Delete this recording?") },
            text = { Text("${recordingTime(file)}, ${megabytes(file.length())}. It cannot be brought back.") },
            confirmButton = { TextButton(onClick = { viewModel.deleteRecording(file); deleting = null }) { Text("Delete", color = AppDanger) } },
            dismissButton = { TextButton(onClick = { deleting = null }) { Text("Keep") } },
        )
    }
}

private const val SHOWN_RECORDINGS = 5

private fun megabytes(bytes: Long) = String.format(java.util.Locale.US, "%.1f MB", bytes / 1_048_576.0)

private fun recordingTime(file: File): String =
    java.text.SimpleDateFormat("d MMM, HH:mm:ss", java.util.Locale.US).format(java.util.Date(file.lastModified()))

@Composable
private fun LogChip(label: String, selected: Boolean, onClick: () -> Unit) {
    FilterChip(
        selected = selected,
        onClick = onClick,
        label = { Text(label) },
        colors = FilterChipDefaults.filterChipColors(
            selectedContainerColor = AppPrimary,
            selectedLabelColor = AppOnPrimary,
            labelColor = TextSecondary,
        ),
        border = FilterChipDefaults.filterChipBorder(
            enabled = true,
            selected = selected,
            borderColor = AppOutline,
        ),
    )
}
