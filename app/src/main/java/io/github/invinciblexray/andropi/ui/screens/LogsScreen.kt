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
import androidx.compose.material.icons.Icons
import androidx.compose.material.icons.filled.Search
import androidx.compose.material.icons.filled.Share
import androidx.compose.material3.FilterChip
import androidx.compose.material3.FilterChipDefaults
import androidx.compose.material3.Icon
import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.OutlinedTextField
import androidx.compose.material3.Text
import androidx.compose.material3.TextButton
import androidx.compose.runtime.Composable
import androidx.compose.runtime.collectAsState
import androidx.compose.runtime.getValue
import androidx.compose.ui.Modifier
import androidx.compose.ui.text.SpanStyle
import androidx.compose.ui.text.buildAnnotatedString
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.text.withStyle
import androidx.compose.ui.unit.dp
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
import io.github.invinciblexray.andropi.ui.theme.AppSurfaceHigh
import io.github.invinciblexray.andropi.ui.theme.AppType
import io.github.invinciblexray.andropi.ui.theme.AppWarning
import io.github.invinciblexray.andropi.ui.theme.Dimens
import io.github.invinciblexray.andropi.ui.theme.Shapes
import io.github.invinciblexray.andropi.ui.theme.TextMuted
import io.github.invinciblexray.andropi.ui.theme.TextPrimary
import io.github.invinciblexray.andropi.ui.theme.TextSecondary

private val LogTags = listOf("GEO", "AI", "ESP32", "SAFETY", "NAV", "CAMERA", "MOTION", "WIFI")

@Composable
fun LogsScreen(viewModel: AndroPiViewModel) {
    val logs by viewModel.filteredLogs.collectAsState()
    val allLogs by viewModel.log.collectAsState()
    val droppedCount by viewModel.droppedLogCount.collectAsState()
    val filterLevel by viewModel.logFilterLevel.collectAsState()
    val filterTag by viewModel.logFilterTag.collectAsState()
    val suppressHttp by viewModel.suppressHttpErrors.collectAsState()
    val searchQuery by viewModel.logSearchQuery.collectAsState()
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
                .padding(Dimens.SpaceS),
            verticalArrangement = Arrangement.spacedBy(Dimens.SpaceS),
        ) {
            Text("Logs", style = MaterialTheme.typography.headlineSmall)
            Text(
                "${logs.size} shown · ${allLogs.size} total · $droppedCount dropped",
                style = MaterialTheme.typography.bodySmall,
                color = TextMuted,
            )
            PrimaryButton("Export & share", { viewModel.exportLogs() }, Modifier.fillMaxWidth(), icon = Icons.Filled.Share)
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
