package io.github.invinciblexray.andropi.ui.screens

import androidx.compose.foundation.background
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.fillMaxHeight
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.heightIn
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.layout.size
import androidx.compose.foundation.layout.width
import androidx.compose.foundation.rememberScrollState
import androidx.compose.foundation.selection.selectable
import androidx.compose.foundation.selection.selectableGroup
import androidx.compose.foundation.text.KeyboardOptions
import androidx.compose.foundation.verticalScroll
import androidx.compose.material.icons.Icons
import androidx.compose.material.icons.filled.Cloud
import androidx.compose.material.icons.filled.Computer
import androidx.compose.material.icons.filled.Info
import androidx.compose.material.icons.filled.Memory
import androidx.compose.material.icons.filled.PrecisionManufacturing
import androidx.compose.material.icons.filled.Smartphone
import androidx.compose.material.icons.filled.Tune
import androidx.compose.material.icons.filled.Visibility
import androidx.compose.material.icons.filled.VisibilityOff
import androidx.compose.material3.Icon
import androidx.compose.material3.IconButton
import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.OutlinedTextField
import androidx.compose.material3.Slider
import androidx.compose.material3.SliderDefaults
import androidx.compose.material3.Text
import androidx.compose.runtime.Composable
import androidx.lifecycle.compose.collectAsStateWithLifecycle
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.remember
import androidx.compose.runtime.saveable.rememberSaveable
import androidx.compose.runtime.setValue
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.draw.clip
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.graphics.vector.ImageVector
import androidx.compose.ui.platform.LocalClipboardManager
import androidx.compose.ui.semantics.Role
import androidx.compose.ui.text.AnnotatedString
import androidx.compose.ui.text.input.KeyboardType
import androidx.compose.ui.text.input.PasswordVisualTransformation
import androidx.compose.ui.text.input.VisualTransformation
import androidx.compose.ui.unit.dp
import io.github.invinciblexray.andropi.ui.components.collectForDisplay
import io.github.invinciblexray.andropi.BuildConfig
import io.github.invinciblexray.andropi.core.CameraResolution
import io.github.invinciblexray.andropi.core.NodeSettings
import io.github.invinciblexray.andropi.core.config.PerformanceProfile
import io.github.invinciblexray.andropi.perception.benchmark.BenchmarkStatus
import io.github.invinciblexray.andropi.perception.model.DetectorModelId
import io.github.invinciblexray.andropi.remote.RemoteSection
import io.github.invinciblexray.andropi.ui.AndroPiViewModel
import io.github.invinciblexray.andropi.ui.components.common.AppCard
import io.github.invinciblexray.andropi.ui.components.common.Banner
import io.github.invinciblexray.andropi.ui.components.common.DangerButton
import io.github.invinciblexray.andropi.ui.components.common.MetricRow
import io.github.invinciblexray.andropi.ui.components.common.PrimaryButton
import io.github.invinciblexray.andropi.ui.components.common.SecondaryButton
import io.github.invinciblexray.andropi.ui.components.common.SegmentedControl
import io.github.invinciblexray.andropi.ui.components.common.StatusChip
import io.github.invinciblexray.andropi.ui.components.common.SwitchRow
import io.github.invinciblexray.andropi.ui.components.common.Tone
import io.github.invinciblexray.andropi.ui.components.common.appTextFieldColors
import io.github.invinciblexray.andropi.ui.theme.AppPrimary
import io.github.invinciblexray.andropi.ui.theme.AppPrimaryContainer
import io.github.invinciblexray.andropi.ui.theme.AppSurface
import io.github.invinciblexray.andropi.ui.theme.AppSurfaceHigh
import io.github.invinciblexray.andropi.ui.theme.AppType
import io.github.invinciblexray.andropi.ui.theme.Dimens
import io.github.invinciblexray.andropi.ui.theme.Shapes
import io.github.invinciblexray.andropi.ui.theme.TextMuted
import io.github.invinciblexray.andropi.ui.theme.TextPrimary
import io.github.invinciblexray.andropi.ui.theme.TextSecondary
import java.util.Locale

private enum class SettingsSection(val title: String, val icon: ImageVector) {
    ROVER("Rover & camera", Icons.Filled.PrecisionManufacturing),
    SIMULATOR("Simulator", Icons.Filled.Computer),
    REMOTE("Remote", Icons.Filled.Smartphone),
    PERCEPTION("Perception", Icons.Filled.Memory),
    SERVER("Server (optional)", Icons.Filled.Cloud),
    ADVANCED("Advanced", Icons.Filled.Tune),
    ABOUT("About", Icons.Filled.Info),
}

private fun fmt(v: Float, decimals: Int): String = String.format(Locale.US, "%.${decimals}f", v)
private fun String.toFloatInput(): Float? = trim().replace(',', '.').toFloatOrNull()

@Composable
fun SettingsScreen(viewModel: AndroPiViewModel) {
    val settings by viewModel.settings.collectAsStateWithLifecycle()
    val status by viewModel.status.collectForDisplay()
    val busy by viewModel.busy.collectAsStateWithLifecycle()
    var section by rememberSaveable { mutableStateOf(SettingsSection.ROVER) }

    // Editable copies of persisted settings ("Save changes" writes them back).
    var host by remember(settings.backendHost) { mutableStateOf(settings.backendHost) }
    var port by remember(settings.backendPort) { mutableStateOf(settings.backendPort.toString()) }
    var vehicleId by remember(settings.vehicleId) { mutableStateOf(settings.vehicleId) }
    var username by remember(settings.username) { mutableStateOf(settings.username) }
    var password by remember(settings.password) { mutableStateOf(settings.password) }
    var passwordVisible by remember { mutableStateOf(false) }
    var phonePerception by remember(settings.phonePerceptionEnabled) { mutableStateOf(settings.phonePerceptionEnabled) }
    var useCamera2 by remember(settings.useCamera2) { mutableStateOf(settings.useCamera2) }
    var selectedModel by remember(settings.selectedDetectorModel) { mutableStateOf(settings.selectedDetectorModel) }
    var cameraRes by remember(settings.cameraResolution) { mutableStateOf(settings.cameraResolution) }
    var cameraHz by remember(settings.cameraFrameHz) { mutableStateOf(settings.cameraFrameHz) }
    var telemetryHz by remember(settings.telemetryHz) { mutableStateOf(settings.telemetryHz) }
    var cameraQuality by remember(settings.cameraJpegQuality) { mutableStateOf(settings.cameraJpegQuality) }
    var autoStart by remember(settings.autoStart) { mutableStateOf(settings.autoStart) }
    var preferHttpFallback by remember(settings.preferHttpFallback) { mutableStateOf(settings.preferHttpFallback) }
    var pitchOffset by remember(settings.pitchOffsetDeg) { mutableStateOf(settings.pitchOffsetDeg) }
    var rollOffset by remember(settings.rollOffsetDeg) { mutableStateOf(settings.rollOffsetDeg) }
    var radarPublishHz by remember(settings.radarPublishHz) { mutableStateOf(settings.radarPublishHz) }
    var sensitivity by remember(settings.detectorSensitivity) { mutableStateOf(settings.detectorSensitivity) }
    var visionFps by remember(settings.visionFps) { mutableStateOf(settings.visionFps) }
    var maxFeatures by remember(settings.maxFeatureCount) { mutableStateOf(settings.maxFeatureCount) }

    val saveAll = {
        viewModel.updateSetting { current ->
            current.copy(
                backendHost = host.trim(),
                backendPort = port.toIntOrNull() ?: 8000,
                vehicleId = vehicleId.trim(),
                username = username.trim(),
                password = password,
                cameraResolution = cameraRes,
                cameraFrameHz = cameraHz,
                telemetryHz = telemetryHz,
                cameraJpegQuality = cameraQuality,
                autoStart = autoStart,
                preferHttpFallback = preferHttpFallback,
                pitchOffsetDeg = pitchOffset,
                rollOffsetDeg = rollOffset,
                phonePerceptionEnabled = phonePerception,
                radarPublishHz = radarPublishHz,
                detectorSensitivity = sensitivity,
                useCamera2 = useCamera2,
                visionFps = visionFps,
                maxFeatureCount = maxFeatures,
                selectedDetectorModel = selectedModel,
            )
        }
    }

    Row(Modifier.fillMaxSize()) {
        // Section list
        Column(
            modifier = Modifier
                .width(220.dp)
                .fillMaxHeight()
                .background(AppSurface)
                .padding(Dimens.SpaceS)
                .selectableGroup(),
            verticalArrangement = Arrangement.spacedBy(Dimens.SpaceXs),
        ) {
            Text(
                "Settings",
                style = MaterialTheme.typography.titleLarge,
                modifier = Modifier.padding(Dimens.SpaceS),
            )
            SettingsSection.entries.forEach { s ->
                val sel = s == section
                Row(
                    modifier = Modifier
                        .fillMaxWidth()
                        .heightIn(min = Dimens.TouchMin)
                        .clip(Shapes.Small)
                        .background(if (sel) AppPrimaryContainer else Color.Transparent)
                        .selectable(selected = sel, role = Role.Tab, onClick = { section = s })
                        .padding(horizontal = Dimens.SpaceM),
                    verticalAlignment = Alignment.CenterVertically,
                    horizontalArrangement = Arrangement.spacedBy(Dimens.SpaceM),
                ) {
                    Icon(s.icon, contentDescription = null, tint = if (sel) AppPrimary else TextMuted, modifier = Modifier.size(20.dp))
                    Text(s.title, style = MaterialTheme.typography.labelLarge, color = if (sel) TextPrimary else TextSecondary)
                }
            }
        }

        // Section content
        Column(
            modifier = Modifier
                .weight(1f)
                .fillMaxHeight()
                .verticalScroll(rememberScrollState())
                .padding(Dimens.SpaceL),
            verticalArrangement = Arrangement.spacedBy(Dimens.SpaceM),
        ) {
            Text(section.title, style = MaterialTheme.typography.headlineSmall)
            when (section) {
                SettingsSection.ROVER -> RoverGeometrySection(viewModel, settings)

                SettingsSection.SIMULATOR -> SimulatorSection(
                    viewModel = viewModel,
                    settings = settings,
                    connected = status.bridge.isSimulated && status.bridge.isConnected,
                )

                SettingsSection.REMOTE -> RemoteSection(
                    viewModel = viewModel,
                    settings = settings,
                    nodeRunning = status.running,
                )

                SettingsSection.PERCEPTION -> {
                    AppCard {
                        SwitchRow(
                            title = "On-device object detection",
                            description = "Runs YOLO / TFLite on the phone. Turn off on low-RAM phones.",
                            checked = phonePerception,
                            onCheckedChange = { phonePerception = it; viewModel.togglePhonePerception(it) },
                        )
                        SwitchRow(
                            title = "Use Camera2 API (experimental)",
                            description = "Direct camera access. Falls back to CameraX automatically if it fails.",
                            checked = useCamera2,
                            onCheckedChange = { useCamera2 = it; viewModel.toggleUseCamera2(it) },
                        )
                    }
                    AppCard(
                        title = "Detector model",
                        trailing = {
                            StatusChip(
                                if (status.phonePerceptionRunning) "Running" else "Standby",
                                if (status.phonePerceptionRunning) Tone.OK else Tone.NEUTRAL,
                            )
                        },
                    ) {
                        SegmentedControl(
                            options = listOf(DetectorModelId.YOLO26N to "YOLO26n", DetectorModelId.SSD_MOBILENET to "SSD MobileNet"),
                            selected = selectedModel,
                            onSelect = { selectedModel = it; viewModel.selectDetectorModel(it) },
                        )
                        Text(
                            when (selectedModel) {
                                DetectorModelId.YOLO26N -> "Primary detector. Uses GPU when possible, falls back to CPU."
                                DetectorModelId.SSD_MOBILENET -> "Fallback detector. CPU only."
                            },
                            style = MaterialTheme.typography.bodySmall,
                            color = TextMuted,
                        )
                    }
                    BenchmarkCard(viewModel, status)
                    SaveBar(onSave = saveAll)
                }

                SettingsSection.SERVER -> {
                    Text(
                        "AndroPi works fully offline. Connect a server only if you use the control-room backend.",
                        style = MaterialTheme.typography.bodyMedium,
                        color = TextMuted,
                    )
                    AppCard(title = "Connection") {
                        Row(horizontalArrangement = Arrangement.spacedBy(Dimens.SpaceM)) {
                            OutlinedTextField(
                                value = host,
                                onValueChange = { host = it },
                                label = { Text("Host / IP") },
                                singleLine = true,
                                keyboardOptions = KeyboardOptions(keyboardType = KeyboardType.Uri),
                                modifier = Modifier.weight(2f),
                                colors = appTextFieldColors(),
                            )
                            OutlinedTextField(
                                value = port,
                                onValueChange = { port = it.filter(Char::isDigit) },
                                label = { Text("Port") },
                                singleLine = true,
                                keyboardOptions = KeyboardOptions(keyboardType = KeyboardType.Number),
                                modifier = Modifier.weight(1f),
                                colors = appTextFieldColors(),
                            )
                        }
                        OutlinedTextField(
                            value = vehicleId,
                            onValueChange = { vehicleId = it },
                            label = { Text("Vehicle ID") },
                            singleLine = true,
                            modifier = Modifier.fillMaxWidth(),
                            colors = appTextFieldColors(),
                        )
                    }
                    AppCard(
                        title = "Sign in",
                        trailing = {
                            StatusChip(
                                if (status.backend.loggedIn) "Signed in" else "Not signed in",
                                if (status.backend.loggedIn) Tone.OK else Tone.NEUTRAL,
                            )
                        },
                    ) {
                        if (status.backend.loggedIn) {
                            MetricRow("User", "${status.backend.username ?: username} (${status.backend.role ?: "operator"})")
                            DangerButton("Sign out", { viewModel.signOut() }, Modifier.fillMaxWidth())
                        } else {
                            Row(horizontalArrangement = Arrangement.spacedBy(Dimens.SpaceM)) {
                                OutlinedTextField(
                                    value = username,
                                    onValueChange = { username = it },
                                    label = { Text("Username") },
                                    singleLine = true,
                                    modifier = Modifier.weight(1f),
                                    colors = appTextFieldColors(),
                                )
                                OutlinedTextField(
                                    value = password,
                                    onValueChange = { password = it },
                                    label = { Text("Password") },
                                    singleLine = true,
                                    keyboardOptions = KeyboardOptions(keyboardType = KeyboardType.Password),
                                    visualTransformation = if (passwordVisible) VisualTransformation.None else PasswordVisualTransformation(),
                                    trailingIcon = {
                                        IconButton(onClick = { passwordVisible = !passwordVisible }) {
                                            Icon(
                                                if (passwordVisible) Icons.Filled.VisibilityOff else Icons.Filled.Visibility,
                                                contentDescription = if (passwordVisible) "Hide password" else "Show password",
                                            )
                                        }
                                    },
                                    modifier = Modifier.weight(1f),
                                    colors = appTextFieldColors(),
                                )
                            }
                            status.backend.lastError?.let { Banner(it, Tone.DANGER, title = "Sign-in failed") }
                            PrimaryButton(
                                text = if (busy) "Signing in…" else "Sign in & connect",
                                onClick = { viewModel.signIn(host, port.toIntOrNull() ?: 8000, vehicleId, username, password) },
                                enabled = !busy && username.isNotBlank(),
                                modifier = Modifier.fillMaxWidth(),
                            )
                        }
                    }
                    SaveBar(onSave = saveAll)
                }

                SettingsSection.ADVANCED -> {
                    Banner("Engineering parameters. Change only if you know what they do.", Tone.WARN)
                    AppCard(title = "Camera & stream") {
                        Text("Resolution", style = MaterialTheme.typography.bodyMedium, color = TextSecondary)
                        SegmentedControl(
                            options = CameraResolution.entries.map { it to it.name },
                            selected = cameraRes,
                            onSelect = { cameraRes = it },
                        )
                        SliderSetting("Camera frame rate", "${cameraHz.toInt()} Hz", cameraHz, { cameraHz = it }, 1f..25f, steps = 23)
                        SliderSetting("Telemetry rate", "${fmt(telemetryHz, 1)} Hz", telemetryHz, { telemetryHz = it }, 0.2f..10f)
                        SliderSetting("JPEG quality", "$cameraQuality%", cameraQuality.toFloat(), { cameraQuality = it.toInt() }, 30f..95f, steps = 12)
                    }
                    AppCard(title = "Startup & network") {
                        SwitchRow("Start automatically", autoStart, { autoStart = it }, description = "Start camera and perception when the app opens.")
                        SwitchRow("Prefer HTTP over WebSocket", preferHttpFallback, { preferHttpFallback = it }, description = "Send telemetry and frames by HTTP POST.")
                    }
                    AppCard(title = "Sensors & vision") {
                        SliderSetting("IMU pitch offset", fmt(pitchOffset, 1) + "°", pitchOffset, { pitchOffset = it }, -45f..45f, onReset = { pitchOffset = 0f })
                        SliderSetting("IMU roll offset", fmt(rollOffset, 1) + "°", rollOffset, { rollOffset = it }, -45f..45f, onReset = { rollOffset = 0f })
                        SliderSetting("Radar publish rate", "${fmt(radarPublishHz, 1)} Hz", radarPublishHz, { radarPublishHz = it }, 0.5f..10f)
                        SliderSetting("Detector sensitivity", fmt(sensitivity, 2), sensitivity, { sensitivity = it }, 0.10f..0.90f)
                        SliderSetting("Vision FPS target", "${visionFps.toInt()} fps", visionFps, { visionFps = it }, 1f..30f)
                        SliderSetting("Corner feature target", "$maxFeatures", maxFeatures.toFloat(), { maxFeatures = it.toInt() }, 20f..500f)
                    }
                    Row(horizontalArrangement = Arrangement.spacedBy(Dimens.SpaceM)) {
                        SecondaryButton(
                            "Reset to defaults",
                            onClick = {
                                cameraRes = CameraResolution.VGA
                                cameraHz = 15.0f
                                telemetryHz = 2.0f
                                cameraQuality = 70
                                autoStart = false
                                preferHttpFallback = false
                                pitchOffset = 0f
                                rollOffset = 0f
                                radarPublishHz = 2.0f
                                sensitivity = 0.35f
                                visionFps = 10.0f
                                maxFeatures = 150
                            },
                            modifier = Modifier.weight(1f),
                        )
                        PrimaryButton("Save changes", saveAll, Modifier.weight(1f))
                    }
                }

                SettingsSection.ABOUT -> {
                    AppCard {
                        MetricRow("App", "AndroPi")
                        MetricRow("Version", "${BuildConfig.VERSION_NAME} (${BuildConfig.VERSION_CODE})")
                        MetricRow("Vehicle ID", status.vehicleId)
                        MetricRow("Rover link", status.bridge.status.label)
                    }
                    Text(
                        "The robot brain on your Android phone. Open source: github.com/InvincibleXray/AndroPi-",
                        style = MaterialTheme.typography.bodySmall,
                        color = TextMuted,
                    )
                }
            }
        }
    }
}

@Composable
private fun SaveBar(onSave: () -> Unit) {
    PrimaryButton("Save changes", onSave, Modifier.fillMaxWidth())
}

@Composable
private fun SliderSetting(
    title: String,
    valueText: String,
    value: Float,
    onValueChange: (Float) -> Unit,
    range: ClosedFloatingPointRange<Float>,
    steps: Int = 0,
    onReset: (() -> Unit)? = null,
) {
    Column {
        Row(verticalAlignment = Alignment.CenterVertically) {
            Text(title, style = MaterialTheme.typography.bodyMedium, color = TextPrimary, modifier = Modifier.weight(1f))
            if (onReset != null) {
                androidx.compose.material3.TextButton(onClick = onReset) { Text("Zero") }
            }
            Text(valueText, style = AppType.Numeric, color = AppPrimary)
        }
        Slider(
            value = value,
            onValueChange = onValueChange,
            valueRange = range,
            steps = steps,
            colors = SliderDefaults.colors(thumbColor = AppPrimary, activeTrackColor = AppPrimary, inactiveTrackColor = AppSurfaceHigh),
        )
    }
}

@Composable
private fun BenchmarkCard(viewModel: AndroPiViewModel, status: io.github.invinciblexray.andropi.core.NodeStatus) {
    val clipboard = LocalClipboardManager.current
    var copied by remember { mutableStateOf(false) }
    val report = status.benchmarkReport
    val running = report != null && (
        report.benchmarkStatus == BenchmarkStatus.WARMING_UP ||
            report.benchmarkStatus == BenchmarkStatus.RUNNING_STEADY_STATE
        )
    AppCard(title = "Benchmark") {
        Row(horizontalArrangement = Arrangement.spacedBy(Dimens.SpaceM)) {
            if (running) {
                DangerButton("Stop benchmark", { viewModel.stopBenchmark() }, Modifier.weight(1f))
            } else {
                PrimaryButton("Run 60 s benchmark", { copied = false; viewModel.startBenchmark(60L) }, Modifier.weight(1f))
            }
            if (report != null) {
                SecondaryButton(
                    if (copied) "Copied" else "Copy report",
                    onClick = { clipboard.setText(AnnotatedString(report.toJsonString())); copied = true },
                )
            }
        }
        if (report != null) {
            MetricRow("Status", report.benchmarkStatus.label)
            MetricRow("Device", "${report.deviceManufacturer} ${report.deviceModel} · API ${report.apiLevel}")
            MetricRow("Backend", "${report.backend}")
            MetricRow("Warm-up", "${report.warmupCompleted}/${report.warmupTarget}")
            MetricRow("Elapsed", "${fmt(report.elapsedSteadyStateMs / 1000f, 1)} / 60 s")
            MetricRow("Latency p50 / p95", "${fmt(report.latencyP50Ms.toFloat(), 1)} / ${fmt(report.latencyP95Ms.toFloat(), 1)} ms")
            MetricRow("Latency min / max", "${report.latencyMinMs} / ${report.latencyMaxMs} ms")
            MetricRow("Rate / max", "${fmt(report.productionInferenceRateHz.toFloat(), 2)} Hz / ${fmt(report.theoreticalDetectorThroughputFps.toFloat(), 1)} fps")
            MetricRow("Frames", "${report.completedFrames} ok · ${report.skippedFrames} skipped · ${report.inferenceFailures} failed")
            MetricRow("Detections", "${report.totalDetections} (${fmt(report.averageDetectionsPerFrame.toFloat(), 2)}/frame)")
            MetricRow("Memory · thermal", "${fmt(report.memoryUsageMb.toFloat(), 1)} MB · ${report.thermalStatus}")
            report.failureReason?.let { Banner(it, Tone.DANGER) }
        } else {
            val snap = status.benchmarkSnapshot
            if (snap != null) {
                MetricRow("Live model", snap.activeModelId?.displayName ?: "None")
                MetricRow("Latency avg / p95", "${fmt(snap.avgLatencyMs.toFloat(), 1)} / ${fmt(snap.p95LatencyMs.toFloat(), 1)} ms")
                MetricRow("Throughput", "${fmt(snap.detectorThroughputFps.toFloat(), 1)} fps · ${fmt(snap.productionRateHz.toFloat(), 1)} Hz")
                MetricRow("Frames", "${snap.successfulInferences} ok · ${snap.skippedFrames} skipped · ${snap.failedInferences} failed")
            } else {
                Text("Runs the detector for 60 s and reports real latency on this phone.", style = MaterialTheme.typography.bodySmall, color = TextMuted)
            }
        }
    }
}

/**
 * Camera mount geometry + rover kinematics (sent to the ESP32 as CONFIG) and the
 * performance profile. Saved separately because saving marks the camera height as calibrated.
 */
@Composable
private fun RoverGeometrySection(viewModel: AndroPiViewModel, settings: NodeSettings) {
    var heightText by remember(settings.cameraHeightM) { mutableStateOf(fmt(settings.cameraHeightM, 3)) }
    var pitchText by remember(settings.cameraMountPitchDeg) { mutableStateOf(fmt(settings.cameraMountPitchDeg, 1)) }
    var aheadText by remember(settings.cameraAheadM) { mutableStateOf(fmt(settings.cameraAheadM, 3)) }
    var hfovText by remember(settings.cameraHfovOverrideDeg) { mutableStateOf(fmt(settings.cameraHfovOverrideDeg, 1)) }
    var vfovText by remember(settings.cameraVfovOverrideDeg) { mutableStateOf(fmt(settings.cameraVfovOverrideDeg, 1)) }
    var widthText by remember(settings.roverSize) { mutableStateOf(fmt(settings.roverSize.widthM, 2)) }
    var lengthText by remember(settings.roverSize) { mutableStateOf(fmt(settings.roverSize.lengthM, 2)) }
    var trackText by remember(settings.trackWidthM) { mutableStateOf(fmt(settings.trackWidthM, 3)) }
    var pivotText by remember(settings.pivotMinPwm) { mutableStateOf(settings.pivotMinPwm.toString()) }
    var driveText by remember(settings.driveMinPwm) { mutableStateOf(settings.driveMinPwm.toString()) }
    var profile by remember(settings.performanceProfile) { mutableStateOf(settings.performanceProfile) }
    val effective = remember(settings) { viewModel.currentCameraGeometry() }
    val heightValue = heightText.toFloatInput()
    val heightOk = heightValue != null && heightValue in NodeSettings.MIN_CAMERA_HEIGHT_M..NodeSettings.MAX_CAMERA_HEIGHT_M
    val decimal = KeyboardOptions(keyboardType = KeyboardType.Decimal)

    if (settings.cameraHeightCalibrated) {
        Banner("Camera height saved: ${fmt(settings.cameraHeightM, 3)} m", Tone.OK)
    } else {
        Banner(
            title = "Camera height not set",
            text = "Distances use a 0.20 m placeholder. Measure from the floor to the camera lens.",
            tone = Tone.WARN,
        )
    }

    AppCard(title = "Camera mount") {
        Row(horizontalArrangement = Arrangement.spacedBy(Dimens.SpaceM)) {
            OutlinedTextField(
                value = heightText,
                onValueChange = { heightText = it },
                label = { Text("Height above floor (m)") },
                isError = !heightOk,
                supportingText = {
                    Text(if (heightOk) "Floor to lens" else "Enter 0.03 – 2.0 m")
                },
                singleLine = true,
                keyboardOptions = decimal,
                modifier = Modifier.weight(1f),
                colors = appTextFieldColors(),
            )
            OutlinedTextField(
                value = pitchText,
                onValueChange = { pitchText = it },
                label = { Text("Tilt down (°)") },
                supportingText = { Text("+ means pointing down") },
                singleLine = true,
                keyboardOptions = decimal,
                modifier = Modifier.weight(1f),
                colors = appTextFieldColors(),
            )
        }
        OutlinedTextField(
            value = aheadText,
            onValueChange = { aheadText = it },
            label = { Text("Lens ahead of the wheels (m)") },
            supportingText = { Text("From the middle between the driven wheels forward to the lens, minus if behind. A wrong value puts obstacles that much off") },
            singleLine = true,
            keyboardOptions = decimal,
            modifier = Modifier.fillMaxWidth(),
            colors = appTextFieldColors(),
        )
        Row(horizontalArrangement = Arrangement.spacedBy(Dimens.SpaceM)) {
            OutlinedTextField(
                value = hfovText,
                onValueChange = { hfovText = it },
                label = { Text("Horizontal FOV (°)") },
                supportingText = { Text("0 = auto") },
                singleLine = true,
                keyboardOptions = decimal,
                modifier = Modifier.weight(1f),
                colors = appTextFieldColors(),
            )
            OutlinedTextField(
                value = vfovText,
                onValueChange = { vfovText = it },
                label = { Text("Vertical FOV (°)") },
                supportingText = { Text("0 = auto") },
                singleLine = true,
                keyboardOptions = decimal,
                modifier = Modifier.weight(1f),
                colors = appTextFieldColors(),
            )
        }
        Text(
            "In use: height ${fmt(effective.heightM, 3)} m · tilt ${fmt(effective.mountPitchDeg, 1)}° · ahead ${fmt(effective.aheadM, 3)} m · " +
                "HFOV ${fmt(effective.hfovDeg, 1)}° · VFOV ${fmt(effective.vfovDeg, 1)}°. " +
                "Tilt is added to IMU pitch only after \"Calibrate level\" (Sensors).",
            style = MaterialTheme.typography.bodySmall,
            color = TextMuted,
        )
    }

    AppCard(title = "Rover") {
        Row(horizontalArrangement = Arrangement.spacedBy(Dimens.SpaceM)) {
            OutlinedTextField(
                value = widthText,
                onValueChange = { widthText = it },
                label = { Text("Rover width (m)") },
                supportingText = { Text("Widest point, wheels and phone included") },
                singleLine = true,
                keyboardOptions = decimal,
                modifier = Modifier.weight(1f),
                colors = appTextFieldColors(),
            )
            OutlinedTextField(
                value = lengthText,
                onValueChange = { lengthText = it },
                label = { Text("Rover length (m)") },
                supportingText = { Text("Never less than measured: it keeps its distance by this") },
                singleLine = true,
                keyboardOptions = decimal,
                modifier = Modifier.weight(1f),
                colors = appTextFieldColors(),
            )
        }
        Row(horizontalArrangement = Arrangement.spacedBy(Dimens.SpaceM)) {
            OutlinedTextField(
                value = trackText,
                onValueChange = { trackText = it },
                label = { Text("Track width (m)") },
                supportingText = { Text("Wheel centre to centre") },
                singleLine = true,
                keyboardOptions = decimal,
                modifier = Modifier.weight(1f),
                colors = appTextFieldColors(),
            )
            OutlinedTextField(
                value = pivotText,
                onValueChange = { pivotText = it.filter(Char::isDigit) },
                label = { Text("Pivot min PWM") },
                supportingText = { Text("45 – 255") },
                singleLine = true,
                keyboardOptions = KeyboardOptions(keyboardType = KeyboardType.Number),
                modifier = Modifier.weight(1f),
                colors = appTextFieldColors(),
            )
        }
        OutlinedTextField(
            value = driveText,
            onValueChange = { driveText = it.filter(Char::isDigit) },
            label = { Text("Autonomous min PWM") },
            supportingText = {
                Text("${NodeSettings.MIN_DRIVE_PWM} – ${NodeSettings.MAX_DRIVE_MIN_PWM}. 45 = off. Yellow BO motors need about 75: raise it until the wheels just start")
            },
            singleLine = true,
            keyboardOptions = KeyboardOptions(keyboardType = KeyboardType.Number),
            modifier = Modifier.fillMaxWidth(),
            colors = appTextFieldColors(),
        )
        Text("Track width and pivot PWM are sent to the ESP32 on connect and on save.", style = MaterialTheme.typography.bodySmall, color = TextMuted)
    }

    AppCard(title = "ARCore") {
        SwitchRow(
            title = "Take pictures through ARCore",
            description = "Google's position measuring runs beside the rover's own one, to compare the two. It steers nothing. Object detection and Follow me rest meanwhile.",
            checked = settings.arCore,
            onCheckedChange = { viewModel.setArCore(it) },
        )
        val line by viewModel.arCoreLine.collectAsStateWithLifecycle()
        Text(line, style = MaterialTheme.typography.bodySmall, color = TextMuted)
    }

    AppCard(title = "Learned while driving") {
        SwitchRow(
            title = "Correct small errors by itself",
            description = "After an autonomous drive the rover adjusts camera tilt, distances, the gyro and the power that starts the motors. Stopping distances never change.",
            checked = settings.selfCalibration,
            onCheckedChange = { viewModel.setSelfCalibration(it) },
        )
        val learned = settings.learned
        Text(
            if (learned.isEmpty) "Nothing learned yet"
            else "Camera tilt ${if (learned.tiltDeg > 0) "+" else ""}${fmt(learned.tiltDeg, 1)}° · distances ×${fmt(learned.distanceScale, 2)} · " +
                "motors start at ${if (learned.driveMinPwm > 0) learned.driveMinPwm else settings.driveMinPwm} PWM · " +
                "gyro ${fmt(learned.gyroScale * 100, 1)} % and ${fmt(learned.gyroDegPerS, 3)}°/s",
            style = MaterialTheme.typography.bodySmall,
            color = TextMuted,
        )
        SecondaryButton(text = "Forget learned values", onClick = { viewModel.forgetLearned() }, enabled = !learned.isEmpty)
        val places by viewModel.rememberedPlaces.collectAsStateWithLifecycle()
        Text(
            if (places == 0) "No places remembered. After a drive the rover keeps what stood around its start."
            else "Remembers what stood around $places start place${if (places == 1) "" else "s"}. Used only to plan a way around, never as proof that a way is free.",
            style = MaterialTheme.typography.bodySmall,
            color = TextMuted,
        )
        SecondaryButton(text = "Forget places", onClick = { viewModel.forgetPlaces() }, enabled = places > 0)
    }

    AppCard(title = "Performance profile") {
        SegmentedControl(
            options = PerformanceProfile.entries.map { it to it.label },
            selected = profile,
            onSelect = { profile = it },
        )
        Text("Detection runs at up to ${profile.maxPerceptionHz.toInt()} Hz.", style = MaterialTheme.typography.bodySmall, color = TextMuted)
    }

    PrimaryButton(
        text = if (heightOk) "Save rover settings" else "Enter a valid camera height",
        enabled = heightOk,
        modifier = Modifier.fillMaxWidth(),
        onClick = {
            heightValue?.let { h ->
                viewModel.saveRoverGeometry(
                    cameraHeightM = h,
                    cameraMountPitchDeg = pitchText.toFloatInput() ?: settings.cameraMountPitchDeg,
                    cameraAheadM = aheadText.toFloatInput() ?: settings.cameraAheadM,
                    hfovOverrideDeg = hfovText.toFloatInput() ?: settings.cameraHfovOverrideDeg,
                    vfovOverrideDeg = vfovText.toFloatInput() ?: settings.cameraVfovOverrideDeg,
                    roverWidthM = widthText.toFloatInput() ?: settings.roverSize.widthM,
                    roverLengthM = lengthText.toFloatInput() ?: settings.roverSize.lengthM,
                    trackWidthM = trackText.toFloatInput() ?: settings.trackWidthM,
                    pivotMinPwm = pivotText.trim().toIntOrNull() ?: settings.pivotMinPwm,
                    driveMinPwm = driveText.trim().toIntOrNull() ?: settings.driveMinPwm,
                    profile = profile,
                )
            }
        },
    )
}

/**
 * PC 3D simulator connection settings. Saved immediately on toggle / save so the
 * transport switches without touching the rest of the settings screen.
 */
@Composable
private fun SimulatorSection(
    viewModel: AndroPiViewModel,
    settings: NodeSettings,
    connected: Boolean,
) {
    var hostText by remember(settings.simulatorHost) { mutableStateOf(settings.simulatorHost) }
    val trimmedHost = hostText.trim()
    val hostValid = NodeSettings.isValidSimulatorHost(trimmedHost)
    val showHostError = hostText.isNotBlank() && !hostValid

    when {
        !settings.simulatorMode -> Banner(
            title = "Real rover active",
            text = "Simulator mode is off. The app talks to the real rover.",
            tone = Tone.NEUTRAL,
        )
        connected -> Banner(
            title = "Simulator connected",
            text = "Connected to the PC simulator at ${settings.simulatorHost}.",
            tone = Tone.OK,
        )
        else -> Banner(
            title = "Simulator not connected",
            text = "Keeps trying to reach ${settings.simulatorHost.ifBlank { "the PC address" }}. Make sure PC and phone are on the same Wi-Fi.",
            tone = Tone.WARN,
        )
    }

    AppCard(title = "Simulator mode") {
        SwitchRow(
            title = "Simulator mode",
            description = "Drives the 3D simulator on the PC. The real rover (USB and Wi-Fi) gets no commands while ON.",
            checked = settings.simulatorMode,
            onCheckedChange = { enable ->
                if (!enable || hostValid) {
                    viewModel.updateSetting { current ->
                        current.copy(
                            simulatorMode = enable,
                            simulatorHost = if (hostValid) trimmedHost else current.simulatorHost,
                        )
                    }
                }
            },
        )
        if (!settings.simulatorMode && !hostValid) {
            Text(
                "Enter a valid PC address below before turning simulator mode on.",
                style = MaterialTheme.typography.bodySmall,
                color = TextMuted,
            )
        }
    }

    AppCard(title = "Connection") {
        OutlinedTextField(
            value = hostText,
            onValueChange = { hostText = it },
            label = { Text("PC address") },
            placeholder = { Text("192.168.1.5") },
            isError = showHostError,
            supportingText = {
                Text(
                    if (showHostError) {
                        "Enter a valid IPv4 address (e.g. 192.168.1.5)"
                    } else {
                        "IPv4 address shown in the PC simulator terminal"
                    },
                )
            },
            singleLine = true,
            keyboardOptions = KeyboardOptions(keyboardType = KeyboardType.Uri),
            modifier = Modifier.fillMaxWidth(),
            colors = appTextFieldColors(),
        )
        PrimaryButton(
            text = "Save address",
            enabled = hostValid && trimmedHost != settings.simulatorHost,
            onClick = {
                viewModel.updateSetting { current ->
                    current.copy(simulatorHost = trimmedHost)
                }
            },
            modifier = Modifier.fillMaxWidth(),
        )
    }
}
