package io.github.invinciblexray.andropi.core

import io.github.invinciblexray.andropi.core.model.RoverSize
import android.app.ActivityManager
import android.content.Context
import androidx.datastore.core.DataStore
import androidx.datastore.preferences.core.Preferences
import androidx.datastore.preferences.core.booleanPreferencesKey
import androidx.datastore.preferences.core.edit
import androidx.datastore.preferences.core.floatPreferencesKey
import androidx.datastore.preferences.core.intPreferencesKey
import androidx.datastore.preferences.core.stringPreferencesKey
import androidx.datastore.preferences.preferencesDataStore
import io.github.invinciblexray.andropi.core.config.PerformanceProfile
import io.github.invinciblexray.andropi.core.model.CameraGeometry
import kotlinx.coroutines.flow.Flow
import kotlinx.coroutines.flow.map

private val Context.dataStore: DataStore<Preferences> by preferencesDataStore(name = "andropi_settings")

/** Camera streaming and analysis resolution presets. */
enum class CameraResolution(val label: String, val width: Int, val height: Int) {
  QVGA("320 × 240", 320, 240),
  NHD("640 × 360", 640, 360),
  VGA("640 × 480", 640, 480),
  HD720("1280 × 720", 1280, 720);

  companion object {
    fun fromName(name: String?): CameraResolution =
      entries.firstOrNull { it.name == name } ?: VGA
  }
}

/**
 * AndroPi configuration.
 */
data class NodeSettings(
  val backendHost: String = DEFAULT_HOST,
  val backendPort: Int = 8000,
  val vehicleId: String = "ROVER-01",
  val username: String = "operator",
  val password: String = "operator123",
  val authToken: String? = null,
  val authRole: String? = null,
  val telemetryHz: Float = 2.0f,
  val cameraFrameHz: Float = 15.0f,
  val cameraResolution: CameraResolution = CameraResolution.VGA,
  val cameraJpegQuality: Int = 70,
  val autoStart: Boolean = false,
  val preferHttpFallback: Boolean = false,
  val pitchOffsetDeg: Float = 0f,
  val rollOffsetDeg: Float = 0f,
  val phonePerceptionEnabled: Boolean = false,
  val radarPublishHz: Float = 2.0f,
  val detectorSensitivity: Float = 0.35f,
  val useCamera2: Boolean = false,
  val visionFps: Float = 10.0f,
  val maxFeatureCount: Int = 150,
  val selectedDetectorModel: io.github.invinciblexray.andropi.perception.model.DetectorModelId =
    io.github.invinciblexray.andropi.perception.model.DetectorModelId.YOLO26N,
  /**
   * Camera optical-centre height above the floor (metres). The phone sits low on the small
   * rover, so the default is 0.20 m — a placeholder until the operator measures it.
   */
  val cameraHeightM: Float = DEFAULT_CAMERA_HEIGHT_M,
  /** False until the operator saves a measured [cameraHeightM]; UI shows a warning while false. */
  val cameraHeightCalibrated: Boolean = false,
  /**
   * Static downward tilt of the camera mount in degrees (positive = looking down), measured
   * at the pose where "Calibrate level" was pressed. Ignored while the IMU level is
   * uncalibrated, because the raw IMU pitch then already measures the absolute tilt.
   */
  val cameraMountPitchDeg: Float = 0f,
  /** Lens ahead of the middle between the wheels (metres, negative = behind it). */
  val cameraAheadM: Float = CameraGeometry.DEFAULT_AHEAD_M,
  /** Horizontal FOV override in degrees; 0 = auto (Camera2 focal length / sensor size). */
  val cameraHfovOverrideDeg: Float = 0f,
  /** Vertical FOV override in degrees; 0 = auto (derived from HFOV and frame aspect). */
  val cameraVfovOverrideDeg: Float = 0f,
  /** Wheel track width (centre to centre, metres). 0.20 = current firmware `ROVER_TRACK_WIDTH_M`. */
  val trackWidthM: Float = DEFAULT_TRACK_WIDTH_M,
  /** Outline from above with wheels and phone (m). */
  val roverSize: RoverSize = RoverSize(),
  /** Minimum PWM the firmware uses for in-place pivots (ground needs more than the 45 deadband). */
  val pivotMinPwm: Int = DEFAULT_PIVOT_MIN_PWM,
  /** Duty from which the motors really start, used for autonomous driving only. 45 = off (firmware deadband). */
  val driveMinPwm: Int = MIN_DRIVE_PWM,
  /** The rover corrects small errors of its own measurements after each drive. */
  val selfCalibration: Boolean = true,
  /** The phone's pictures come through ARCore, whose position is compared with the rover's own. It steers nothing. */
  val arCore: Boolean = false,
  /** What it found so far on the real rover; what it learns in the simulator is never stored. */
  val learned: LearnedCorrections = LearnedCorrections.NONE,
  /** Lite / Balanced / Power. Currently only caps the on-device AI inference rate. */
  val performanceProfile: PerformanceProfile = PerformanceProfile.BALANCED,
  /** Drive the PC simulator instead of a real rover. Off by default, never enabled silently. */
  val simulatorMode: Boolean = false,
  /** IPv4 address of the PC that runs `simulator/`. */
  val simulatorHost: String = "",
  /** Remote control TCP server. Off by default; pairing key is kept separately in Keystore-encrypted storage. */
  val remoteControlEnabled: Boolean = false,
  val remoteLinkLossPolicy: io.github.invinciblexray.andropi.link.LinkLossPolicy =
    io.github.invinciblexray.andropi.link.LinkLossPolicy.STOP,
) {
  val httpBaseUrl: String get() = "http://$backendHost:$backendPort"

  val wsIngestUrl: String get() = "ws://$backendHost:$backendPort/ws/ingest/$vehicleId"

  val telemetryIntervalMs: Long get() = (1000f / telemetryHz.coerceIn(0.2f, 10f)).toLong()

  val cameraIntervalMs: Long get() = (1000f / cameraFrameHz.coerceIn(1f, 25f)).toLong()

  val hasCredentials: Boolean get() = username.isNotBlank() && password.isNotBlank()

  val isAuthenticated: Boolean get() = !authToken.isNullOrBlank()

  val isHostConfigured: Boolean get() = backendHost.isNotBlank()

  fun toRadarConfig(): RadarConfig =
    RadarConfig(
      backendUrl = httpBaseUrl,
      vehicleId = vehicleId,
      operatorUsername = username,
      operatorPassword = password,
      uplinkRateHz = radarPublishHz,
      detectionThreshold = detectorSensitivity,
    )

  /**
   * Resolves the physical camera geometry used by distance estimation and the geometric
   * vision pipeline.
   *
   * FOV priority: explicit override (> 0) → [autoHfovDeg] from Camera2 characteristics →
   * legacy fallback 68° / 52°. When HFOV is known (override or auto) and VFOV is not
   * overridden, VFOV is derived from the analysed frame aspect ratio (square pixels,
   * full-width crop assumed).
   *
   * @param autoHfovDeg HFOV of the main back camera from `HardwareCapabilityManager`, or null.
   */
  fun cameraGeometry(autoHfovDeg: Float? = null): CameraGeometry {
    val hfovFromOverride = cameraHfovOverrideDeg.takeIf { it in MIN_FOV_OVERRIDE_DEG..MAX_FOV_OVERRIDE_DEG }
    val hfovFromAuto = autoHfovDeg?.takeIf { it.isFinite() && it in MIN_AUTO_HFOV_DEG..MAX_AUTO_HFOV_DEG }
    val hfov = hfovFromOverride ?: hfovFromAuto ?: FALLBACK_HFOV_DEG
    val vfovOverride = cameraVfovOverrideDeg.takeIf { it in MIN_FOV_OVERRIDE_DEG..MAX_FOV_OVERRIDE_DEG }
    val vfov = when {
      vfovOverride != null -> vfovOverride
      hfovFromOverride != null || hfovFromAuto != null -> deriveVfovDeg(hfov, cameraResolution.width, cameraResolution.height)
      else -> FALLBACK_VFOV_DEG
    }
    return CameraGeometry(
      heightM = sanitizeCameraHeightM(cameraHeightM),
      mountPitchDeg = sanitizeMountPitchDeg(cameraMountPitchDeg),
      hfovDeg = hfov,
      vfovDeg = vfov,
      isCalibrated = cameraHeightCalibrated,
      aheadM = sanitizeCameraAheadM(cameraAheadM),
    )
  }

  companion object {
    const val DEFAULT_HOST = "10.144.146.199"

    const val DEFAULT_CAMERA_HEIGHT_M = 0.20f
    const val DEFAULT_TRACK_WIDTH_M = 0.20f
    const val DEFAULT_PIVOT_MIN_PWM = 100

    const val MIN_CAMERA_HEIGHT_M = 0.03f
    const val MAX_CAMERA_HEIGHT_M = 2.0f
    const val MAX_MOUNT_PITCH_DEG = 60f
    const val MIN_CAMERA_AHEAD_M = -0.20f
    const val MAX_CAMERA_AHEAD_M = 0.40f
    const val MIN_TRACK_WIDTH_M = 0.08f // = firmware CONFIG clamp
    const val MAX_TRACK_WIDTH_M = 0.60f // = firmware CONFIG clamp
    const val MIN_PIVOT_PWM = 45 // firmware deadband / CONFIG clamp
    const val MAX_PIVOT_PWM = 255
    const val MIN_DRIVE_PWM = 45
    /** More would make slow driving fast on motors that do not need it. */
    const val MAX_DRIVE_MIN_PWM = 110

    /** Legacy hardcoded values, used only when nothing better is known. */
    const val FALLBACK_HFOV_DEG = 68f
    const val FALLBACK_VFOV_DEG = 52f
    const val MIN_FOV_OVERRIDE_DEG = 15f
    const val MAX_FOV_OVERRIDE_DEG = 150f
    private const val MIN_AUTO_HFOV_DEG = 40f
    private const val MAX_AUTO_HFOV_DEG = 120f

    fun sanitizeCameraHeightM(v: Float): Float =
      if (v.isFinite()) v.coerceIn(MIN_CAMERA_HEIGHT_M, MAX_CAMERA_HEIGHT_M) else DEFAULT_CAMERA_HEIGHT_M

    fun sanitizeMountPitchDeg(v: Float): Float =
      if (v.isFinite()) v.coerceIn(-MAX_MOUNT_PITCH_DEG, MAX_MOUNT_PITCH_DEG) else 0f

    fun sanitizeCameraAheadM(v: Float): Float =
      if (v.isFinite()) v.coerceIn(MIN_CAMERA_AHEAD_M, MAX_CAMERA_AHEAD_M) else CameraGeometry.DEFAULT_AHEAD_M

    fun sanitizeTrackWidthM(v: Float): Float =
      if (v.isFinite()) v.coerceIn(MIN_TRACK_WIDTH_M, MAX_TRACK_WIDTH_M) else DEFAULT_TRACK_WIDTH_M

    private val IPV4 = Regex("""(25[0-5]|2[0-4]\d|1?\d?\d)(\.(25[0-5]|2[0-4]\d|1?\d?\d)){3}""")

    /** A plain IPv4 address, as printed by the simulator. */
    fun isValidSimulatorHost(host: String): Boolean = IPV4.matches(host.trim())

    fun sanitizePivotMinPwm(v: Int): Int = v.coerceIn(MIN_PIVOT_PWM, MAX_PIVOT_PWM)

    fun sanitizeDriveMinPwm(v: Int): Int = v.coerceIn(MIN_DRIVE_PWM, MAX_DRIVE_MIN_PWM)

    /** FOV override: 0 (auto) or a value inside [MIN_FOV_OVERRIDE_DEG, MAX_FOV_OVERRIDE_DEG]. */
    fun sanitizeFovOverrideDeg(v: Float): Float =
      if (v.isFinite() && v in MIN_FOV_OVERRIDE_DEG..MAX_FOV_OVERRIDE_DEG) v else 0f

    /** VFOV of a frame of [width] × [height] cut from a lens with horizontal FOV [hfovDeg]. */
    fun deriveVfovDeg(hfovDeg: Float, width: Int, height: Int): Float {
      if (width <= 0 || height <= 0) return FALLBACK_VFOV_DEG
      val halfH = Math.toRadians(hfovDeg / 2.0)
      val halfV = kotlin.math.atan(kotlin.math.tan(halfH) * height.toDouble() / width.toDouble())
      return Math.toDegrees(2.0 * halfV).toFloat()
    }
  }
}

/**
 * Radar subsystem configuration.
 */
data class RadarConfig(
    val backendUrl: String = DEFAULT_BACKEND_URL,
    val vehicleId: String = "ROVER-01",
    val nodeId: String = DEFAULT_NODE_ID,
    val operatorUsername: String = "operator",
    val operatorPassword: String = "operator123",
    val uplinkRateHz: Float = 2.0f,
    val detectionThreshold: Float = 0.35f,
) {
    val hasCredentials: Boolean
        get() = operatorUsername.isNotBlank() && operatorPassword.isNotBlank()

    val isBackendConfigured: Boolean
        get() = backendUrl.isNotBlank()

    companion object {
        const val DEFAULT_BACKEND_URL = "http://10.144.146.199:8000"
        const val DEFAULT_NODE_ID = "ANDROPI_NODE"
    }
}

/**
 * Persisted settings backed by Preferences DataStore.
 */
class SettingsStore(private val context: Context) {

  private val defaultPhonePerception: Boolean by lazy {
    val actManager = context.getSystemService(Context.ACTIVITY_SERVICE) as? ActivityManager
    val memInfo = ActivityManager.MemoryInfo()
    actManager?.getMemoryInfo(memInfo)
    val totalRamGb = memInfo.totalMem / (1024.0 * 1024.0 * 1024.0)
    totalRamGb >= 3.5 // true for Mi 11X (8GB) and S24 Ultra (12GB), false for Redmi 6A (2GB)
  }

  val settings: Flow<NodeSettings> =
    context.dataStore.data.map { p -> read(p) }

  /** Single source of truth for decoding persisted preferences (used by [settings] and [update]). */
  private fun read(p: Preferences): NodeSettings =
    NodeSettings(
      backendHost = p[KEY_HOST] ?: NodeSettings.DEFAULT_HOST,
      backendPort = p[KEY_PORT] ?: 8000,
      vehicleId = p[KEY_VEHICLE] ?: "ROVER-01",
      username = p[KEY_USER] ?: "operator",
      password = p[KEY_PASS] ?: "operator123",
      authToken = p[KEY_AUTH_TOKEN],
      authRole = p[KEY_AUTH_ROLE],
      telemetryHz = p[KEY_TELEMETRY_HZ] ?: 2.0f,
      cameraFrameHz = p[KEY_CAMERA_HZ] ?: 15.0f,
      cameraResolution = CameraResolution.fromName(p[KEY_CAMERA_RES]),
      cameraJpegQuality = (p[KEY_CAMERA_QUALITY] ?: 70).coerceIn(30, 95),
      autoStart = p[KEY_AUTOSTART] ?: false,
      preferHttpFallback = p[KEY_PREFER_HTTP] ?: false,
      pitchOffsetDeg = p[KEY_PITCH_OFFSET] ?: 0f,
      rollOffsetDeg = p[KEY_ROLL_OFFSET] ?: 0f,
      phonePerceptionEnabled = p[KEY_PHONE_PERCEPTION] ?: defaultPhonePerception,
      radarPublishHz = p[KEY_RADAR_PUBLISH_HZ] ?: 2.0f,
      detectorSensitivity = p[KEY_SENSITIVITY] ?: 0.35f,
      useCamera2 = p[KEY_USE_CAMERA2] ?: false,
      visionFps = p[KEY_VISION_FPS] ?: 10.0f,
      maxFeatureCount = p[KEY_MAX_FEATURES] ?: 150,
      selectedDetectorModel = io.github.invinciblexray.andropi.perception.model.DetectorModelId.fromId(p[KEY_SELECTED_MODEL]),
      cameraHeightM = NodeSettings.sanitizeCameraHeightM(p[KEY_CAMERA_HEIGHT_M] ?: NodeSettings.DEFAULT_CAMERA_HEIGHT_M),
      cameraHeightCalibrated = p[KEY_CAMERA_HEIGHT_CALIBRATED] ?: false,
      cameraMountPitchDeg = NodeSettings.sanitizeMountPitchDeg(p[KEY_CAMERA_MOUNT_PITCH] ?: 0f),
      cameraAheadM = NodeSettings.sanitizeCameraAheadM(p[KEY_CAMERA_AHEAD_M] ?: CameraGeometry.DEFAULT_AHEAD_M),
      cameraHfovOverrideDeg = NodeSettings.sanitizeFovOverrideDeg(p[KEY_CAMERA_HFOV_OVERRIDE] ?: 0f),
      cameraVfovOverrideDeg = NodeSettings.sanitizeFovOverrideDeg(p[KEY_CAMERA_VFOV_OVERRIDE] ?: 0f),
      roverSize = RoverSize(
        RoverSize.sanitize(p[KEY_ROVER_WIDTH_M] ?: RoverSize.DEFAULT_WIDTH_M, RoverSize.DEFAULT_WIDTH_M),
        RoverSize.sanitize(p[KEY_ROVER_LENGTH_M] ?: RoverSize.DEFAULT_LENGTH_M, RoverSize.DEFAULT_LENGTH_M),
      ),
      trackWidthM = NodeSettings.sanitizeTrackWidthM(p[KEY_TRACK_WIDTH_M] ?: NodeSettings.DEFAULT_TRACK_WIDTH_M),
      pivotMinPwm = NodeSettings.sanitizePivotMinPwm(p[KEY_PIVOT_MIN_PWM] ?: NodeSettings.DEFAULT_PIVOT_MIN_PWM),
      driveMinPwm = NodeSettings.sanitizeDriveMinPwm(p[KEY_DRIVE_MIN_PWM] ?: NodeSettings.MIN_DRIVE_PWM),
      selfCalibration = p[KEY_SELF_CALIBRATION] ?: true,
      arCore = p[KEY_ARCORE] ?: false,
      learned = LearnedCorrections(p[KEY_LEARNED_TILT] ?: 0f, p[KEY_LEARNED_SCALE] ?: 1f, p[KEY_LEARNED_PWM] ?: 0, p[KEY_LEARNED_GYRO_SCALE] ?: 0f, p[KEY_LEARNED_GYRO_DRIFT] ?: 0f).bounded(),
      performanceProfile = PerformanceProfile.fromName(p[KEY_PERFORMANCE_PROFILE]),
      simulatorMode = p[KEY_SIMULATOR_MODE] ?: false,
      simulatorHost = p[KEY_SIMULATOR_HOST] ?: "",
      remoteControlEnabled = p[KEY_REMOTE_ENABLED] ?: false,
      remoteLinkLossPolicy = io.github.invinciblexray.andropi.link.LinkLossPolicy.entries
        .firstOrNull { it.name == p[KEY_REMOTE_LINK_LOSS] }
        ?: io.github.invinciblexray.andropi.link.LinkLossPolicy.STOP,
    )

  suspend fun update(transform: (NodeSettings) -> NodeSettings) {
    context.dataStore.edit { p ->
      val current = read(p)
      val next = transform(current)
      p[KEY_HOST] = next.backendHost.trim()
      p[KEY_PORT] = next.backendPort
      p[KEY_VEHICLE] = next.vehicleId.trim()
      p[KEY_USER] = next.username.trim()
      p[KEY_PASS] = next.password
      if (next.authToken != null) {
        p[KEY_AUTH_TOKEN] = next.authToken
      } else {
        p.remove(KEY_AUTH_TOKEN)
      }
      if (next.authRole != null) {
        p[KEY_AUTH_ROLE] = next.authRole
      } else {
        p.remove(KEY_AUTH_ROLE)
      }
      p[KEY_TELEMETRY_HZ] = next.telemetryHz
      p[KEY_CAMERA_HZ] = next.cameraFrameHz
      p[KEY_CAMERA_RES] = next.cameraResolution.name
      p[KEY_CAMERA_QUALITY] = next.cameraJpegQuality
      p[KEY_AUTOSTART] = next.autoStart
      p[KEY_PREFER_HTTP] = next.preferHttpFallback
      p[KEY_PITCH_OFFSET] = next.pitchOffsetDeg
      p[KEY_ROLL_OFFSET] = next.rollOffsetDeg
      p[KEY_PHONE_PERCEPTION] = next.phonePerceptionEnabled
      p[KEY_RADAR_PUBLISH_HZ] = next.radarPublishHz
      p[KEY_SENSITIVITY] = next.detectorSensitivity
      p[KEY_USE_CAMERA2] = next.useCamera2
      p[KEY_VISION_FPS] = next.visionFps
      p[KEY_MAX_FEATURES] = next.maxFeatureCount
      p[KEY_SELECTED_MODEL] = next.selectedDetectorModel.id
      p[KEY_CAMERA_HEIGHT_M] = NodeSettings.sanitizeCameraHeightM(next.cameraHeightM)
      p[KEY_CAMERA_HEIGHT_CALIBRATED] = next.cameraHeightCalibrated
      p[KEY_CAMERA_MOUNT_PITCH] = NodeSettings.sanitizeMountPitchDeg(next.cameraMountPitchDeg)
      p[KEY_CAMERA_AHEAD_M] = NodeSettings.sanitizeCameraAheadM(next.cameraAheadM)
      p[KEY_CAMERA_HFOV_OVERRIDE] = NodeSettings.sanitizeFovOverrideDeg(next.cameraHfovOverrideDeg)
      p[KEY_CAMERA_VFOV_OVERRIDE] = NodeSettings.sanitizeFovOverrideDeg(next.cameraVfovOverrideDeg)
      p[KEY_ROVER_WIDTH_M] = RoverSize.sanitize(next.roverSize.widthM, RoverSize.DEFAULT_WIDTH_M)
      p[KEY_ROVER_LENGTH_M] = RoverSize.sanitize(next.roverSize.lengthM, RoverSize.DEFAULT_LENGTH_M)
      p[KEY_TRACK_WIDTH_M] = NodeSettings.sanitizeTrackWidthM(next.trackWidthM)
      p[KEY_PIVOT_MIN_PWM] = NodeSettings.sanitizePivotMinPwm(next.pivotMinPwm)
      p[KEY_DRIVE_MIN_PWM] = NodeSettings.sanitizeDriveMinPwm(next.driveMinPwm)
      p[KEY_SELF_CALIBRATION] = next.selfCalibration
      p[KEY_ARCORE] = next.arCore
      val learned = next.learned.bounded()
      p[KEY_LEARNED_TILT] = learned.tiltDeg
      p[KEY_LEARNED_SCALE] = learned.distanceScale
      p[KEY_LEARNED_PWM] = learned.driveMinPwm
      p[KEY_LEARNED_GYRO_SCALE] = learned.gyroScale
      p[KEY_LEARNED_GYRO_DRIFT] = learned.gyroDegPerS
      p[KEY_PERFORMANCE_PROFILE] = next.performanceProfile.name
      p[KEY_SIMULATOR_MODE] = next.simulatorMode
      p[KEY_SIMULATOR_HOST] = next.simulatorHost.trim()
      p[KEY_REMOTE_ENABLED] = next.remoteControlEnabled
      p[KEY_REMOTE_LINK_LOSS] = next.remoteLinkLossPolicy.name
    }
  }

  private companion object {
    val KEY_HOST = stringPreferencesKey("backend_host")
    val KEY_PORT = intPreferencesKey("backend_port")
    val KEY_VEHICLE = stringPreferencesKey("vehicle_id")
    val KEY_USER = stringPreferencesKey("username")
    val KEY_PASS = stringPreferencesKey("password")
    val KEY_AUTH_TOKEN = stringPreferencesKey("auth_token")
    val KEY_AUTH_ROLE = stringPreferencesKey("auth_role")
    val KEY_TELEMETRY_HZ = floatPreferencesKey("telemetry_hz")
    val KEY_CAMERA_HZ = floatPreferencesKey("camera_hz")
    val KEY_CAMERA_RES = stringPreferencesKey("camera_resolution")
    val KEY_CAMERA_QUALITY = intPreferencesKey("camera_jpeg_quality")
    val KEY_AUTOSTART = booleanPreferencesKey("auto_start")
    val KEY_PREFER_HTTP = booleanPreferencesKey("prefer_http_fallback")
    val KEY_PITCH_OFFSET = floatPreferencesKey("pitch_offset_deg")
    val KEY_ROLL_OFFSET = floatPreferencesKey("roll_offset_deg")
    val KEY_PHONE_PERCEPTION = booleanPreferencesKey("phone_perception_enabled")
    val KEY_RADAR_PUBLISH_HZ = floatPreferencesKey("radar_publish_hz")
    val KEY_SENSITIVITY = floatPreferencesKey("detector_sensitivity")
    val KEY_USE_CAMERA2 = booleanPreferencesKey("use_camera2")
    val KEY_VISION_FPS = floatPreferencesKey("vision_fps")
    val KEY_MAX_FEATURES = intPreferencesKey("max_features")
    val KEY_SELECTED_MODEL = stringPreferencesKey("selected_detector_model")
    val KEY_CAMERA_HEIGHT_M = floatPreferencesKey("camera_height_m")
    val KEY_CAMERA_HEIGHT_CALIBRATED = booleanPreferencesKey("camera_height_calibrated")
    val KEY_CAMERA_MOUNT_PITCH = floatPreferencesKey("camera_mount_pitch_deg")
    val KEY_CAMERA_AHEAD_M = floatPreferencesKey("camera_ahead_m")
    val KEY_CAMERA_HFOV_OVERRIDE = floatPreferencesKey("camera_hfov_override_deg")
    val KEY_CAMERA_VFOV_OVERRIDE = floatPreferencesKey("camera_vfov_override_deg")
    val KEY_TRACK_WIDTH_M = floatPreferencesKey("track_width_m")
    val KEY_PIVOT_MIN_PWM = intPreferencesKey("pivot_min_pwm")
    val KEY_DRIVE_MIN_PWM = intPreferencesKey("drive_min_pwm")
    val KEY_SELF_CALIBRATION = booleanPreferencesKey("self_calibration")
    val KEY_ARCORE = booleanPreferencesKey("arcore")
    val KEY_ROVER_WIDTH_M = floatPreferencesKey("rover_width_m")
    val KEY_ROVER_LENGTH_M = floatPreferencesKey("rover_length_m")
    val KEY_LEARNED_TILT = floatPreferencesKey("learned_tilt_deg")
    val KEY_LEARNED_SCALE = floatPreferencesKey("learned_distance_scale")
    val KEY_LEARNED_PWM = intPreferencesKey("learned_drive_min_pwm")
    val KEY_LEARNED_GYRO_SCALE = floatPreferencesKey("learned_gyro_scale")
    val KEY_LEARNED_GYRO_DRIFT = floatPreferencesKey("learned_gyro_deg_per_s")
    val KEY_PERFORMANCE_PROFILE = stringPreferencesKey("performance_profile")
    val KEY_SIMULATOR_MODE = booleanPreferencesKey("simulator_mode")
    val KEY_SIMULATOR_HOST = stringPreferencesKey("simulator_host")
    val KEY_REMOTE_ENABLED = booleanPreferencesKey("remote_control_enabled")
    val KEY_REMOTE_LINK_LOSS = stringPreferencesKey("remote_link_loss_policy")
  }
}

