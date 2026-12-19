package io.github.invinciblexray.andropi.bridge

import kotlinx.serialization.json.Json
import kotlinx.serialization.json.JsonObject
import kotlinx.serialization.json.JsonPrimitive
import kotlinx.serialization.json.buildJsonObject
import kotlinx.serialization.json.floatOrNull
import kotlinx.serialization.json.jsonPrimitive

/**
 * One decoded telemetry line from the ESP32.
 */
data class BridgeTelemetry(
  val ultrasonicFront: Float? = null,
  val ultrasonicLeft: Float? = null,
  val ultrasonicRight: Float? = null,
  val irLeft: Int? = null,
  val irCenter: Int? = null,
  val irRight: Int? = null,
  val imuAxG: Float? = null,
  val imuAyG: Float? = null,
  val imuAzG: Float? = null,
  val imuPitchDeg: Float? = null,
  val imuRollDeg: Float? = null,
  val estop: Boolean? = null,
  val uptimeMs: Long? = null,
  val timestamp: Long = 0L,
  // Optional motor diagnostics (firmware protocol 1.1+). Older firmware omits them -> null.
  /** Sequence number of the last DRIVE/legacy motion frame the firmware applied. */
  val lastAppliedSeq: Long? = null,
  /** Signed PWM currently applied to the left wheel (-255..255, negative = reverse). */
  val pwmLeft: Int? = null,
  /** Signed PWM currently applied to the right wheel (-255..255, negative = reverse). */
  val pwmRight: Int? = null,
  /**
   * Firmware software E-stop latch (set by EMERGENCY_STOP, cleared only by CLEAR_ESTOP).
   * Deliberately separate from [estop] (physical E-stop bit) so the app's SafetyController
   * does not escalate on it and dead-lock the CLEAR_ESTOP recovery handshake.
   */
  val estopLatched: Boolean? = null,
  // Optional sensor-hub fields (firmware protocol 1.2+). Present ONLY when the sensor is ON +
  // ONLINE with a fresh reading; an absent / disabled sensor never sends a value.
  /** Front ToF range (m). */
  val tofFront: Float? = null,
  /** Raw accumulated quadrature ticks, left / right wheel. */
  val encLeftTicks: Long? = null,
  val encRightTicks: Long? = null,
  /** True once the firmware has verified that encoder ticks follow the motors. */
  val encVerified: Boolean? = null,
  /** True only for the PC simulator (`"sim":true` in every line). Real firmware never sends it. */
  val simulated: Boolean = false,
) {
  val minObstacleM: Float?
    get() = listOfNotNull(ultrasonicFront, ultrasonicLeft, ultrasonicRight, tofFront).minOrNull()

  val hasRanges: Boolean
    get() = ultrasonicFront != null || ultrasonicLeft != null || ultrasonicRight != null || tofFront != null

  val hasIr: Boolean get() = irLeft != null || irCenter != null || irRight != null

  val hasImu: Boolean get() = imuPitchDeg != null && imuRollDeg != null
}

/**
 * Single mapping BridgeTelemetry -> domain [io.github.invinciblexray.andropi.core.model.Esp32SensorState]
 * (USB, Wi-Fi and the controller fallback all use this, so a new firmware field is mapped once).
 */
fun BridgeTelemetry.toSensorState(timestampMs: Long = timestamp): io.github.invinciblexray.andropi.core.model.Esp32SensorState =
  io.github.invinciblexray.andropi.core.model.Esp32SensorState(
    ultrasonicFrontM = ultrasonicFront,
    ultrasonicLeftM = ultrasonicLeft,
    ultrasonicRightM = ultrasonicRight,
    tofFrontM = tofFront,
    irLeft = irLeft,
    irCenter = irCenter,
    irRight = irRight,
    wheelTicksLeft = encLeftTicks,
    wheelTicksRight = encRightTicks,
    chassisImuPitchDeg = imuPitchDeg,
    chassisImuRollDeg = imuRollDeg,
    hardwareEStop = estop ?: false,
    firmwareEstopLatched = estopLatched ?: false,
    uptimeMs = uptimeMs,
    timestampMs = timestampMs,
  )

/** One sensor slot reported by the firmware CAPS line (protocol 1.2). */
data class RoverSensorCap(
  val id: String,
  /** ULTRASONIC, TOF, WHEEL_ENCODER, IMU, ... */
  val kind: String,
  /** ONLINE, ABSENT, UNVERIFIED, FAULT, NO_DRIVER. */
  val status: String,
  /** Operator ON/OFF as stored in the firmware (NVS). */
  val enabled: Boolean,
)

/** Firmware capability report (protocol 1.2 CAPS line). */
data class RoverCapabilities(
  val firmwareVersion: String?,
  val protocolVersion: String?,
  val reflexStopM: Float?,
  val sensors: List<RoverSensorCap>,
)

data class BridgeReject(val line: String, val reason: String)

sealed interface BridgeParse {
  data class Ok(val telemetry: BridgeTelemetry) : BridgeParse
  data class Notice(val text: String) : BridgeParse
  data class Rejected(val reason: String) : BridgeParse
}

/**
 * Newline-delimited JSON codec for the phone <-> ESP32 serial link.
 */
object BridgeCodec {

  private val json = Json {
    ignoreUnknownKeys = true
    isLenient = true
  }

  const val MIN_RANGE_M = 0.02f
  const val MAX_RANGE_M = 4.5f
  private const val MAX_ACCEL_G = 16f

  fun parse(line: String, now: Long): BridgeParse {
    val trimmed = line.trim()
    if (trimmed.isEmpty()) return BridgeParse.Rejected("empty line")
    if (!trimmed.startsWith("{")) return BridgeParse.Notice(trimmed)

    val obj =
      try {
        json.parseToJsonElement(trimmed) as? JsonObject
          ?: return BridgeParse.Rejected("not a JSON object")
      } catch (e: Exception) {
        return BridgeParse.Rejected("malformed JSON: ${e.message?.take(60) ?: "parse error"}")
      }

    if (obj.containsKey("type") && !obj.containsKey("ultrasonic_front")) {
      return BridgeParse.Notice(trimmed)
    }

    val t =
      BridgeTelemetry(
        ultrasonicFront = obj.range("ultrasonic_front"),
        ultrasonicLeft = obj.range("ultrasonic_left"),
        ultrasonicRight = obj.range("ultrasonic_right"),
        irLeft = obj.digital("ir_left"),
        irCenter = obj.digital("ir_center"),
        irRight = obj.digital("ir_right"),
        imuAxG = obj.accel("imu_ax"),
        imuAyG = obj.accel("imu_ay"),
        imuAzG = obj.accel("imu_az"),
        imuPitchDeg = obj.angle("imu_pitch"),
        imuRollDeg = obj.angle("imu_roll"),
        estop = obj.bool("estop") ?: obj.bool("emergency_stop"),
        uptimeMs = obj.long("uptime_ms"),
        timestamp = now,
        lastAppliedSeq = obj.long("seq"),
        pwmLeft = obj.pwm("pwm_l"),
        pwmRight = obj.pwm("pwm_r"),
        estopLatched = obj.bool("estop_latched"),
        tofFront = obj.range("tof_front"),
        encLeftTicks = obj.long("enc_l"),
        encRightTicks = obj.long("enc_r"),
        encVerified = obj.bool("enc_ok"),
        simulated = obj.bool("sim") ?: false,
      )

    // Firmware 1.2 sends only the fields of sensors that are ON + ONLINE, so a rover with no
    // optional sensors sends a heartbeat-only line (uptime_ms, estop, pwm...). That line is still
    // valid telemetry: it proves the link and the firmware are alive.
    if (!t.hasRanges && !t.hasIr && !t.hasImu && t.uptimeMs == null &&
      t.encLeftTicks == null && t.estop == null
    ) {
      return BridgeParse.Rejected("no usable sensor fields")
    }
    return BridgeParse.Ok(t)
  }

  /**
   * Parses a firmware CAPS line (protocol 1.2), e.g.
   * `{"type":"CAPS","fw":"1.2.0","proto":"1.2","reflex_stop_m":0.15,"sensors":[{"id":"us_front",
   * "kind":"ULTRASONIC","status":"ONLINE","enabled":true}, ...]}`.
   * Returns null for any other line.
   */
  fun parseCaps(line: String): RoverCapabilities? {
    val trimmed = line.trim()
    if (!trimmed.startsWith("{") || !trimmed.contains("\"CAPS\"")) return null
    val obj = try {
      json.parseToJsonElement(trimmed) as? JsonObject ?: return null
    } catch (e: Exception) {
      return null
    }
    val type = (obj["type"] as? JsonPrimitive)?.content ?: return null
    if (!type.equals("CAPS", ignoreCase = true)) return null
    val sensors = (obj["sensors"] as? kotlinx.serialization.json.JsonArray).orEmpty().mapNotNull { el ->
      val o = el as? JsonObject ?: return@mapNotNull null
      val id = (o["id"] as? JsonPrimitive)?.content?.takeIf { it.isNotBlank() } ?: return@mapNotNull null
      RoverSensorCap(
        id = id,
        kind = (o["kind"] as? JsonPrimitive)?.content ?: "UNKNOWN",
        status = (o["status"] as? JsonPrimitive)?.content?.uppercase() ?: "ABSENT",
        enabled = o.bool("enabled") ?: false,
      )
    }
    return RoverCapabilities(
      firmwareVersion = (obj["fw"] as? JsonPrimitive)?.content,
      protocolVersion = (obj["proto"] as? JsonPrimitive)?.content,
      reflexStopM = obj.num("reflex_stop_m"),
      sensors = sensors,
    )
  }

  /** `{"command":"GET_CAPS","type":"GET_CAPS"}`: asks the firmware to (re)send its CAPS line. */
  fun encodeGetCaps(): String = "{\"command\":\"GET_CAPS\",\"type\":\"GET_CAPS\"}"

  /** `{"command":"SENSOR_ENABLE","type":"SENSOR_ENABLE","id":"us_front","on":true}`. */
  fun encodeSensorEnable(sensorId: String, on: Boolean): String {
    val obj = buildJsonObject {
      put("command", JsonPrimitive("SENSOR_ENABLE"))
      put("type", JsonPrimitive("SENSOR_ENABLE"))
      put("id", JsonPrimitive(sensorId))
      put("on", JsonPrimitive(on))
    }
    return obj.toString()
  }

  fun encodeCommand(
    type: String,
    value: Float?,
    seq: Long? = null,
    timestampMs: Long? = null,
  ): String {
    val obj = buildJsonObject {
      put("command", JsonPrimitive(type))
      put("type", JsonPrimitive(type))
      put("value", JsonPrimitive(value ?: 0f))
      if (seq != null) put("seq", JsonPrimitive(seq))
      if (timestampMs != null) put("timestamp_ms", JsonPrimitive(timestampMs))
    }
    return obj.toString()
  }

  /** Default DRIVE time-to-live; the firmware stops if no fresh DRIVE arrives within it. */
  const val DEFAULT_DRIVE_TTL_MS = 500
  const val MIN_DRIVE_TTL_MS = 100
  const val MAX_DRIVE_TTL_MS = 1000

  /**
   * Encodes the continuous differential-drive command (firmware protocol 1.1):
   *
   * `{"command":"DRIVE","type":"DRIVE","v":0.2510,"w":-0.4000,"ttl_ms":500,"seq":7,"timestamp_ms":...}`
   *
   * - `v` linear m/s, `w` angular rad/s (+ = CCW / left). The firmware does the wheel split
   *   with its own (CONFIG-able) track width, so (v, w) is never quantised to discrete moves.
   * - Numbers are written in plain fixed-point (4 decimals), never scientific notation:
   *   Kotlin prints e.g. 5.0E-4 for tiny floats and a naive embedded parser would read "5.0".
   * - "command" and "type" are both present, matching [encodeCommand], so the firmware's
   *   existing command-name lookup ("command" first) works unchanged.
   */
  fun encodeDrive(
    linearMps: Float,
    angularRadS: Float,
    ttlMs: Int = DEFAULT_DRIVE_TTL_MS,
    seq: Long? = null,
    timestampMs: Long? = null,
  ): String {
    val ttl = ttlMs.coerceIn(MIN_DRIVE_TTL_MS, MAX_DRIVE_TTL_MS)
    val sb = StringBuilder(128)
    sb.append("{\"command\":\"DRIVE\",\"type\":\"DRIVE\"")
    sb.append(",\"v\":").append(fixed(linearMps))
    sb.append(",\"w\":").append(fixed(angularRadS))
    sb.append(",\"ttl_ms\":").append(ttl)
    if (seq != null) sb.append(",\"seq\":").append(seq)
    if (timestampMs != null) sb.append(",\"timestamp_ms\":").append(timestampMs)
    sb.append('}')
    return sb.toString()
  }

  /**
   * Encodes the runtime geometry/drive configuration (firmware protocol 1.1):
   *
   * `{"command":"CONFIG","type":"CONFIG","track_width":0.2000,"pivot_min_pwm":100,"seq":..,"timestamp_ms":..}`
   *
   * The firmware clamps track_width to 0.08..0.60 m and pivot_min_pwm to 45..255 and keeps the
   * values in RAM (lost on reboot -> app re-sends after every connect).
   */
  fun encodeConfig(
    trackWidthM: Float,
    pivotMinPwm: Int,
    seq: Long? = null,
    timestampMs: Long? = null,
  ): String {
    val sb = StringBuilder(128)
    sb.append("{\"command\":\"CONFIG\",\"type\":\"CONFIG\"")
    sb.append(",\"track_width\":").append(fixed(trackWidthM))
    sb.append(",\"pivot_min_pwm\":").append(pivotMinPwm)
    if (seq != null) sb.append(",\"seq\":").append(seq)
    if (timestampMs != null) sb.append(",\"timestamp_ms\":").append(timestampMs)
    sb.append('}')
    return sb.toString()
  }

  /** Plain fixed-point with 4 decimals, no exponent, no "-0.0000". Caller must reject NaN/Inf. */
  private fun fixed(value: Float): String {
    val rounded = Math.round(value.toDouble() * 10_000.0) / 10_000.0
    val clean = if (rounded == 0.0) 0.0 else rounded
    return String.format(java.util.Locale.US, "%.4f", clean)
  }

  private fun JsonObject.num(key: String): Float? {
    val p = this[key] as? JsonPrimitive ?: return null
    if (p.isString && p.content.equals("null", ignoreCase = true)) return null
    val v = p.floatOrNull ?: return null
    return if (v.isNaN() || v.isInfinite()) null else v
  }

  private fun JsonObject.range(key: String): Float? =
    num(key)?.takeIf { it in MIN_RANGE_M..MAX_RANGE_M }

  private fun JsonObject.digital(key: String): Int? =
    num(key)?.let { if (it >= 0.5f) 1 else 0 }

  private fun JsonObject.accel(key: String): Float? =
    num(key)?.takeIf { kotlin.math.abs(it) <= MAX_ACCEL_G }

  private fun JsonObject.pwm(key: String): Int? =
    num(key)?.takeIf { kotlin.math.abs(it) <= 255f }?.toInt()

  private fun JsonObject.angle(key: String): Float? = num(key)?.takeIf { kotlin.math.abs(it) <= 180f }

  private fun JsonObject.bool(key: String): Boolean? {
    val p = this[key] as? JsonPrimitive ?: return null
    p.content.lowercase().let {
      if (it == "true" || it == "1") return true
      if (it == "false" || it == "0") return false
    }
    return null
  }

  private fun JsonObject.long(key: String): Long? =
    (this[key] as? JsonPrimitive)?.jsonPrimitive?.content?.toDoubleOrNull()?.toLong()
}

