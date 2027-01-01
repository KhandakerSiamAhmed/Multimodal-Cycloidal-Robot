package com.digitaltwin.armremote.protocol

import org.json.JSONObject

enum class JointId(
    val wireName: String,
    val label: String,
    val ratioLabel: String,
) {
    J1("J1", "Base Yaw", "11:1"),
    J2("J2", "Shoulder Pitch", "22:1"),
    J3("J3", "Elbow Pitch", "22:1"),
    J4("J4", "Wrist Pitch", "1:1");

    companion object {
        fun fromWire(value: String): JointId? = entries.firstOrNull { it.wireName == value }
    }
}

enum class PitchMode(val wireName: String) {
    AUTO("auto"),
    FIXED("fixed");

    companion object {
        fun fromWire(value: String?): PitchMode =
            if (value == "fixed") FIXED else AUTO
    }
}

enum class IkBranch(val label: String) {
    AUTO("Auto"),
    FRONT_UP("F-Up"),
    FRONT_DN("F-Dn"),
    BACK_UP("B-Up"),
    BACK_DN("B-Dn");

    fun toWireValue(): Any = if (this == AUTO) "auto" else ordinal - 1

    companion object {
        fun fromWire(raw: Any?): IkBranch = when (raw) {
            is Number -> when (raw.toInt()) {
                0 -> FRONT_UP
                1 -> FRONT_DN
                2 -> BACK_UP
                3 -> BACK_DN
                else -> AUTO
            }
            else -> AUTO
        }
    }
}

data class Vec3Mm(
    val x: Float,
    val y: Float,
    val z: Float,
)

data class JointState(
    val deg: Float = 0f,
    val motorDeg: Float = 0f,
    val rpm: Float = 0f,
    val running: Boolean = false,
    val minDeg: Float? = null,
    val maxDeg: Float? = null,
    val status: String = "provisional",
)

data class IkState(
    val enabled: Boolean = false,
    val targetMm: Vec3Mm = Vec3Mm(202.6f, -284.5f, 163.6f),
    val status: String? = null,
    val errorMm: Float? = null,
    val pitchMode: PitchMode = PitchMode.AUTO,
    val pitchDeg: Float = 0f,
    val branch: IkBranch = IkBranch.AUTO,
    val activeBranch: Int? = null,
    val solver: String = "analytical",
)

data class J4LockState(
    val enabled: Boolean = false,
    val deg: Float = 0f,
    val groundDeg: Float? = 10.1f,
)

data class RobotStateSnapshot(
    val joints: Map<JointId, JointState> = JointId.entries.associateWith { JointState() },
    val tcpMm: Vec3Mm = Vec3Mm(202.6f, -284.5f, 163.6f),
    val ik: IkState = IkState(),
    val j4Lock: J4LockState = J4LockState(),
    val timestampMs: Long = 0L,
    val source: String = "default",
)

sealed interface RemoteCommand {
    data class FkJoint(val joint: JointId, val deg: Float) : RemoteCommand
    data class FkAll(
        val j1: Float? = null,
        val j2: Float? = null,
        val j3: Float? = null,
        val j4: Float? = null,
    ) : RemoteCommand
    data class FkVel(val joint: JointId, val rpm: Float, val run: Boolean? = null) : RemoteCommand
    data class IkTarget(
        val xMm: Float,
        val yMm: Float,
        val zMm: Float,
        val pitchMode: PitchMode? = null,
        val pitchDeg: Float? = null,
        val branch: IkBranch? = null,
    ) : RemoteCommand
    data class IkNudge(val dxMm: Float, val dyMm: Float, val dzMm: Float) : RemoteCommand
    data class J4Lock(val enabled: Boolean, val deg: Float? = null) : RemoteCommand
    data object EStop : RemoteCommand
    data object Home : RemoteCommand
    data class Ping(val t: Long = System.currentTimeMillis()) : RemoteCommand
}

object RobotProtocol {
    const val PROTOCOL_ID = "robot-remote-v1"

    private fun round2(v: Float): Double =
        (Math.round(v.toDouble() * 100.0) / 100.0).let { if (it == -0.0) 0.0 else it }

    fun encodeCommand(cmd: RemoteCommand): String {
        val obj = JSONObject()
        when (cmd) {
            is RemoteCommand.FkJoint -> {
                obj.put("type", "fk_joint")
                obj.put("joint", cmd.joint.wireName)
                obj.put("deg", round2(cmd.deg))
            }
            is RemoteCommand.FkAll -> {
                obj.put("type", "fk_all")
                cmd.j1?.let { obj.put("j1", round2(it)) }
                cmd.j2?.let { obj.put("j2", round2(it)) }
                cmd.j3?.let { obj.put("j3", round2(it)) }
                cmd.j4?.let { obj.put("j4", round2(it)) }
            }
            is RemoteCommand.FkVel -> {
                obj.put("type", "fk_vel")
                obj.put("joint", cmd.joint.wireName)
                obj.put("rpm", round2(cmd.rpm))
                cmd.run?.let { obj.put("run", it) }
            }
            is RemoteCommand.IkTarget -> {
                obj.put("type", "ik_target")
                obj.put("x", round2(cmd.xMm))
                obj.put("y", round2(cmd.yMm))
                obj.put("z", round2(cmd.zMm))
                cmd.pitchMode?.let { obj.put("pitchMode", it.wireName) }
                cmd.pitchDeg?.let { obj.put("pitchDeg", round2(it)) }
                cmd.branch?.let { obj.put("branch", it.toWireValue()) }
            }
            is RemoteCommand.IkNudge -> {
                obj.put("type", "ik_nudge")
                obj.put("dx", round2(cmd.dxMm))
                obj.put("dy", round2(cmd.dyMm))
                obj.put("dz", round2(cmd.dzMm))
            }
            is RemoteCommand.J4Lock -> {
                obj.put("type", "j4_lock")
                obj.put("enabled", cmd.enabled)
                cmd.deg?.let { obj.put("deg", round2(it)) }
            }
            RemoteCommand.EStop -> {
                obj.put("type", "estop")
            }
            RemoteCommand.Home -> {
                obj.put("type", "home")
            }
            is RemoteCommand.Ping -> {
                obj.put("type", "ping")
                obj.put("t", cmd.t)
            }
        }
        return obj.toString()
    }

    /**
     * Parse either:
     *  - robot-remote-v1 {"type":"state",...} from Digital Twin / future robot bridge
     *  - ESP32-C6 /status or /angle JSON (joint1..joint4, cumulative, speed_rpm)
     */
    fun parseStateLine(
        line: String,
        fallback: RobotStateSnapshot = RobotStateSnapshot(),
    ): RobotStateSnapshot? {
        val trimmed = line.trim()
        if (!trimmed.startsWith("{")) return null
        val obj = try {
            JSONObject(trimmed)
        } catch (_: Exception) {
            return null
        }

        if (obj.optString("type") == "state") {
            return parseTwinState(obj, fallback)
        }
        return parseEsp32Status(obj, fallback)
    }

    fun parsePongTimestamp(line: String): Long? {
        val trimmed = line.trim()
        if (!trimmed.startsWith("{")) return null
        return try {
            val obj = JSONObject(trimmed)
            if (obj.optString("type") == "pong" && obj.has("t")) {
                obj.getLong("t")
            } else {
                null
            }
        } catch (_: Exception) {
            null
        }
    }

    private fun parseTwinState(
        obj: JSONObject,
        fallback: RobotStateSnapshot,
    ): RobotStateSnapshot {
        val jointsJson = obj.optJSONObject("joints")
        val parsedJoints = fallback.joints.toMutableMap()
        if (jointsJson != null) {
            for (id in JointId.entries) {
                val jObj = jointsJson.optJSONObject(id.wireName) ?: continue
                val prev = parsedJoints[id] ?: JointState()
                parsedJoints[id] = JointState(
                    deg = jObj.optFiniteFloat("deg") ?: prev.deg,
                    motorDeg = jObj.optFiniteFloat("motorDeg") ?: prev.motorDeg,
                    rpm = jObj.optFiniteFloat("rpm") ?: prev.rpm,
                    running = jObj.optBoolean("running", prev.running),
                    minDeg = if (jObj.isNull("minDeg")) null else jObj.optFiniteFloat("minDeg"),
                    maxDeg = if (jObj.isNull("maxDeg")) null else jObj.optFiniteFloat("maxDeg"),
                    status = jObj.optString("status", prev.status),
                )
            }
        }

        val tcpMm = obj.optVec3Mm("tcpMm") ?: fallback.tcpMm

        val ikObj = obj.optJSONObject("ik")
        val ikState = if (ikObj != null) {
            IkState(
                enabled = ikObj.optBoolean("enabled", fallback.ik.enabled),
                targetMm = ikObj.optVec3Mm("targetMm") ?: tcpMm,
                status = if (ikObj.has("status") && !ikObj.isNull("status")) {
                    ikObj.optString("status")
                } else {
                    null
                },
                errorMm = if (ikObj.isNull("errorMm")) null else ikObj.optFiniteFloat("errorMm"),
                pitchMode = PitchMode.fromWire(ikObj.optString("pitchMode", fallback.ik.pitchMode.wireName)),
                pitchDeg = ikObj.optFiniteFloat("pitchDeg") ?: fallback.ik.pitchDeg,
                branch = IkBranch.fromWire(ikObj.opt("branch")),
                activeBranch = if (ikObj.has("activeBranch") && !ikObj.isNull("activeBranch")) {
                    ikObj.optInt("activeBranch")
                } else {
                    null
                },
                solver = ikObj.optString("solver", fallback.ik.solver),
            )
        } else {
            fallback.ik
        }

        val lockObj = obj.optJSONObject("j4Lock")
        val lockState = if (lockObj != null) {
            J4LockState(
                enabled = lockObj.optBoolean("enabled", fallback.j4Lock.enabled),
                deg = lockObj.optFiniteFloat("deg") ?: fallback.j4Lock.deg,
                groundDeg = if (lockObj.isNull("groundDeg")) null else lockObj.optFiniteFloat("groundDeg"),
            )
        } else {
            fallback.j4Lock
        }

        return RobotStateSnapshot(
            joints = parsedJoints,
            tcpMm = tcpMm,
            ik = ikState,
            j4Lock = lockState,
            timestampMs = obj.optLong("ts", System.currentTimeMillis()),
            source = "twin",
        )
    }

    private fun parseEsp32Status(
        obj: JSONObject,
        fallback: RobotStateSnapshot,
    ): RobotStateSnapshot? {
        val j1 = obj.optFiniteFloat("joint1") ?: obj.optFiniteFloat("cumulative")
        val j2 = obj.optFiniteFloat("joint2")
        val j3 = obj.optFiniteFloat("joint3")
        val j4 = obj.optFiniteFloat("joint4")
        if (j1 == null && j2 == null && j3 == null && j4 == null) return null

        val speedRpm = obj.optFiniteFloat("speed_rpm") ?: 0f
        val parsedJoints = fallback.joints.toMutableMap()
        j1?.let {
            val prev = parsedJoints[JointId.J1] ?: JointState()
            parsedJoints[JointId.J1] = prev.copy(deg = it, rpm = speedRpm)
        }
        j2?.let {
            val prev = parsedJoints[JointId.J2] ?: JointState()
            parsedJoints[JointId.J2] = prev.copy(deg = it)
        }
        j3?.let {
            val prev = parsedJoints[JointId.J3] ?: JointState()
            parsedJoints[JointId.J3] = prev.copy(deg = it)
        }
        j4?.let {
            val prev = parsedJoints[JointId.J4] ?: JointState()
            parsedJoints[JointId.J4] = prev.copy(deg = it)
        }

        return fallback.copy(
            joints = parsedJoints,
            timestampMs = System.currentTimeMillis(),
            source = "esp32",
        )
    }

    private fun JSONObject.optFiniteFloat(key: String): Float? {
        if (!has(key) || isNull(key)) return null
        val d = optDouble(key, Double.NaN)
        return if (d.isFinite()) d.toFloat() else null
    }

    private fun JSONObject.optVec3Mm(key: String): Vec3Mm? {
        val arr = optJSONArray(key) ?: return null
        if (arr.length() < 3) return null
        val x = arr.optDouble(0, Double.NaN)
        val y = arr.optDouble(1, Double.NaN)
        val z = arr.optDouble(2, Double.NaN)
        return if (x.isFinite() && y.isFinite() && z.isFinite()) {
            Vec3Mm(x.toFloat(), y.toFloat(), z.toFloat())
        } else {
            null
        }
    }
}
