package com.digitaltwin.armremote.viewmodel

import android.content.Context
import androidx.lifecycle.ViewModel
import androidx.lifecycle.viewModelScope
import com.digitaltwin.armremote.BuildConfig
import com.digitaltwin.armremote.protocol.IkBranch
import com.digitaltwin.armremote.protocol.JointId
import com.digitaltwin.armremote.protocol.PitchMode
import com.digitaltwin.armremote.protocol.RemoteCommand
import com.digitaltwin.armremote.protocol.RobotProtocol
import com.digitaltwin.armremote.protocol.RobotStateSnapshot
import com.digitaltwin.armremote.protocol.Vec3Mm
import com.digitaltwin.armremote.transport.ConnectionState
import com.digitaltwin.armremote.transport.RobotTransport
import com.digitaltwin.armremote.transport.ScannedBluetoothDevice
import com.digitaltwin.armremote.transport.TransportKind
import com.digitaltwin.armremote.update.AppUpdateManager
import com.digitaltwin.armremote.update.CheckReleaseResult
import com.digitaltwin.armremote.update.UpdateStatus
import kotlinx.coroutines.Job
import kotlinx.coroutines.delay
import kotlinx.coroutines.flow.MutableStateFlow
import kotlinx.coroutines.flow.StateFlow
import kotlinx.coroutines.flow.asStateFlow
import kotlinx.coroutines.flow.update
import kotlinx.coroutines.launch
import java.io.IOException

enum class ControlMode {
    FK,
    IK,
}

data class ArmRemoteUiState(
    val mode: ControlMode = ControlMode.FK,
    val connectionState: ConnectionState = ConnectionState.DISCONNECTED,
    val activeTransport: TransportKind? = null,
    val endpointLabel: String = "Offline",
    val errorMessage: String? = null,
    val latencyMs: Int? = null,
    val robotState: RobotStateSnapshot = RobotStateSnapshot(),
    val ikStepMm: Float = 10f,
    val wifiTwinHost: String = "192.168.0.191:5173",
    val wifiEsp32Host: String = "joint1.local",
    val isScanningBle: Boolean = false,
    val bleDevices: List<ScannedBluetoothDevice> = emptyList(),
    val pairedBtDevices: List<ScannedBluetoothDevice> = emptyList(),
    val lastBtAddress: String? = null,
    val updateStatus: UpdateStatus = UpdateStatus.Idle,
    val updateBannerDismissed: Boolean = false,
)

class ArmRemoteViewModel : ViewModel() {
    private val _uiState = MutableStateFlow(ArmRemoteUiState())
    val uiState: StateFlow<ArmRemoteUiState> = _uiState.asStateFlow()

    private val updateManager = AppUpdateManager()
    private var updateJob: Job? = null

    private var transport: RobotTransport? = null
    private var transportJobs: List<Job> = emptyList()

    private var pendingThrottledCommand: RemoteCommand? = null
    private var throttleJob: Job? = null
    private var lastSentAtMs: Long = 0L

    fun attachTransport(newTransport: RobotTransport, endpointLabel: String) {
        detachTransport()
        transport = newTransport
        _uiState.update {
            it.copy(
                activeTransport = newTransport.kind,
                endpointLabel = endpointLabel,
                errorMessage = null,
            )
        }

        val stateJob = viewModelScope.launch {
            newTransport.connectionState.collect { st ->
                _uiState.update { it.copy(connectionState = st) }
            }
        }
        val errJob = viewModelScope.launch {
            newTransport.errorMessage.collect { msg ->
                _uiState.update { it.copy(errorMessage = msg) }
            }
        }
        val latJob = viewModelScope.launch {
            newTransport.latencyMs.collect { ms ->
                _uiState.update { it.copy(latencyMs = ms) }
            }
        }
        val rxJob = viewModelScope.launch {
            newTransport.incomingLines.collect { line ->
                val parsed = RobotProtocol.parseStateLine(line, _uiState.value.robotState)
                if (parsed != null) {
                    _uiState.update { it.copy(robotState = parsed) }
                }
            }
        }
        transportJobs = listOf(stateJob, errJob, latJob, rxJob)
    }

    fun disconnect() {
        pendingThrottledCommand = null
        throttleJob?.cancel()
        throttleJob = null
        detachTransport()
        _uiState.update {
            it.copy(
                connectionState = ConnectionState.DISCONNECTED,
                activeTransport = null,
                endpointLabel = "Offline",
                latencyMs = null,
            )
        }
    }

    private fun detachTransport() {
        transportJobs.forEach { it.cancel() }
        transportJobs = emptyList()
        transport?.disconnect()
        transport = null
    }

    fun setMode(mode: ControlMode) {
        _uiState.update { it.copy(mode = mode) }
    }

    fun setWifiTwinHost(host: String) {
        _uiState.update { it.copy(wifiTwinHost = host) }
    }

    fun setWifiEsp32Host(host: String) {
        _uiState.update { it.copy(wifiEsp32Host = host) }
    }

    fun setIkStepMm(stepMm: Float) {
        _uiState.update { it.copy(ikStepMm = stepMm) }
    }

    fun setBleScanning(scanning: Boolean) {
        _uiState.update {
            it.copy(
                isScanningBle = scanning,
                bleDevices = if (scanning) emptyList() else it.bleDevices,
            )
        }
    }

    fun onBleDeviceFound(device: ScannedBluetoothDevice) {
        _uiState.update { state ->
            val updated = state.bleDevices
                .filterNot { it.address == device.address }
                .plus(device)
                .sortedWith(compareByDescending<ScannedBluetoothDevice> { it.hasNusUuid }.thenByDescending { it.rssi ?: -999 })
            state.copy(bleDevices = updated)
        }
    }

    fun setPairedBtDevices(devices: List<ScannedBluetoothDevice>) {
        _uiState.update { it.copy(pairedBtDevices = devices) }
    }

    fun setLastBtAddress(address: String?) {
        _uiState.update { it.copy(lastBtAddress = address) }
    }

    fun setError(message: String?) {
        _uiState.update { it.copy(errorMessage = message) }
    }

    fun checkForUpdates(silent: Boolean = false) {
        val current = _uiState.value.updateStatus
        if (current is UpdateStatus.Checking || current is UpdateStatus.Downloading || current is UpdateStatus.Verifying) {
            return
        }
        updateJob?.cancel()
        if (!silent) {
            _uiState.update { it.copy(updateStatus = UpdateStatus.Checking) }
        }
        updateJob = viewModelScope.launch {
            when (
                val result = updateManager.checkLatestRelease(
                    repo = BuildConfig.UPDATE_REPO,
                    currentVersionCode = BuildConfig.VERSION_CODE,
                    currentVersionName = BuildConfig.VERSION_NAME,
                )
            ) {
                is CheckReleaseResult.UpdateAvailable -> {
                    _uiState.update {
                        it.copy(
                            updateStatus = UpdateStatus.Available(result.release),
                            updateBannerDismissed = false,
                        )
                    }
                }
                CheckReleaseResult.UpToDate -> {
                    _uiState.update {
                        it.copy(
                            updateStatus = if (silent) UpdateStatus.Idle else UpdateStatus.UpToDate(System.currentTimeMillis()),
                        )
                    }
                }
                is CheckReleaseResult.Failure -> {
                    _uiState.update {
                        it.copy(
                            updateStatus = if (silent) UpdateStatus.Idle else UpdateStatus.Error(result.message),
                        )
                    }
                }
            }
        }
    }

    fun downloadUpdate(appContext: Context) {
        val release = when (val st = _uiState.value.updateStatus) {
            is UpdateStatus.Available -> st.release
            is UpdateStatus.Error -> return
            else -> return
        }
        updateJob?.cancel()
        _uiState.update {
            it.copy(
                updateStatus = UpdateStatus.Downloading(release, 0),
                updateBannerDismissed = false,
            )
        }
        updateJob = viewModelScope.launch {
            try {
                val apkFile = updateManager.downloadAndVerifyApk(
                    context = appContext.applicationContext,
                    release = release,
                    onProgress = { pct ->
                        _uiState.update {
                            it.copy(updateStatus = UpdateStatus.Downloading(release, pct))
                        }
                    },
                    onVerifying = {
                        _uiState.update {
                            it.copy(updateStatus = UpdateStatus.Verifying(release))
                        }
                    },
                )
                _uiState.update {
                    it.copy(
                        updateStatus = UpdateStatus.ReadyToInstall(release, apkFile.absolutePath),
                        updateBannerDismissed = false,
                    )
                }
            } catch (e: SecurityException) {
                _uiState.update {
                    it.copy(updateStatus = UpdateStatus.Error(e.message ?: "Checksum verification failed"))
                }
            } catch (e: IOException) {
                _uiState.update {
                    it.copy(updateStatus = UpdateStatus.Error(e.message ?: "Download failed"))
                }
            }
        }
    }

    fun dismissUpdateBanner() {
        _uiState.update { it.copy(updateBannerDismissed = true) }
    }

    fun setJointAngleDeg(joint: JointId, rawDeg: Float, immediate: Boolean = false) {
        val current = _uiState.value.robotState
        if (joint == JointId.J4 && current.j4Lock.enabled) {
            // Respect J4 Ground-Angle Lock — ignore manual J4 jogs while locked
            return
        }
        val jState = current.joints[joint] ?: return
        val clamped = clampDeg(rawDeg, jState.minDeg, jState.maxDeg)

        // Optimistic local update for fluid slider feedback
        _uiState.update { st ->
            val updatedJoints = st.robotState.joints.toMutableMap()
            updatedJoints[joint] = jState.copy(deg = clamped)
            st.copy(robotState = st.robotState.copy(joints = updatedJoints))
        }

        val cmd = RemoteCommand.FkJoint(joint, clamped)
        if (immediate) sendImmediate(cmd) else sendThrottled(cmd)
    }

    fun nudgeJointDeg(joint: JointId, deltaDeg: Float) {
        val currentDeg = _uiState.value.robotState.joints[joint]?.deg ?: 0f
        setJointAngleDeg(joint, currentDeg + deltaDeg, immediate = true)
    }

    fun setJ4Lock(enabled: Boolean, angleDeg: Float? = null) {
        val current = _uiState.value.robotState
        val targetDeg = angleDeg ?: current.j4Lock.groundDeg ?: current.j4Lock.deg
        _uiState.update { st ->
            st.copy(
                robotState = st.robotState.copy(
                    j4Lock = st.robotState.j4Lock.copy(
                        enabled = enabled,
                        deg = targetDeg,
                    ),
                    ik = st.robotState.ik.copy(
                        pitchMode = if (enabled) PitchMode.FIXED else PitchMode.AUTO,
                        pitchDeg = targetDeg,
                    ),
                ),
            )
        }
        sendImmediate(RemoteCommand.J4Lock(enabled, if (enabled) targetDeg else null))
    }

    fun setIkTargetMm(target: Vec3Mm, immediate: Boolean = false) {
        val currentIk = _uiState.value.robotState.ik
        _uiState.update { st ->
            st.copy(
                robotState = st.robotState.copy(
                    ik = st.robotState.ik.copy(enabled = true, targetMm = target),
                ),
            )
        }
        val cmd = RemoteCommand.IkTarget(
            xMm = target.x,
            yMm = target.y,
            zMm = target.z,
            pitchMode = currentIk.pitchMode,
            pitchDeg = if (currentIk.pitchMode == PitchMode.FIXED) currentIk.pitchDeg else null,
            branch = currentIk.branch,
        )
        if (immediate) sendImmediate(cmd) else sendThrottled(cmd)
    }

    fun nudgeIkMm(dx: Float = 0f, dy: Float = 0f, dz: Float = 0f) {
        val cur = _uiState.value.robotState.ik.targetMm
        val next = Vec3Mm(cur.x + dx, cur.y + dy, cur.z + dz)
        _uiState.update { st ->
            st.copy(
                robotState = st.robotState.copy(
                    ik = st.robotState.ik.copy(enabled = true, targetMm = next),
                ),
            )
        }
        sendImmediate(RemoteCommand.IkNudge(dx, dy, dz))
    }

    fun syncIkTargetToTcp() {
        val tcp = _uiState.value.robotState.tcpMm
        setIkTargetMm(tcp, immediate = true)
    }

    fun setIkPitch(mode: PitchMode, fixedDeg: Float = 0f) {
        _uiState.update { st ->
            st.copy(
                robotState = st.robotState.copy(
                    ik = st.robotState.ik.copy(
                        pitchMode = mode,
                        pitchDeg = if (mode == PitchMode.FIXED) fixedDeg else st.robotState.ik.pitchDeg,
                    ),
                    j4Lock = st.robotState.j4Lock.copy(
                        enabled = mode == PitchMode.FIXED,
                        deg = if (mode == PitchMode.FIXED) fixedDeg else st.robotState.j4Lock.deg,
                    ),
                ),
            )
        }
        sendImmediate(
            RemoteCommand.J4Lock(
                enabled = mode == PitchMode.FIXED,
                deg = if (mode == PitchMode.FIXED) fixedDeg else null,
            ),
        )
    }

    fun setIkBranch(branch: IkBranch) {
        val ik = _uiState.value.robotState.ik
        _uiState.update { st ->
            st.copy(
                robotState = st.robotState.copy(
                    ik = st.robotState.ik.copy(branch = branch),
                ),
            )
        }
        sendImmediate(
            RemoteCommand.IkTarget(
                xMm = ik.targetMm.x,
                yMm = ik.targetMm.y,
                zMm = ik.targetMm.z,
                pitchMode = ik.pitchMode,
                pitchDeg = if (ik.pitchMode == PitchMode.FIXED) ik.pitchDeg else null,
                branch = branch,
            ),
        )
    }

    fun sendHome() {
        pendingThrottledCommand = null
        throttleJob?.cancel()
        throttleJob = null
        _uiState.update { st ->
            val zeroed = st.robotState.joints.mapValues { (_, js) ->
                js.copy(deg = 0f, rpm = 0f, running = false)
            }
            st.copy(robotState = st.robotState.copy(joints = zeroed))
        }
        sendImmediate(RemoteCommand.Home)
    }

    fun sendEStop() {
        // Safety bypass: drop any pending motion command immediately
        pendingThrottledCommand = null
        throttleJob?.cancel()
        throttleJob = null
        _uiState.update { st ->
            val stopped = st.robotState.joints.mapValues { (_, js) ->
                js.copy(rpm = 0f, running = false)
            }
            st.copy(robotState = st.robotState.copy(joints = stopped))
        }
        sendImmediate(RemoteCommand.EStop)
    }

    private fun sendImmediate(cmd: RemoteCommand) {
        pendingThrottledCommand = null
        throttleJob?.cancel()
        throttleJob = null
        lastSentAtMs = System.currentTimeMillis()
        transport?.sendLine(RobotProtocol.encodeCommand(cmd))
    }

    private fun sendThrottled(cmd: RemoteCommand) {
        val now = System.currentTimeMillis()
        val elapsed = now - lastSentAtMs
        if (elapsed >= THROTTLE_MS) {
            lastSentAtMs = now
            transport?.sendLine(RobotProtocol.encodeCommand(cmd))
        } else {
            pendingThrottledCommand = cmd
            if (throttleJob?.isActive != true) {
                val waitMs = (THROTTLE_MS - elapsed).coerceAtLeast(1L)
                throttleJob = viewModelScope.launch {
                    delay(waitMs)
                    val pending = pendingThrottledCommand
                    pendingThrottledCommand = null
                    if (pending != null) {
                        lastSentAtMs = System.currentTimeMillis()
                        transport?.sendLine(RobotProtocol.encodeCommand(pending))
                    }
                }
            }
        }
    }

    override fun onCleared() {
        super.onCleared()
        detachTransport()
    }

    companion object {
        private const val THROTTLE_MS = 33L // ~30 Hz max continuous drag rate

        fun clampDeg(deg: Float, minDeg: Float?, maxDeg: Float?): Float {
            val lo = minDeg ?: -180f
            val hi = maxDeg ?: 180f
            return deg.coerceIn(lo, hi)
        }
    }
}
