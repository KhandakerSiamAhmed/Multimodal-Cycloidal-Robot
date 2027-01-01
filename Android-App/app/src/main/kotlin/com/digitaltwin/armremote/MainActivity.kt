package com.digitaltwin.armremote

import android.Manifest
import android.content.ActivityNotFoundException
import android.content.pm.PackageManager
import android.os.Build
import android.os.Bundle
import androidx.activity.ComponentActivity
import androidx.activity.SystemBarStyle
import androidx.activity.compose.rememberLauncherForActivityResult
import androidx.activity.compose.setContent
import androidx.activity.enableEdgeToEdge
import androidx.activity.result.contract.ActivityResultContracts
import androidx.compose.foundation.BorderStroke
import androidx.compose.foundation.background
import androidx.compose.foundation.clickable
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Box
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.Spacer
import androidx.compose.foundation.layout.WindowInsets
import androidx.compose.foundation.layout.defaultMinSize
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.layout.safeDrawing
import androidx.compose.foundation.layout.width
import androidx.compose.foundation.layout.windowInsetsPadding
import androidx.compose.foundation.shape.RoundedCornerShape
import androidx.compose.material3.HorizontalDivider
import androidx.compose.material3.Surface
import androidx.compose.material3.Text
import androidx.compose.runtime.Composable
import androidx.compose.runtime.LaunchedEffect
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.remember
import androidx.compose.runtime.setValue
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.graphics.toArgb
import androidx.compose.ui.platform.LocalContext
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.text.style.TextOverflow
import androidx.compose.ui.tooling.preview.Preview
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import androidx.core.content.ContextCompat
import androidx.lifecycle.compose.collectAsStateWithLifecycle
import androidx.lifecycle.viewmodel.compose.viewModel
import com.digitaltwin.armremote.data.ConnectionPreferences
import com.digitaltwin.armremote.protocol.RobotStateSnapshot
import com.digitaltwin.armremote.transport.BleNusTransport
import com.digitaltwin.armremote.transport.BluetoothClassicSppTransport
import com.digitaltwin.armremote.transport.ConnectionState
import com.digitaltwin.armremote.transport.TransportKind
import com.digitaltwin.armremote.transport.WifiEsp32HttpTransport
import com.digitaltwin.armremote.transport.WifiWsTransport
import com.digitaltwin.armremote.ui.components.ConnectionSheet
import com.digitaltwin.armremote.ui.components.ConnectionSheetContent
import com.digitaltwin.armremote.ui.components.FkControlScreen
import com.digitaltwin.armremote.ui.components.IkControlScreen
import com.digitaltwin.armremote.ui.components.TopControlBar
import com.digitaltwin.armremote.ui.theme.AccentBlue
import com.digitaltwin.armremote.ui.theme.ArmRemoteTheme
import com.digitaltwin.armremote.ui.theme.BgApp
import com.digitaltwin.armremote.ui.theme.BgSurface
import com.digitaltwin.armremote.ui.theme.BorderHairline
import com.digitaltwin.armremote.ui.theme.TextMuted
import com.digitaltwin.armremote.ui.theme.TextPrimary
import com.digitaltwin.armremote.ui.theme.TextSecondary
import com.digitaltwin.armremote.update.AppUpdateManager
import com.digitaltwin.armremote.update.UpdateStatus
import com.digitaltwin.armremote.viewmodel.ArmRemoteViewModel
import com.digitaltwin.armremote.viewmodel.ControlMode
import java.io.File

class MainActivity : ComponentActivity() {
    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        enableEdgeToEdge(
            statusBarStyle = SystemBarStyle.dark(Color(0xFF111214).toArgb()),
            navigationBarStyle = SystemBarStyle.dark(Color(0xFF111214).toArgb()),
        )
        setContent {
            ArmRemoteTheme {
                ArmRemoteRoot()
            }
        }
    }
}

private fun requiredBluetoothPermissions(): Array<String> =
    if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.S) {
        arrayOf(
            Manifest.permission.BLUETOOTH_SCAN,
            Manifest.permission.BLUETOOTH_CONNECT,
        )
    } else {
        arrayOf(Manifest.permission.ACCESS_FINE_LOCATION)
    }

@Composable
private fun ArmRemoteRoot(
    vm: ArmRemoteViewModel = viewModel(),
) {
    val context = LocalContext.current
    val prefs = remember { ConnectionPreferences(context) }
    val bleHelper = remember { BleNusTransport(context.applicationContext) }
    val sppHelper = remember { BluetoothClassicSppTransport(context.applicationContext) }

    // Seed saved hosts once
    remember {
        vm.setWifiTwinHost(prefs.wifiTwinHost)
        vm.setWifiEsp32Host(prefs.wifiEsp32Host)
        vm.setLastBtAddress(prefs.lastBtAddress)
        true
    }

    val state by vm.uiState.collectAsStateWithLifecycle()
    var showConnectionSheet by remember { mutableStateOf(false) }
    var pendingInstallApkPath by remember { mutableStateOf<String?>(null) }

    fun launchApkInstaller(apkPath: String) {
        val file = File(apkPath)
        if (!file.exists()) {
            vm.setError("Downloaded APK file is no longer available. Please download again.")
            return
        }
        try {
            context.startActivity(AppUpdateManager.createInstallIntent(context, file))
        } catch (_: ActivityNotFoundException) {
            vm.setError("No package installer activity available on this device.")
        } catch (e: SecurityException) {
            vm.setError(e.message ?: "Unable to launch package installer.")
        }
    }

    val unknownSourcesLauncher = rememberLauncherForActivityResult(
        contract = ActivityResultContracts.StartActivityForResult(),
    ) {
        val apkPath = pendingInstallApkPath
        pendingInstallApkPath = null
        if (apkPath != null && AppUpdateManager.canInstallPackages(context)) {
            launchApkInstaller(apkPath)
        }
    }

    fun triggerInstall(apkPath: String) {
        if (AppUpdateManager.canInstallPackages(context)) {
            launchApkInstaller(apkPath)
        } else {
            pendingInstallApkPath = apkPath
            try {
                unknownSourcesLauncher.launch(AppUpdateManager.createUnknownSourcesIntent(context))
            } catch (_: ActivityNotFoundException) {
                pendingInstallApkPath = null
                vm.setError("Please enable 'Install unknown apps' for Arm Remote in Settings.")
            }
        }
    }

    LaunchedEffect(Unit) {
        AppUpdateManager.cleanupStaleApks(context.applicationContext)
        vm.checkForUpdates(silent = true)
    }

    val currentVersionLabel = "v${BuildConfig.VERSION_NAME} · build ${BuildConfig.VERSION_CODE}"

    var hasBtPermissions by remember {
        mutableStateOf(
            requiredBluetoothPermissions().all { perm ->
                ContextCompat.checkSelfPermission(context, perm) == PackageManager.PERMISSION_GRANTED
            },
        )
    }

    val permissionLauncher = rememberLauncherForActivityResult(
        contract = ActivityResultContracts.RequestMultiplePermissions(),
    ) { result ->
        hasBtPermissions = result.values.all { it }
        if (hasBtPermissions) {
            vm.setPairedBtDevices(sppHelper.listPairedDevices())
        }
    }

    Column(
        modifier = Modifier
            .fillMaxSize()
            .background(BgApp)
            .windowInsetsPadding(WindowInsets.safeDrawing),
    ) {
        TopControlBar(
            connectionState = state.connectionState,
            activeTransport = state.activeTransport,
            endpointLabel = state.endpointLabel,
            latencyMs = state.latencyMs,
            mode = state.mode,
            onOpenConnection = {
                if (hasBtPermissions) {
                    vm.setPairedBtDevices(sppHelper.listPairedDevices())
                }
                showConnectionSheet = true
            },
            onHome = vm::sendHome,
            onEStop = vm::sendEStop,
            onModeChange = vm::setMode,
        )

        val bannerStatus = state.updateStatus
        if (
            !state.updateBannerDismissed &&
            (
                bannerStatus is UpdateStatus.Available ||
                    bannerStatus is UpdateStatus.Downloading ||
                    bannerStatus is UpdateStatus.Verifying ||
                    bannerStatus is UpdateStatus.ReadyToInstall
                )
        ) {
            UpdateBanner(
                status = bannerStatus,
                onDownload = { vm.downloadUpdate(context.applicationContext) },
                onInstall = { path -> triggerInstall(path) },
                onDismiss = vm::dismissUpdateBanner,
            )
        }

        when (state.mode) {
            ControlMode.FK -> FkControlScreen(
                robotState = state.robotState,
                onJointChange = vm::setJointAngleDeg,
                onJointNudge = vm::nudgeJointDeg,
                onJ4LockChange = vm::setJ4Lock,
                modifier = Modifier.weight(1f),
            )
            ControlMode.IK -> IkControlScreen(
                robotState = state.robotState,
                stepMm = state.ikStepMm,
                onStepMmChange = vm::setIkStepMm,
                onTargetChange = vm::setIkTargetMm,
                onNudge = { dx, dy, dz -> vm.nudgeIkMm(dx, dy, dz) },
                onSyncToTcp = vm::syncIkTargetToTcp,
                onPitchChange = vm::setIkPitch,
                onBranchChange = vm::setIkBranch,
                modifier = Modifier.weight(1f),
            )
        }
    }

    if (showConnectionSheet) {
        ConnectionSheet(
            connectionState = state.connectionState,
            errorMessage = state.errorMessage,
            wifiTwinHost = state.wifiTwinHost,
            wifiEsp32Host = state.wifiEsp32Host,
            isScanningBle = state.isScanningBle,
            bleDevices = state.bleDevices,
            pairedBtDevices = state.pairedBtDevices,
            hasBtPermissions = hasBtPermissions,
            onRequestBtPermissions = { permissionLauncher.launch(requiredBluetoothPermissions()) },
            onWifiTwinHostChange = vm::setWifiTwinHost,
            onWifiEsp32HostChange = vm::setWifiEsp32Host,
            onConnectWifiTwin = { host ->
                prefs.wifiTwinHost = host
                prefs.lastTransport = TransportKind.WIFI_TWIN_WS
                val t = WifiWsTransport(host)
                vm.attachTransport(t, host.ifBlank { "192.168.0.191:5173" })
                showConnectionSheet = false
            },
            onConnectWifiEsp32 = { host ->
                prefs.wifiEsp32Host = host
                prefs.lastTransport = TransportKind.WIFI_ESP32_HTTP
                val t = WifiEsp32HttpTransport(host)
                vm.attachTransport(t, host.ifBlank { "joint1.local" })
                showConnectionSheet = false
            },
            onToggleBleScan = {
                if (state.isScanningBle) {
                    bleHelper.stopScan()
                    vm.setBleScanning(false)
                } else {
                    vm.setBleScanning(true)
                    bleHelper.startScan(
                        onDeviceFound = vm::onBleDeviceFound,
                        onError = { err ->
                            vm.setBleScanning(false)
                            vm.setError(err)
                        },
                    )
                }
            },
            onConnectBle = { dev ->
                prefs.lastTransport = TransportKind.BLE_NUS
                prefs.lastBtAddress = dev.address
                vm.setBleScanning(false)
                val t = BleNusTransport(context.applicationContext)
                vm.attachTransport(t, dev.name)
                t.connect(dev.address)
                showConnectionSheet = false
            },
            onRefreshPairedBt = {
                vm.setPairedBtDevices(sppHelper.listPairedDevices())
            },
            onConnectClassicBt = { dev ->
                prefs.lastTransport = TransportKind.BT_CLASSIC_SPP
                prefs.lastBtAddress = dev.address
                val t = BluetoothClassicSppTransport(context.applicationContext)
                vm.attachTransport(t, dev.name)
                t.connect(dev.address)
                showConnectionSheet = false
            },
            onDisconnect = {
                bleHelper.stopScan()
                vm.setBleScanning(false)
                vm.disconnect()
            },
            onDismiss = {
                bleHelper.stopScan()
                vm.setBleScanning(false)
                showConnectionSheet = false
            },
            updateStatus = state.updateStatus,
            currentVersionLabel = currentVersionLabel,
            onCheckUpdates = { vm.checkForUpdates(silent = false) },
            onDownloadUpdate = { vm.downloadUpdate(context.applicationContext) },
            onInstallUpdate = { path -> triggerInstall(path) },
        )
    }
}

@Composable
private fun UpdateBanner(
    status: UpdateStatus,
    onDownload: () -> Unit,
    onInstall: (String) -> Unit,
    onDismiss: () -> Unit,
) {
    val label = when (status) {
        is UpdateStatus.Available -> "Update v${status.release.versionName} available"
        is UpdateStatus.Downloading -> "Downloading v${status.release.versionName} (${status.progressPercent}%)"
        is UpdateStatus.Verifying -> "Verifying v${status.release.versionName}…"
        is UpdateStatus.ReadyToInstall -> "v${status.release.versionName} ready to install"
        else -> return
    }
    val actionLabel = when (status) {
        is UpdateStatus.Available -> "Download"
        is UpdateStatus.ReadyToInstall -> "Install"
        else -> null
    }
    val canDismiss = status is UpdateStatus.Available || status is UpdateStatus.ReadyToInstall

    Column(
        modifier = Modifier
            .fillMaxWidth()
            .background(BgSurface),
    ) {
        Row(
            modifier = Modifier
                .fillMaxWidth()
                .padding(horizontal = 12.dp, vertical = 6.dp),
            verticalAlignment = Alignment.CenterVertically,
            horizontalArrangement = Arrangement.spacedBy(8.dp),
        ) {
            Text(
                text = label,
                fontSize = 12.sp,
                fontWeight = FontWeight.Medium,
                color = TextPrimary,
                maxLines = 1,
                overflow = TextOverflow.Ellipsis,
                modifier = Modifier.weight(1f),
            )
            if (actionLabel != null) {
                Surface(
                    modifier = Modifier
                        .defaultMinSize(minHeight = 40.dp)
                        .clickable {
                            when (status) {
                                is UpdateStatus.Available -> onDownload()
                                is UpdateStatus.ReadyToInstall -> onInstall(status.apkFilePath)
                                else -> {}
                            }
                        },
                    color = AccentBlue,
                    shape = RoundedCornerShape(6.dp),
                ) {
                    Box(
                        modifier = Modifier.padding(horizontal = 12.dp, vertical = 8.dp),
                        contentAlignment = Alignment.Center,
                    ) {
                        Text(
                            text = actionLabel,
                            fontSize = 12.sp,
                            fontWeight = FontWeight.SemiBold,
                            color = TextPrimary,
                        )
                    }
                }
            }
            if (canDismiss) {
                Surface(
                    modifier = Modifier
                        .defaultMinSize(minWidth = 40.dp, minHeight = 40.dp)
                        .clickable(onClick = onDismiss),
                    color = BgApp,
                    shape = RoundedCornerShape(6.dp),
                    border = BorderStroke(1.dp, BorderHairline),
                ) {
                    Box(contentAlignment = Alignment.Center) {
                        Text(
                            text = "×",
                            fontSize = 16.sp,
                            color = TextSecondary,
                        )
                    }
                }
            }
        }
        HorizontalDivider(thickness = 1.dp, color = BorderHairline)
    }
}

@Preview(showBackground = true, backgroundColor = 0xFF111214, widthDp = 390, heightDp = 844)
@Composable
private fun FkScreenPreview() {
    ArmRemoteTheme {
        Column(modifier = Modifier.fillMaxSize().background(BgApp)) {
            TopControlBar(
                connectionState = ConnectionState.CONNECTED,
                activeTransport = TransportKind.WIFI_TWIN_WS,
                endpointLabel = "192.168.0.191:5173",
                latencyMs = 12,
                mode = ControlMode.FK,
                onOpenConnection = {},
                onHome = {},
                onEStop = {},
                onModeChange = {},
            )
            FkControlScreen(
                robotState = RobotStateSnapshot(),
                onJointChange = { _, _, _ -> },
                onJointNudge = { _, _ -> },
                onJ4LockChange = { _, _ -> },
            )
        }
    }
}

@Preview(showBackground = true, backgroundColor = 0xFF111214, widthDp = 390, heightDp = 844)
@Composable
private fun IkScreenPreview() {
    ArmRemoteTheme {
        Column(modifier = Modifier.fillMaxSize().background(BgApp)) {
            TopControlBar(
                connectionState = ConnectionState.DISCONNECTED,
                activeTransport = null,
                endpointLabel = "Offline",
                latencyMs = null,
                mode = ControlMode.IK,
                onOpenConnection = {},
                onHome = {},
                onEStop = {},
                onModeChange = {},
            )
            IkControlScreen(
                robotState = RobotStateSnapshot(),
                stepMm = 10f,
                onStepMmChange = {},
                onTargetChange = { _, _ -> },
                onNudge = { _, _, _ -> },
                onSyncToTcp = {},
                onPitchChange = { _, _ -> },
                onBranchChange = {},
            )
        }
    }
}

@Preview(showBackground = true, backgroundColor = 0xFF16171A, widthDp = 390, heightDp = 420)
@Composable
private fun ConnectionSheetPreview() {
    ArmRemoteTheme {
        ConnectionSheetContent(
            connectionState = ConnectionState.DISCONNECTED,
            errorMessage = null,
            wifiTwinHost = "192.168.0.191:5173",
            wifiEsp32Host = "joint1.local",
            isScanningBle = false,
            bleDevices = emptyList(),
            pairedBtDevices = emptyList(),
            hasBtPermissions = false,
            onRequestBtPermissions = {},
            onWifiTwinHostChange = {},
            onWifiEsp32HostChange = {},
            onConnectWifiTwin = {},
            onConnectWifiEsp32 = {},
            onToggleBleScan = {},
            onConnectBle = {},
            onRefreshPairedBt = {},
            onConnectClassicBt = {},
            onDisconnect = {},
            updateStatus = UpdateStatus.Idle,
            currentVersionLabel = "v1.1.0 · build 2",
        )
    }
}
