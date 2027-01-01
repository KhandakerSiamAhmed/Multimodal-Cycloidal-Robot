package com.digitaltwin.armremote

import android.Manifest
import android.content.pm.PackageManager
import android.os.Build
import android.os.Bundle
import androidx.activity.ComponentActivity
import androidx.activity.SystemBarStyle
import androidx.activity.compose.rememberLauncherForActivityResult
import androidx.activity.compose.setContent
import androidx.activity.enableEdgeToEdge
import androidx.activity.result.contract.ActivityResultContracts
import androidx.compose.foundation.background
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.WindowInsets
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.safeDrawing
import androidx.compose.foundation.layout.windowInsetsPadding
import androidx.compose.runtime.Composable
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.remember
import androidx.compose.runtime.setValue
import androidx.compose.ui.Modifier
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.graphics.toArgb
import androidx.compose.ui.platform.LocalContext
import androidx.compose.ui.tooling.preview.Preview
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
import com.digitaltwin.armremote.ui.theme.ArmRemoteTheme
import com.digitaltwin.armremote.ui.theme.BgApp
import com.digitaltwin.armremote.viewmodel.ArmRemoteViewModel
import com.digitaltwin.armremote.viewmodel.ControlMode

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
        )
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
        )
    }
}
