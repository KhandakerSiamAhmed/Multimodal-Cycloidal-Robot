package com.digitaltwin.armremote.ui.components

import androidx.compose.foundation.BorderStroke
import androidx.compose.foundation.Image
import androidx.compose.foundation.background
import androidx.compose.foundation.border
import androidx.compose.foundation.clickable
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Box
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.Spacer
import androidx.compose.foundation.layout.defaultMinSize
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.height
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.layout.size
import androidx.compose.foundation.layout.width
import androidx.compose.foundation.rememberScrollState
import androidx.compose.foundation.shape.RoundedCornerShape
import androidx.compose.foundation.verticalScroll
import androidx.compose.material3.Button
import androidx.compose.material3.ButtonDefaults
import androidx.compose.material3.ExperimentalMaterial3Api
import androidx.compose.material3.HorizontalDivider
import androidx.compose.material3.LinearProgressIndicator
import androidx.compose.material3.ModalBottomSheet
import androidx.compose.material3.OutlinedButton
import androidx.compose.material3.OutlinedTextField
import androidx.compose.material3.OutlinedTextFieldDefaults
import androidx.compose.material3.Surface
import androidx.compose.material3.Text
import androidx.compose.material3.rememberModalBottomSheetState
import androidx.compose.runtime.Composable
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableIntStateOf
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.remember
import androidx.compose.runtime.setValue
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.draw.clip
import androidx.compose.ui.layout.ContentScale
import androidx.compose.ui.res.painterResource
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.text.style.TextOverflow
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import com.digitaltwin.armremote.R
import com.digitaltwin.armremote.transport.ConnectionState
import com.digitaltwin.armremote.transport.ScannedBluetoothDevice
import com.digitaltwin.armremote.transport.TransportKind
import com.digitaltwin.armremote.ui.theme.AccentBlue
import com.digitaltwin.armremote.ui.theme.AccentBlueBorder
import com.digitaltwin.armremote.ui.theme.AccentBlueSoft
import com.digitaltwin.armremote.ui.theme.AccentBlueText
import com.digitaltwin.armremote.ui.theme.BgApp
import com.digitaltwin.armremote.ui.theme.BgRaised
import com.digitaltwin.armremote.ui.theme.BgSurface
import com.digitaltwin.armremote.ui.theme.BorderHairline
import com.digitaltwin.armremote.ui.theme.BorderStrong
import com.digitaltwin.armremote.ui.theme.StatusErrSoft
import com.digitaltwin.armremote.ui.theme.StatusErrText
import com.digitaltwin.armremote.ui.theme.StatusOkSoft
import com.digitaltwin.armremote.ui.theme.StatusOkText
import com.digitaltwin.armremote.ui.theme.TabularReadoutSmall
import com.digitaltwin.armremote.ui.theme.TextMuted
import com.digitaltwin.armremote.ui.theme.TextPrimary
import com.digitaltwin.armremote.ui.theme.TextSecondary
import com.digitaltwin.armremote.update.UpdateStatus

@OptIn(ExperimentalMaterial3Api::class)
@Composable
fun ConnectionSheet(
    connectionState: ConnectionState,
    errorMessage: String?,
    wifiTwinHost: String,
    wifiEsp32Host: String,
    isScanningBle: Boolean,
    bleDevices: List<ScannedBluetoothDevice>,
    pairedBtDevices: List<ScannedBluetoothDevice>,
    hasBtPermissions: Boolean,
    onRequestBtPermissions: () -> Unit,
    onWifiTwinHostChange: (String) -> Unit,
    onWifiEsp32HostChange: (String) -> Unit,
    onConnectWifiTwin: (String) -> Unit,
    onConnectWifiEsp32: (String) -> Unit,
    onToggleBleScan: () -> Unit,
    onConnectBle: (ScannedBluetoothDevice) -> Unit,
    onRefreshPairedBt: () -> Unit,
    onConnectClassicBt: (ScannedBluetoothDevice) -> Unit,
    onDisconnect: () -> Unit,
    onDismiss: () -> Unit,
    updateStatus: UpdateStatus = UpdateStatus.Idle,
    currentVersionLabel: String = "",
    onCheckUpdates: () -> Unit = {},
    onDownloadUpdate: () -> Unit = {},
    onInstallUpdate: (String) -> Unit = {},
) {
    val sheetState = rememberModalBottomSheetState(skipPartiallyExpanded = true)
    ModalBottomSheet(
        onDismissRequest = onDismiss,
        sheetState = sheetState,
        containerColor = BgSurface,
        contentColor = TextPrimary,
        shape = RoundedCornerShape(topStart = 16.dp, topEnd = 16.dp),
    ) {
        ConnectionSheetContent(
            connectionState = connectionState,
            errorMessage = errorMessage,
            wifiTwinHost = wifiTwinHost,
            wifiEsp32Host = wifiEsp32Host,
            isScanningBle = isScanningBle,
            bleDevices = bleDevices,
            pairedBtDevices = pairedBtDevices,
            hasBtPermissions = hasBtPermissions,
            onRequestBtPermissions = onRequestBtPermissions,
            onWifiTwinHostChange = onWifiTwinHostChange,
            onWifiEsp32HostChange = onWifiEsp32HostChange,
            onConnectWifiTwin = onConnectWifiTwin,
            onConnectWifiEsp32 = onConnectWifiEsp32,
            onToggleBleScan = onToggleBleScan,
            onConnectBle = onConnectBle,
            onRefreshPairedBt = onRefreshPairedBt,
            onConnectClassicBt = onConnectClassicBt,
            onDisconnect = onDisconnect,
            updateStatus = updateStatus,
            currentVersionLabel = currentVersionLabel,
            onCheckUpdates = onCheckUpdates,
            onDownloadUpdate = onDownloadUpdate,
            onInstallUpdate = onInstallUpdate,
        )
    }
}

@Composable
fun ConnectionSheetContent(
    connectionState: ConnectionState,
    errorMessage: String?,
    wifiTwinHost: String,
    wifiEsp32Host: String,
    isScanningBle: Boolean,
    bleDevices: List<ScannedBluetoothDevice>,
    pairedBtDevices: List<ScannedBluetoothDevice>,
    hasBtPermissions: Boolean,
    onRequestBtPermissions: () -> Unit,
    onWifiTwinHostChange: (String) -> Unit,
    onWifiEsp32HostChange: (String) -> Unit,
    onConnectWifiTwin: (String) -> Unit,
    onConnectWifiEsp32: (String) -> Unit,
    onToggleBleScan: () -> Unit,
    onConnectBle: (ScannedBluetoothDevice) -> Unit,
    onRefreshPairedBt: () -> Unit,
    onConnectClassicBt: (ScannedBluetoothDevice) -> Unit,
    onDisconnect: () -> Unit,
    updateStatus: UpdateStatus = UpdateStatus.Idle,
    currentVersionLabel: String = "",
    onCheckUpdates: () -> Unit = {},
    onDownloadUpdate: () -> Unit = {},
    onInstallUpdate: (String) -> Unit = {},
) {
    var selectedTab by remember { mutableIntStateOf(0) } // 0=Wi-Fi, 1=BLE, 2=BT Classic
    var wifiSubMode by remember { mutableStateOf(TransportKind.WIFI_TWIN_WS) }
    val isConnectedOrConnecting =
        connectionState == ConnectionState.CONNECTED || connectionState == ConnectionState.CONNECTING

    Column(
        modifier = Modifier
            .fillMaxWidth()
            .verticalScroll(rememberScrollState())
            .padding(horizontal = 16.dp)
            .padding(bottom = 24.dp),
        verticalArrangement = Arrangement.spacedBy(12.dp),
    ) {
        Row(
            modifier = Modifier.fillMaxWidth(),
            horizontalArrangement = Arrangement.SpaceBetween,
            verticalAlignment = Alignment.CenterVertically,
        ) {
            Row(
                verticalAlignment = Alignment.CenterVertically,
                horizontalArrangement = Arrangement.spacedBy(8.dp),
            ) {
                Image(
                    painter = painterResource(R.drawable.app_logo),
                    contentDescription = "4-DOF Digital Twin logo",
                    contentScale = ContentScale.Crop,
                    modifier = Modifier
                        .size(24.dp)
                        .clip(RoundedCornerShape(4.dp))
                        .border(1.dp, BorderStrong, RoundedCornerShape(4.dp)),
                )
                Text(
                    text = "Connection",
                    fontSize = 16.sp,
                    fontWeight = FontWeight.SemiBold,
                    color = TextPrimary,
                )
            }
            if (isConnectedOrConnecting) {
                OutlinedButton(
                    onClick = onDisconnect,
                    modifier = Modifier.defaultMinSize(minHeight = 48.dp),
                    border = BorderStroke(1.dp, BorderStrong),
                    shape = RoundedCornerShape(6.dp),
                ) {
                    Text("Disconnect", fontSize = 12.sp, color = TextPrimary)
                }
            }
        }

        if (!errorMessage.isNullOrBlank()) {
            Surface(
                color = StatusErrSoft,
                shape = RoundedCornerShape(6.dp),
                border = BorderStroke(1.dp, StatusErrText.copy(alpha = 0.4f)),
                modifier = Modifier.fillMaxWidth(),
            ) {
                Text(
                    text = errorMessage,
                    fontSize = 12.sp,
                    color = StatusErrText,
                    modifier = Modifier.padding(10.dp),
                )
            }
        }

        // 3-tab transport selector
        Row(
            modifier = Modifier.fillMaxWidth(),
            horizontalArrangement = Arrangement.spacedBy(8.dp),
        ) {
            listOf("Wi-Fi", "BLE", "BT Classic").forEachIndexed { idx, title ->
                val selected = selectedTab == idx
                Surface(
                    modifier = Modifier
                        .weight(1f)
                        .height(48.dp)
                        .clickable { selectedTab = idx },
                    color = if (selected) AccentBlueSoft else BgRaised,
                    shape = RoundedCornerShape(6.dp),
                    border = BorderStroke(1.dp, if (selected) AccentBlueBorder else BorderHairline),
                ) {
                    Box(contentAlignment = Alignment.Center) {
                        Text(
                            text = title,
                            fontSize = 13.sp,
                            fontWeight = if (selected) FontWeight.SemiBold else FontWeight.Medium,
                            color = if (selected) AccentBlueText else TextSecondary,
                        )
                    }
                }
            }
        }

        HorizontalDivider(thickness = 1.dp, color = BorderHairline)

        when (selectedTab) {
            0 -> {
                Row(
                    modifier = Modifier.fillMaxWidth(),
                    horizontalArrangement = Arrangement.spacedBy(8.dp),
                ) {
                    listOf(
                        TransportKind.WIFI_TWIN_WS to "Digital Twin (WS)",
                        TransportKind.WIFI_ESP32_HTTP to "ESP32-C6 (HTTP)",
                    ).forEach { (kind, label) ->
                        val selected = wifiSubMode == kind
                        Surface(
                            modifier = Modifier
                                .weight(1f)
                                .height(48.dp)
                                .clickable { wifiSubMode = kind },
                            color = if (selected) BgRaised else BgApp,
                            shape = RoundedCornerShape(6.dp),
                            border = BorderStroke(1.dp, if (selected) BorderStrong else BorderHairline),
                        ) {
                            Box(contentAlignment = Alignment.Center) {
                                Text(
                                    text = label,
                                    fontSize = 12.sp,
                                    color = if (selected) TextPrimary else TextMuted,
                                )
                            }
                        }
                    }
                }

                val isTwin = wifiSubMode == TransportKind.WIFI_TWIN_WS
                val hostValue = if (isTwin) wifiTwinHost else wifiEsp32Host
                OutlinedTextField(
                    value = hostValue,
                    onValueChange = { if (isTwin) onWifiTwinHostChange(it) else onWifiEsp32HostChange(it) },
                    label = { Text(if (isTwin) "Twin Host : Port" else "ESP32 Host / IP") },
                    placeholder = { Text(if (isTwin) "192.168.0.191:5173" else "joint1.local") },
                    singleLine = true,
                    modifier = Modifier.fillMaxWidth(),
                    colors = OutlinedTextFieldDefaults.colors(
                        focusedBorderColor = AccentBlue,
                        unfocusedBorderColor = BorderHairline,
                        focusedTextColor = TextPrimary,
                        unfocusedTextColor = TextPrimary,
                        focusedContainerColor = BgApp,
                        unfocusedContainerColor = BgApp,
                    ),
                )

                Button(
                    onClick = {
                        if (isTwin) onConnectWifiTwin(wifiTwinHost) else onConnectWifiEsp32(wifiEsp32Host)
                    },
                    modifier = Modifier
                        .fillMaxWidth()
                        .height(48.dp),
                    shape = RoundedCornerShape(6.dp),
                    colors = ButtonDefaults.buttonColors(containerColor = AccentBlue),
                ) {
                    Text(
                        text = if (connectionState == ConnectionState.ERROR) "Retry Connect" else "Connect",
                        fontSize = 14.sp,
                        fontWeight = FontWeight.SemiBold,
                        color = TextPrimary,
                    )
                }
            }

            1 -> {
                if (!hasBtPermissions) {
                    PermissionPrompt(
                        message = "Bluetooth scan and connect permissions are required to discover BLE robots.",
                        onGrant = onRequestBtPermissions,
                    )
                } else {
                    Row(
                        modifier = Modifier.fillMaxWidth(),
                        horizontalArrangement = Arrangement.spacedBy(8.dp),
                        verticalAlignment = Alignment.CenterVertically,
                    ) {
                        Button(
                            onClick = onToggleBleScan,
                            modifier = Modifier
                                .weight(1f)
                                .height(48.dp),
                            shape = RoundedCornerShape(6.dp),
                            colors = ButtonDefaults.buttonColors(
                                containerColor = if (isScanningBle) BgRaised else AccentBlue,
                            ),
                        ) {
                            Text(
                                text = if (isScanningBle) "Stop Scan" else "Scan BLE Devices",
                                fontSize = 13.sp,
                                fontWeight = FontWeight.SemiBold,
                                color = TextPrimary,
                            )
                        }
                    }

                    if (isScanningBle) {
                        LinearProgressIndicator(
                            modifier = Modifier.fillMaxWidth(),
                            color = AccentBlue,
                            trackColor = BgRaised,
                        )
                    }

                    if (bleDevices.isEmpty()) {
                        EmptyStateRow(
                            if (isScanningBle) "Scanning for Nordic UART Service (NUS) devices…"
                            else "No BLE devices found yet. Tap Scan to discover nearby hardware.",
                        )
                    } else {
                        Column(modifier = Modifier.fillMaxWidth()) {
                            bleDevices.forEach { dev ->
                                DeviceRow(
                                    device = dev,
                                    onClick = { onConnectBle(dev) },
                                )
                                HorizontalDivider(thickness = 1.dp, color = BorderHairline)
                            }
                        }
                    }
                }
            }

            2 -> {
                if (!hasBtPermissions) {
                    PermissionPrompt(
                        message = "Bluetooth connect permission is required to list paired SPP devices.",
                        onGrant = onRequestBtPermissions,
                    )
                } else {
                    OutlinedButton(
                        onClick = onRefreshPairedBt,
                        modifier = Modifier
                            .fillMaxWidth()
                            .height(48.dp),
                        border = BorderStroke(1.dp, BorderStrong),
                        shape = RoundedCornerShape(6.dp),
                    ) {
                        Text("Refresh Paired Devices", fontSize = 13.sp, color = TextPrimary)
                    }

                    if (pairedBtDevices.isEmpty()) {
                        EmptyStateRow("No paired Bluetooth devices found. Pair your PC, ESP32, or HC-05 in Android Bluetooth settings first.")
                    } else {
                        Column(modifier = Modifier.fillMaxWidth()) {
                            pairedBtDevices.forEach { dev ->
                                DeviceRow(
                                    device = dev,
                                    onClick = { onConnectClassicBt(dev) },
                                )
                                HorizontalDivider(thickness = 1.dp, color = BorderHairline)
                            }
                        }
                    }
                }
            }
        }

        if (currentVersionLabel.isNotEmpty()) {
            HorizontalDivider(thickness = 1.dp, color = BorderHairline)
            AppUpdateSection(
                currentVersionLabel = currentVersionLabel,
                updateStatus = updateStatus,
                onCheckUpdates = onCheckUpdates,
                onDownloadUpdate = onDownloadUpdate,
                onInstallUpdate = onInstallUpdate,
            )
        }
    }
}

@Composable
private fun AppUpdateSection(
    currentVersionLabel: String,
    updateStatus: UpdateStatus,
    onCheckUpdates: () -> Unit,
    onDownloadUpdate: () -> Unit,
    onInstallUpdate: (String) -> Unit,
) {
    Column(
        modifier = Modifier.fillMaxWidth(),
        verticalArrangement = Arrangement.spacedBy(8.dp),
    ) {
        Row(
            modifier = Modifier.fillMaxWidth(),
            horizontalArrangement = Arrangement.SpaceBetween,
            verticalAlignment = Alignment.CenterVertically,
        ) {
            Text(
                text = "App Update",
                fontSize = 13.sp,
                fontWeight = FontWeight.SemiBold,
                color = TextPrimary,
            )
            Text(
                text = currentVersionLabel,
                style = TabularReadoutSmall.copy(color = TextMuted),
            )
        }

        val statusText = when (updateStatus) {
            UpdateStatus.Idle -> "GitHub Releases OTA (SHA-256 verified)"
            UpdateStatus.Checking -> "Checking GitHub Releases…"
            is UpdateStatus.UpToDate -> "Up to date"
            is UpdateStatus.Available -> "Update available: v${updateStatus.release.versionName}"
            is UpdateStatus.Downloading -> "Downloading v${updateStatus.release.versionName} · ${updateStatus.progressPercent}%"
            is UpdateStatus.Verifying -> "Verifying SHA-256 checksum…"
            is UpdateStatus.ReadyToInstall -> "Ready to install v${updateStatus.release.versionName}"
            is UpdateStatus.Error -> updateStatus.message
        }
        val statusColor = when (updateStatus) {
            is UpdateStatus.UpToDate -> StatusOkText
            is UpdateStatus.Available, is UpdateStatus.ReadyToInstall -> AccentBlueText
            is UpdateStatus.Error -> StatusErrText
            else -> TextSecondary
        }

        Text(
            text = statusText,
            fontSize = 12.sp,
            color = statusColor,
        )

        when (updateStatus) {
            UpdateStatus.Checking, is UpdateStatus.Verifying -> {
                LinearProgressIndicator(
                    modifier = Modifier.fillMaxWidth(),
                    color = AccentBlue,
                    trackColor = BgRaised,
                )
            }
            is UpdateStatus.Downloading -> {
                LinearProgressIndicator(
                    progress = { updateStatus.progressPercent.coerceIn(0, 100) / 100f },
                    modifier = Modifier.fillMaxWidth(),
                    color = AccentBlue,
                    trackColor = BgRaised,
                )
            }
            is UpdateStatus.Available -> {
                Button(
                    onClick = onDownloadUpdate,
                    modifier = Modifier
                        .fillMaxWidth()
                        .height(48.dp),
                    shape = RoundedCornerShape(6.dp),
                    colors = ButtonDefaults.buttonColors(containerColor = AccentBlue),
                ) {
                    Text(
                        text = "Download v${updateStatus.release.versionName}",
                        fontSize = 13.sp,
                        fontWeight = FontWeight.SemiBold,
                        color = TextPrimary,
                    )
                }
            }
            is UpdateStatus.ReadyToInstall -> {
                Button(
                    onClick = { onInstallUpdate(updateStatus.apkFilePath) },
                    modifier = Modifier
                        .fillMaxWidth()
                        .height(48.dp),
                    shape = RoundedCornerShape(6.dp),
                    colors = ButtonDefaults.buttonColors(containerColor = AccentBlue),
                ) {
                    Text(
                        text = "Install v${updateStatus.release.versionName}",
                        fontSize = 13.sp,
                        fontWeight = FontWeight.SemiBold,
                        color = TextPrimary,
                    )
                }
            }
            UpdateStatus.Idle, is UpdateStatus.UpToDate, is UpdateStatus.Error -> {
                OutlinedButton(
                    onClick = onCheckUpdates,
                    modifier = Modifier
                        .fillMaxWidth()
                        .height(48.dp),
                    border = BorderStroke(1.dp, BorderStrong),
                    shape = RoundedCornerShape(6.dp),
                ) {
                    Text("Check for Updates", fontSize = 13.sp, color = TextPrimary)
                }
            }
        }
    }
}

@Composable
private fun PermissionPrompt(
    message: String,
    onGrant: () -> Unit,
) {
    Column(
        modifier = Modifier
            .fillMaxWidth()
            .padding(vertical = 8.dp),
        verticalArrangement = Arrangement.spacedBy(10.dp),
    ) {
        Text(text = message, fontSize = 12.sp, color = TextSecondary)
        Button(
            onClick = onGrant,
            modifier = Modifier
                .fillMaxWidth()
                .height(48.dp),
            shape = RoundedCornerShape(6.dp),
            colors = ButtonDefaults.buttonColors(containerColor = AccentBlue),
        ) {
            Text("Grant Bluetooth Permissions", fontSize = 13.sp, color = TextPrimary)
        }
    }
}

@Composable
private fun EmptyStateRow(text: String) {
    Box(
        modifier = Modifier
            .fillMaxWidth()
            .padding(vertical = 20.dp),
        contentAlignment = Alignment.Center,
    ) {
        Text(text = text, fontSize = 12.sp, color = TextMuted)
    }
}

@Composable
private fun DeviceRow(
    device: ScannedBluetoothDevice,
    onClick: () -> Unit,
) {
    Row(
        modifier = Modifier
            .fillMaxWidth()
            .defaultMinSize(minHeight = 52.dp)
            .clickable(onClick = onClick)
            .padding(vertical = 8.dp),
        verticalAlignment = Alignment.CenterVertically,
    ) {
        Column(modifier = Modifier.weight(1f)) {
            Text(
                text = device.name,
                fontSize = 13.sp,
                fontWeight = FontWeight.Medium,
                color = TextPrimary,
                maxLines = 1,
                overflow = TextOverflow.Ellipsis,
            )
            Text(
                text = device.address,
                style = TabularReadoutSmall.copy(color = TextMuted),
            )
        }
        if (device.hasNusUuid) {
            Spacer(Modifier.width(8.dp))
            Box(
                modifier = Modifier
                    .background(StatusOkSoft, RoundedCornerShape(4.dp))
                    .padding(horizontal = 6.dp, vertical = 2.dp),
            ) {
                Text(
                    text = "NUS",
                    fontSize = 10.sp,
                    fontWeight = FontWeight.SemiBold,
                    color = StatusOkText,
                )
            }
        }
        if (device.rssi != null) {
            Spacer(Modifier.width(8.dp))
            Text(
                text = "${device.rssi} dBm",
                style = TabularReadoutSmall.copy(color = TextSecondary),
            )
        }
    }
}
