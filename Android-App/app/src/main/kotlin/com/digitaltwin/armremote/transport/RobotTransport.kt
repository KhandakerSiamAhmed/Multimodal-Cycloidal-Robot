package com.digitaltwin.armremote.transport

import kotlinx.coroutines.flow.SharedFlow
import kotlinx.coroutines.flow.StateFlow

enum class TransportKind(val label: String) {
    WIFI_TWIN_WS("Wi-Fi WS"),
    WIFI_ESP32_HTTP("Wi-Fi HTTP"),
    BLE_NUS("BLE"),
    BT_CLASSIC_SPP("BT SPP"),
}

enum class ConnectionState {
    DISCONNECTED,
    CONNECTING,
    CONNECTED,
    ERROR,
}

data class ScannedBluetoothDevice(
    val name: String,
    val address: String,
    val rssi: Int? = null,
    val hasNusUuid: Boolean = false,
)

interface RobotTransport {
    val kind: TransportKind
    val connectionState: StateFlow<ConnectionState>
    val errorMessage: StateFlow<String?>
    val latencyMs: StateFlow<Int?>
    val incomingLines: SharedFlow<String>

    fun sendLine(line: String): Boolean
    fun disconnect()
}
