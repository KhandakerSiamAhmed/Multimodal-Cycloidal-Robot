package com.digitaltwin.armremote.data

import android.content.Context
import com.digitaltwin.armremote.transport.TransportKind

class ConnectionPreferences(context: Context) {
    private val prefs = context.getSharedPreferences("arm_remote_prefs", Context.MODE_PRIVATE)

    var wifiTwinHost: String
        get() = prefs.getString(KEY_WIFI_TWIN_HOST, "192.168.0.191:5173") ?: "192.168.0.191:5173"
        set(value) = prefs.edit().putString(KEY_WIFI_TWIN_HOST, value.trim()).apply()

    var wifiEsp32Host: String
        get() = prefs.getString(KEY_WIFI_ESP32_HOST, "joint1.local") ?: "joint1.local"
        set(value) = prefs.edit().putString(KEY_WIFI_ESP32_HOST, value.trim()).apply()

    var lastTransport: TransportKind
        get() {
            val raw = prefs.getString(KEY_TRANSPORT, TransportKind.WIFI_TWIN_WS.name)
            return TransportKind.entries.firstOrNull { it.name == raw }
                ?: TransportKind.WIFI_TWIN_WS
        }
        set(value) = prefs.edit().putString(KEY_TRANSPORT, value.name).apply()

    var lastBtAddress: String?
        get() = prefs.getString(KEY_BT_ADDRESS, null)
        set(value) = prefs.edit().putString(KEY_BT_ADDRESS, value).apply()

    companion object {
        private const val KEY_WIFI_TWIN_HOST = "wifi_twin_host"
        private const val KEY_WIFI_ESP32_HOST = "wifi_esp32_host"
        private const val KEY_TRANSPORT = "last_transport"
        private const val KEY_BT_ADDRESS = "last_bt_address"
    }
}
