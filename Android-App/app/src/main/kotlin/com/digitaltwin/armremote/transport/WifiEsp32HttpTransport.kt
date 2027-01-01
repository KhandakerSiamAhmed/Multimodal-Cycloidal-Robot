package com.digitaltwin.armremote.transport

import kotlinx.coroutines.CoroutineScope
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.Job
import kotlinx.coroutines.SupervisorJob
import kotlinx.coroutines.delay
import kotlinx.coroutines.flow.MutableSharedFlow
import kotlinx.coroutines.flow.MutableStateFlow
import kotlinx.coroutines.flow.SharedFlow
import kotlinx.coroutines.flow.StateFlow
import kotlinx.coroutines.flow.asSharedFlow
import kotlinx.coroutines.flow.asStateFlow
import kotlinx.coroutines.isActive
import kotlinx.coroutines.launch
import okhttp3.MediaType.Companion.toMediaType
import okhttp3.OkHttpClient
import okhttp3.Request
import okhttp3.RequestBody.Companion.toRequestBody
import java.util.concurrent.TimeUnit

/**
 * Direct Wi-Fi HTTP transport compatible with the ESP32-C6 firmware:
 *   - Polls GET /status (falls back to /angle on 404) at ~20 Hz
 *   - Sends POST /api/zero on {"type":"home"}
 *   - Sends POST /api/cmd with the JSON payload for all other commands
 */
class WifiEsp32HttpTransport(
    rawHost: String,
    private val pollIntervalMs: Long = 50L,
) : RobotTransport {
    override val kind: TransportKind = TransportKind.WIFI_ESP32_HTTP

    private val baseUrl: String = normalizeBaseUrl(rawHost)
    private val scope = CoroutineScope(SupervisorJob() + Dispatchers.IO)
    private val client = OkHttpClient.Builder()
        .connectTimeout(3, TimeUnit.SECONDS)
        .readTimeout(3, TimeUnit.SECONDS)
        .build()

    private val _connectionState = MutableStateFlow(ConnectionState.CONNECTING)
    override val connectionState: StateFlow<ConnectionState> = _connectionState.asStateFlow()

    private val _errorMessage = MutableStateFlow<String?>(null)
    override val errorMessage: StateFlow<String?> = _errorMessage.asStateFlow()

    private val _latencyMs = MutableStateFlow<Int?>(null)
    override val latencyMs: StateFlow<Int?> = _latencyMs.asStateFlow()

    private val _incomingLines = MutableSharedFlow<String>(extraBufferCapacity = 32)
    override val incomingLines: SharedFlow<String> = _incomingLines.asSharedFlow()

    private var pollJob: Job? = null
    private var useStatusEndpoint = true

    init {
        startPolling()
    }

    private fun startPolling() {
        _connectionState.value = ConnectionState.CONNECTING
        _errorMessage.value = null
        pollJob = scope.launch {
            while (isActive) {
                val t0 = System.currentTimeMillis()
                try {
                    val endpoint = if (useStatusEndpoint) "/status" else "/angle"
                    val req = Request.Builder().url("$baseUrl$endpoint").get().build()
                    client.newCall(req).execute().use { res ->
                        if (res.code == 404 && useStatusEndpoint) {
                            useStatusEndpoint = false
                            return@use
                        }
                        if (!res.isSuccessful) {
                            _connectionState.value = ConnectionState.ERROR
                            _errorMessage.value = "HTTP ${res.code} from $baseUrl$endpoint"
                            return@use
                        }
                        val body = res.body?.string().orEmpty()
                        if (body.isNotBlank()) {
                            _connectionState.value = ConnectionState.CONNECTED
                            _errorMessage.value = null
                            _latencyMs.value = (System.currentTimeMillis() - t0).toInt()
                            _incomingLines.tryEmit(body)
                        }
                    }
                } catch (e: Exception) {
                    if (isActive) {
                        _connectionState.value = ConnectionState.ERROR
                        _errorMessage.value = e.message ?: "Cannot reach $baseUrl"
                        _latencyMs.value = null
                    }
                }
                delay(pollIntervalMs)
            }
        }
    }

    override fun sendLine(line: String): Boolean {
        scope.launch {
            try {
                val isHome = line.contains("\"type\":\"home\"")
                val url = if (isHome) "$baseUrl/api/zero" else "$baseUrl/api/cmd"
                val body = line.toRequestBody(JSON_MEDIA_TYPE)
                val req = Request.Builder().url(url).post(body).build()
                client.newCall(req).execute().close()
            } catch (_: Exception) {
                // Next poll will surface connection errors
            }
        }
        return true
    }

    override fun disconnect() {
        pollJob?.cancel()
        pollJob = null
        _connectionState.value = ConnectionState.DISCONNECTED
        _latencyMs.value = null
    }

    companion object {
        private val JSON_MEDIA_TYPE = "application/json; charset=utf-8".toMediaType()

        fun normalizeBaseUrl(raw: String): String {
            val s = raw.trim().removeSuffix("/")
            if (s.isEmpty()) return "http://joint1.local"
            return if (s.startsWith("http://", ignoreCase = true) || s.startsWith("https://", ignoreCase = true)) {
                s
            } else {
                "http://$s"
            }
        }
    }
}
