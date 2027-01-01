package com.digitaltwin.armremote.transport

import com.digitaltwin.armremote.protocol.RemoteCommand
import com.digitaltwin.armremote.protocol.RobotProtocol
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
import okhttp3.OkHttpClient
import okhttp3.Request
import okhttp3.Response
import okhttp3.WebSocket
import okhttp3.WebSocketListener
import java.util.concurrent.TimeUnit

class WifiWsTransport(
    private val rawHost: String,
) : RobotTransport {
    override val kind: TransportKind = TransportKind.WIFI_TWIN_WS

    private val scope = CoroutineScope(SupervisorJob() + Dispatchers.IO)
    private val client = OkHttpClient.Builder()
        .connectTimeout(5, TimeUnit.SECONDS)
        .readTimeout(0, TimeUnit.MILLISECONDS)
        .pingInterval(20, TimeUnit.SECONDS)
        .build()

    private val _connectionState = MutableStateFlow(ConnectionState.CONNECTING)
    override val connectionState: StateFlow<ConnectionState> = _connectionState.asStateFlow()

    private val _errorMessage = MutableStateFlow<String?>(null)
    override val errorMessage: StateFlow<String?> = _errorMessage.asStateFlow()

    private val _latencyMs = MutableStateFlow<Int?>(null)
    override val latencyMs: StateFlow<Int?> = _latencyMs.asStateFlow()

    private val _incomingLines = MutableSharedFlow<String>(extraBufferCapacity = 64)
    override val incomingLines: SharedFlow<String> = _incomingLines.asSharedFlow()

    private var webSocket: WebSocket? = null
    private var pingJob: Job? = null
    private var closedByUser = false

    val normalizedUrl: String = normalizeWsUrl(rawHost)

    init {
        connect()
    }

    private fun connect() {
        _connectionState.value = ConnectionState.CONNECTING
        _errorMessage.value = null
        val request = try {
            Request.Builder().url(normalizedUrl).build()
        } catch (e: Exception) {
            _connectionState.value = ConnectionState.ERROR
            _errorMessage.value = "Invalid address: ${e.message ?: rawHost}"
            return
        }

        webSocket = client.newWebSocket(
            request,
            object : WebSocketListener() {
                override fun onOpen(webSocket: WebSocket, response: Response) {
                    _connectionState.value = ConnectionState.CONNECTED
                    _errorMessage.value = null
                    sendPing()
                    startPingLoop()
                }

                override fun onMessage(webSocket: WebSocket, text: String) {
                    val pongTs = RobotProtocol.parsePongTimestamp(text)
                    if (pongTs != null) {
                        val rtt = (System.currentTimeMillis() - pongTs).coerceAtLeast(0L)
                        _latencyMs.value = rtt.toInt()
                        return
                    }
                    _incomingLines.tryEmit(text)
                }

                override fun onClosing(webSocket: WebSocket, code: Int, reason: String) {
                    webSocket.close(code, reason)
                }

                override fun onClosed(webSocket: WebSocket, code: Int, reason: String) {
                    pingJob?.cancel()
                    if (!closedByUser) {
                        _connectionState.value = ConnectionState.DISCONNECTED
                    }
                    _latencyMs.value = null
                }

                override fun onFailure(webSocket: WebSocket, t: Throwable, response: Response?) {
                    pingJob?.cancel()
                    if (!closedByUser) {
                        _connectionState.value = ConnectionState.ERROR
                        _errorMessage.value = t.message ?: "Unable to reach $normalizedUrl"
                    }
                    _latencyMs.value = null
                }
            },
        )
    }

    private fun startPingLoop() {
        pingJob?.cancel()
        pingJob = scope.launch {
            while (isActive) {
                delay(4000L)
                sendPing()
            }
        }
    }

    private fun sendPing() {
        sendLine(RobotProtocol.encodeCommand(RemoteCommand.Ping(System.currentTimeMillis())))
    }

    override fun sendLine(line: String): Boolean {
        val ws = webSocket ?: return false
        return ws.send(line)
    }

    override fun disconnect() {
        closedByUser = true
        pingJob?.cancel()
        webSocket?.close(1000, "Client disconnect")
        webSocket = null
        _connectionState.value = ConnectionState.DISCONNECTED
        _latencyMs.value = null
    }

    companion object {
        fun normalizeWsUrl(raw: String): String {
            var s = raw.trim().removeSuffix("/")
            if (s.isEmpty()) s = "192.168.0.191:5173"
            if (s.startsWith("http://", ignoreCase = true)) {
                s = "ws://" + s.substring(7)
            } else if (s.startsWith("https://", ignoreCase = true)) {
                s = "wss://" + s.substring(8)
            } else if (!s.startsWith("ws://", ignoreCase = true) && !s.startsWith("wss://", ignoreCase = true)) {
                s = "ws://$s"
            }

            // Append :5173 when host has no explicit port
            val schemeEnd = s.indexOf("://") + 3
            val pathStart = s.indexOf('/', schemeEnd).let { if (it == -1) s.length else it }
            val authority = s.substring(schemeEnd, pathStart)
            val pathAndQuery = s.substring(pathStart)
            val finalAuthority = if (':' !in authority) "$authority:5173" else authority

            return if (pathAndQuery.isEmpty()) {
                "${s.substring(0, schemeEnd)}$finalAuthority/ws/remote?role=controller"
            } else if (pathAndQuery.contains("/ws/remote")) {
                "${s.substring(0, schemeEnd)}$finalAuthority$pathAndQuery"
            } else {
                "${s.substring(0, schemeEnd)}$finalAuthority${pathAndQuery.removeSuffix("/")}/ws/remote?role=controller"
            }
        }
    }
}
