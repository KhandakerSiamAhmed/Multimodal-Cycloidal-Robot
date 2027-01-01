package com.digitaltwin.armremote.transport

import android.annotation.SuppressLint
import android.bluetooth.BluetoothAdapter
import android.bluetooth.BluetoothManager
import android.bluetooth.BluetoothSocket
import android.content.Context
import kotlinx.coroutines.CoroutineScope
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.Job
import kotlinx.coroutines.SupervisorJob
import kotlinx.coroutines.flow.MutableSharedFlow
import kotlinx.coroutines.flow.MutableStateFlow
import kotlinx.coroutines.flow.SharedFlow
import kotlinx.coroutines.flow.StateFlow
import kotlinx.coroutines.flow.asSharedFlow
import kotlinx.coroutines.flow.asStateFlow
import kotlinx.coroutines.isActive
import kotlinx.coroutines.launch
import java.io.BufferedReader
import java.io.InputStreamReader
import java.io.OutputStream
import java.util.UUID

/**
 * Bluetooth Classic SPP (RFCOMM) transport for HC-05, ESP32 Classic,
 * or Windows PC Incoming Bluetooth COM port (via Digital Twin Web Serial).
 */
@SuppressLint("MissingPermission")
class BluetoothClassicSppTransport(
    context: Context,
) : RobotTransport {
    override val kind: TransportKind = TransportKind.BT_CLASSIC_SPP

    private val bluetoothManager =
        context.getSystemService(Context.BLUETOOTH_SERVICE) as? BluetoothManager
    private val adapter: BluetoothAdapter? get() = bluetoothManager?.adapter
    private val scope = CoroutineScope(SupervisorJob() + Dispatchers.IO)

    private val _connectionState = MutableStateFlow(ConnectionState.DISCONNECTED)
    override val connectionState: StateFlow<ConnectionState> = _connectionState.asStateFlow()

    private val _errorMessage = MutableStateFlow<String?>(null)
    override val errorMessage: StateFlow<String?> = _errorMessage.asStateFlow()

    private val _latencyMs = MutableStateFlow<Int?>(null)
    override val latencyMs: StateFlow<Int?> = _latencyMs.asStateFlow()

    private val _incomingLines = MutableSharedFlow<String>(extraBufferCapacity = 64)
    override val incomingLines: SharedFlow<String> = _incomingLines.asSharedFlow()

    private var socket: BluetoothSocket? = null
    private var outputStream: OutputStream? = null
    private var ioJob: Job? = null

    fun listPairedDevices(): List<ScannedBluetoothDevice> {
        val btAdapter = adapter ?: return emptyList()
        return try {
            btAdapter.bondedDevices.orEmpty().map { dev ->
                ScannedBluetoothDevice(
                    name = dev.name ?: "Paired Device",
                    address = dev.address,
                )
            }.sortedBy { it.name.lowercase() }
        } catch (_: Exception) {
            emptyList()
        }
    }

    fun connect(address: String) {
        disconnect()
        val btAdapter = adapter
        if (btAdapter == null || !btAdapter.isEnabled) {
            _connectionState.value = ConnectionState.ERROR
            _errorMessage.value = "Bluetooth is turned off."
            return
        }

        _connectionState.value = ConnectionState.CONNECTING
        _errorMessage.value = null

        ioJob = scope.launch {
            try {
                val device = btAdapter.getRemoteDevice(address)
                val rfcomm = device.createRfcommSocketToServiceRecord(SPP_UUID)
                btAdapter.cancelDiscovery()
                rfcomm.connect()

                socket = rfcomm
                outputStream = rfcomm.outputStream
                _connectionState.value = ConnectionState.CONNECTED
                _errorMessage.value = null

                val reader = BufferedReader(InputStreamReader(rfcomm.inputStream, Charsets.UTF_8))
                while (isActive) {
                    val line = reader.readLine() ?: break
                    if (line.isNotBlank()) {
                        _incomingLines.tryEmit(line.trim())
                    }
                }
                if (_connectionState.value == ConnectionState.CONNECTED) {
                    _connectionState.value = ConnectionState.DISCONNECTED
                }
            } catch (e: Exception) {
                if (isActive) {
                    _connectionState.value = ConnectionState.ERROR
                    _errorMessage.value = e.message ?: "Bluetooth SPP connection failed."
                }
            } finally {
                closeSocket()
            }
        }
    }

    override fun sendLine(line: String): Boolean {
        val stream = outputStream ?: return false
        scope.launch {
            try {
                synchronized(this@BluetoothClassicSppTransport) {
                    stream.write("$line\n".toByteArray(Charsets.UTF_8))
                    stream.flush()
                }
            } catch (_: Exception) {
                // Reader coroutine handles disconnect
            }
        }
        return true
    }

    private fun closeSocket() {
        try {
            outputStream?.close()
        } catch (_: Exception) {
        }
        try {
            socket?.close()
        } catch (_: Exception) {
        }
        outputStream = null
        socket = null
    }

    override fun disconnect() {
        ioJob?.cancel()
        ioJob = null
        closeSocket()
        _connectionState.value = ConnectionState.DISCONNECTED
        _latencyMs.value = null
    }

    companion object {
        val SPP_UUID: UUID = UUID.fromString("00001101-0000-1000-8000-00805F9B34FB")
    }
}
