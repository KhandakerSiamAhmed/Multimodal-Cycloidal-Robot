package com.digitaltwin.armremote.transport

import android.annotation.SuppressLint
import android.bluetooth.BluetoothAdapter
import android.bluetooth.BluetoothDevice
import android.bluetooth.BluetoothGatt
import android.bluetooth.BluetoothGattCallback
import android.bluetooth.BluetoothGattCharacteristic
import android.bluetooth.BluetoothGattDescriptor
import android.bluetooth.BluetoothManager
import android.bluetooth.BluetoothProfile
import android.bluetooth.le.ScanCallback
import android.bluetooth.le.ScanResult
import android.bluetooth.le.ScanSettings
import android.content.Context
import android.os.Build
import kotlinx.coroutines.flow.MutableSharedFlow
import kotlinx.coroutines.flow.MutableStateFlow
import kotlinx.coroutines.flow.SharedFlow
import kotlinx.coroutines.flow.StateFlow
import kotlinx.coroutines.flow.asSharedFlow
import kotlinx.coroutines.flow.asStateFlow
import java.util.UUID
import java.util.concurrent.ConcurrentLinkedQueue
import java.util.concurrent.atomic.AtomicBoolean

/**
 * Bluetooth LE Nordic UART Service (NUS) transport for ESP32-C6 / future robot firmware.
 * Uses newline-delimited JSON frames with MTU-aware chunking.
 */
@SuppressLint("MissingPermission")
class BleNusTransport(
    private val context: Context,
) : RobotTransport {
    override val kind: TransportKind = TransportKind.BLE_NUS

    private val bluetoothManager =
        context.getSystemService(Context.BLUETOOTH_SERVICE) as? BluetoothManager
    private val adapter: BluetoothAdapter? get() = bluetoothManager?.adapter

    private val _connectionState = MutableStateFlow(ConnectionState.DISCONNECTED)
    override val connectionState: StateFlow<ConnectionState> = _connectionState.asStateFlow()

    private val _errorMessage = MutableStateFlow<String?>(null)
    override val errorMessage: StateFlow<String?> = _errorMessage.asStateFlow()

    private val _latencyMs = MutableStateFlow<Int?>(null)
    override val latencyMs: StateFlow<Int?> = _latencyMs.asStateFlow()

    private val _incomingLines = MutableSharedFlow<String>(extraBufferCapacity = 64)
    override val incomingLines: SharedFlow<String> = _incomingLines.asSharedFlow()

    private var gatt: BluetoothGatt? = null
    private var rxChar: BluetoothGattCharacteristic? = null
    private var maxChunkBytes = 20
    private val writeQueue = ConcurrentLinkedQueue<ByteArray>()
    private val writeInFlight = AtomicBoolean(false)
    private val rxLineBuffer = StringBuilder()

    private var scanCallback: ScanCallback? = null

    fun isBluetoothEnabled(): Boolean = adapter?.isEnabled == true

    fun startScan(
        onDeviceFound: (ScannedBluetoothDevice) -> Unit,
        onError: (String) -> Unit,
    ) {
        val btAdapter = adapter
        if (btAdapter == null || !btAdapter.isEnabled) {
            onError("Bluetooth is turned off.")
            return
        }
        val scanner = btAdapter.bluetoothLeScanner
        if (scanner == null) {
            onError("BLE scanner unavailable on this device.")
            return
        }
        stopScan()

        val cb = object : ScanCallback() {
            override fun onScanResult(callbackType: Int, result: ScanResult) {
                val device = result.device ?: return
                val hasNus = result.scanRecord?.serviceUuids?.any {
                    it.uuid.equals(NUS_SERVICE_UUID)
                } == true
                val name = result.scanRecord?.deviceName ?: device.name ?: "Unnamed BLE"
                onDeviceFound(
                    ScannedBluetoothDevice(
                        name = name,
                        address = device.address,
                        rssi = result.rssi,
                        hasNusUuid = hasNus,
                    ),
                )
            }

            override fun onScanFailed(errorCode: Int) {
                onError("BLE scan failed (code $errorCode).")
            }
        }
        scanCallback = cb
        val settings = ScanSettings.Builder()
            .setScanMode(ScanSettings.SCAN_MODE_LOW_LATENCY)
            .build()
        scanner.startScan(null, settings, cb)
    }

    fun stopScan() {
        val cb = scanCallback ?: return
        scanCallback = null
        try {
            adapter?.bluetoothLeScanner?.stopScan(cb)
        } catch (_: Exception) {
            // Ignore
        }
    }

    fun connect(address: String) {
        stopScan()
        disconnect()
        val btAdapter = adapter
        if (btAdapter == null || !btAdapter.isEnabled) {
            _connectionState.value = ConnectionState.ERROR
            _errorMessage.value = "Bluetooth is turned off."
            return
        }
        val device: BluetoothDevice = try {
            btAdapter.getRemoteDevice(address)
        } catch (e: Exception) {
            _connectionState.value = ConnectionState.ERROR
            _errorMessage.value = "Invalid BLE address: $address"
            return
        }

        _connectionState.value = ConnectionState.CONNECTING
        _errorMessage.value = null
        rxLineBuffer.clear()
        writeQueue.clear()
        writeInFlight.set(false)

        gatt = device.connectGatt(context, false, gattCallback, BluetoothDevice.TRANSPORT_LE)
    }

    private val gattCallback = object : BluetoothGattCallback() {
        override fun onConnectionStateChange(g: BluetoothGatt, status: Int, newState: Int) {
            if (status != BluetoothGatt.GATT_SUCCESS) {
                _connectionState.value = ConnectionState.ERROR
                _errorMessage.value = "BLE connection error (status $status)."
                closeGatt()
                return
            }
            when (newState) {
                BluetoothProfile.STATE_CONNECTED -> {
                    g.requestMtu(247)
                }
                BluetoothProfile.STATE_DISCONNECTED -> {
                    _connectionState.value = ConnectionState.DISCONNECTED
                    closeGatt()
                }
            }
        }

        override fun onMtuChanged(g: BluetoothGatt, mtu: Int, status: Int) {
            maxChunkBytes = if (status == BluetoothGatt.GATT_SUCCESS && mtu > 23) {
                (mtu - 3).coerceAtMost(244)
            } else {
                20
            }
            g.discoverServices()
        }

        override fun onServicesDiscovered(g: BluetoothGatt, status: Int) {
            if (status != BluetoothGatt.GATT_SUCCESS) {
                _connectionState.value = ConnectionState.ERROR
                _errorMessage.value = "BLE service discovery failed ($status)."
                closeGatt()
                return
            }
            val service = g.getService(NUS_SERVICE_UUID)
            if (service == null) {
                _connectionState.value = ConnectionState.ERROR
                _errorMessage.value = "Device does not expose Nordic UART Service (NUS)."
                closeGatt()
                return
            }
            rxChar = service.getCharacteristic(NUS_RX_CHAR_UUID)
            val txChar = service.getCharacteristic(NUS_TX_CHAR_UUID)
            if (rxChar == null || txChar == null) {
                _connectionState.value = ConnectionState.ERROR
                _errorMessage.value = "NUS RX/TX characteristics missing."
                closeGatt()
                return
            }

            g.setCharacteristicNotification(txChar, true)
            val cccd = txChar.getDescriptor(CCCD_UUID)
            if (cccd != null) {
                if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.TIRAMISU) {
                    g.writeDescriptor(cccd, BluetoothGattDescriptor.ENABLE_NOTIFICATION_VALUE)
                } else {
                    @Suppress("DEPRECATION")
                    cccd.value = BluetoothGattDescriptor.ENABLE_NOTIFICATION_VALUE
                    @Suppress("DEPRECATION")
                    g.writeDescriptor(cccd)
                }
            } else {
                _connectionState.value = ConnectionState.CONNECTED
            }
        }

        override fun onDescriptorWrite(
            g: BluetoothGatt,
            descriptor: BluetoothGattDescriptor,
            status: Int,
        ) {
            if (status == BluetoothGatt.GATT_SUCCESS) {
                _connectionState.value = ConnectionState.CONNECTED
                _errorMessage.value = null
            } else {
                _connectionState.value = ConnectionState.ERROR
                _errorMessage.value = "Failed to subscribe to BLE notifications ($status)."
            }
        }

        @Deprecated("Deprecated in Java")
        override fun onCharacteristicChanged(
            g: BluetoothGatt,
            characteristic: BluetoothGattCharacteristic,
        ) {
            @Suppress("DEPRECATION")
            val bytes = characteristic.value ?: return
            handleIncomingBytes(bytes)
        }

        override fun onCharacteristicChanged(
            g: BluetoothGatt,
            characteristic: BluetoothGattCharacteristic,
            value: ByteArray,
        ) {
            handleIncomingBytes(value)
        }

        override fun onCharacteristicWrite(
            g: BluetoothGatt,
            characteristic: BluetoothGattCharacteristic,
            status: Int,
        ) {
            writeInFlight.set(false)
            drainWriteQueue()
        }
    }

    private fun handleIncomingBytes(bytes: ByteArray) {
        val text = bytes.toString(Charsets.UTF_8)
        synchronized(rxLineBuffer) {
            rxLineBuffer.append(text)
            while (true) {
                val nl = rxLineBuffer.indexOf("\n")
                if (nl < 0) break
                val line = rxLineBuffer.substring(0, nl).trim()
                rxLineBuffer.delete(0, nl + 1)
                if (line.isNotEmpty()) {
                    _incomingLines.tryEmit(line)
                }
            }
        }
    }

    override fun sendLine(line: String): Boolean {
        if (_connectionState.value != ConnectionState.CONNECTED || rxChar == null || gatt == null) {
            return false
        }
        val bytes = "$line\n".toByteArray(Charsets.UTF_8)
        var offset = 0
        while (offset < bytes.size) {
            val end = (offset + maxChunkBytes).coerceAtMost(bytes.size)
            writeQueue.add(bytes.copyOfRange(offset, end))
            offset = end
        }
        drainWriteQueue()
        return true
    }

    private fun drainWriteQueue() {
        val g = gatt ?: return
        val ch = rxChar ?: return
        if (!writeInFlight.compareAndSet(false, true)) return
        val chunk = writeQueue.poll()
        if (chunk == null) {
            writeInFlight.set(false)
            return
        }
        val started = if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.TIRAMISU) {
            g.writeCharacteristic(
                ch,
                chunk,
                BluetoothGattCharacteristic.WRITE_TYPE_DEFAULT,
            ) == 0
        } else {
            @Suppress("DEPRECATION")
            ch.value = chunk
            ch.writeType = BluetoothGattCharacteristic.WRITE_TYPE_DEFAULT
            @Suppress("DEPRECATION")
            g.writeCharacteristic(ch)
        }
        if (!started) {
            writeInFlight.set(false)
        }
    }

    private fun closeGatt() {
        try {
            gatt?.close()
        } catch (_: Exception) {
            // Ignore
        }
        gatt = null
        rxChar = null
        writeQueue.clear()
        writeInFlight.set(false)
    }

    override fun disconnect() {
        stopScan()
        try {
            gatt?.disconnect()
        } catch (_: Exception) {
            // Ignore
        }
        closeGatt()
        _connectionState.value = ConnectionState.DISCONNECTED
        _latencyMs.value = null
    }

    companion object {
        val NUS_SERVICE_UUID: UUID = UUID.fromString("6E400001-B5A3-F393-E0A9-E50E24DCCA9E")
        val NUS_RX_CHAR_UUID: UUID = UUID.fromString("6E400002-B5A3-F393-E0A9-E50E24DCCA9E")
        val NUS_TX_CHAR_UUID: UUID = UUID.fromString("6E400003-B5A3-F393-E0A9-E50E24DCCA9E")
        val CCCD_UUID: UUID = UUID.fromString("00002902-0000-1000-8000-00805F9B34FB")
    }
}
