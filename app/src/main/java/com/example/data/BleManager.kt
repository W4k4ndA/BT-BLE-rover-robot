package com.example.data

import android.Manifest
import android.annotation.SuppressLint
import android.bluetooth.BluetoothAdapter
import android.bluetooth.BluetoothDevice
import android.bluetooth.BluetoothGatt
import android.bluetooth.BluetoothGattCallback
import android.bluetooth.BluetoothGattCharacteristic
import android.bluetooth.BluetoothGattDescriptor
import android.bluetooth.BluetoothManager
import android.bluetooth.BluetoothProfile
import android.bluetooth.BluetoothStatusCodes
import android.bluetooth.le.BluetoothLeScanner
import android.bluetooth.le.ScanCallback
import android.bluetooth.le.ScanResult
import android.bluetooth.le.ScanSettings
import android.content.Context
import android.content.pm.PackageManager
import android.os.Build
import android.os.ParcelUuid
import androidx.core.content.ContextCompat
import com.example.domain.BluetoothConnectionState
import com.example.domain.BluetoothDeviceUi
import kotlinx.coroutines.CompletableDeferred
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
import kotlinx.coroutines.launch
import kotlinx.coroutines.sync.Mutex
import kotlinx.coroutines.sync.withLock
import kotlinx.coroutines.withTimeoutOrNull
import java.util.UUID

/**
 * Gestor de Bluetooth Low Energy (BLE GATT) para comunicación bidireccional
 * de baja latencia con el módulo ESP32-C3 SuperMini usando el perfil Nordic UART Service (NUS).
 *
 * - Service UUID: 6E400001-B5A3-F393-E0A9-E50E24DCCA9E
 * - RX Char UUID (App -> ESP32): 6E400002-B5A3-F393-E0A9-E50E24DCCA9E
 * - TX Char UUID (ESP32 -> App Notify): 6E400003-B5A3-F393-E0A9-E50E24DCCA9E
 */
class BleManager(private val context: Context) {

    companion object {
        val NUS_SERVICE_UUID: UUID = UUID.fromString("6E400001-B5A3-F393-E0A9-E50E24DCCA9E")
        val NUS_RX_CHAR_UUID: UUID = UUID.fromString("6E400002-B5A3-F393-E0A9-E50E24DCCA9E")
        val NUS_TX_CHAR_UUID: UUID = UUID.fromString("6E400003-B5A3-F393-E0A9-E50E24DCCA9E")
        val CCCD_UUID: UUID = UUID.fromString("00002902-0000-1000-8000-00805F9B34FB")

        private const val SCAN_TIMEOUT_MS = 12_000L
        private const val CONNECT_TIMEOUT_MS = 10_000L
        private const val WRITE_TIMEOUT_MS = 400L
        private const val DEFAULT_ATT_PAYLOAD = 20
        private const val REQUESTED_MTU = 128
    }

    private val bluetoothManager =
        context.getSystemService(Context.BLUETOOTH_SERVICE) as? BluetoothManager
    private val bluetoothAdapter: BluetoothAdapter? = bluetoothManager?.adapter

    private val scope = CoroutineScope(SupervisorJob() + Dispatchers.IO)
    private val writeMutex = Mutex()
    private val rxLineBuffer = StringBuilder()

    private var activeGatt: BluetoothGatt? = null
    private var rxCharacteristic: BluetoothGattCharacteristic? = null
    private var txCharacteristic: BluetoothGattCharacteristic? = null
    private var maxWritePayloadBytes: Int = DEFAULT_ATT_PAYLOAD

    private var activeScanCallback: ScanCallback? = null
    private var scanTimeoutJob: Job? = null
    private var connectTimeoutJob: Job? = null

    @Volatile
    private var pendingDeviceName: String = ""
    @Volatile
    private var pendingDeviceAddress: String = ""
    @Volatile
    private var isUserDisconnecting: Boolean = false
    @Volatile
    private var servicesDiscoveryStarted: Boolean = false
    @Volatile
    private var pendingWriteAck: CompletableDeferred<Boolean>? = null

    private val _connectionState =
        MutableStateFlow<BluetoothConnectionState>(BluetoothConnectionState.Disconnected)
    val connectionState: StateFlow<BluetoothConnectionState> = _connectionState.asStateFlow()

    private val _pairedDevices = MutableStateFlow<List<BluetoothDeviceUi>>(emptyList())
    val pairedDevices: StateFlow<List<BluetoothDeviceUi>> = _pairedDevices.asStateFlow()

    private val _discoveredDevices = MutableStateFlow<List<BluetoothDeviceUi>>(emptyList())
    val discoveredDevices: StateFlow<List<BluetoothDeviceUi>> = _discoveredDevices.asStateFlow()

    private val _isScanning = MutableStateFlow(false)
    val isScanning: StateFlow<Boolean> = _isScanning.asStateFlow()

    private val _incomingLines = MutableSharedFlow<String>(extraBufferCapacity = 64)
    val incomingLines: SharedFlow<String> = _incomingLines.asSharedFlow()

    fun isBluetoothSupported(): Boolean {
        val hasBleFeature = context.packageManager.hasSystemFeature(PackageManager.FEATURE_BLUETOOTH_LE)
        return bluetoothAdapter != null && hasBleFeature
    }

    fun isBluetoothEnabled(): Boolean = bluetoothAdapter?.isEnabled == true

    fun hasRequiredPermissions(): Boolean = requiredPermissions().all { perm ->
        ContextCompat.checkSelfPermission(context, perm) == PackageManager.PERMISSION_GRANTED
    }

    fun hasConnectPermission(): Boolean {
        return if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.S) {
            ContextCompat.checkSelfPermission(
                context,
                Manifest.permission.BLUETOOTH_CONNECT,
            ) == PackageManager.PERMISSION_GRANTED
        } else {
            ContextCompat.checkSelfPermission(
                context,
                Manifest.permission.BLUETOOTH,
            ) == PackageManager.PERMISSION_GRANTED
        }
    }

    fun hasScanPermission(): Boolean {
        return if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.S) {
            ContextCompat.checkSelfPermission(
                context,
                Manifest.permission.BLUETOOTH_SCAN,
            ) == PackageManager.PERMISSION_GRANTED
        } else {
            ContextCompat.checkSelfPermission(
                context,
                Manifest.permission.ACCESS_FINE_LOCATION,
            ) == PackageManager.PERMISSION_GRANTED
        }
    }

    /**
     * Permisos requeridos para BLE según la versión de Android:
     * - Android 12+ (API 31+): BLUETOOTH_CONNECT y BLUETOOTH_SCAN (sin ubicación gracias a neverForLocation).
     * - Android 11 e inferior: BLUETOOTH, BLUETOOTH_ADMIN y ACCESS_FINE_LOCATION para escaneo BLE.
     */
    fun requiredPermissions(): Array<String> {
        return if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.S) {
            arrayOf(
                Manifest.permission.BLUETOOTH_CONNECT,
                Manifest.permission.BLUETOOTH_SCAN,
            )
        } else {
            arrayOf(
                Manifest.permission.BLUETOOTH,
                Manifest.permission.BLUETOOTH_ADMIN,
                Manifest.permission.ACCESS_FINE_LOCATION,
            )
        }
    }

    @SuppressLint("MissingPermission")
    fun refreshPairedDevices() {
        val adapter = bluetoothAdapter ?: return
        if (!hasConnectPermission()) {
            _pairedDevices.value = emptyList()
            return
        }
        try {
            val bonded = adapter.bondedDevices.orEmpty()
                .filter { device ->
                    device.type == BluetoothDevice.DEVICE_TYPE_LE ||
                        device.type == BluetoothDevice.DEVICE_TYPE_DUAL ||
                        device.type == BluetoothDevice.DEVICE_TYPE_UNKNOWN
                }
                .map { it.toUiDevice(isPaired = true, advertisedName = null, hasNusUuid = false, rssi = null) }
                .sortedWith(
                    compareByDescending<BluetoothDeviceUi> { it.isEspLikely }
                        .thenBy { it.name.lowercase() },
                )
            _pairedDevices.value = bonded
        } catch (_: SecurityException) {
            _pairedDevices.value = emptyList()
        }
    }

    @SuppressLint("MissingPermission")
    fun startScan() {
        val adapter = bluetoothAdapter ?: return
        if (!hasRequiredPermissions() || !adapter.isEnabled) return

        val scanner: BluetoothLeScanner = adapter.bluetoothLeScanner ?: return
        stopScan()

        _discoveredDevices.value = emptyList()

        val callback = object : ScanCallback() {
            override fun onScanResult(callbackType: Int, result: ScanResult) {
                handleScanResult(result)
            }

            override fun onBatchScanResults(results: MutableList<ScanResult>) {
                results.forEach { handleScanResult(it) }
            }

            override fun onScanFailed(errorCode: Int) {
                _isScanning.value = false
                scanTimeoutJob?.cancel()
            }
        }

        val settings = ScanSettings.Builder()
            .setScanMode(ScanSettings.SCAN_MODE_LOW_LATENCY)
            .build()

        activeScanCallback = callback
        try {
            scanner.startScan(null, settings, callback)
            _isScanning.value = true
            scanTimeoutJob = scope.launch {
                delay(SCAN_TIMEOUT_MS)
                stopScan()
            }
        } catch (_: SecurityException) {
            activeScanCallback = null
            _isScanning.value = false
        }
    }

    @SuppressLint("MissingPermission")
    fun stopScan() {
        scanTimeoutJob?.cancel()
        scanTimeoutJob = null
        val callback = activeScanCallback ?: run {
            _isScanning.value = false
            return
        }
        activeScanCallback = null
        val scanner = bluetoothAdapter?.bluetoothLeScanner
        if (scanner != null && hasScanPermission() && isBluetoothEnabled()) {
            runCatching { scanner.stopScan(callback) }
        }
        _isScanning.value = false
    }

    @SuppressLint("MissingPermission")
    private fun handleScanResult(result: ScanResult) {
        if (!hasConnectPermission()) return
        val device = result.device ?: return
        val record = result.scanRecord
        val advertisedName = record?.deviceName?.takeIf { it.isNotBlank() }
        val deviceName = try {
            device.name?.takeIf { it.isNotBlank() }
        } catch (_: SecurityException) {
            null
        }
        val effectiveName = advertisedName ?: deviceName
        val hasNusUuid = record?.serviceUuids
            ?.any { it == ParcelUuid(NUS_SERVICE_UUID) } == true

        // Omitir beacons BLE anónimos que no anuncian el servicio NUS del rover
        if (effectiveName == null && !hasNusUuid) return

        val uiDevice = device.toUiDevice(
            isPaired = _pairedDevices.value.any { it.address == device.address },
            advertisedName = effectiveName,
            hasNusUuid = hasNusUuid,
            rssi = result.rssi,
        )

        val current = _discoveredDevices.value.toMutableList()
        val existingIdx = current.indexOfFirst { it.address == uiDevice.address }
        if (existingIdx >= 0) {
            val existing = current[existingIdx]
            current[existingIdx] = existing.copy(
                name = if (uiDevice.name != "Dispositivo BLE") uiDevice.name else existing.name,
                isEspLikely = existing.isEspLikely || uiDevice.isEspLikely,
                rssi = uiDevice.rssi,
            )
        } else {
            current.add(uiDevice)
        }

        _discoveredDevices.value = current.sortedWith(
            compareByDescending<BluetoothDeviceUi> { it.isEspLikely }
                .thenByDescending { it.rssi ?: Int.MIN_VALUE },
        )
    }

    @SuppressLint("MissingPermission")
    fun connect(deviceUi: BluetoothDeviceUi) {
        val adapter = bluetoothAdapter
        if (adapter == null) {
            _connectionState.value = BluetoothConnectionState.Error("Hardware BLE no disponible")
            return
        }
        if (!hasConnectPermission()) {
            _connectionState.value = BluetoothConnectionState.Error("Permiso BLUETOOTH_CONNECT requerido")
            return
        }

        stopScan()
        closeGattOnly()

        isUserDisconnecting = false
        servicesDiscoveryStarted = false
        maxWritePayloadBytes = DEFAULT_ATT_PAYLOAD
        pendingDeviceName = deviceUi.name
        pendingDeviceAddress = deviceUi.address

        _connectionState.value = BluetoothConnectionState.Connecting(
            deviceName = deviceUi.name,
            address = deviceUi.address,
        )

        try {
            val device = adapter.getRemoteDevice(deviceUi.address)
            val gatt = device.connectGatt(
                context,
                false,
                gattCallback,
                BluetoothDevice.TRANSPORT_LE,
            )
            if (gatt == null) {
                _connectionState.value = BluetoothConnectionState.Error(
                    "No se pudo iniciar la conexión BLE con ${deviceUi.name}",
                )
                return
            }
            activeGatt = gatt

            connectTimeoutJob?.cancel()
            connectTimeoutJob = scope.launch {
                delay(CONNECT_TIMEOUT_MS)
                if (_connectionState.value is BluetoothConnectionState.Connecting) {
                    closeGattOnly()
                    _connectionState.value = BluetoothConnectionState.Error(
                        "Tiempo agotado al enlazar por BLE con ${deviceUi.name}",
                    )
                }
            }
        } catch (e: SecurityException) {
            closeGattOnly()
            _connectionState.value = BluetoothConnectionState.Error(
                "Permiso denegado: ${e.localizedMessage ?: "Bluetooth"}",
            )
        } catch (_: IllegalArgumentException) {
            closeGattOnly()
            _connectionState.value = BluetoothConnectionState.Error("Dirección BLE inválida")
        }
    }

    @SuppressLint("MissingPermission")
    fun disconnect() {
        isUserDisconnecting = true
        connectTimeoutJob?.cancel()
        closeGattOnly()
        _connectionState.value = BluetoothConnectionState.Disconnected
    }

    @SuppressLint("MissingPermission")
    suspend fun sendCommand(command: String): Boolean {
        val gatt = activeGatt ?: return false
        val char = rxCharacteristic ?: return false
        if (_connectionState.value !is BluetoothConnectionState.Connected) return false
        if (!hasConnectPermission()) return false

        val payload = if (command.endsWith("\n")) command else "$command\n"
        val bytes = payload.toByteArray(Charsets.UTF_8)
        val chunkLimit = maxWritePayloadBytes.coerceAtLeast(DEFAULT_ATT_PAYLOAD)

        val supportsNoResponse =
            (char.properties and BluetoothGattCharacteristic.PROPERTY_WRITE_NO_RESPONSE) != 0
        val writeType = if (supportsNoResponse) {
            BluetoothGattCharacteristic.WRITE_TYPE_NO_RESPONSE
        } else {
            BluetoothGattCharacteristic.WRITE_TYPE_DEFAULT
        }

        return writeMutex.withLock {
            try {
                var offset = 0
                while (offset < bytes.size) {
                    val end = (offset + chunkLimit).coerceAtMost(bytes.size)
                    val chunk = bytes.copyOfRange(offset, end)
                    val ack = CompletableDeferred<Boolean>()
                    pendingWriteAck = ack

                    val initiated = writeCharacteristicCompat(gatt, char, chunk, writeType)
                    if (!initiated) {
                        pendingWriteAck = null
                        return@withLock false
                    }

                    val completed = withTimeoutOrNull(WRITE_TIMEOUT_MS) { ack.await() } ?: true
                    pendingWriteAck = null
                    if (!completed) {
                        return@withLock false
                    }
                    offset = end
                }
                true
            } catch (_: SecurityException) {
                pendingWriteAck = null
                false
            }
        }
    }

    @SuppressLint("MissingPermission")
    private fun writeCharacteristicCompat(
        gatt: BluetoothGatt,
        characteristic: BluetoothGattCharacteristic,
        data: ByteArray,
        writeType: Int,
    ): Boolean {
        return if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.TIRAMISU) {
            gatt.writeCharacteristic(characteristic, data, writeType) == BluetoothStatusCodes.SUCCESS
        } else {
            @Suppress("DEPRECATION")
            characteristic.writeType = writeType
            @Suppress("DEPRECATION")
            characteristic.value = data
            @Suppress("DEPRECATION")
            gatt.writeCharacteristic(characteristic)
        }
    }

    @SuppressLint("MissingPermission")
    private fun writeDescriptorCompat(
        gatt: BluetoothGatt,
        descriptor: BluetoothGattDescriptor,
        value: ByteArray,
    ): Boolean {
        return if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.TIRAMISU) {
            gatt.writeDescriptor(descriptor, value) == BluetoothStatusCodes.SUCCESS
        } else {
            @Suppress("DEPRECATION")
            descriptor.value = value
            @Suppress("DEPRECATION")
            gatt.writeDescriptor(descriptor)
        }
    }

    private val gattCallback = object : BluetoothGattCallback() {
        @SuppressLint("MissingPermission")
        override fun onConnectionStateChange(gatt: BluetoothGatt, status: Int, newState: Int) {
            if (newState == BluetoothProfile.STATE_CONNECTED && status == BluetoothGatt.GATT_SUCCESS) {
                if (!hasConnectPermission()) {
                    closeGattOnly()
                    _connectionState.value = BluetoothConnectionState.Error("Permiso BLUETOOTH_CONNECT requerido")
                    return
                }
                servicesDiscoveryStarted = false
                val mtuRequested = runCatching { gatt.requestMtu(REQUESTED_MTU) }.getOrDefault(false)
                if (!mtuRequested) {
                    servicesDiscoveryStarted = true
                    gatt.discoverServices()
                }
            } else if (newState == BluetoothProfile.STATE_DISCONNECTED) {
                val wasConnecting = _connectionState.value is BluetoothConnectionState.Connecting
                val wasConnected = _connectionState.value is BluetoothConnectionState.Connected
                closeGattOnly()

                if (isUserDisconnecting) {
                    _connectionState.value = BluetoothConnectionState.Disconnected
                } else if (wasConnecting) {
                    _connectionState.value = BluetoothConnectionState.Error(
                        "No se pudo enlazar por BLE con $pendingDeviceName (status $status)",
                    )
                } else if (wasConnected) {
                    _connectionState.value = BluetoothConnectionState.Error(
                        "Conexión BLE interrumpida con el ESP32",
                    )
                }
            }
        }

        @SuppressLint("MissingPermission")
        override fun onMtuChanged(gatt: BluetoothGatt, mtu: Int, status: Int) {
            if (status == BluetoothGatt.GATT_SUCCESS && mtu > 23) {
                maxWritePayloadBytes = (mtu - 3).coerceAtLeast(DEFAULT_ATT_PAYLOAD)
            }
            if (!servicesDiscoveryStarted && hasConnectPermission()) {
                servicesDiscoveryStarted = true
                gatt.discoverServices()
            }
        }

        @SuppressLint("MissingPermission")
        override fun onServicesDiscovered(gatt: BluetoothGatt, status: Int) {
            if (status != BluetoothGatt.GATT_SUCCESS) {
                closeGattOnly()
                _connectionState.value = BluetoothConnectionState.Error(
                    "Error al descubrir servicios GATT ($status)",
                )
                return
            }

            val nusService = gatt.getService(NUS_SERVICE_UUID)
            val rxChar = nusService?.getCharacteristic(NUS_RX_CHAR_UUID)
            val txChar = nusService?.getCharacteristic(NUS_TX_CHAR_UUID)

            if (nusService == null || rxChar == null || txChar == null) {
                closeGattOnly()
                _connectionState.value = BluetoothConnectionState.Error(
                    "$pendingDeviceName no expone el servicio BLE UART (NUS) del ESP32",
                )
                return
            }

            rxCharacteristic = rxChar
            txCharacteristic = txChar

            if (!hasConnectPermission()) {
                closeGattOnly()
                return
            }

            gatt.setCharacteristicNotification(txChar, true)
            val cccd = txChar.getDescriptor(CCCD_UUID)
            if (cccd != null) {
                val started = writeDescriptorCompat(
                    gatt,
                    cccd,
                    BluetoothGattDescriptor.ENABLE_NOTIFICATION_VALUE,
                )
                if (!started) {
                    markGattConnected()
                }
            } else {
                markGattConnected()
            }
        }

        override fun onDescriptorWrite(
            gatt: BluetoothGatt,
            descriptor: BluetoothGattDescriptor,
            status: Int,
        ) {
            if (descriptor.uuid == CCCD_UUID) {
                markGattConnected()
            }
        }

        override fun onCharacteristicWrite(
            gatt: BluetoothGatt,
            characteristic: BluetoothGattCharacteristic,
            status: Int,
        ) {
            pendingWriteAck?.complete(status == BluetoothGatt.GATT_SUCCESS)
        }

        override fun onCharacteristicChanged(
            gatt: BluetoothGatt,
            characteristic: BluetoothGattCharacteristic,
            value: ByteArray,
        ) {
            if (characteristic.uuid == NUS_TX_CHAR_UUID) {
                handleIncomingBytes(value)
            }
        }

        @Deprecated("Deprecated in Java")
        @Suppress("DEPRECATION")
        override fun onCharacteristicChanged(
            gatt: BluetoothGatt,
            characteristic: BluetoothGattCharacteristic,
        ) {
            if (Build.VERSION.SDK_INT < Build.VERSION_CODES.TIRAMISU &&
                characteristic.uuid == NUS_TX_CHAR_UUID
            ) {
                characteristic.value?.let { handleIncomingBytes(it) }
            }
        }
    }

    private fun markGattConnected() {
        connectTimeoutJob?.cancel()
        connectTimeoutJob = null
        _connectionState.value = BluetoothConnectionState.Connected(
            deviceName = pendingDeviceName,
            address = pendingDeviceAddress,
        )
    }

    private fun handleIncomingBytes(bytes: ByteArray) {
        if (bytes.isEmpty()) return
        val chunk = String(bytes, Charsets.UTF_8)
        synchronized(rxLineBuffer) {
            rxLineBuffer.append(chunk)
            var newlineIdx = rxLineBuffer.indexOf("\n")
            while (newlineIdx >= 0) {
                val rawLine = rxLineBuffer.substring(0, newlineIdx).trim('\r', ' ')
                rxLineBuffer.delete(0, newlineIdx + 1)
                if (rawLine.isNotBlank()) {
                    _incomingLines.tryEmit(rawLine)
                }
                newlineIdx = rxLineBuffer.indexOf("\n")
            }
            if (rxLineBuffer.length > 256) {
                rxLineBuffer.clear()
            }
        }
    }

    @SuppressLint("MissingPermission")
    private fun closeGattOnly() {
        connectTimeoutJob?.cancel()
        connectTimeoutJob = null
        pendingWriteAck?.cancel()
        pendingWriteAck = null
        rxCharacteristic = null
        txCharacteristic = null
        synchronized(rxLineBuffer) { rxLineBuffer.clear() }

        val gatt = activeGatt
        activeGatt = null
        if (gatt != null) {
            if (hasConnectPermission()) {
                runCatching { gatt.disconnect() }
                runCatching { gatt.close() }
            } else {
                runCatching { gatt.close() }
            }
        }
    }

    fun release() {
        stopScan()
        closeGattOnly()
    }

    @SuppressLint("MissingPermission")
    private fun BluetoothDevice.toUiDevice(
        isPaired: Boolean,
        advertisedName: String?,
        hasNusUuid: Boolean,
        rssi: Int?,
    ): BluetoothDeviceUi {
        val safeName = advertisedName ?: try {
            name?.takeIf { it.isNotBlank() } ?: "Dispositivo BLE"
        } catch (_: SecurityException) {
            "Dispositivo BLE"
        }
        val upper = safeName.uppercase()
        val isEsp = hasNusUuid ||
            upper.contains("ESP") ||
            upper.contains("ROVER") ||
            upper.contains("CAR") ||
            upper.contains("ROBOT") ||
            upper.contains("NEODRIVE")
        return BluetoothDeviceUi(
            name = safeName,
            address = address,
            isPaired = isPaired,
            isEspLikely = isEsp,
            rssi = rssi,
        )
    }
}
