/**
 * ============================================================================
 *  ESP32-WROOM-32 // ROVER-MK1 - Firmware PlatformIO (Bluetooth Low Energy - BLE)
 * ============================================================================
 *  Descripción:
 *    Controlador de tracción diferencial para carrito robótico con motores TT,
 *    comunicado bidireccionalmente con la app Android "ESP32 Rover" mediante
 *    Bluetooth Low Energy (BLE) usando el perfil Nordic UART Service (NUS).
 *
 *  Perfil BLE GATT (Nordic UART Service):
 *    - Service UUID : 6E400001-B5A3-F393-E0A9-E50E24DCCA9E
 *    - RX Char UUID : 6E400002-B5A3-F393-E0A9-E50E24DCCA9E (App -> ESP32: WRITE / WRITE_NR)
 *    - TX Char UUID : 6E400003-B5A3-F393-E0A9-E50E24DCCA9E (ESP32 -> App: NOTIFY / READ)
 *
 *  Características implementadas:
 *    1. Recepción de comandos diferenciales en formato:
 *         - "L:<izq>,R:<der>\n"  (formato por defecto de la app)
 *         - "M:<izq>,<der>\n"    (formato alternativo)
 *         - "<izq>,<der>\n"      (formato CSV)
 *         - "L<izq> R<der>\n"    (formato espacio)
 *       Rango esperado desde la app: -100..+100 (preseleccionado por defecto; configurable en APP_MAX_PWM).
 *
 *    2. Generación de PWM por hardware mediante el periférico LEDC del ESP32:
 *         - 2 canales PWM independientes (Canales 0 y 1) para ENA y ENB.
 *         - 4 pines digitales de salida (IN1, IN2, IN3, IN4) para el sentido.
 *         - Resolución de 10 bits (rango de ciclo de trabajo: 0 a 1023).
 *         - Frecuencia de 2000 Hz (2 kHz), óptima para motores DC tipo TT
 *           con puente H L298N.
 *
 *    3. Telemetría de batería en tiempo real (ESP32 -> App Android vía BLE Notify):
 *         - Lectura calibrada en milivoltios por ADC1 (GPIO 34) con filtro EMA.
 *         - Envío periódico en formato "BAT:<porcentaje>,V:<voltaje>\n".
 *
 *    4. Seguridad (Failsafe):
 *         - Detención inmediata de los 2 canales PWM y los 4 pines de dirección
 *           si se pierde el enlace BLE o expira el Watchdog.
 *         - Reinicio automático del advertising BLE tras desconexión para
 *           permitir reconexión inmediata desde la app.
 * ============================================================================
 */

#include <Arduino.h>
#include <BLE2902.h>
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <Preferences.h>
#include <cctype>
#include <cstring>

// Verifica en tiempo de compilación que el chip tenga soporte BLE/Bluedroid habilitado
#if !defined(CONFIG_BT_ENABLED) || !defined(CONFIG_BLUEDROID_ENABLED)
#error "Bluetooth BLE no está habilitado en la configuración de esta placa ESP32."
#endif

// ============================================================================
// 1. CONFIGURACIÓN BLE GATT (NORDIC UART SERVICE) Y HARDWARE (ESP32-WROOM-32)
// ============================================================================

// Nombre visible en el escaneo BLE de la app Android.
// Nota: La app destaca automáticamente nombres que contengan "ESP32" o "ROVER",
// además de detectar el UUID del servicio NUS aunque se cambie el nombre.
static constexpr const char* BT_DEVICE_NAME = "ESP32_ROVER";

// UUIDs estándar del servicio Nordic UART Service (NUS)
static constexpr const char* NUS_SERVICE_UUID = "6E400001-B5A3-F393-E0A9-E50E24DCCA9E";
static constexpr const char* NUS_RX_CHAR_UUID = "6E400002-B5A3-F393-E0A9-E50E24DCCA9E"; // App -> ESP32
static constexpr const char* NUS_TX_CHAR_UUID = "6E400003-B5A3-F393-E0A9-E50E24DCCA9E"; // ESP32 -> App

// Pines para puente H L298N (4 salidas digitales de dirección + 2 PWM Enable):
//   - Motor Derecho:   IN1 -> D12, IN2 -> D13, ENA (PWM Canal 0) -> D26
//   - Motor Izquierdo: IN3 -> D14, IN4 -> D27, ENB (PWM Canal 1) -> D25
//
// NOTA DE HARDWARE SOBRE GPIO 12 (D12):
//   GPIO 12 es un pin de arranque ("strapping pin") en el ESP32. Los pines IN1..IN4
//   del L298N son entradas de alta impedancia y normalmente arrancan sin problema;
//   sin embargo, si al cargar código por USB ves un error de arranque/flash,
//   desconecta temporalmente D12 durante el flasheo.
static constexpr uint8_t PIN_IN1 = 12; // D12 -> Dirección A Motor Derecho
static constexpr uint8_t PIN_IN2 = 13; // D13 -> Dirección B Motor Derecho
                                       // Están invertidos respecto al circuito debido a que el motor giraba al revés

static constexpr uint8_t PIN_IN3 = 14; // D14 -> Dirección A Motor Izquierdo
static constexpr uint8_t PIN_IN4 = 27; // D27 -> Dirección B Motor Izquierdo
static constexpr uint8_t PIN_ENA = 26; // D26 -> Canal 0 LEDC (Velocidad Motor Derecho)
static constexpr uint8_t PIN_ENB = 25; // D25 -> Canal 1 LEDC (Velocidad Motor Izquierdo)

// LED integrado de la placa DevKit v1 (indicador visual de conexión BLE)
static constexpr uint8_t PIN_STATUS_LED = 2;

// Pin ADC1 para medir el voltaje de la batería mediante un divisor resistivo.
// IMPORTANTE: Usamos GPIO 34 (ADC1_CH6) y NO pines de ADC2 (GPIO 0,2,4,12..15,25..27),
// ya que en el ESP32 el controlador ADC2 entra en conflicto con el radio Wi-Fi/BT.
static constexpr uint8_t PIN_BATTERY_ADC = 34;

// ============================================================================
// 2. CONFIGURACIÓN DEL DRIVER LEDC (PWM POR HARDWARE)
// ============================================================================

// Solo 2 canales LEDC asignados para controlar la velocidad vía ENA y ENB
static constexpr uint8_t LEDC_CH_ENA = 0;
static constexpr uint8_t LEDC_CH_ENB = 1;

// Frecuencia PWM de 2000 Hz (2 kHz), óptima para motores TT con L298N
static constexpr uint32_t PWM_FREQ_HZ = 2000;

// Resolución de 10 bits -> valores válidos de duty cycle de 0 a 1023 (2^10 - 1)
static constexpr uint8_t  PWM_RESOLUTION_BITS = 10;
static constexpr uint16_t PWM_MAX_DUTY        = (1U << PWM_RESOLUTION_BITS) - 1U; // 1023

// Escala máxima enviada por la app Android (por defecto ±100; cambia a 255 si
// seleccionas ±255 en la consola de protocolo de la app).
static constexpr int APP_MAX_PWM = 100;

// Compensación mínima de arranque (stiction) para motores TT en escala 10 bits.
static constexpr uint16_t TT_MIN_START_DUTY = 220;

// ============================================================================
// 3. CONFIGURACIÓN DE TELEMETRÍA DE BATERÍA Y SEGURIDAD (FAILSAFE)
// ============================================================================

// Divisor de tensión para batería 2S LiPo / Li-Ion (6.4 V descargada .. 8.4 V llena)
static constexpr float DIVIDER_R1_KOHM = 97.9f; // valor medido real de la resistencia de 100K
static constexpr float DIVIDER_R2_KOHM = 46.2f; // valor medido real de la resistencia de 47K
static constexpr float BATTERY_DIVIDER_FACTOR =
    (DIVIDER_R1_KOHM + DIVIDER_R2_KOHM) / DIVIDER_R2_KOHM;

// Umbrales de voltaje para cálculo de porcentaje (ajusta según tu paquete: 2S vs 3S)
static constexpr float BATTERY_MIN_VOLTS = 6.00f; // 0% (3.0V por celda en 2S)
static constexpr float BATTERY_MAX_VOLTS = 8.40f; // 100% (4.2V por celda en 2S)

// Intervalo de envío de telemetría hacia la app móvil (ms)
static constexpr unsigned long TELEMETRY_INTERVAL_MS = 1000UL;

// Tiempo máximo sin recibir tramas en movimiento antes de activar paro de seguridad.
// La app reenvía keepalive cada 250 ms mientras el joystick está activo, por lo que
// 1000 ms garantiza que una pérdida abrupta de señal detenga el robot al instante.
static constexpr unsigned long FAILSAFE_TIMEOUT_MS = 1000UL;

// ============================================================================
// 4. VARIABLES GLOBALES DE ESTADO Y COLA SEGURA PARA CALLBACKS BLE
// ============================================================================

Preferences roverPrefs;

BLEServer*         pBleServer         = nullptr;
BLECharacteristic* pTxCharacteristic  = nullptr;
BLECharacteristic* pRxCharacteristic  = nullptr;

volatile bool deviceConnected    = false;
bool          oldDeviceConnected = false;

// Búfer circular protegido por mutex para transferir bytes desde el hilo BLE a loop()
static constexpr size_t BLE_RX_QUEUE_SIZE = 512;
portMUX_TYPE bleRxMux = portMUX_INITIALIZER_UNLOCKED;
char   bleRxQueue[BLE_RX_QUEUE_SIZE];
volatile size_t bleRxHead = 0;
volatile size_t bleRxTail = 0;

String activeBtDeviceName = BT_DEVICE_NAME;
String rxBuffer;
int currentLeftCmd  = 0;
int currentRightCmd = 0;

unsigned long lastCommandMs            = 0;
unsigned long lastTelemetryMs          = 0;
float         filteredBatteryVolts     = 0.0f;
bool          batteryFilterInitialized = false;

// ============================================================================
// 5. CAPA DE ABSTRACCIÓN LEDC (COMPATIBLE CON ARDUINO-ESP32 v2.x Y v3.x)
// ============================================================================

void setupLedcChannel(uint8_t pin, uint8_t channel, uint32_t freqHz, uint8_t resolutionBits) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
    ledcAttachChannel(pin, freqHz, resolutionBits, channel);
#else
    ledcSetup(channel, freqHz, resolutionBits);
    ledcAttachPin(pin, channel);
#endif
}

void writeLedcDuty(uint8_t pin, uint8_t channel, uint16_t duty) {
    const uint16_t safeDuty = (duty > PWM_MAX_DUTY) ? PWM_MAX_DUTY : duty;
#if ESP_ARDUINO_VERSION_MAJOR >= 3
    ledcWriteChannel(channel, safeDuty);
    (void)pin;
#else
    ledcWrite(channel, safeDuty);
    (void)pin;
#endif
}

// ============================================================================
// 6. CONTROL DE MOTORES TT (CONVERSIÓN DE ESCALA Y SENTIDO DE GIRO)
// ============================================================================

uint16_t mapAppSpeedTo10BitDuty(int speedMag) {
    if (speedMag <= 0) {
        return 0;
    }
    const int clamped = (speedMag > APP_MAX_PWM) ? APP_MAX_PWM : speedMag;
    const uint32_t span = PWM_MAX_DUTY - TT_MIN_START_DUTY;
    const uint16_t duty = static_cast<uint16_t>(
        TT_MIN_START_DUTY + ((static_cast<uint32_t>(clamped) * span) / APP_MAX_PWM)
    );
    return (duty > PWM_MAX_DUTY) ? PWM_MAX_DUTY : duty;
}

void driveSingleMotor(int signedSpeed,
                      uint8_t pinInA, uint8_t pinInB,
                      uint8_t pinPwm, uint8_t chPwm) {
    if (signedSpeed > 0) {
        const uint16_t duty = mapAppSpeedTo10BitDuty(signedSpeed);
        digitalWrite(pinInB, LOW);
        digitalWrite(pinInA, HIGH);
        writeLedcDuty(pinPwm, chPwm, duty);
    } else if (signedSpeed < 0) {
        const uint16_t duty = mapAppSpeedTo10BitDuty(-signedSpeed);
        digitalWrite(pinInA, LOW);
        digitalWrite(pinInB, HIGH);
        writeLedcDuty(pinPwm, chPwm, duty);
    } else {
        writeLedcDuty(pinPwm, chPwm, 0);
        digitalWrite(pinInA, LOW);
        digitalWrite(pinInB, LOW);
    }
}

void applyMotorCommands(int leftSpeed, int rightSpeed) {
    currentLeftCmd  = constrain(leftSpeed, -APP_MAX_PWM, APP_MAX_PWM);
    currentRightCmd = constrain(rightSpeed, -APP_MAX_PWM, APP_MAX_PWM);

    // Canal B (IN3/IN4/ENB) mueve la rueda izquierda física y Canal A (IN1/IN2/ENA)
    // la derecha física.
    driveSingleMotor(currentLeftCmd,  PIN_IN3, PIN_IN4, PIN_ENB, LEDC_CH_ENB);
    driveSingleMotor(currentRightCmd, PIN_IN1, PIN_IN2, PIN_ENA, LEDC_CH_ENA);
}

void stopAllMotors() {
    applyMotorCommands(0, 0);
}

// ============================================================================
// 7. UTILIDADES BLE TX / RX Y CALLBACKS GATT
// ============================================================================

void enqueueBleRxBytes(const uint8_t* data, size_t len) {
    if (data == nullptr || len == 0) {
        return;
    }
    portENTER_CRITICAL(&bleRxMux);
    for (size_t i = 0; i < len; ++i) {
        const size_t nextHead = (bleRxHead + 1) % BLE_RX_QUEUE_SIZE;
        if (nextHead != bleRxTail) {
            bleRxQueue[bleRxHead] = static_cast<char>(data[i]);
            bleRxHead = nextHead;
        }
    }
    portEXIT_CRITICAL(&bleRxMux);
}

bool dequeueBleRxByte(char& outChar) {
    bool hasData = false;
    portENTER_CRITICAL(&bleRxMux);
    if (bleRxTail != bleRxHead) {
        outChar = bleRxQueue[bleRxTail];
        bleRxTail = (bleRxTail + 1) % BLE_RX_QUEUE_SIZE;
        hasData = true;
    }
    portEXIT_CRITICAL(&bleRxMux);
    return hasData;
}

void clearBleRxQueue() {
    portENTER_CRITICAL(&bleRxMux);
    bleRxHead = 0;
    bleRxTail = 0;
    portEXIT_CRITICAL(&bleRxMux);
}

/**
 * Envía una cadena ASCII hacia la app móvil mediante notificación GATT (NUS TX).
 */
void sendBleNotification(const char* text) {
    if (!deviceConnected || pTxCharacteristic == nullptr || text == nullptr) {
        return;
    }
    const size_t len = std::strlen(text);
    if (len == 0) {
        return;
    }
    pTxCharacteristic->setValue(reinterpret_cast<uint8_t*>(const_cast<char*>(text)), len);
    pTxCharacteristic->notify();
}

class RoverServerCallbacks : public BLEServerCallbacks {
    void onConnect(BLEServer* pServer) override {
        (void)pServer;
        deviceConnected = true;
        lastCommandMs = millis();
        Serial.println("[BLE] Cliente conectado al servidor GATT.");
    }

    void onDisconnect(BLEServer* pServer) override {
        (void)pServer;
        deviceConnected = false;
        Serial.println("[BLE] Cliente desconectado.");
    }
};

class RoverRxCallbacks : public BLECharacteristicCallbacks {
    void onWrite(BLECharacteristic* pCharacteristic) override {
        const uint8_t* rawData = pCharacteristic->getData();
        const size_t   rawLen  = pCharacteristic->getLength();
        if (rawData != nullptr && rawLen > 0) {
            enqueueBleRxBytes(rawData, rawLen);
            // Si el cliente escribió sin '\n' (ej. terminal genérica BLE), añadimos '\n'
            if (rawData[rawLen - 1] != '\n' && rawData[rawLen - 1] != '\r') {
                const uint8_t nl = '\n';
                enqueueBleRxBytes(&nl, 1);
            }
        }
    }
};

// ============================================================================
// 8. PARSER DE COMANDOS BLE Y CONFIGURACIÓN PERSISTENTE EN NVS
// ============================================================================

bool parseMotorCommandLine(const String& rawLine, int& outLeft, int& outRight) {
    String line = rawLine;
    line.trim();
    if (line.length() == 0) {
        return false;
    }

    // Caso 1: Formato por defecto "L:<izq>,R:<der>"
    const int lColonIdx = line.indexOf("L:");
    const int rColonIdx = line.indexOf(",R:");
    if (lColonIdx >= 0 && rColonIdx > lColonIdx) {
        outLeft  = line.substring(lColonIdx + 2, rColonIdx).toInt();
        outRight = line.substring(rColonIdx + 3).toInt();
        return true;
    }

    // Caso 2: Formato "M:<izq>,<der>"
    if (line.startsWith("M:")) {
        const int commaIdx = line.indexOf(',', 2);
        if (commaIdx > 2) {
            outLeft  = line.substring(2, commaIdx).toInt();
            outRight = line.substring(commaIdx + 1).toInt();
            return true;
        }
    }

    // Caso 3: Formato "L<izq> R<der>"
    if (line.startsWith("L")) {
        const int rSpaceIdx = line.indexOf(" R");
        if (rSpaceIdx > 1) {
            outLeft  = line.substring(1, rSpaceIdx).toInt();
            outRight = line.substring(rSpaceIdx + 2).toInt();
            return true;
        }
    }

    // Caso 4: Formato CSV simple "<izq>,<der>"
    const int commaIdx = line.indexOf(',');
    if (commaIdx > 0) {
        outLeft  = line.substring(0, commaIdx).toInt();
        outRight = line.substring(commaIdx + 1).toInt();
        return true;
    }

    return false;
}

String sanitizeBluetoothName(const String& rawName) {
    String clean;
    for (size_t i = 0; i < rawName.length() && clean.length() < 24; ++i) {
        const char ch = rawName[i];
        const bool allowed = std::isalnum(static_cast<unsigned char>(ch)) ||
                             ch == '_' || ch == '-' || ch == ' ';
        if (allowed) {
            clean += ch;
        }
    }
    clean.trim();
    return clean;
}

String loadSavedBluetoothName() {
    roverPrefs.begin("rover_cfg", true);
    String stored = roverPrefs.getString("bt_name", BT_DEVICE_NAME);
    roverPrefs.end();

    String clean = sanitizeBluetoothName(stored);
    if (clean.length() == 0) {
        clean = BT_DEVICE_NAME;
    }
    return clean;
}

bool handleConfigCommand(const String& rawLine) {
    String line = rawLine;
    line.trim();
    if (line.length() == 0) {
        return false;
    }

    if (line.equalsIgnoreCase("NAME_RESET")) {
        stopAllMotors();
        roverPrefs.begin("rover_cfg", false);
        roverPrefs.remove("bt_name");
        roverPrefs.end();

        char msg[48];
        snprintf(msg, sizeof(msg), "NAME_OK:%s\n", BT_DEVICE_NAME);
        sendBleNotification(msg);
        Serial.printf("[BLE] Nombre restablecido a \"%s\". Reiniciando ESP32...\n", BT_DEVICE_NAME);
        delay(350);
        ESP.restart();
        return true;
    }

    if (line.startsWith("NAME:")) {
        const String cleanName = sanitizeBluetoothName(line.substring(5));
        if (cleanName.length() == 0) {
            sendBleNotification("NAME_ERR:Nombre invalido\n");
            Serial.println("[BLE] Comando NAME rechazado (nombre vacío o inválido).");
            return true;
        }

        stopAllMotors();
        roverPrefs.begin("rover_cfg", false);
        roverPrefs.putString("bt_name", cleanName);
        roverPrefs.end();

        char msg[48];
        snprintf(msg, sizeof(msg), "NAME_OK:%s\n", cleanName.c_str());
        sendBleNotification(msg);
        Serial.printf("[BLE] Nombre guardado en NVS: \"%s\". Reiniciando ESP32...\n", cleanName.c_str());
        delay(350);
        ESP.restart();
        return true;
    }

    return false;
}

/**
 * Procesa bytes acumulados desde la característica BLE RX sin bloquear el loop principal.
 */
void processBleInput() {
    char c = '\0';
    while (dequeueBleRxByte(c)) {
        if (c == '\r') {
            continue;
        }
        if (c == '\n') {
            if (!handleConfigCommand(rxBuffer)) {
                int leftVal  = 0;
                int rightVal = 0;
                if (parseMotorCommandLine(rxBuffer, leftVal, rightVal)) {
                    applyMotorCommands(leftVal, rightVal);
                    lastCommandMs = millis();
                }
            }
            rxBuffer = "";
        } else {
            if (rxBuffer.length() < 48) {
                rxBuffer += c;
            } else {
                rxBuffer = "";
            }
        }
    }
}

// ============================================================================
// 9. MEDICIÓN Y ENVÍO DE TELEMETRÍA DE BATERÍA EN TIEMPO REAL
// ============================================================================

float readFilteredBatteryVoltage() {
    uint32_t sumMilliVolts = 0;
    constexpr int SAMPLES = 8;
    for (int i = 0; i < SAMPLES; ++i) {
        sumMilliVolts += analogReadMilliVolts(PIN_BATTERY_ADC);
    }
    const float pinVolts = (static_cast<float>(sumMilliVolts) / SAMPLES) / 1000.0f;
    const float instantBatVolts = pinVolts * BATTERY_DIVIDER_FACTOR;

    if (!batteryFilterInitialized) {
        filteredBatteryVolts = instantBatVolts;
        batteryFilterInitialized = true;
    } else {
        filteredBatteryVolts = (0.20f * instantBatVolts) + (0.80f * filteredBatteryVolts);
    }
    return filteredBatteryVolts;
}

int computeBatteryPercentage(float volts) {
    if (volts <= BATTERY_MIN_VOLTS) return 0;
    if (volts >= BATTERY_MAX_VOLTS) return 100;
    const float ratio = (volts - BATTERY_MIN_VOLTS) / (BATTERY_MAX_VOLTS - BATTERY_MIN_VOLTS);
    return constrain(static_cast<int>(ratio * 100.0f + 0.5f), 0, 100);
}

void sendBatteryTelemetryIfDue(unsigned long nowMs) {
    if (nowMs - lastTelemetryMs < TELEMETRY_INTERVAL_MS) {
        return;
    }
    lastTelemetryMs = nowMs;

    const float volts = readFilteredBatteryVoltage();
    const int pct     = computeBatteryPercentage(volts);

    // Formato exacto esperado por TelemetryParser.kt en la app Android
    char telemetryMsg[40];
    snprintf(telemetryMsg, sizeof(telemetryMsg), "BAT:%d,V:%.2f\n", pct, volts);

    if (deviceConnected) {
        sendBleNotification(telemetryMsg);
    }

    // Eco por USB para diagnóstico rápido sin necesidad de conectar el teléfono
    Serial.printf("[TELEMETRIA] %s", telemetryMsg);
}

// ============================================================================
// 10. INICIALIZACIÓN DEL SERVIDOR BLE GATT Y LOOP PRINCIPAL
// ============================================================================

void setupBleServer(const String& deviceName) {
    BLEDevice::init(deviceName.c_str());
    BLEDevice::setMTU(128);

    pBleServer = BLEDevice::createServer();
    pBleServer->setCallbacks(new RoverServerCallbacks());

    BLEService* pService = pBleServer->createService(NUS_SERVICE_UUID);

    // Característica TX (ESP32 -> App Android): Notificaciones GATT
    pTxCharacteristic = pService->createCharacteristic(
        NUS_TX_CHAR_UUID,
        BLECharacteristic::PROPERTY_NOTIFY | BLECharacteristic::PROPERTY_READ
    );
    pTxCharacteristic->addDescriptor(new BLE2902());

    // Característica RX (App Android -> ESP32): Escritura con y sin respuesta para baja latencia
    pRxCharacteristic = pService->createCharacteristic(
        NUS_RX_CHAR_UUID,
        BLECharacteristic::PROPERTY_WRITE | BLECharacteristic::PROPERTY_WRITE_NR
    );
    pRxCharacteristic->setCallbacks(new RoverRxCallbacks());

    pService->start();

    BLEAdvertising* pAdvertising = BLEDevice::getAdvertising();
    pAdvertising->addServiceUUID(NUS_SERVICE_UUID);
    pAdvertising->setScanResponse(true);
    pAdvertising->setMinPreferred(0x06);
    pAdvertising->setMinPreferred(0x12);
    BLEDevice::startAdvertising();

    Serial.printf("[BLE] Listo. Anunciando como \"%s\" (NUS UUID: %s)\n",
                  deviceName.c_str(), NUS_SERVICE_UUID);
}

void setup() {
    Serial.begin(115200);
    delay(200);
    Serial.println("\n=== INICIANDO ESP32 ROVER-MK1 BLE (PlatformIO) ===");

    pinMode(PIN_STATUS_LED, OUTPUT);
    digitalWrite(PIN_STATUS_LED, LOW);

    // Configurar atenuación ADC a 11 dB (rango lineal hasta ~3.1V en el pin)
    analogReadResolution(12);
    analogSetPinAttenuation(PIN_BATTERY_ADC, ADC_11db);

    // Configurar los 4 pines digitales de dirección del puente H como salida
    pinMode(PIN_IN1, OUTPUT);
    pinMode(PIN_IN2, OUTPUT);
    pinMode(PIN_IN3, OUTPUT);
    pinMode(PIN_IN4, OUTPUT);
    digitalWrite(PIN_IN1, LOW);
    digitalWrite(PIN_IN2, LOW);
    digitalWrite(PIN_IN3, LOW);
    digitalWrite(PIN_IN4, LOW);

    // Inicializar únicamente los 2 canales LEDC para ENA y ENB a 2000 Hz y 10 bits (0..1023)
    setupLedcChannel(PIN_ENA, LEDC_CH_ENA, PWM_FREQ_HZ, PWM_RESOLUTION_BITS);
    setupLedcChannel(PIN_ENB, LEDC_CH_ENB, PWM_FREQ_HZ, PWM_RESOLUTION_BITS);

    // Garantizar motores completamente detenidos antes de abrir el servidor BLE
    stopAllMotors();

    // Leer nombre personalizado guardado en NVS (o usar ESP32_ROVER por defecto)
    activeBtDeviceName = loadSavedBluetoothName();

    setupBleServer(activeBtDeviceName);
    Serial.printf("[LEDC] 2 canales (ENA/ENB) @ %lu Hz, %u bits (duty max = %u)\n",
                  static_cast<unsigned long>(PWM_FREQ_HZ),
                  PWM_RESOLUTION_BITS,
                  PWM_MAX_DUTY);

    lastCommandMs   = millis();
    lastTelemetryMs = millis();
}

void loop() {
    const unsigned long nowMs = millis();
    const bool connectedNow = deviceConnected;

    // Indicador visual de estado en el LED integrado de la placa
    digitalWrite(PIN_STATUS_LED, connectedNow ? HIGH : LOW);

    if (connectedNow) {
        // 1. Procesar comandos entrantes de dirección y velocidad desde la característica BLE RX
        processBleInput();

        // 2. Watchdog de seguridad: si el robot estaba en movimiento y se dejó de
        //    recibir tramas durante > FAILSAFE_TIMEOUT_MS, detener motores.
        const bool isMoving = (currentLeftCmd != 0) || (currentRightCmd != 0);
        if (isMoving && (nowMs - lastCommandMs > FAILSAFE_TIMEOUT_MS)) {
            Serial.println("[FAILSAFE] Timeout de comandos BLE -> Deteniendo motores.");
            stopAllMotors();
        }

        // 3. Enviar telemetría de batería por notificación BLE hacia la app Android
        sendBatteryTelemetryIfDue(nowMs);
    } else {
        // Failsafe inmediato ante desconexión o pérdida del cliente BLE
        if (currentLeftCmd != 0 || currentRightCmd != 0) {
            Serial.println("[FAILSAFE] Cliente BLE desconectado -> Deteniendo motores.");
            stopAllMotors();
        }
        rxBuffer = "";
        clearBleRxQueue();
        sendBatteryTelemetryIfDue(nowMs);
    }

    // Gestión de transición desconexión -> reiniciar advertising para permitir reconexión
    if (!connectedNow && oldDeviceConnected) {
        delay(250);
        BLEDevice::startAdvertising();
        Serial.println("[BLE] Advertising reiniciado. Esperando nueva conexión...");
        oldDeviceConnected = connectedNow;
    }
    if (connectedNow && !oldDeviceConnected) {
        oldDeviceConnected = connectedNow;
    }

    // Breve pausa de 2 ms para ceder tiempo al stack FreeRTOS / BLE
    delay(2);
}
