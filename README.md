# 🤖 ESP32 Rover — Controlador Bluetooth Low Energy (BLE) & Firmware PlatformIO

[![Platform](https://img.shields.io/badge/Android-Kotlin%20%2B%20Jetpack%20Compose-3DDC84?logo=android&logoColor=white)](#)
[![MCU](https://img.shields.io/badge/ESP32--C3-SuperMini%20%7C%20TB6612FNG-E7352C?logo=espressif&logoColor=white)](#)
[![Bluetooth](https://img.shields.io/badge/Protocol-Bluetooth%20Low%20Energy%20(BLE%20NUS)-0082FC?logo=bluetooth&logoColor=white)](#)
[![PWM](https://img.shields.io/badge/PWM-LEDC%204ch%20%7C%2010--bit%20%40%202kHz-00F0FF)](#)

Sistema completo de robótica móvil basado en **Bluetooth Low Energy (BLE)**, compuesto por una **aplicación móvil Android futurista** (`esp32-BLE-rover-movile`, estética neón y chasis metálico cepillado) y un **firmware C++ para ESP32-C3 SuperMini** con driver **SparkFun TB6612FNG** (compatible con **Arduino IDE** y **PlatformIO**) comunicados mediante un servidor **BLE GATT** compatible con el perfil estándar **Nordic UART Service (NUS)**.

> **⚡ Énfasis en BLE (Bluetooth Low Energy):**  
> A diferencia del Bluetooth Classic (SPP), la comunicación **BLE** no requiere emparejamiento previo desde los ajustes de Android: la app escanea anuncios BLE en tiempo real, detecta automáticamente al rover mediante el UUID del servicio NUS (incluso si personalizas el nombre del robot), muestra la intensidad de señal (**RSSI en dBm**) y transmite comandos de tracción con **escritura sin respuesta (`WRITE_TYPE_NO_RESPONSE`)** a ~22 Hz mientras recibe telemetría en vivo por **notificaciones GATT**. Además, al usar BLE estándar, el firmware del ESP32 es compatible tanto con Android como con clientes BLE de **iOS (`CoreBluetooth`)** sin certificación MFi.

---

## 🎯 ¿En qué consiste el proyecto?

**ESP32 Rover** conecta un teléfono Android con un carrito robótico de tracción diferencial (2 motores DC tipo TT + puente H) directamente por **BLE** sin necesidad de router Wi-Fi ni servidores externos:

- 📱 **App Android (`app/`)**:
  - **Joystick Virtual Diferencial**: Calcula en tiempo real la mezcla *Arcade Drive* de los motores izquierdo y derecho (`L:<izq>,R:<der>\n`, con escala `±100` preseleccionada por defecto y opción de cambiar a `±255`).
    - ⬆️ **Arriba**: Ambos motores avanzan.
    - ⬇️ **Abajo**: Ambos motores retroceden.
    - ⬅️ / ➡️ **Izquierda / Derecha**: Giro diferencial suave o pivote sobre su propio eje.
  - **Estética Futurista Neón + Metálica**: Tipografía técnica (*Orbitron*, *Rajdhani*, *JetBrains Mono*), biseles en titanio cepillado, retícula táctica y retroalimentación háptica con retorno elástico al soltar.
  - **Enlace BLE Directo (`CONECTAR BLE`)**: Gestiona permisos de Android 12+ (`BLUETOOTH_SCAN` con `neverForLocation` y `BLUETOOTH_CONNECT`) y Android 11 o inferior (`ACCESS_FINE_LOCATION`), inicia el escaneo BLE automáticamente al abrir el panel, prioriza dispositivos que anuncian el servicio NUS (`ESP32`) y muestra su nivel de señal RSSI (`dBm`).
  - **Indicador de Batería en Tiempo Real**: Barra neón segmentada que muestra la telemetría enviada por notificaciones GATT desde el ESP32 (`BAT:xx,V:x.xx`) junto al nivel de batería del teléfono.
  - **Consola ESP32, Calibración & Modos de Potencia**: Selector `50% ECO`, `75% SPORT`, `100% TURBO`, botón de paro de emergencia (**PARO**), visor TX/RX BLE en vivo y calibración por software para **invertir el giro de cada motor** e **intercambiar el motor izquierdo/derecho** sin tocar el cableado.

- 🧠 **Firmware ESP32-C3 SuperMini (`firmware_esp32/`)**:
  - **Servidor BLE GATT (Nordic UART Service)**: Implementado con la librería nativa de Espressif (`BLEDevice.h`, `BLEServer.h`, `BLE2902.h`, compatible con Bluedroid y NimBLE), MTU negociado de `128` bytes, escritura rápida con/sin respuesta y notificaciones GATT.
  - **Driver LEDC por Hardware (4 canales)**: 4 canales PWM independientes (`0..3`) aplicados directamente a `AIN1`/`AIN2` y `BIN1`/`BIN2` a **2000 Hz** y **10 bits de resolución (`0..1023`)** para controlar el driver **SparkFun TB6612FNG** (con `PWMA`, `PWMB` y `STBY` fijos a `+5 V`).
  - **Compensación de arranque (*stiction*)**: Mapeo suave desde `TT_MIN_START_DUTY` hasta `1023` para vencer la fricción de los engranajes plásticos a baja velocidad.
  - **Telemetría de batería (`4×AA`)**: Lectura calibrada en milivoltios por divisor `100 kΩ / 47 kΩ` con filtro exponencial (EMA) y validación de muestras (`GPIO 5` coincide con el circuito; ver nota `ADC2` abajo).
  - **Failsafe / Watchdog y Reconexión BLE**: Detiene los 4 canales PWM al instante ante desconexión BLE o si transcurren más de `1000 ms` sin recibir tramas en movimiento, y reinicia automáticamente el *advertising* BLE para permitir reconectar sin reiniciar el ESP32-C3.

---

## ⚙️ Cómo funciona BLE dentro del código del ESP32

El flujo BLE en [`firmware_esp32/src/main.cpp`](firmware_esp32/src/main.cpp) está diseñado para ser seguro entre tareas de FreeRTOS y mantener baja latencia en el control de motores:

1. **Inicialización del servidor GATT (`setupBleServer`)**:
   - Carga el nombre personalizado desde memoria flash no volátil (**NVS / `Preferences`**) o usa `"ESP32_ROVER"` por defecto, inicializa el stack con `BLEDevice::init(...)` y solicita `BLEDevice::setMTU(128)` para que tramas largas (como `NAME:...`) viajen en un solo paquete.
   - Crea el servicio **NUS** (`6E400001-B5A3-F393-E0A9-E50E24DCCA9E`) con dos características:
     - **RX (`6E400002-...`)**: configurada con `PROPERTY_WRITE | PROPERTY_WRITE_NR` para recibir comandos de la app Android a alta frecuencia sin esperar ACK de aplicación.
     - **TX (`6E400003-...`)**: configurada con `PROPERTY_NOTIFY | PROPERTY_READ` más un descriptor **`BLE2902` (CCCD)** para que el teléfono pueda suscribirse a notificaciones de telemetría.
   - Configura el *advertising* agregando `NUS_SERVICE_UUID` y activando `setScanResponse(true)` (para que el nombre completo del rover aparezca en el escaneo activo junto al UUID).

2. **Recepción segura entre hilos (`RoverRxCallbacks` + cola circular `bleRxQueue`)**:
   - En el stack Bluedroid del ESP32, el callback `RoverRxCallbacks::onWrite()` se ejecuta en una tarea interna del controlador BLE, distinta al hilo principal de Arduino (`loop()`).
   - Para evitar condiciones de carrera con los pines PWM o la memoria NVS, `onWrite()` **no modifica los motores directamente**: copia los bytes entrantes (`pCharacteristic->getData()` / `getLength()`) dentro de una cola circular (`bleRxQueue` de 512 bytes) protegida por el mutex `portMUX_TYPE` (`enqueueBleRxBytes()`). Si un cliente BLE genérico envía un comando sin salto de línea `\n`, el callback añade uno automáticamente.
   - En cada iteración de `loop()`, `processBleInput()` extrae los bytes con `dequeueBleRxByte()`, arma la línea en `rxBuffer`, verifica si es un comando de configuración (`NAME:...` / `NAME_RESET`) o extrae las velocidades izquierda/derecha (`parseMotorCommandLine`) para aplicar el PWM con `applyMotorCommands()` y actualizar el reloj del *watchdog* (`lastCommandMs`).

3. **Envío de telemetría por notificaciones (`sendBleNotification`)**:
   - Cada `1000 ms`, `sendBatteryTelemetryIfDue()` promedia hasta 8 lecturas calibradas válidas del pin `GPIO 5` (o `GPIO 0` si se reubica a `ADC1`), aplica el filtro EMA y formatea `"BAT:<pct>,V:<volts>\n"` para el paquete `4×AA` (`4.00 V – 6.40 V`).
   - Cuando `deviceConnected` es `true`, `sendBleNotification()` carga esa cadena en `pTxCharacteristic->setValue(...)` y llama a `pTxCharacteristic->notify()` para enviarla instantáneamente al teléfono.

4. **Gestión de conexión, desconexión y re-advertising (`RoverServerCallbacks` + `loop()`)**:
   - `RoverServerCallbacks::onConnect()` activa `deviceConnected = true` y reinicia `lastCommandMs` para que el *watchdog* arranque limpio.
   - `RoverServerCallbacks::onDisconnect()` marca `deviceConnected = false`. En el siguiente ciclo de `loop()`, el firmware ejecuta `stopAllMotors()`, vacía la cola RX (`clearBleRxQueue()`), espera `250 ms` tras la transición y llama a `BLEDevice::startAdvertising()` para volver a ser visible de inmediato.

---

## 🛠️ ¿Para qué sirve?

- 🚀 Controlar de forma inalámbrica y de baja latencia robots móviles diferenciales con **ESP32-C3 SuperMini** y **TB6612FNG** mediante **BLE**.
- 🎓 Aprender e impartir talleres de **robótica educativa**, **electrónica de potencia (driver TB6612FNG y PWM)**, **servicios GATT/BLE** y **desarrollo Android + sistemas embebidos**.
- 🧪 Probar y depurar tramas ASCII sobre **BLE NUS** usando la consola TX/RX integrada en la app (o herramientas BLE estándar como *nRF Connect* / *Bluefruit Connect* en Android e iOS).

---

## 🔌 Esquema de conexiones (Hardware)

<p align="center">
  <img src="circuit/bt-ble-rover-robot.png" alt="Diagrama de conexiones ESP32-C3 SuperMini, driver SparkFun TB6612FNG, regulador L7805CV, portapilas 4xAA y divisor de voltaje 100k/47k" width="760" />
</p>

| Señal / Función | Pin ESP32-C3 SuperMini / Fuente | Tipo / Canal LEDC | Destino (`circuit/bt-ble-circuit.ckt`) |
| :--- | :---: | :---: | :--- |
| 🔋 Alimentación `+BATT` (`6.0 V` nom.) | `4×AA (+)` riel izquierdo | Potencia | `TB6612FNG VM`, `L7805CV IN`, `R1 (100 kΩ)` |
| ⚡ Alimentación `+5 V` regulada | `L7805CV OUT` | Lógica regulada | `ESP32-C3 5V`, `TB6612FNG VCC / STBY / PWMA / PWMB` |
| ⚫ Tierra común (`GND`) | `4×AA (−)` ambos rieles | Referencia común | `ESP32-C3 GND`, `TB6612FNG GND (×3)`, `L7805CV GND`, `R2 (47 kΩ)` |
| 🛞 Motor Derecho Dirección/PWM A | `GPIO 3` (`3/A3`) | PWM Canal `0` (`LEDC`) | `TB6612FNG AIN1` *(salida `A01`/`A02`)* |
| 🛞 Motor Derecho Dirección/PWM B | `GPIO 4` (`4/A4`) | PWM Canal `1` (`LEDC`) | `TB6612FNG AIN2` *(salida `A01`/`A02`)* |
| 🛞 Motor Izquierdo Dirección/PWM A | `GPIO 1` (`1/A1`) | PWM Canal `2` (`LEDC`) | `TB6612FNG BIN1` *(salida `B01`/`B02`)* |
| 🛞 Motor Izquierdo Dirección/PWM B | `GPIO 2` (`2/A2`) | PWM Canal `3` (`LEDC`) | `TB6612FNG BIN2` *(salida `B01`/`B02`)* |
| 🔋 Sensor Batería (Divisor `100 kΩ / 47 kΩ`) | `GPIO 5` (`5/A5/ADC`)\* | `ADC2_CH0` | Punto medio del divisor resistivo (`1.92 V @ 6.0 V`) |
| 💡 LED Estado BLE | `GPIO 8` | Digital `OUTPUT` (activo `LOW`) | LED azul integrado en el ESP32-C3 SuperMini |

> \* **Notas importantes de hardware:**  
> 1. **`PWMA`, `PWMB` y `STBY` a `+5 V`:** En este circuito esos pines están fijos en alto, por eso el firmware genera PWM directamente sobre `AIN1`/`AIN2` y `BIN1`/`BIN2` usando 4 canales LEDC.  
> 2. **Aviso sobre `GPIO 5` (`ADC2`) con BLE activo:** En el ESP32-C3, `GPIO 0..4` pertenecen a `ADC1` y `GPIO 5` es el único pin en `ADC2`. El radio BLE comparte recursos con `ADC2`, por lo que las lecturas analógicas en `GPIO 5` pueden fallar o saturarse mientras hay conexión BLE. El firmware valida las muestras para no enviar datos erróneos; si deseas telemetría de batería 100% continua, mueve el cable del divisor al pin libre **`GPIO 0` (`ADC1_CH0`)** y cambia `PIN_BATTERY_ADC = 0`.  
> 3. **Alimentación:** Usa pilas AA alcalinas nuevas y une todas las tierras (`GND`). El archivo de diseño editable de Cirkit Designer está en [`circuit/bt-ble-circuit.ckt`](circuit/bt-ble-circuit.ckt).

---

## 🚀 Cómo se usa (Paso a paso)

### Paso 1: Cargar el firmware BLE en el ESP32-C3 SuperMini

Puedes subir el código al **ESP32-C3 SuperMini** usando **Arduino IDE** (opción más sencilla para principiantes) o **PlatformIO**.

#### Opción A: Cargar el código desde Arduino IDE (paso a paso)
1. **Instala Arduino IDE** (se recomienda la versión **2.x** desde [arduino.cc](https://www.arduino.cc/en/software)).
2. **Agrega el soporte para placas ESP32**:
   - Ve a **Archivo → Preferencias** (en macOS: **Arduino IDE → Settings**).
   - En el campo **URLs adicionales de Gestor de Tarjetas**, pega la siguiente dirección y pulsa **OK**:
     ```text
     https://espressif.github.io/arduino-esp32/package_esp32_index.json
     ```
3. **Instala el paquete `esp32`**:
   - Abre **Herramientas → Placa → Gestor de Tarjetas…** (o el ícono de placas en la barra lateral).
   - Busca **`esp32`** e instala **esp32 by Espressif Systems**.
4. **Crea el sketch con el firmware**:
   - Abre **Archivo → Nuevo Sketch** (guárdalo por ejemplo como `ESP32C3_Rover_BLE`).
   - Borra todo el contenido por defecto (`setup()` y `loop()` vacíos).
   - Copia todo el código de [`firmware_esp32/src/main.cpp`](firmware_esp32/src/main.cpp) y pégalo en el sketch.  
   *(No necesitas instalar librerías adicionales: `BLEDevice.h`, `BLEServer.h`, `BLE2902.h` y `Preferences.h` ya vienen incluidas con el paquete oficial de Espressif).*
5. **Configura la placa ESP32-C3 SuperMini (muy importante para BLE y Serial USB)**:
   - **Herramientas → Placa → esp32 → `ESP32C3 Dev Module`**.
   - **Herramientas → USB CDC On Boot → `Enabled`** *(obligatorio para ver mensajes en el Monitor Serie por el puerto USB-C del SuperMini)*.
   - **Herramientas → Partition Scheme → `Huge APP (3MB No OTA/1MB SPIFFS)`** *(recomendado para que el stack BLE quepa sin errores de memoria Flash)*.
   - **Herramientas → Upload Speed → `921600`** *(si falla la carga, bájalo a `115200`)*.
6. **Conecta y selecciona el puerto USB**:
   - Conecta tu ESP32-C3 SuperMini al computador con un cable USB-C **de datos** (no solo de carga).
   - Si no entra en modo carga automáticamente: mantén presionado **`BOOT`**, pulsa y suelta **`RST`**, y luego suelta **`BOOT`**.
   - Selecciona el puerto en **Herramientas → Puerto** (en Windows `COMx`; en Linux `/dev/ttyACMx`; en macOS `/dev/cu.usbmodem...`).
7. **Sube el programa**:
   - Haz clic en el botón **Subir (→)** y espera a que muestre `Hard resetting via RTS pin...`.
8. **Verifica que esté funcionando**:
   - Abre **Herramientas → Monitor Serie** y selecciona **`115200` baudios** abajo a la derecha.
   - Presiona **`RST`** y confirma que aparezca:
     ```text
     [BLE] Listo. Anunciando como "ESP32_ROVER" (NUS UUID: 6E400001-B5A3-F393-E0A9-E50E24DCCA9E)
     [LEDC] 4 canales (AIN1/AIN2/BIN1/BIN2) @ 2000 Hz, 10 bits (duty max = 1023)
     ```

#### Opción B: Cargar el código con PlatformIO
1. Abre la carpeta `firmware_esp32/` en **VS Code con PlatformIO** (ya configurada para `esp32-c3-devkitm-1` con USB CDC).
2. Conecta tu placa **ESP32-C3 SuperMini** por USB-C y ejecuta:
   ```bash
   cd firmware_esp32
   pio run --target upload
   pio device monitor
   ```
3. Verifica en el monitor serial los mismos mensajes `[BLE] Listo...` y `[LEDC] 4 canales...`.

### Paso 2: Instalar (o compilar) la App Android
La aplicación ya se encuentra compilada y lista para instalar:
1. **Desde GitHub Releases (recomendado, descarga directa):**
   Descarga el último APK BLE generado automáticamente desde [GitHub Releases (`esp32-BLE-rover-movile.apk`)](https://github.com/W4k4ndA/BT-BLE-rover-robot/releases/latest/download/esp32-BLE-rover-movile.apk) o escanea este código QR directamente desde tu teléfono Android:

   <p align="center">
     <a href="https://github.com/W4k4ndA/BT-BLE-rover-robot/releases/latest/download/esp32-BLE-rover-movile.apk">
       <img src="qr-descarga-apk.png" alt="QR de descarga directa del APK en GitHub Releases" width="220" />
     </a>
   </p>

2. **Desde el repositorio (APK precompilado):** También puedes descargar e instalar el archivo [`apk/esp32-rover.apk`](apk/esp32-rover.apk).
3. **Compilación manual (opcional, desde el código fuente en `app/`):**
   Si deseas compilarla tú mismo, abre el proyecto raíz en Android Studio / AI Studio o ejecuta:
   ```bash
   gradle :app:assembleDebug
   ```
   y luego instala el APK generado en tu dispositivo Android.

### Paso 3: Conectar por BLE y conducir
1. En el teléfono, pulsa **CONECTAR BLE** en la esquina superior derecha.
2. Concede los permisos de Bluetooth BLE y activa el adaptador si se solicita (no necesitas vincular el ESP32 manualmente en los ajustes de Android).
3. El escaneo BLE iniciará automáticamente; selecciona **`ESP32_ROVER`** (identificado con la insignia `ESP32` y su señal en `dBm`).
4. Cuando el LED cambie a **verde neón**, desliza el **joystick virtual** para conducir y observa en tiempo real el consumo PWM de cada motor y el nivel de batería del robot.

---

## 📡 Protocolo de comunicación BLE (Nordic UART Service - NUS)

- **Servicio GATT:** `6E400001-B5A3-F393-E0A9-E50E24DCCA9E`
- **App ➡️ ESP32 — Característica RX (`6E400002-B5A3-F393-E0A9-E50E24DCCA9E`, `WRITE` / `WRITE_NR`, ~22 Hz + Keepalive 250 ms):**
  - Por defecto (escala `±100` preseleccionada): `L:<izq>,R:<der>\n` (ej. `L:85,R:100`, `L:-75,R:75`, `L:0,R:0`). En la pestaña **ESP32** puedes cambiar la escala a `±255` si ajustas `APP_MAX_PWM = 255` en el firmware.
  - Formatos alternativos configurables en la pestaña **ESP32**: `M:<izq>,<der>`, `<izq>,<der>`, `L<izq> R<der>`.
  - Configuración BLE persistente (NVS): `NAME:<nuevo_nombre>\n` (guarda el nombre y reinicia el ESP32) y `NAME_RESET\n` (restaura `ESP32_ROVER`).
- **ESP32 ➡️ App — Característica TX (`6E400003-B5A3-F393-E0A9-E50E24DCCA9E`, `NOTIFY` / `READ`, cada 1000 ms):**
  - Telemetría de batería (`4×AA`): `BAT:<porcentaje>,V:<voltaje>\n` (ej. `BAT:82,V:5.95`).
  - Confirmación de renombrado: `NAME_OK:<nombre>\n` o `NAME_ERR:<detalle>\n`.

---

## 🧪 Ejercicios y prácticas recomendadas

Una vez armado el robot y en funcionamiento, puedes realizar estas prácticas progresivas:

1. ⚖️ **Calibración de zona muerta y arranque (*Stiction*):**
   - Modifica `TT_MIN_START_DUTY` en `firmware_esp32/src/main.cpp` (entre `0` y `350`) y observa cómo cambia la suavidad del arranque lento usando el modo **50% ECO** de la app.
2. 🔄 **Corrección de deriva mecánica (Trimming):**
   - Si un motor TT gira ligeramente más rápido que el otro al ir recto (`L:100,R:100`), agrega un factor de compensación (por ejemplo `0.95f`) en `applyMotorCommands()` para que el carrito siga una línea recta perfecta.
3. 🚧 **Sensor ultrasónico anticolisión (HC-SR04):**
   - Añade un HC-SR04 al ESP32 y bloquea el avance (`leftSpeed > 0 && rightSpeed > 0`) si detecta un obstáculo a menos de `20 cm`, enviando una alerta por notificación BLE con `sendBleNotification()` hacia el visor RX de la app.
4. ⚡ **Perfilado de descarga de batería bajo carga:**
   - Registra la caída de voltaje reportada en `V:x.xx` cuando el carrito pasa de reposo a **100% TURBO** y ajusta el parámetro `alpha` del filtro exponencial EMA (`filteredBatteryVolts`) para equilibrar rapidez y estabilidad de lectura.
5. 🏁 **Circuito de slalom y control proporcional:**
   - Coloca 5 conos en el suelo y cronometra el recorrido comparando el modo **50% ECO**, **75% SPORT** y **100% TURBO**, midiendo cómo influye el límite de potencia en la precisión de las curvas cerradas.
6. 🔦 **Luces de freno y reversa automáticas:**
   - Conecta LEDs traseros a dos pines extra del ESP32 que se enciendan automáticamente cuando `currentLeftCmd < 0 && currentRightCmd < 0` (reversa) o cuando ambos pasen de movimiento a `0` (freno).
7. 🧭 **Control de rumbo en lazo cerrado con IMU (MPU6050):**
   - Integra un giroscopio MPU6050 por I2C y un controlador PID sencillo en el ESP32 para mantener el ángulo recto aunque el suelo tenga desniveles cuando la app envíe `joyX = 0`.
