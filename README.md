# 🌱 Chinampa X (v3.1)
**Sistema Mecatrónico Automatizado de Control Microclimático en Lazo Cerrado y Monitoreo Inteligente por Visión Artificial para Cultivo de Precisión**

[![TecNM](https://img.shields.io/badge/TecNM-Instituto%20Tecnol%C3%B3gico%20de%20Iztapalapa-0F2C59?style=flat-square)](https://www.iztapalapa.tecnm.mx/)
[![Grupo](https://img.shields.io/badge/Grupo-IME--M7A-0D9488?style=flat-square)]()
[![Arquitectura](https://img.shields.io/badge/Arquitectura-Dual%20ESP32%20%2B%20ESP32--S3-EA580C?style=flat-square)]()
[![IA](https://img.shields.io/badge/Visi%C3%B3n%20IA-Groq%20Qwen%203.8%2027B-2563EB?style=flat-square)]()

---

## 📋 Descripción General

**Chinampa X** es una cámara bioclimática automatizada de cultivo de precisión ($63.60 \times 48.60 \times 32.00\text{ cm}$) inspirada en el principio de regulación térmica e hídrica de las chinampas del Valle de México. El sistema está diseñado para la germinación controlada de plántulas de alta sensibilidad y la fructificación de hongos gourmet (como *Lentinula edodes* grado Donko).

Para garantizar un lazo de control determinístico sin bloqueos por latencia de red, la versión **v3.1** implementa una **arquitectura distribuida de dos microcontroladores**:
1. **Nodo de Tiempo Real (`ESP32 DOIT DevKit C v1`):** Adquisición digital de sensores, ejecución del controlador **PID bidireccional** ($T_s = 2.0\text{ s}$) con protección *anti-windup*, lógica determinística mediante temporizadores `TON` y conmutación PWM de potencia.
2. **Nodo de Supervisión HMI y Visión Artificial (`DFRobot DFR1154 / ESP32-S3`):** Servidor web embebido en `LittleFS`, respaldo redundante de configuración (`microSD` + `NVS`), captura fotográfica VGA con cámara **OV3660**, iluminación infrarroja automática nocturna y diagnóstico fitosanitario multimodal mediante la **API de Groq**.

---

## ⚙️ Arquitectura del Sistema y Características Principales

* **Control Térmico Bidireccional (PID):**
  * **Calefacción (`DIRECT`):** Arreglo paralelo de cable resistivo de silicona ($3 \times 1.7\text{ m}$ a $5\,\Omega/\text{m}$, $50.82\text{ W}$ a $12\text{ V}_{\text{cc}}$) gobernado por MOSFET de nivel lógico **IRLZ44N**.
  * **Enfriamiento (`REVERSE`):** 2 celdas termoeléctricas Peltier **TEC1-12706** ($132\text{ W}$ combinados) conmutadas a $20\text{ kHz}$ mediante módulo dual **AOD4184A / D4184** acoplado a un **filtro paso-bajas Buck LC** ($L = 100\,\mu\text{H}$, $C = 1000\,\mu\text{F}$, $f_c = 503.3\text{ Hz}$, atenuación de $64.0\text{ dB}$).
  * **Enclavamiento de Seguridad:** Activación obligatoria al $100\%$ de los ventiladores internos y externos de disipación siempre que `pctPeltier > 0`.
* **Control Higrométrico y Ventilación:**
  * Humidificador ultrasónico piezoeléctrico excitado mediante oscilador astable **NE555 + IRFZ44N** con control por histéresis ($30\% - 95\%\text{ HR}$).
  * **3 bancos independientes de ventilación PWM** (flujo interno, cara fría Peltier y cara caliente Peltier).
* **Fotobiomodulación UV-Solar:**
  * Ciclo circadiano automatizado de **16 h ON / 8 h OFF** con rampas lineales de $1\text{ h}$ al amanecer y atardecer.
* **Visión Artificial e Interfaz Web (HMI):**
  * Panel web responsivo alojado en `LittleFS` con operación híbrida **Wi-Fi STA** (conexión a internet para Groq Vision) y modo respaldo **Access Point local** (`Chinampa_X` en `http://192.168.4.1`).
  * Activación automática de iluminación infrarroja (`GPIO 47`) cuando la luz UV está apagada (`0%`) para inspección nocturna.

---

## 📂 Estructura del Repositorio

```text
proyecto_chinampa_x/
├── doc/
│   ├── Chinampa_X_Informe_Final_IME_M7A-v3.docx   # Informe técnico completo (Formato TecNM / CACEI)
│   └── Chinampa_X_Informe_Final_IME_M7A-v3.pdf    # Versión PDF lista para entrega
├── src/
│   └── arduino IDE/
│       ├── ESP32-DevKit-C-v1/
│       │   └── ESP32-DevKit-C-v1.ino              # Firmware Nodo Tiempo Real (PID, TON, UART2, NVS)
│       └── ESP32-S3-DFR1154/
│           ├── ESP32-S3-DFR1154.ino               # Firmware Nodo Maestro (HMI, OV3660, SD, Groq API)
│           └── data/
│               └── index.html                     # Interfaz Hombre-Máquina (HMI Web v3.1 para LittleFS)
└── README.md
```

---

## 🔌 Mapa de Conexiones y Pines (Pinout)

### Enlace Inter-MCU (Bus UART Cruzado a `115200 bps`, `8N1`, tramas JSON)
| ESP32 DOIT DevKit C v1 | DFRobot DFR1154 (ESP32-S3) | Descripción |
| :--- | :--- | :--- |
| `GPIO 16` (`RX2`) | `GPIO 43` (`TX`) | Recepción de consignas y comandos desde HMI |
| `GPIO 17` (`TX2`) | `GPIO 44` (`RX`) | Envío de telemetría de sensores y estados cada $2.0\text{ s}$ |
| `GND` | `GND` | Tierra común de referencia en topología estrella |

### Periféricos — `ESP32 DOIT DevKit C v1` (Control en Tiempo Real)
| Pin GPIO | Señal | Protocolo / Tipo | Carga / Periférico Conectado |
| :--- | :--- | :--- | :--- |
| `GPIO 21 / 22` | `SDA / SCL` | $\text{I}^2\text{C}$ (`0x44`) | Sensor ambiental **Sensirion SHT30** (Temp. y HR) |
| `GPIO 4` | `DATA_1W` | 1-Wire | Sonda hermética **DS18B20** (Temperatura de sustrato) |
| `GPIO 26` | `PWM_CAL` | PWM 8-bit | MOSFET **IRLZ44N** — Cable calefactable ($50.82\text{ W}$) |
| `GPIO 27` | `PWM_PELT` | PWM $20\text{ kHz}$ | Módulo Dual **AOD4184A** + Filtro LC — 2 Celdas Peltier ($132\text{ W}$) |
| `GPIO 14` | `PWM_VFLUJO` | PWM 8-bit | MOSFET **IRLZ44N** — Banco 1: Ventiladores de flujo interno |
| `GPIO 32` | `PWM_VPEXT` | PWM 8-bit | MOSFET **IRLZ44N** — Banco 2: Ventiladores disipador caliente Peltier |
| `GPIO 33` | `PWM_VPINT` | PWM 8-bit | MOSFET **IRLZ44N** — Banco 3: Ventiladores disipador frío Peltier |
| `GPIO 25` | `PWM_LUZ` | PWM 8-bit | MOSFET **IRLZ44N** — Tira LED UV-Solar ($18\text{ W}$) |
| `GPIO 13` | `CTRL_HUMI` | Digital | Oscilador **NE555 + IRFZ44N** — Humidificador ultrasónico |
| `GPIO 2` | `HEARTBEAT` | Digital | LED integrado de estado (4 destellos cada $2\text{ s}$) |

### Periféricos — `DFRobot DFR1154` (ESP32-S3 AI Camera)
| Pin GPIO | Señal | Protocolo / Tipo | Función |
| :--- | :--- | :--- | :--- |
| `GPIO 47` | `PIN_IR` | Digital | Arreglo de LEDs infrarrojos para visión nocturna |
| `GPIO 10–13` | `SPI_SD` | SPI ($4\text{ MHz}$) | Ranura microSD (`/config.json` y `/ultima_foto.jpg`) |
| `DVP + SCCB` | `OV3660` | Cámara 3 MP | Captura VGA JPEG ($640 \times 480$) en PSRAM externa ($8\text{ MB}$) |

---

## 🛠️ Requisitos de Software y Despliegue

### 1. Bibliotecas Necesarias (Arduino IDE / PlatformIO)
* `PID` (`PID_v1` por Brett Beauregard)
* `ArduinoJson` (v7.x)
* `ArtronShop_SHT3x`
* `OneWire` y `DallasTemperature`
* Bibliotecas nativas del core ESP32 (`WiFi`, `WebServer`, `HTTPClient`, `WiFiClientSecure`, `LittleFS`, `SD`, `Preferences`, `esp_camera`)

### 2. Configuración de Credenciales (Seguridad)
Antes de compilar `src/arduino IDE/ESP32-S3-DFR1154/ESP32-S3-DFR1154.ino`, configura tus credenciales locales en las constantes correspondientes (nunca subas tu llave activa a repositorios públicos):
```cpp
const char* WIFI_SSID = "TU_RED_WIFI";
const char* WIFI_PASS = "TU_CONTRASEÑA_WIFI";
const char* GROQ_API_KEY = "gsk_TU_API_KEY_DE_GROQ";
```

### 3. Carga de Firmware y Sistema de Archivos
1. **ESP32 DOIT DevKit C v1:** Seleccionar placa *DOIT ESP32 DEVKIT V1* y cargar `ESP32-DevKit-C-v1.ino`.
2. **DFRobot DFR1154:** Seleccionar placa *ESP32S3 Dev Module* con **PSRAM habilitada (`OPI PSRAM`)** y partición con **LittleFS**.
3. Subir la carpeta `data/` (`index.html`) mediante la herramienta **ESP32 Sketch Data Upload (LittleFS)** y posteriormente cargar `ESP32-S3-DFR1154.ino`.

---

## 👥 Equipo de Desarrollo (Grupo IME-M7A)

* **Olazagasti Galindo Donkan Adonai** (`231080435`) — *Arquitectura Dual-ESP32, Firmware PID/IA, Diseño Electrónico y Filtro LC*
* **Alvarez Mendoza Mauricio** — *Integración Hardware, Potencia y Pruebas Experimentales*
* **Tentle Ibañez Karla Itzel** — *Documentación Técnica, Sensores e Interfaz HMI*
* **Trejo Cabrera Sergio Valente** — *Estructura Térmica, Cableado y Validación de Actuadores*
* **Valdez Sánchez Alexandra** — *Protocolo de Pruebas, Presupuesto y Control de Calidad*

**Docente:** Ing. Sigfrido Oscar Soria Frías  
**Asignaturas:** Sistemas Inteligentes para la Automatización Industrial · Microcontroladores y Microprocesadores  
**Institución:** Tecnológico Nacional de México — Instituto Tecnológico de Iztapalapa (Periodo 2026-2)