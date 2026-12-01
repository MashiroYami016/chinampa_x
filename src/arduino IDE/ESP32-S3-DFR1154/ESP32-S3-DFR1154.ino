#include <WiFi.h>
#include <WebServer.h>
#include <LittleFS.h>
#include <FS.h>
#include <SD.h>
#include <SPI.h>
#include <Preferences.h>
#include <HTTPClient.h>
#include <WiFiClientSecure.h>
#include <ArduinoJson.h>
#include <esp_camera.h>
#include <esp_err.h>
#include <mbedtls/base64.h>
#include <stdlib.h>
#include <esp_partition.h>

// ============================================================================
// CHINAMPA - DFRobot DFR1154 (ESP32-S3 + OV3660)
// WebServer + LittleFS + microSD + UART + Groq Vision
// UART JSON: auto, sp, spHum, cicloLuz, luzCircMax,
//            ventFlujoInt, ventPeltierInt, ventPeltierExt, pelt, cal, luz, humi
// ============================================================================

// --------------------------- CREDENCIALES -----------------------------------
const char *WIFI_STA_SSID = "ESTABLECER SSID";
const char *WIFI_STA_PASS = "PASSWORD SSID";

const char *WIFI_AP_SSID = "Chinampa_X";
const char *WIFI_AP_PASS = "ESTABLECER CONTRASEÑA";

const char *GROQ_API_KEY = "Aqui API KEY GROQ";
const char *GROQ_MODEL = "qwen/qwen3.8-27b";
const char *GROQ_URL = "https://api.groq.com/openai/v1/chat/completions";

// ------------------------------- UART ---------------------------------------
const int PIN_UART_TX = 43;
const int PIN_UART_RX = 44;

// --------------------------- MICROSD (SPI) ----------------------------------
const int SD_SCK_PIN  = 12;
const int SD_MISO_PIN = 13;
const int SD_MOSI_PIN = 11;
const int SD_CS_PIN   = 10;

// --------------------------- CAMARA OV3660 ----------------------------------
#define PWDN_GPIO_NUM   -1
#define RESET_GPIO_NUM  -1
#define XCLK_GPIO_NUM    5
#define Y9_GPIO_NUM      4
#define Y8_GPIO_NUM      6
#define Y7_GPIO_NUM      7
#define Y6_GPIO_NUM     14
#define Y5_GPIO_NUM     17
#define Y4_GPIO_NUM     21
#define Y3_GPIO_NUM     18
#define Y2_GPIO_NUM     16
#define VSYNC_GPIO_NUM   1
#define HREF_GPIO_NUM    2
#define PCLK_GPIO_NUM   15
#define SIOD_GPIO_NUM    8
#define SIOC_GPIO_NUM    9

// ---------------------------- OBJETOS ---------------------------------------
WebServer server(80);
Preferences prefs;

bool sdDisponible = false;
bool camaraDisponible = false;
bool littleFsDisponible = false;
bool pendienteGuardarSD = false;

static constexpr uint8_t PIN_IR = 47;
static constexpr uint8_t IR_ON_LEVEL = HIGH;
static constexpr uint8_t IR_OFF_LEVEL = LOW;
bool irEncendido = false;

unsigned long ultimaTelemetriaUART = 0;
bool telemetriaUARTRecibida = false;
unsigned long ultimoCambioSlider = 0;

// ------------------------- ESTADO COMPARTIDO --------------------------------
struct EstadoChinampa {
  float tempCama = 0.0f;
  float tempAmbiente = 0.0f;
  float humAmbiente = 0.0f;
  float pwmOut = 0.0f;

  int ventFlujoInt = 0;
  int ventPeltierInt = 0;
  int ventPeltierExt = 0;

  int pelt = 0;
  int cal = 0;
  int luz = 0;
  int humi = 0;

  bool modoAuto = false;
  double setpoint = 30.0;
  double setpointHum = 70.0;

  bool cicloLuz = false;
  int luzCircMax = 100;

  String modoTexto = "MANUAL";
  String diagnosticoIA = "Sin análisis reciente.";
};

EstadoChinampa estado;

// ============================================================================
// LITTLEFS
// ============================================================================
bool iniciarLittleFS() {
  Serial.println("\n========== DIAGNOSTICO LITTLEFS ==========");
  Serial.printf("Flash detectada: %u MB\n", (unsigned)(ESP.getFlashChipSize() / (1024 * 1024)));

  const esp_partition_t *particion =
      esp_partition_find_first(ESP_PARTITION_TYPE_DATA, ESP_PARTITION_SUBTYPE_ANY, "spiffs");

  if (particion == nullptr) {
    Serial.println("ERROR: NO EXISTE LA PARTICION SPIFFS.");
    Serial.println("==========================================");
    return false;
  }

  bool montado = LittleFS.begin(false, "/littlefs", 10, "spiffs");
  if (!montado) {
    Serial.println("ERROR: particion encontrada, pero LittleFS no pudo montarse.");
    Serial.println("==========================================");
    return false;
  }

  Serial.println("LittleFS montado correctamente.");
  Serial.printf("Espacio total: %u bytes | Usado: %u bytes\n",
                (unsigned)LittleFS.totalBytes(), (unsigned)LittleFS.usedBytes());

  if (!LittleFS.exists("/index.html")) {
    Serial.println("ADVERTENCIA: falta index.html.");
  } else {
    Serial.println("index.html encontrado correctamente.");
  }
  Serial.println("==========================================");
  return true;
}

// ============================================================================
// MICROSD
// ============================================================================
bool iniciarSD() {
  pinMode(SD_CS_PIN, OUTPUT);
  digitalWrite(SD_CS_PIN, HIGH);

  SPI.begin(SD_SCK_PIN, SD_MISO_PIN, SD_MOSI_PIN, SD_CS_PIN);

  if (!SD.begin(SD_CS_PIN, SPI, 4000000)) {
    Serial.println("ERROR: SD.begin() no pudo inicializar la microSD.");
    return false;
  }

  uint8_t tipo = SD.cardType();
  if (tipo == CARD_NONE) {
    Serial.println("ERROR: No se detectó una tarjeta microSD.");
    SD.end();
    return false;
  }

  Serial.printf("microSD OK. Tipo: %u | Capacidad: %llu MB\n",
                (unsigned)tipo, SD.cardSize() / (1024ULL * 1024ULL));
  return true;
}

// ============================================================================
// CAMARA OV3660
// ============================================================================
bool iniciarCamara() {
  Serial.printf("PSRAM: %s | Total: %u bytes | Libre: %u bytes\n",
                psramFound() ? "DETECTADA" : "NO DETECTADA",
                (unsigned)ESP.getPsramSize(),
                (unsigned)ESP.getFreePsram());

  camera_config_t config = {};
  config.ledc_channel = LEDC_CHANNEL_0;
  config.ledc_timer = LEDC_TIMER_0;

  config.pin_d0 = Y2_GPIO_NUM;
  config.pin_d1 = Y3_GPIO_NUM;
  config.pin_d2 = Y4_GPIO_NUM;
  config.pin_d3 = Y5_GPIO_NUM;
  config.pin_d4 = Y6_GPIO_NUM;
  config.pin_d5 = Y7_GPIO_NUM;
  config.pin_d6 = Y8_GPIO_NUM;
  config.pin_d7 = Y9_GPIO_NUM;

  config.pin_xclk = XCLK_GPIO_NUM;
  config.pin_pclk = PCLK_GPIO_NUM;
  config.pin_vsync = VSYNC_GPIO_NUM;
  config.pin_href = HREF_GPIO_NUM;

  config.pin_sccb_sda = SIOD_GPIO_NUM;
  config.pin_sccb_scl = SIOC_GPIO_NUM;

  config.pin_pwdn = PWDN_GPIO_NUM;
  config.pin_reset = RESET_GPIO_NUM;

  config.xclk_freq_hz = 20000000;
  config.pixel_format = PIXFORMAT_JPEG;
  config.frame_size = FRAMESIZE_VGA;
  config.jpeg_quality = 14;
  config.fb_count = 1;
  config.fb_location = CAMERA_FB_IN_PSRAM;
  config.grab_mode = CAMERA_GRAB_LATEST;
  config.jpeg_buffer_size = 0;

  esp_err_t err = esp_camera_init(&config);
  if (err != ESP_OK) {
    Serial.printf("ERROR iniciando OV3660: 0x%08X (%s)\n",
                  (unsigned)err, esp_err_to_name(err));
    return false;
  }

  sensor_t *sensor = esp_camera_sensor_get();
  if (sensor != nullptr && sensor->id.PID == OV3660_PID) {
    sensor->set_vflip(sensor, 1);
    sensor->set_brightness(sensor, 1);
    sensor->set_saturation(sensor, -2);
  }

  Serial.println("Cámara OV3660 iniciada correctamente.");
  return true;
}

// ============================================================================
// ILUMINACION INFRARROJA
// ============================================================================
void actualizarIRSegunIluminacion() {
  const bool debeEncenderIR = (estado.luz <= 0);
  digitalWrite(PIN_IR, debeEncenderIR ? IR_ON_LEVEL : IR_OFF_LEVEL);
  irEncendido = debeEncenderIR;
}

// ============================================================================
// CONFIGURACION: SD + NVS (Preferences)
// ============================================================================
String crearJsonConfiguracion() {
  JsonDocument doc;
  doc["auto"] = estado.modoAuto;
  doc["sp"] = estado.setpoint;
  doc["spHum"] = estado.setpointHum;
  doc["cicloLuz"] = estado.cicloLuz;
  doc["luzCircMax"] = estado.luzCircMax;
  doc["ventFlujoInt"] = estado.ventFlujoInt;
  doc["ventPeltierInt"] = estado.ventPeltierInt;
  doc["ventPeltierExt"] = estado.ventPeltierExt;
  doc["pelt"] = estado.pelt;
  doc["cal"] = estado.cal;
  doc["luz"] = estado.luz;
  doc["humi"] = estado.humi;

  String jsonStr;
  serializeJson(doc, jsonStr);
  return jsonStr;
}

void guardarConfiguracion() {
  String jsonStr = crearJsonConfiguracion();

  if (sdDisponible) {
    File f = SD.open("/config.json", FILE_WRITE);
    if (f) {
      size_t escritos = f.print(jsonStr);
      f.close();
      if (escritos != jsonStr.length()) {
        Serial.println("ADVERTENCIA: escritura incompleta de config.json en SD.");
      }
    } else {
      Serial.println("ADVERTENCIA: no se pudo abrir config.json en SD.");
    }
  }

  prefs.begin("chinampa_s3", false);
  prefs.putString("cfg", jsonStr);
  prefs.end();
  Serial.println("Configuración guardada en NVS.");
}

bool aplicarConfiguracionDesdeJson(const String &jsonStr) {
  JsonDocument doc;
  DeserializationError error = deserializeJson(doc, jsonStr);
  if (error) {
    Serial.printf("JSON de configuración inválido: %s\n", error.c_str());
    return false;
  }

  estado.modoAuto = doc["auto"] | false;
  estado.setpoint = constrain((double)(doc["sp"] | 30.0), 10.0, 40.0);
  estado.setpointHum = constrain((double)(doc["spHum"] | 70.0), 30.0, 95.0);
  estado.cicloLuz = doc["cicloLuz"] | false;
  estado.luzCircMax = constrain((int)(doc["luzCircMax"] | 100), 0, 100);

  estado.ventFlujoInt = doc["ventFlujoInt"] | (doc["vent"] | 0);
  estado.ventPeltierInt = doc["ventPeltierInt"] | 0;
  estado.ventPeltierExt = doc["ventPeltierExt"] | 0;

  estado.ventFlujoInt = constrain(estado.ventFlujoInt, 0, 100);
  estado.ventPeltierInt = constrain(estado.ventPeltierInt, 0, 100);
  estado.ventPeltierExt = constrain(estado.ventPeltierExt, 0, 100);
  estado.pelt = constrain((int)(doc["pelt"] | 0), 0, 100);
  estado.cal = constrain((int)(doc["cal"] | 0), 0, 100);
  estado.luz = constrain((int)(doc["luz"] | 0), 0, 100);
  estado.humi = constrain((int)(doc["humi"] | 0), 0, 100);
  return true;
}

void cargarConfiguracion() {
  String jsonStr;

  if (sdDisponible && SD.exists("/config.json")) {
    File f = SD.open("/config.json", FILE_READ);
    if (f) {
      jsonStr = f.readString();
      f.close();
    }
  }

  if (jsonStr.length() > 0 && aplicarConfiguracionDesdeJson(jsonStr)) {
    Serial.println("Configuración cargada desde microSD.");
    return;
  }

  prefs.begin("chinampa_s3", true);
  jsonStr = prefs.getString("cfg", "");
  prefs.end();

  if (jsonStr.length() > 0 && aplicarConfiguracionDesdeJson(jsonStr)) {
    Serial.println("Configuración cargada desde NVS.");
  } else {
    Serial.println("No hay configuración guardada; se usan valores iniciales.");
  }
}

// ============================================================================
// COMUNICACION UART
// ============================================================================
void enviarConfigPorUART() {
  JsonDocument doc;
  doc["auto"] = estado.modoAuto;
  doc["sp"] = estado.setpoint;
  doc["spHum"] = estado.setpointHum;
  doc["cicloLuz"] = estado.cicloLuz;
  doc["luzCircMax"] = estado.luzCircMax;

  doc["ventFlujoInt"] = estado.ventFlujoInt;
  doc["ventPeltierInt"] = estado.ventPeltierInt;
  doc["ventPeltierExt"] = estado.ventPeltierExt;
  doc["vent"] = estado.ventFlujoInt;

  doc["pelt"] = estado.pelt;
  doc["cal"] = estado.cal;
  doc["luz"] = estado.luz;
  doc["humi"] = estado.humi;

  serializeJson(doc, Serial1);
  Serial1.println();
}

void procesarTelemetriaUART(String linea) {
  linea.trim();
  if (linea.length() == 0) return;

  JsonDocument doc;
  DeserializationError error = deserializeJson(doc, linea);
  if (error) {
    Serial.printf("UART: JSON inválido: %s\n", error.c_str());
    return;
  }

  estado.tempCama = doc["tempCama"] | estado.tempCama;
  estado.tempAmbiente = doc["tempAmbiente"] | estado.tempAmbiente;
  estado.humAmbiente = doc["humAmbiente"] | estado.humAmbiente;
  estado.pwmOut = doc["pwmOut"] | estado.pwmOut;

  const char *modo = doc["modo"] | nullptr;
  if (modo != nullptr) estado.modoTexto = modo;

  if (estado.modoAuto) {
    estado.ventFlujoInt = doc["ventFlujoInt"] | (doc["vent"] | estado.ventFlujoInt);
    estado.ventPeltierInt = doc["ventPeltierInt"] | estado.ventPeltierInt;
    estado.ventPeltierExt = doc["ventPeltierExt"] | estado.ventPeltierExt;
    estado.pelt = doc["pelt"] | estado.pelt;
    estado.cal = doc["cal"] | estado.cal;
    estado.humi = doc["humi"] | estado.humi;
  }

  if (estado.cicloLuz) {
    estado.luz = doc["luz"] | estado.luz;
  }

  ultimaTelemetriaUART = millis();
  telemetriaUARTRecibida = true;
  actualizarIRSegunIluminacion();
}

void leerTelemetriaUART() {
  static String lineaUART;

  while (Serial1.available()) {
    char c = (char)Serial1.read();

    if (c == '\n') {
      procesarTelemetriaUART(lineaUART);
      lineaUART = "";
    } else if (c != '\r') {
      if (lineaUART.length() < 700) {
        lineaUART += c;
      } else {
        lineaUART = "";
        Serial.println("UART: línea descartada por exceder 700 caracteres.");
      }
    }
  }
}

// ============================================================================
// CAPTURA Y ALMACENAMIENTO DE FOTOGRAFIA
// ============================================================================
bool capturarYGuardarFoto() {
  if (!camaraDisponible) {
    Serial.println("ERROR: la cámara no está inicializada.");
    return false;
  }

  actualizarIRSegunIluminacion();
  if (irEncendido) delay(150);

  camera_fb_t *fb = esp_camera_fb_get();
  if (fb == nullptr) {
    Serial.println("ERROR: esp_camera_fb_get() devolvió NULL.");
    return false;
  }

  Serial.printf("Foto capturada: %u bytes (%ux%u)\n",
                (unsigned)fb->len, (unsigned)fb->width, (unsigned)fb->height);

  fs::FS &fs = sdDisponible ? (fs::FS &)SD : (fs::FS &)LittleFS;

  const char *tmpPath = "/ultima_foto.tmp";
  const char *finalPath = "/ultima_foto.jpg";
  if (fs.exists(tmpPath)) fs.remove(tmpPath);

  File file = fs.open(tmpPath, FILE_WRITE);
  if (!file) {
    Serial.println("ERROR: no se pudo abrir /ultima_foto.tmp para escribir.");
    esp_camera_fb_return(fb);
    return false;
  }

  const size_t bytesEsperados = fb->len;
  const size_t escritos = file.write(fb->buf, bytesEsperados);
  file.flush();
  file.close();
  esp_camera_fb_return(fb);

  if (escritos != bytesEsperados) {
    Serial.printf("ERROR: escritura incompleta (%u/%u bytes).\n",
                  (unsigned)escritos, (unsigned)bytesEsperados);
    fs.remove(tmpPath);
    return false;
  }

  if (fs.exists(finalPath)) fs.remove(finalPath);
  if (!fs.rename(tmpPath, finalPath)) {
    Serial.println("ERROR: no se pudo renombrar la fotografia temporal.");
    fs.remove(tmpPath);
    return false;
  }

  Serial.printf("Bytes guardados: %u\n", (unsigned)escritos);
  return true;
}

// ============================================================================
// ANALISIS DE IMAGEN CON GROQ VISION
// ============================================================================
String analizarFotoConGroq() {
  if (WiFi.status() != WL_CONNECTED) {
    return "Sin internet: conecta la DFR1154 a una red Wi-Fi con acceso a internet.";
  }

  if (String(GROQ_API_KEY).length() < 20 ||
      String(GROQ_API_KEY) == "PEGA_AQUI_TU_API_KEY") {
    return "Falta configurar GROQ_API_KEY en el código.";
  }

  fs::FS &fs = sdDisponible ? (fs::FS &)SD : (fs::FS &)LittleFS;
  File file = fs.open("/ultima_foto.jpg", FILE_READ);
  if (!file) return "No se encontró /ultima_foto.jpg.";

  size_t len = file.size();
  if (len == 0 || len > 5 * 1024 * 1024) {
    file.close();
    return "La fotografía está vacía o supera el límite local de 5 MB.";
  }

  uint8_t *imageBuffer = (uint8_t *)ps_malloc(len);
  if (imageBuffer == nullptr) imageBuffer = (uint8_t *)malloc(len);

  if (imageBuffer == nullptr) {
    file.close();
    return "Error: no hay memoria suficiente para leer la fotografía.";
  }

  size_t leidos = file.read(imageBuffer, len);
  file.close();
  if (leidos != len) {
    free(imageBuffer);
    return "Error leyendo la fotografía desde el almacenamiento.";
  }

  size_t base64Capacity = 4 * ((len + 2) / 3) + 1;
  unsigned char *base64Buffer = (unsigned char *)ps_malloc(base64Capacity);
  if (base64Buffer == nullptr) base64Buffer = (unsigned char *)malloc(base64Capacity);

  if (base64Buffer == nullptr) {
    free(imageBuffer);
    return "Error reservando memoria para convertir la imagen a Base64.";
  }

  size_t base64Length = 0;
  int b64err = mbedtls_base64_encode(base64Buffer, base64Capacity,
                                     &base64Length, imageBuffer, len);
  free(imageBuffer);

  if (b64err != 0) {
    free(base64Buffer);
    return "Error convirtiendo la fotografía a Base64.";
  }
  base64Buffer[base64Length] = '\0';

  String imageBase64;
  imageBase64.reserve(base64Length);
  imageBase64 = (const char *)base64Buffer;
  free(base64Buffer);

  WiFiClientSecure client;
  client.setInsecure();
  client.setTimeout(30000);

  HTTPClient http;
  http.setTimeout(45000);

  if (!http.begin(client, GROQ_URL)) {
    return "Error iniciando la conexión HTTPS con Groq.";
  }

  http.addHeader("Content-Type", "application/json");
  http.addHeader("Authorization", String("Bearer ") + GROQ_API_KEY);

  JsonDocument req;
  req["model"] = GROQ_MODEL;
  req["max_completion_tokens"] = 1500;
  req["temperature"] = 0.2;

  JsonArray messages = req["messages"].to<JsonArray>();
  JsonObject msg = messages.add<JsonObject>();
  msg["role"] = "user";

  JsonArray content = msg["content"].to<JsonArray>();

  JsonObject imagePart = content.add<JsonObject>();
  imagePart["type"] = "image_url";
  imagePart["image_url"]["url"] = String("data:image/jpeg;base64,") + imageBase64;

  JsonObject textPart = content.add<JsonObject>();
  textPart["type"] = "text";
  textPart["text"] =
      "Analiza esta imagen de una charola germinadora en una cámara cerrada. "
      "Responde en español y en máximo 3 líneas: 1) estado general visible de las plantas; "
      "2) posibles signos visibles de estrés hídrico, térmico o plagas; "
      "3) una recomendación breve. No inventes síntomas que no puedan observarse en la imagen.";

  String payload;
  serializeJson(req, payload);
  imageBase64 = "";

  int httpCode = http.POST(payload);
  String responseBody = http.getString();
  String resultado = "Error API Groq. HTTP " + String(httpCode);

  if (httpCode == HTTP_CODE_OK) {
    JsonDocument responseDoc;
    DeserializationError error = deserializeJson(responseDoc, responseBody);

    if (!error) {
      JsonObject msgObj = responseDoc["choices"][0]["message"];
      String textoContent = String(msgObj["content"] | "");
      String textoReasoning = String(msgObj["reasoning"] | "");
      textoContent.trim();
      textoReasoning.trim();

      if (textoContent.length() > 0) {
        resultado = textoContent;
      } else if (textoReasoning.length() > 0) {
        resultado = textoReasoning;
      } else {
        const char *finish = responseDoc["choices"][0]["finish_reason"] | "desconocido";
        const char *refusal = msgObj["refusal"] | nullptr;
        int compTokens = responseDoc["usage"]["completion_tokens"] | -1;

        if (refusal != nullptr) {
          resultado = "Groq rechazó el análisis: " + String(refusal);
        } else {
          resultado = "Sin contenido (finish_reason: " + String(finish) +
                      ", completion_tokens: " + String(compTokens) + ").";
        }
      }
    } else {
      resultado = "No se pudo interpretar la respuesta JSON de Groq.";
    }
  } else {
    if (responseBody.length() > 350) responseBody.remove(350);
    if (responseBody.length() > 0) resultado += ": " + responseBody;
  }

  http.end();
  return resultado;
}

// ============================================================================
// RUTAS DEL SERVIDOR WEB
// ============================================================================
void configurarRutasWeb() {
  server.on("/", HTTP_GET, []() {
    if (!littleFsDisponible) {
      server.send(500, "text/plain", "LittleFS no está disponible.");
      return;
    }

    File file = LittleFS.open("/index.html", FILE_READ);
    if (!file) {
      server.send(404, "text/plain", "Sube index.html a LittleFS.");
      return;
    }

    server.sendHeader("Cache-Control", "no-store, no-cache, must-revalidate");
    server.streamFile(file, "text/html; charset=utf-8");
    file.close();
  });

  server.on("/status", HTTP_GET, []() {
    JsonDocument doc;
    doc["tempCama"] = estado.tempCama;
    doc["tempAmbiente"] = estado.tempAmbiente;
    doc["humAmbiente"] = estado.humAmbiente;
    doc["pwmOut"] = estado.pwmOut;
    doc["ventFlujoInt"] = estado.ventFlujoInt;
    doc["ventPeltierInt"] = estado.ventPeltierInt;
    doc["ventPeltierExt"] = estado.ventPeltierExt;
    doc["vent"] = estado.ventFlujoInt;
    doc["pelt"] = estado.pelt;
    doc["cal"] = estado.cal;
    doc["luz"] = estado.luz;
    doc["humi"] = estado.humi;
    doc["auto"] = estado.modoAuto ? 1 : 0;
    doc["setpoint"] = estado.setpoint;
    doc["setpointHum"] = estado.setpointHum;
    doc["cicloLuz"] = estado.cicloLuz ? 1 : 0;
    doc["luzCircMax"] = estado.luzCircMax;
    doc["modo"] = estado.modoTexto;
    doc["ia"] = estado.diagnosticoIA;
    doc["sd"] = sdDisponible;
    doc["camara"] = camaraDisponible;
    doc["ir"] = irEncendido;
    doc["wifi"] = WiFi.status() == WL_CONNECTED;
    doc["uart"] = telemetriaUARTRecibida && (millis() - ultimaTelemetriaUART < 4000);
    doc["uartAgeMs"] = telemetriaUARTRecibida ? (millis() - ultimaTelemetriaUART) : 0;

    String output;
    serializeJson(doc, output);
    server.send(200, "application/json", output);
  });

  server.on("/update", HTTP_GET, []() {
    bool huboCambios = false;

    if (server.hasArg("auto")) {
      estado.modoAuto = (server.arg("auto") == "1");
      huboCambios = true;
    }
    if (server.hasArg("setpoint")) {
      estado.setpoint = constrain(server.arg("setpoint").toDouble(), 10.0, 40.0);
      huboCambios = true;
    }
    if (server.hasArg("setpointHum")) {
      estado.setpointHum = constrain(server.arg("setpointHum").toDouble(), 30.0, 95.0);
      huboCambios = true;
    }
    if (server.hasArg("cicloLuz")) {
      estado.cicloLuz = (server.arg("cicloLuz") == "1");
      huboCambios = true;
    }
    if (server.hasArg("luzCircMax")) {
      estado.luzCircMax = constrain(server.arg("luzCircMax").toInt(), 0, 100);
      huboCambios = true;
    }

    // La iluminación UV manual es independiente del modo automático térmico/hídrico
    if (!estado.cicloLuz && server.hasArg("luz")) {
      estado.luz = constrain(server.arg("luz").toInt(), 0, 100);
      huboCambios = true;
    }

    if (!estado.modoAuto) {
      if (server.hasArg("ventFlujoInt")) {
        estado.ventFlujoInt = constrain(server.arg("ventFlujoInt").toInt(), 0, 100);
        huboCambios = true;
      } else if (server.hasArg("vent")) {
        estado.ventFlujoInt = constrain(server.arg("vent").toInt(), 0, 100);
        huboCambios = true;
      }
      if (server.hasArg("ventPeltierInt")) {
        estado.ventPeltierInt = constrain(server.arg("ventPeltierInt").toInt(), 0, 100);
        huboCambios = true;
      }
      if (server.hasArg("ventPeltierExt")) {
        estado.ventPeltierExt = constrain(server.arg("ventPeltierExt").toInt(), 0, 100);
        huboCambios = true;
      }
      if (server.hasArg("pelt")) { estado.pelt = constrain(server.arg("pelt").toInt(), 0, 100); huboCambios = true; }
      if (server.hasArg("cal"))  { estado.cal  = constrain(server.arg("cal").toInt(), 0, 100); huboCambios = true; }
      if (server.hasArg("humi")) { estado.humi = constrain(server.arg("humi").toInt(), 0, 100); huboCambios = true; }
    }

    if (huboCambios) {
      actualizarIRSegunIluminacion();
      enviarConfigPorUART();
      pendienteGuardarSD = true;
      ultimoCambioSlider = millis();
    }

    server.send(200, "text/plain", "OK");
  });

  server.on("/capture", HTTP_GET, []() {
    if (capturarYGuardarFoto()) {
      server.send(200, "text/plain", "OK");
    } else {
      server.send(500, "text/plain", "Error de captura o almacenamiento.");
    }
  });

  server.on("/foto", HTTP_GET, []() {
    fs::FS &fs = sdDisponible ? (fs::FS &)SD : (fs::FS &)LittleFS;
    File file = fs.open("/ultima_foto.jpg", FILE_READ);
    if (!file) {
      server.send(404, "text/plain", "Sin foto guardada.");
      return;
    }

    server.sendHeader("Cache-Control", "no-store, no-cache, must-revalidate, max-age=0");
    server.sendHeader("Pragma", "no-cache");
    server.sendHeader("Expires", "0");
    server.streamFile(file, "image/jpeg");
    file.close();
  });

  server.on("/analizar", HTTP_GET, []() {
    if (!capturarYGuardarFoto()) {
      server.send(500, "text/plain", "No se pudo capturar/guardar la foto.");
      return;
    }

    estado.diagnosticoIA = analizarFotoConGroq();
    server.send(200, "text/plain; charset=utf-8", estado.diagnosticoIA);
  });

  server.onNotFound([]() {
    server.send(404, "text/plain", "Ruta no encontrada.");
  });
}

// ============================================================================
// WIFI: STA Y RESPALDO AP
// ============================================================================
void iniciarWiFi() {
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);
  WiFi.setAutoReconnect(true);

  bool credencialesConfiguradas =
      String(WIFI_STA_SSID) != "NOMBRE_DE_TU_HOTSPOT" &&
      String(WIFI_STA_PASS) != "CONTRASENA_DE_TU_HOTSPOT" &&
      String(WIFI_STA_SSID).length() > 0;

  bool conectado = false;

  if (credencialesConfiguradas) {
    Serial.printf("Buscando red Wi-Fi: %s\n", WIFI_STA_SSID);
    WiFi.begin(WIFI_STA_SSID, WIFI_STA_PASS);

    unsigned long inicio = millis();
    while (WiFi.status() != WL_CONNECTED && millis() - inicio < 15000) {
      delay(500);
      Serial.print('.');
    }
    conectado = (WiFi.status() == WL_CONNECTED);
  }

  if (conectado) {
    Serial.println("\nWi-Fi conectado. IP: " + WiFi.localIP().toString());
  } else {
    Serial.println("\nNo se pudo conectar como STA. Activando Access Point local...");
    WiFi.disconnect(true, true);
    WiFi.mode(WIFI_AP);

    if (WiFi.softAP(WIFI_AP_SSID, WIFI_AP_PASS)) {
      Serial.print("AP listo. SSID: ");
      Serial.println(WIFI_AP_SSID);
      Serial.print("IP: ");
      Serial.println(WiFi.softAPIP());
    } else {
      Serial.println("ERROR: no se pudo iniciar el Access Point.");
    }
  }
}

// ============================================================================
// SETUP
// ============================================================================
void setup() {
  Serial.begin(115200);
  delay(1200);
  Serial.println("\n============================================");
  Serial.println(" CHINAMPA - DFR1154 ESP32-S3 v3.1");
  Serial.println("============================================");

  pinMode(PIN_IR, OUTPUT);
  digitalWrite(PIN_IR, IR_OFF_LEVEL);
  irEncendido = false;

  Serial1.begin(115200, SERIAL_8N1, PIN_UART_RX, PIN_UART_TX);

  littleFsDisponible = iniciarLittleFS();
  sdDisponible = iniciarSD();
  camaraDisponible = iniciarCamara();

  cargarConfiguracion();
  actualizarIRSegunIluminacion();
  delay(1000);
  enviarConfigPorUART();

  iniciarWiFi();
  configurarRutasWeb();
  server.begin();
  Serial.println("Servidor HTTP iniciado en puerto 80.");
}

// ============================================================================
// LOOP
// ============================================================================
void loop() {
  server.handleClient();
  leerTelemetriaUART();

  if (pendienteGuardarSD && (millis() - ultimoCambioSlider > 1500)) {
    pendienteGuardarSD = false;
    guardarConfiguracion();
  }

  delay(2);
}