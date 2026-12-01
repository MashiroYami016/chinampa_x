#include <PID_v1.h>
#include <ArtronShop_SHT3x.h>
#include <Wire.h>
#include <DallasTemperature.h>
#include <OneWire.h>
#include <Preferences.h>
#include <ArduinoJson.h>

// ============================================================================
// CHINAMPA X - CONTROLADOR SECUNDARIO (ESP32 DevKit C v1)
// Control térmico PID, control hídrico (Humidificador + Flujo),
// 3 bancos de ventiladores PWM y ciclo circadiano UV independiente.
// Escala de porcentajes 0-100% sincronizada por UART con DFR1154.
// ============================================================================

// --- DEFINICIÓN DE PINES (ESP32 DevKit C v1) ---
const int pinHeartbeat       = 2;   // LED integrado (Señal de vida)
const int pinVentFlujoInt    = 14;  // MOSFET 1: Ventiladores internos de flujo
const int pinVentPeltierExt  = 32;
  // MOSFET 2: Ventiladores externos Peltier
const int pinVentPeltierInt  = 33;  // MOSFET 3: Ventiladores internos Peltier
const int pinPeltier         = 27;  // Módulo D4184: Celda Peltier (Enfriamiento)
const int pinCalentador      = 26;  // MOSFET 4: Calefacción
const int pinLuz             = 25;  // MOSFET 5: Luces UV
const int pinHumidificador   = 13;  // Relay 1: Humidificador
const int pinDS18B20         = 4;   // Sensor de temperatura de la cama (OneWire)

// Pines UART2 hacia ESP32-S3 DFR1154
const int pinRX2             = 16;  // Conectar a GPIO 43 (TX) de la DFR1154
const int pinTX2             = 17;  // Conectar a GPIO 44 (RX) de la DFR1154

// --- ESTRUCTURAS DE CONTADORES Y TEMPORIZADORES (TON) ---
#define numeroDeContadores 8
struct contador {
  byte entrada;
  byte salida;
  byte habilitar;
  int cuentaActual;
  int cuentaMaxima;
  byte reset;
  byte aux1;
  byte aux2;
} C[numeroDeContadores];

#define numeroDeTON 16
struct temporizador {
  byte entrada;
  byte salida;
  unsigned long tiempo;
  unsigned long tiempoActual;
} TON[numeroDeTON];

struct temporizadorAux {
  byte bandera;
  unsigned long tiempo_Aux1;
  unsigned long tiempo_Aux2;
} TON_Aux[numeroDeTON];

// --- VARIABLES DE CONTROL Y ESTADO ---
bool modoAutomatico = false;
bool esModoFrio = false;
bool prevModoFrio = false;
bool primeraLecturaCama = false;

double Setpoint = 30.0;       // Temperatura deseada (°C)
double SetpointHum = 70.0;    // Humedad relativa deseada (%)
double Input = 25.0;          // Temperatura actual de la cama (°C)
double Output = 0.0;          // Salida PID (0-255)
double Kp = 20.0, Ki = 5.0, Kd = 1.0;

// Niveles expresados en porcentaje (0-100%)
int pctVentFlujoInt   = 0;
int pctVentPeltierInt = 0;
int pctVentPeltierExt = 0;
int pctPeltier        = 0;
int pctCalentador     = 0;
int pctLuz            = 0;
int pctLuzManual      = 0;
int pctLuzCircMax     = 100;
bool cicloLuzActivo   = false;

float tempAmbiente = 25.0;
float humAmbiente  = 0.0;
int pctHumidificadorManual = 0;
int estadoHumi = 0;           // 0 o 100 para telemetría

// --- OBJETOS ---
PID myPID(&Input, &Output, &Setpoint, Kp, Ki, Kd, DIRECT);
ArtronShop_SHT3x sht3x(0x44, &Wire);
OneWire ourWire(pinDS18B20);
DallasTemperature DS18B20(&ourWire);
Preferences prefs;

// --- CONVERSIÓN PORCENTAJE (0-100%) A PWM (0-255) ---
int pctToPwm(int pct) {
  pct = constrain(pct, 0, 100);
  if (pct == 0) return 0;
  if (pct == 100) return 255;
  return map(pct, 0, 100, 0, 255);
}

// --- FUNCIONES DE CONTADOR Y TEMPORIZADOR ---
void actualizarContador(byte numeroContador) {
  if (!C[numeroContador].habilitar) {
    C[numeroContador].salida = 0;
    C[numeroContador].cuentaActual = 0;
  } else {
    C[numeroContador].aux2 = C[numeroContador].aux1 & !C[numeroContador].entrada;
    if (C[numeroContador].aux2) {
      C[numeroContador].cuentaActual++;
    }
  }
  if (C[numeroContador].reset) {
    C[numeroContador].cuentaActual = 0;
  }
  C[numeroContador].salida = (C[numeroContador].cuentaActual >= C[numeroContador].cuentaMaxima) ? 1 : 0;
  C[numeroContador].aux1 = C[numeroContador].entrada;
  C[numeroContador].reset = 0;
}

void actualizarTON(int i) {
  if (TON[i].entrada) {
    if (!TON_Aux[i].bandera) {
      TON_Aux[i].bandera = true;
      TON_Aux[i].tiempo_Aux1 = millis();
    }
    TON_Aux[i].tiempo_Aux2 = millis();
    TON[i].tiempoActual = TON_Aux[i].tiempo_Aux2 - TON_Aux[i].tiempo_Aux1;
    if (TON[i].tiempoActual >= TON[i].tiempo) {
      TON[i].salida = true;
    }
  } else {
    TON[i].salida = false;
    TON_Aux[i].bandera = false;
    TON[i].tiempoActual = 0;
  }
}

// --- REINICIO LIMPIO DEL INTEGRADOR PID (ANTI-WINDUP) ---
void reiniciarPID() {
  myPID.SetMode(MANUAL);
  Output = 0.0;
  myPID.SetMode(AUTOMATIC);
}

// --- MEMORIA NO VOLÁTIL (RECUPERACIÓN ANTE CORTE DE LUZ) ---
void guardarConfigNVS() {
  prefs.begin("chinampa", false);
  prefs.putBool("auto", modoAutomatico);
  prefs.putDouble("sp", Setpoint);
  prefs.putDouble("spHum", SetpointHum);
  prefs.putInt("vFlujo", pctVentFlujoInt);
  prefs.putInt("vPInt", pctVentPeltierInt);
  prefs.putInt("vPExt", pctVentPeltierExt);
  prefs.putInt("pelt", pctPeltier);
  prefs.putInt("cal", pctCalentador);
  prefs.putInt("luzMan", pctLuzManual);
  prefs.putInt("luzMax", pctLuzCircMax);
  prefs.putBool("cicloLuz", cicloLuzActivo);
  prefs.putInt("humi", pctHumidificadorManual);
  prefs.end();
}

void cargarConfigNVS() {
  prefs.begin("chinampa", true);
  modoAutomatico         = prefs.getBool("auto", false);
  Setpoint               = prefs.getDouble("sp", 30.0);
  SetpointHum            = prefs.getDouble("spHum", 70.0);
  pctVentFlujoInt        = prefs.getInt("vFlujo", 0);
  pctVentPeltierInt      = prefs.getInt("vPInt", 0);
  pctVentPeltierExt      = prefs.getInt("vPExt", 0);
  pctPeltier             = prefs.getInt("pelt", 0);
  pctCalentador          = prefs.getInt("cal", 0);
  pctLuzManual           = prefs.getInt("luzMan", 0);
  pctLuzCircMax          = prefs.getInt("luzMax", 100);
  cicloLuzActivo         = prefs.getBool("cicloLuz", false);
  pctLuz                 = pctLuzManual;
  pctHumidificadorManual = prefs.getInt("humi", 0);
  prefs.end();
}

// --- CICLO CIRCADIANO UV (16H ON / 8H OFF CON RAMPA DE 1H HASTA maxPct) ---
int calcularPorcentajeCircadiano(unsigned long msTranscurridos, int maxPct) {
  const unsigned long UNA_HORA   = 3600000UL;   // 1 hora en ms
  const unsigned long FIN_MESETA = 54000000UL;  // 15 horas (1h subida + 14h meseta)
  const unsigned long FIN_BAJADA = 57600000UL;  // 16 horas (15h + 1h bajada)

  maxPct = constrain(maxPct, 0, 100);
  if (msTranscurridos < UNA_HORA) {
    return map(msTranscurridos, 0, UNA_HORA, 0, maxPct);
  } else if (msTranscurridos < FIN_MESETA) {
    return maxPct;
  } else if (msTranscurridos < FIN_BAJADA) {
    return map(msTranscurridos, FIN_MESETA, FIN_BAJADA, maxPct, 0);
  } else {
    return 0;
  }
}

// --- RECEPCIÓN DE COMANDOS DESDE LA DFR1154 ---
void procesarUART() {
  static String bufferUART;

  while (Serial2.available()) {
    char c = (char)Serial2.read();
    if (c == '\n') {
      bufferUART.trim();
      if (bufferUART.length() > 0) {
        JsonDocument doc;
        if (!deserializeJson(doc, bufferUART)) {
          bool prevAuto = modoAutomatico;
          bool prevCiclo = cicloLuzActivo;

          if (doc["auto"].is<bool>())       modoAutomatico = doc["auto"];
          if (doc["sp"].is<double>())       Setpoint = constrain((double)doc["sp"], 10.0, 40.0);
          if (doc["spHum"].is<double>())    SetpointHum = constrain((double)doc["spHum"], 30.0, 95.0);
          if (doc["cicloLuz"].is<bool>())   cicloLuzActivo = doc["cicloLuz"];
          if (doc["luzCircMax"].is<int>())  pctLuzCircMax = constrain((int)doc["luzCircMax"], 0, 100);

          if (!prevAuto && modoAutomatico) {
            reiniciarPID();
          }

          // Si se activa el ciclo circadiano, arranca desde el amanecer (t = 0)
          if (!prevCiclo && cicloLuzActivo) {
            TON[4].entrada = 0;
            actualizarTON(4);
          }

          // Luz manual es independiente del modo automático térmico/hídrico
          if (!cicloLuzActivo && doc["luz"].is<int>()) {
            pctLuzManual = constrain((int)doc["luz"], 0, 100);
            pctLuz = pctLuzManual;
          }

          if (!modoAutomatico) {
            if (doc["ventFlujoInt"].is<int>())   pctVentFlujoInt = constrain((int)doc["ventFlujoInt"], 0, 100);
            if (doc["ventPeltierInt"].is<int>()) pctVentPeltierInt = constrain((int)doc["ventPeltierInt"], 0, 100);
            if (doc["ventPeltierExt"].is<int>()) pctVentPeltierExt = constrain((int)doc["ventPeltierExt"], 0, 100);
            if (doc["pelt"].is<int>())           pctPeltier = constrain((int)doc["pelt"], 0, 100);
            if (doc["cal"].is<int>())            pctCalentador = constrain((int)doc["cal"], 0, 100);
            if (doc["humi"].is<int>())           pctHumidificadorManual = constrain((int)doc["humi"], 0, 100);
          }

          guardarConfigNVS();
        }
      }
      bufferUART = "";
    } else if (c != '\r') {
      if (bufferUART.length() < 700) {
        bufferUART += c;
      } else {
        bufferUART = "";
      }
    }
  }
}

// --- ENVÍO DE TELEMETRÍA HACIA LA DFR1154 ---
void enviarTelemetriaUART() {
  JsonDocument doc;
  doc["tempCama"]       = Input;
  doc["tempAmbiente"]   = tempAmbiente;
  doc["humAmbiente"]    = humAmbiente;
  doc["pwmOut"]         = Output;
  doc["ventFlujoInt"]   = pctVentFlujoInt;
  doc["ventPeltierInt"] = pctVentPeltierInt;
  doc["ventPeltierExt"] = pctVentPeltierExt;
  doc["pelt"]           = pctPeltier;
  doc["cal"]            = pctCalentador;
  doc["luz"]            = pctLuz;
  doc["humi"]           = estadoHumi;
  doc["auto"]           = modoAutomatico;
  doc["sp"]             = Setpoint;
  doc["spHum"]          = SetpointHum;
  doc["cicloLuz"]       = cicloLuzActivo;
  doc["luzCircMax"]     = pctLuzCircMax;
  doc["modo"]           = modoAutomatico ? (esModoFrio ? "FRIO" : "CALOR") : "MANUAL";

  serializeJson(doc, Serial2);
  Serial2.println();
}

void setup() {
  Serial.begin(115200);
  Serial2.begin(115200, SERIAL_8N1, pinRX2, pinTX2);

  pinMode(pinHeartbeat, OUTPUT);
  pinMode(pinVentFlujoInt, OUTPUT);
  pinMode(pinVentPeltierExt, OUTPUT);
  pinMode(pinVentPeltierInt, OUTPUT);
  pinMode(pinPeltier, OUTPUT);
  pinMode(pinCalentador, OUTPUT);
  pinMode(pinLuz, OUTPUT);
  pinMode(pinHumidificador, OUTPUT);

  cargarConfigNVS();

  Wire.begin();
  if (!sht3x.begin()) {
    Serial.println("Advertencia: SHT3x no detectado en I2C.");
  }
  DS18B20.begin();
  DS18B20.requestTemperatures();
  float tInit = DS18B20.getTempCByIndex(0);
  if (tInit != DEVICE_DISCONNECTED_C) {
    Input = tInit;
    primeraLecturaCama = true;
  }

  myPID.SetSampleTime(2000);     // Sincronizado exactamente con TON[3] (2000 ms)
  myPID.SetOutputLimits(0, 255);
  myPID.SetMode(AUTOMATIC);

  // Configuración de Temporizadores TON y Contador
  TON[0].tiempo = 600;          // Pulso encendido LED vida
  TON[1].tiempo = 200;          // Pulso apagado LED vida
  TON[2].tiempo = 2000;         // Pausa entre ráfagas de vida
  C[0].cuentaMaxima = 4;        // 4 destellos por ráfaga

  TON[3].tiempo = 2000;         // Ciclo de lectura de sensores y envío UART (2 s)
  TON[4].tiempo = 86400000UL;   // Ciclo circadiano UV de 24 horas
}

void loop() {
  // 1. Señal de vida en GPIO 2 (Ráfaga de 4 destellos con TON + Contador)
  TON[0].entrada = !TON[1].salida && !C[0].salida;
  actualizarTON(0);

  TON[1].entrada = TON[0].salida;
  actualizarTON(1);

  C[0].habilitar = !TON[2].salida;
  C[0].entrada = TON[0].salida;
  actualizarContador(0);

  TON[2].entrada = C[0].salida;
  actualizarTON(2);

  digitalWrite(pinHeartbeat, TON[0].salida);

  // 2. Escuchar comandos entrantes desde la DFR1154
  procesarUART();

  // 3. Reloj de ciclo circadiano UV (independiente del modo automático térmico/hídrico)
  TON[4].entrada = cicloLuzActivo ? 1 : 0;
  actualizarTON(4);
  if (TON[4].salida) {
    TON[4].entrada = 0;
    actualizarTON(4);
  }

  // 4. Ciclo de sensores, control y telemetría cada 2 segundos
  TON[3].entrada = 1;
  actualizarTON(3);

  if (TON[3].salida) {
    TON[3].entrada = 0;
    actualizarTON(3);

    bool shtOk = sht3x.measure();
    if (shtOk) {
      tempAmbiente = sht3x.temperature();
      humAmbiente  = sht3x.humidity();
    }

    DS18B20.requestTemperatures();
    float tempCamaActual = DS18B20.getTempCByIndex(0);
    if (tempCamaActual != DEVICE_DISCONNECTED_C) {
      Input = tempCamaActual;
      if (!primeraLecturaCama) {
        primeraLecturaCama = true;
        reiniciarPID();
      }
    }

    // --- A) CONTROL DE ILUMINACIÓN UV (INDEPENDIENTE) ---
    if (cicloLuzActivo) {
      pctLuz = calcularPorcentajeCircadiano(TON[4].tiempoActual, pctLuzCircMax);
    } else {
      pctLuz = pctLuzManual;
    }

    // --- B) CONTROL TÉRMICO Y HÍDRICO ---
    if (modoAutomatico) {
      // Decidir modo frío vs calor comparando Setpoint contra temperatura ambiente SHT30
      esModoFrio = (Setpoint < (tempAmbiente - 0.3));

      if (esModoFrio != prevModoFrio) {
        prevModoFrio = esModoFrio;
        reiniciarPID();
      }

      myPID.SetControllerDirection(esModoFrio ? REVERSE : DIRECT);
      myPID.Compute();

      int salidaPidPct = map((int)Output, 0, 255, 0, 100);

      if (esModoFrio) {
        // Solo enfría si la cama realmente está por encima del Setpoint
        pctPeltier    = (Input > Setpoint) ? salidaPidPct : 0;
        pctCalentador = 0;
      } else {
        // Solo calienta si la cama realmente está por debajo del Setpoint
        pctCalentador = (Input < Setpoint) ? salidaPidPct : 0;
        pctPeltier    = 0;
      }

      // Seguridad obligatoria: si la celda Peltier trabaja, sus ventiladores van al 100%
      if (pctPeltier > 0) {
        pctVentPeltierExt = 100;
        pctVentPeltierInt = 100;
      } else {
        pctVentPeltierExt = 0;
        pctVentPeltierInt = 0;
      }

      // Control automático de humedad (Humidificador + Ventiladores de flujo interno)
      if (shtOk) {
        if (humAmbiente < (SetpointHum - 1.5)) {
          // Falta humedad: enciende humidificador y baja flujo para distribuir niebla
          estadoHumi = 100;
          pctVentFlujoInt = 30;
        } else if (humAmbiente >= SetpointHum) {
          // Humedad alcanzada o alta: apaga humidificador y ajusta ventilación de flujo
          estadoHumi = 0;
          float exceso = humAmbiente - SetpointHum;
          if (exceso > 2.0) {
            pctVentFlujoInt = constrain((int)(45 + exceso * 5.0), 45, 100);
          } else {
            pctVentFlujoInt = 40;
          }
        }
      }
    } else {
      // Modo Manual térmico/hídrico
      estadoHumi = (pctHumidificadorManual > 0) ? 100 : 0;
    }

    // --- C) APLICAR SALIDAS FÍSICAS PWM Y DIGITAL ---
    analogWrite(pinVentFlujoInt,   pctToPwm(pctVentFlujoInt));
    analogWrite(pinVentPeltierExt, pctToPwm(pctVentPeltierExt));
    analogWrite(pinVentPeltierInt, pctToPwm(pctVentPeltierInt));
    analogWrite(pinPeltier,        pctToPwm(pctPeltier));
    analogWrite(pinCalentador,     pctToPwm(pctCalentador));
    analogWrite(pinLuz,            pctToPwm(pctLuz));
    digitalWrite(pinHumidificador, (estadoHumi > 0) ? HIGH : LOW);

    // --- D) ENVIAR TELEMETRÍA POR UART HACIA DFR1154 ---
    enviarTelemetriaUART();

    Serial.printf("Cama:%.1fC(SP:%.1f) | Amb:%.1fC | Hum:%.0f%%(SP:%.0f%%) | Pelt:%d%% Cal:%d%% | vFlujo:%d%% vPInt:%d%% vPExt:%d%% | Luz:%d%%(%s)\n",
                  Input, Setpoint, tempAmbiente, humAmbiente, SetpointHum,
                  pctPeltier, pctCalentador, pctVentFlujoInt, pctVentPeltierInt, pctVentPeltierExt,
                  pctLuz, cicloLuzActivo ? "CICLO" : "MAN");
  }
}