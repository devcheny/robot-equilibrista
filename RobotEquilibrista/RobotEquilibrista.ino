// Robot equilibrista: ESP32-C6 + MPU6050 (GY-521) + 2x NEMA17 con TMC2209 por UART
// Control remoto por BLE (servicio UART de Nordic) con la app Bluefruit Connect,
// o con emisora RC por i-BUS / S.BUS en GPIO20 (Radio.ino).
// WiFi: página web de ajuste y actualización OTA (Red.ino).
// Ver README.md para el cableado, los comandos y cómo ajustarlo.

#include <Wire.h>
#include <Preferences.h>
#include <BLEDevice.h>
#include <BLEServer.h>
#include "soc/gpio_reg.h"

// ---------------- Pines ----------------
#define PIN_STEP_I  0     // motor izquierdo
#define PIN_DIR_I   1
#define PIN_STEP_D  2     // motor derecho
#define PIN_DIR_D   3
#define PIN_EN      4     // EN de los dos drivers (LOW = activo)
#define PIN_BAT     5     // batería: LiPo+ -> 100 kΩ -> GPIO5 -> 20 kΩ -> GND
#define PIN_SDA     6     // GY-521
#define PIN_SCL     7
#define PIN_TMC_TX  18    // UART de los TMC2209 (a PDN_UART a través de 1 kΩ)
#define PIN_TMC_RX  19    // UART de los TMC2209 (directo a PDN_UART)

// ---------------- Montaje del GY-521 ----------------
// Eje impreso en la placa que apunta hacia delante y hacia arriba con el robot
// derecho (0 = X, 1 = Y, 2 = Z) y su signo (+1 si apunta el lado +, -1 si el -).
// Valores medidos con MPU_Ejes: placa horizontal, eje -X hacia delante
#define IMU_DELANTE        0
#define IMU_SIGNO_DELANTE  -1
#define IMU_ARRIBA         2
#define IMU_SIGNO_ARRIBA   1

// ---------------- Mecánica / drivers ----------------
#define MICROPASOS   8         // 1600 pasos por vuelta
#define R_SENSE      0.11f     // resistencia de medida del módulo TMC2209 (Ω)
#define ISR_HZ       40000     // frecuencia del generador de pasos
#define PERIODO_US   5000      // lazo de control a 200 Hz
#define ANG_CAIDA    45.0f     // por encima de esto se considera caído
#define ACEL_MAX     30000.0f  // aceleración máxima de las ruedas (pasos/s²)
// Margen de velocidad para equilibrar: yendo rápido, el robot necesita poder acelerar
// todavía más para recuperarse. Si las ruedas tocan vmax, se cae hacia delante.
#define VEL_MANDO_MAX 0.75f    // la marcha pedida no pasa de este % de vmax
#define VEL_FRENO     0.85f    // por encima de este % de vmax se inclina atrás para frenar
#define FRENO_GRADOS  0.01f    // grados de inclinación atrás por cada paso/s de exceso

// ---------------- Parámetros ajustables (se guardan con "save") ----------------
// Comunes: no dependen del perfil. Campos nuevos siempre al final (los guardados con
// una versión anterior se cargan igual y los que faltan quedan con su valor por defecto)
struct Params {
  float trim;     // ángulo de equilibrio (°)
  float vmax;     // velocidad máxima de las ruedas (pasos/s)
  float ma;       // corriente de los motores (mA RMS)
  float invi;     // 1 = invertir el motor izquierdo
  float invd;     // 1 = invertir el motor derecho
  float lacel;    // levantarse: aceleración del impulso de las ruedas (pasos/s²)
  float lt;       // levantarse: tiempo máximo del intento (ms)
  float lmax;     // levantarse: no intentarlo si está más tumbado que esto (°)
  float ta;       // trim automático en reposo: segundos para volver a su sitio (0 = apagado)
  float rueda;    // odometría: diámetro de la rueda (mm)
  float kyaw;     // odometría: corrección de escala del giroscopio vertical (1 = sin corregir)
  float kbat;     // batería: corrección de la lectura para que coincida con el polímetro
  float vbmin;    // batería: por debajo de esto (V) se desarma; avisa 0,6 V antes
  float zumb;     // zumbador: 0 = silencio, 1 = activo, 2 = pasivo
  float avel;     // avanza: velocidad (pasos/s)
  float aacel;    // avanza: deceleración al acercarse al destino (pasos/s²)
  float agiro;    // gira: diferencia entre ruedas (pasos/s)
  float gcomp;    // gira: grados que se añaden a cada giro (se queda corto siempre lo mismo)
  float via;      // odometría: distancia efectiva entre ruedas (mm); se aprende sola en cada gira
};

// Perfiles de estabilización: reposo (parado y sin mando), normal y sport (en marcha).
// En reposo solo se usan kp, kd, sp, si, angmax y fd.
struct Perfil {
  float kp;       // lazo de ángulo: pasos/s² por grado
  float kd;       // lazo de ángulo: pasos/s² por °/s
  float sp;       // lazo de velocidad: grados por paso/s de error
  float si;       // lazo de velocidad: integral
  float angmax;   // inclinación máxima que puede pedir el lazo de velocidad (°)
  float vmarcha;  // velocidad de avance con el mando a fondo (pasos/s)
  float vgiro;    // diferencia entre ruedas con el giro a fondo (pasos/s)
  float rampa;    // aceleración pedida con el mando (pasos/s²)
  float frenada;  // deceleración al soltar o cambiar de sentido (pasos/s²)
  float fd;       // filtro paso bajo del giroscopio en el término D (Hz; 0 = sin filtro)
};
enum { PF_REPOSO, PF_NORMAL, PF_SPORT, NUM_PERFILES };
const char* const NOMBRE_PERFIL[NUM_PERFILES] = {"reposo", "normal", "sport"};
const char PREFIJO_PERFIL[] = "rns";   // cadena: se busca con strchr
bool migrado = false;                  // se han creado los perfiles a partir del formato antiguo

// Ajuste probado en el robot montado (2026-10-17). "reset" vuelve a estos valores
const Params DEFECTO = {
  1.55f,     // trim (depende del montaje: repetir autotrim si cambia)
  15000,     // vmax
  1100,      // ma
  1,         // invi
  0,         // invd
  20000,     // lacel (levantarse)
  800,       // lt (levantarse, ms)
  150,       // lmax (levantarse, °)
  15,        // ta (trim automático, s). Con 4 oscilaba solo (vaivén de ~30 cm cada 15-20 s)
  90,        // rueda (mm): calibrado con avanza 2 y -2 (media de ida y vuelta)
  1.026f,    // kyaw: calibrado con la ruta de 12 m (los giros se pasaban un 1,4 %)
  1,         // kbat
  9.9f,      // vbmin (3S: 3,3 V por celda)
  1,         // zumb
  1200,      // avel (~0,21 m/s con ruedas de 90 mm)
  1500,      // aacel
  500,       // agiro
  0,         // gcomp (°): el error de giro era de escala (kyaw), no fijo
  175,       // via (mm): valor inicial; gira lo ajusta
};
//                                     kp    kd   sp      si       angmax vmarcha vgiro rampa  frenada fd
const Perfil DEFECTO_PF[NUM_PERFILES] = {
  /* reposo */                        {3000, 260, 0.003f, 0.0005f, 20,    9000,   2000, 12000, 26000,  20},
  /* normal */                        {3000, 260, 0.012f, 0.0005f, 20,    9000,   2000, 12000, 26000,  0},
  /* sport  */                        {3000, 260, 0.012f, 0.0005f, 20,    9000,   2000, 12000, 26000,  0},
};
Params P = DEFECTO;
Perfil PF[NUM_PERFILES] = {DEFECTO_PF[0], DEFECTO_PF[1], DEFECTO_PF[2]};

struct { const char* nombre; float Params::*campo; float min, max; } TABLA[] = {
  {"trim", &Params::trim, -45, 45}, {"vmax", &Params::vmax, 0, 20000}, {"ma", &Params::ma, 100, 2000},
  {"invi", &Params::invi, 0, 1}, {"invd", &Params::invd, 0, 1},
  {"lacel", &Params::lacel, 1000, 80000}, {"lt", &Params::lt, 100, 3000}, {"lmax", &Params::lmax, 15, 180},
  {"ta", &Params::ta, 0, 60},
  {"rueda", &Params::rueda, 20, 300}, {"kyaw", &Params::kyaw, 0.8f, 1.2f},
  {"kbat", &Params::kbat, 0.8f, 1.2f}, {"vbmin", &Params::vbmin, 6, 25},
  {"zumb", &Params::zumb, 0, 2},
  {"avel", &Params::avel, 100, 15000}, {"aacel", &Params::aacel, 200, 20000}, {"agiro", &Params::agiro, 50, 5000},
  {"gcomp", &Params::gcomp, -10, 10}, {"via", &Params::via, 80, 400},
};
struct { const char* nombre; float Perfil::*campo; float min, max; } TABLA_PF[] = {
  {"kp", &Perfil::kp, 0, 20000}, {"kd", &Perfil::kd, 0, 3000}, {"sp", &Perfil::sp, 0, 0.05f},
  {"si", &Perfil::si, 0, 0.05f}, {"angmax", &Perfil::angmax, 1, 20},
  {"vmarcha", &Perfil::vmarcha, 0, 20000}, {"vgiro", &Perfil::vgiro, 0, 10000},
  {"rampa", &Perfil::rampa, 100, 50000}, {"frenada", &Perfil::frenada, 100, 50000},
  {"fd", &Perfil::fd, 0, 100},
};

// Formato guardado hasta el 2026-10-17 (un solo bloque "p"): solo para migrarlo
struct ParamsAntiguos {
  float kp, kd, sp, si, trim, vmax, vmarcha, vgiro, ma, invi, invd,
        rampa, frenada, angmax, spr, angl, spl, lacel, lt, lmax;
};

Preferences prefs;

// Línea de comando en construcción (USB o BLE). Aquí arriba porque Arduino declara
// las funciones al principio del archivo y necesitan conocer el tipo.
struct Linea { char b[200]; uint8_t n = 0; uint32_t t = 0; };

// ============================================================
//  Salida por USB y por BLE
// ============================================================
BLECharacteristic* bleTx = nullptr;
volatile bool bleConectado = false;
volatile bool bleDesconectado = false;
// Se ha perdido el mando (emisora o Bluetooth) estando armado: si está caído se desarma
// enseguida; si equilibra, se queda parado en el sitio y se desarma en cuanto se caiga
bool desarmarAlCaer = false;
float bateriaV = 0;            // tensión de la batería filtrada; 0 = sin medida
bool bateriaBaja = false;       // por debajo de vbmin: desarmado hasta que se recupere
bool bateriaAviso = false;      // por debajo de vbmin + 0,6 V más de 5 s
extern bool rcActivo;          // Radio.ino: hay tramas de la emisora
String logWeb;                 // últimos mensajes, para la consola de la página web
uint32_t logTotal = 0;         // caracteres escritos desde el arranque
// out() se llama desde la tarea de control y desde loop(): el mutex evita que se mezclen
SemaphoreHandle_t mutexOut = nullptr;

void out(const char* fmt, ...) {
  char buf[160];
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(buf, sizeof buf, fmt, ap);
  va_end(ap);
  if (mutexOut) xSemaphoreTake(mutexOut, portMAX_DELAY);
  Serial.print(buf);
  logWeb += buf;
  logTotal += strlen(buf);
  if (logWeb.length() > 4000) logWeb.remove(0, logWeb.length() - 3000);
  if (bleConectado && bleTx) {
    size_t n = strlen(buf);
    for (size_t i = 0; i < n; i += 20) {
      bleTx->setValue((uint8_t*)buf + i, min((size_t)20, n - i));
      bleTx->notify();
    }
  }
  if (mutexOut) xSemaphoreGive(mutexOut);
}

// ============================================================
//  Generador de pasos (interrupción de temporizador)
// ============================================================
// Acumulador de fase de 31 bits: cada vez que pasa de 2^31 cambia el nivel de STEP. Los
// TMC2209 se configuran con dedge = 1 (un paso en cada flanco), así que cada cambio es un
// paso. Con 31 bits el incremento cabe en un int32 con signo hasta ISR_HZ pasos/s.
#define VEL_MAX_PASOS 20000.0f   // tope absoluto de las ruedas (pasos/s)
struct Motor {
  uint8_t step, dir;
  volatile int32_t inc;     // incremento por tick, con signo = sentido
  volatile bool inv;
  uint32_t acc;
  bool nivel;
  int8_t sentido;           // último sentido escrito en DIR (0 = forzar reescritura)
};
Motor motores[2] = {{PIN_STEP_I, PIN_DIR_I}, {PIN_STEP_D, PIN_DIR_D}};

static inline void IRAM_ATTR pinNivel(uint8_t pin, bool v) {
  if (v) REG_WRITE(GPIO_OUT_W1TS_REG, 1UL << pin);
  else   REG_WRITE(GPIO_OUT_W1TC_REG, 1UL << pin);
}

static inline void IRAM_ATTR tickMotor(Motor& m) {
  int32_t inc = m.inc;
  if (inc == 0) return;
  int8_t s = inc > 0 ? 1 : -1;
  if (s != m.sentido) {            // cambiar DIR y esperar un tick antes del paso
    pinNivel(m.dir, (s > 0) != m.inv);
    m.sentido = s;
    return;
  }
  uint32_t a = m.acc + (uint32_t)(inc > 0 ? inc : -inc);
  if (a >= 0x80000000u) {
    a -= 0x80000000u;
    m.nivel = !m.nivel;
    pinNivel(m.step, m.nivel);
  }
  m.acc = a;
}

void ARDUINO_ISR_ATTR onTimer() {
  tickMotor(motores[0]);
  tickMotor(motores[1]);
}

void velocidadMotores(float vi, float vd) {   // pasos/s, positivo = hacia delante
  const float k = 2147483648.0f / ISR_HZ;
  motores[0].inc = (int32_t)(constrain(vi, -VEL_MAX_PASOS, VEL_MAX_PASOS) * k);
  motores[1].inc = (int32_t)(constrain(vd, -VEL_MAX_PASOS, VEL_MAX_PASOS) * k);
}

void aplicarInversion() {
  for (int i = 0; i < 2; i++) {
    motores[i].inv = (i == 0 ? P.invi : P.invd) != 0;
    motores[i].sentido = 0;
  }
}

// ============================================================
//  TMC2209 por UART (bus de un hilo compartido, direcciones 0 y 1)
// ============================================================
HardwareSerial& TMC = Serial1;
bool tmcOk = false;
uint32_t ultimaComprobacionTmc = 0;

enum { GCONF = 0x00, GSTAT = 0x01, IHOLD_IRUN = 0x10, CHOPCONF = 0x6C };
// I_scale_analog=0 (ignora el potenciómetro), en_SpreadCycle, pdn_disable,
// mstep_reg_select (micropasos por UART), multistep_filt
const uint32_t GCONF_VAL = (1 << 2) | (1 << 6) | (1 << 7) | (1 << 8);

uint8_t tmcCrc(const uint8_t* d, int n) {
  uint8_t crc = 0;
  for (int i = 0; i < n; i++) {
    uint8_t b = d[i];
    for (int j = 0; j < 8; j++) {
      crc = ((crc >> 7) ^ (b & 1)) ? (crc << 1) ^ 0x07 : crc << 1;
      b >>= 1;
    }
  }
  return crc;
}

void tmcEscribir(uint8_t dir, uint8_t reg, uint32_t val) {
  uint8_t d[8] = {0x05, dir, (uint8_t)(reg | 0x80),
                  (uint8_t)(val >> 24), (uint8_t)(val >> 16), (uint8_t)(val >> 8), (uint8_t)val, 0};
  d[7] = tmcCrc(d, 7);
  TMC.write(d, 8);
  TMC.flush();
}

bool tmcLeer(uint8_t dir, uint8_t reg, uint32_t& val) {
  delay(2);                                // el eco de las escrituras llega al buffer con retraso
  while (TMC.available()) TMC.read();
  uint8_t d[4] = {0x05, dir, reg, 0};
  d[3] = tmcCrc(d, 3);
  TMC.write(d, 4);
  TMC.flush();

  // Llegan el eco de la petición (4 bytes) y la respuesta (8 bytes), y a veces
  // también restos del eco de escrituras anteriores: leer hasta encontrar la respuesta
  uint8_t b[64];
  int n = 0;
  uint32_t t0 = micros();
  while (n < (int)sizeof b && micros() - t0 < 10000) {
    if (!TMC.available()) continue;
    b[n++] = TMC.read();
    if (n < 8) continue;
    uint8_t* r = b + n - 8;
    if (r[0] == 0x05 && r[1] == 0xFF && r[2] == reg && tmcCrc(r, 7) == r[7]) {
      val = (uint32_t)r[3] << 24 | (uint32_t)r[4] << 16 | (uint32_t)r[5] << 8 | r[6];
      return true;
    }
  }
  return false;
}

bool tmcConfigurar(uint8_t dir) {
  // Corriente: I_rms = (CS+1)/32 * Vfs/(Rsense+0.02) / √2
  bool vsense = false;
  float cs = 32.0f * 1.41421f * P.ma / 1000.0f * (R_SENSE + 0.02f) / 0.325f - 1;
  if (cs < 16) {
    vsense = true;
    cs = 32.0f * 1.41421f * P.ma / 1000.0f * (R_SENSE + 0.02f) / 0.180f - 1;
  }
  uint32_t c = (uint32_t)constrain(cs, 0.0f, 31.0f);

  uint32_t mres = 0;
  for (int m = 256; m > MICROPASOS && mres < 8; m >>= 1) mres++;

  uint32_t chop = 0x53                  // toff=3, hstrt=5, hend=0 (valores de fábrica)
                | (2UL << 15)           // tbl
                | ((uint32_t)vsense << 17)
                | (mres << 24)
                | (1UL << 28)           // intpol: interpola a 256 micropasos
                | (1UL << 29);          // dedge: paso en ambos flancos

  tmcEscribir(dir, GSTAT, 0x07);
  tmcEscribir(dir, GCONF, GCONF_VAL);
  tmcEscribir(dir, CHOPCONF, chop);
  tmcEscribir(dir, IHOLD_IRUN, c | (c << 8) | (6UL << 16));   // misma corriente parado

  uint32_t g;
  return tmcLeer(dir, GCONF, g) && (g & 0x3FF) == GCONF_VAL;
}

uint8_t tmcRx = PIN_TMC_RX, tmcTx = PIN_TMC_TX;

void tmcPines(uint8_t rx, uint8_t tx) {
  TMC.end();
  TMC.begin(115200, SERIAL_8N1, rx, tx);
  delay(20);
}

bool tmcIniciar() {
  bool ok0 = false, ok1 = false;
  // Prueba los pines como están y, si nadie contesta, intercambiados (por si se cruzaron al soldar)
  for (int intento = 0; intento < 2 && !ok0 && !ok1; intento++) {
    if (intento) {
      uint8_t t = tmcRx; tmcRx = tmcTx; tmcTx = t;
      tmcPines(tmcRx, tmcTx);
    }
    ok0 = tmcConfigurar(0);
    ok1 = tmcConfigurar(1);
  }
  if (!ok0 && !ok1) {   // nada funcionó: volver a los pines originales
    tmcRx = PIN_TMC_RX; tmcTx = PIN_TMC_TX;
    tmcPines(tmcRx, tmcTx);
  } else if (tmcRx != PIN_TMC_RX) {
    out("Los cables del UART estan intercambiados: uso RX = GPIO%d, TX = GPIO%d\n", tmcRx, tmcTx);
  }
  out("TMC2209 izquierdo (dir 0): %s | derecho (dir 1): %s\n", ok0 ? "OK" : "SIN RESPUESTA", ok1 ? "OK" : "SIN RESPUESTA");
  tmcOk = ok0 && ok1;
  if (!tmcOk) out("Revisa el cable UART, MS1/MS2 y que los drivers tengan alimentacion de motor (VM). Usa 'uart' para diagnosticar.\n");
  return tmcOk;
}

// Diagnóstico del bus: pide GCONF a las 4 direcciones posibles, también con TX/RX
// intercambiados, y muestra lo que vuelve (eco de la petición y/o respuesta).
void tmcDiagnostico() {
  // 1. Cable sin UART: un pin como salida y el otro como entrada, en los dos sentidos
  TMC.end();
  for (int sentido = 0; sentido < 2; sentido++) {
    uint8_t sal = sentido ? PIN_TMC_RX : PIN_TMC_TX;
    uint8_t ent = sentido ? PIN_TMC_TX : PIN_TMC_RX;
    pinMode(ent, INPUT);
    pinMode(sal, OUTPUT);
    digitalWrite(sal, HIGH); delay(2); int alto = digitalRead(ent);
    digitalWrite(sal, LOW);  delay(2); int bajo = digitalRead(ent);
    out("Cable: GPIO%d=1 -> GPIO%d lee %d | GPIO%d=0 -> GPIO%d lee %d  => %s\n", sal, ent, alto, sal, ent, bajo,
        alto == 1 && bajo == 0 ? "CONECTADOS" : alto == bajo ? "NO conectados (o algo fija el nivel)" : "raro");
    pinMode(sal, INPUT);
  }
  pinMode(PIN_TMC_RX, INPUT_PULLUP); pinMode(PIN_TMC_TX, INPUT_PULLUP); delay(2);
  int r1 = digitalRead(PIN_TMC_RX), t1 = digitalRead(PIN_TMC_TX);
  pinMode(PIN_TMC_RX, INPUT_PULLDOWN); pinMode(PIN_TMC_TX, INPUT_PULLDOWN); delay(2);
  int r0 = digitalRead(PIN_TMC_RX), t0 = digitalRead(PIN_TMC_TX);
  out("Sin salidas: GPIO%d pullup=%d pulldown=%d | GPIO%d pullup=%d pulldown=%d (1/0 = libre, igual = algo lo fija)\n",
      PIN_TMC_RX, r1, r0, PIN_TMC_TX, t1, t0);
  pinMode(PIN_TMC_RX, INPUT); pinMode(PIN_TMC_TX, INPUT);

  // 2. UART: pide GCONF a las 4 direcciones
  for (int cambio = 0; cambio < 2; cambio++) {
    uint8_t rx = cambio ? PIN_TMC_TX : PIN_TMC_RX;
    uint8_t tx = cambio ? PIN_TMC_RX : PIN_TMC_TX;
    tmcPines(rx, tx);
    out("RX = GPIO%d, TX = GPIO%d%s\n", rx, tx, cambio ? " (intercambiados)" : "");
    for (uint8_t dir = 0; dir < 4; dir++) {
      while (TMC.available()) TMC.read();
      uint8_t d[4] = {0x05, dir, GCONF, 0};
      d[3] = tmcCrc(d, 3);
      TMC.write(d, 4);
      TMC.flush();
      uint8_t b[16];
      int n = 0;
      uint32_t t0 = micros();
      while (n < 16 && micros() - t0 < 10000)
        if (TMC.available()) b[n++] = TMC.read();
      char hex[52] = "";
      for (int i = 0, p = 0; i < n; i++) p += snprintf(hex + p, sizeof hex - p, "%02X ", b[i]);
      bool eco = n >= 4 && !memcmp(b, d, 4);
      out("  dir %d: %2d bytes [%s] -> %s\n", dir, n, hex,
          n == 0 ? "nada, ni eco" : n > 4 ? "RESPONDE" : eco ? "solo eco, el driver no contesta" : "basura");
    }
  }
  tmcPines(tmcRx, tmcTx);
}

// Si un driver pierde la alimentación de motor, vuelve a la configuración de fábrica
// (potenciómetro, otros micropasos): se detecta con el bit reset de GSTAT.
void tmcComprobar() {
  for (uint8_t dir = 0; dir < 2; dir++) {
    uint32_t g;
    if (!tmcLeer(dir, GSTAT, g) || (g & 1)) {
      out("TMC2209 %d reiniciado o sin respuesta, reconfigurando\n", dir);
      if (!tmcConfigurar(dir)) tmcOk = false;
    }
  }
}

// ============================================================
//  MPU6050 (GY-521)
// ============================================================
const uint8_t MPU = 0x68;
const int EJE_GIRO = 3 - IMU_DELANTE - IMU_ARRIBA;
// Eje de cabeceo = arriba × delante; positivo cuando el robot se inclina hacia delante
const float SIGNO_GIRO = IMU_SIGNO_DELANTE * IMU_SIGNO_ARRIBA * ((IMU_ARRIBA + 1) % 3 == IMU_DELANTE ? 1 : -1);
float offsetGiro = 0;
float offsetYaw = 0;           // offset del giroscopio vertical (rumbo)
float giroArriba = 0;          // giro alrededor del eje vertical (°/s, positivo = a la izquierda)
#define GIRO_QUIETO 1.5f       // °/s de ruido por debajo del cual se considera que está quieto

void mpuEscribir(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU);
  Wire.write(reg);
  Wire.write(val);
  Wire.endTransmission();
}

bool mpuIniciar() {
  Wire.beginTransmission(MPU);
  if (Wire.endTransmission() != 0) return false;
  mpuEscribir(0x6B, 0x01);   // despertar, reloj del giroscopio X
  mpuEscribir(0x1A, 0x03);   // filtro paso bajo ~44 Hz
  mpuEscribir(0x1B, 0x08);   // giroscopio ±500 °/s
  mpuEscribir(0x1C, 0x00);   // acelerómetro ±2 g
  return true;
}

// Devuelve el ángulo según el acelerómetro (°) y la velocidad de cabeceo (°/s)
bool mpuLeer(float& angAcel, float& giro) {
  Wire.beginTransmission(MPU);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(MPU, (uint8_t)14) != 14) return false;
  int16_t v[7];
  for (int i = 0; i < 7; i++) v[i] = (Wire.read() << 8) | Wire.read();
  float aDelante = IMU_SIGNO_DELANTE * (float)v[IMU_DELANTE];
  float aArriba  = IMU_SIGNO_ARRIBA  * (float)v[IMU_ARRIBA];
  angAcel = atan2f(-aDelante, aArriba) * 57.29578f;
  giro = SIGNO_GIRO * v[4 + EJE_GIRO] / 65.5f - offsetGiro;
  giroArriba = IMU_SIGNO_ARRIBA * v[4 + IMU_ARRIBA] / 65.5f - offsetYaw;
  return true;
}

// Al encender: mide el giroscopio parado. Si se está moviendo (la lectura varía), lo repite:
// un offset medido en movimiento falsea el ángulo varios grados y el robot no se aguanta.
void calibrarGiro() {
  out("Calibrando giroscopio, no muevas el robot...\n");
  offsetGiro = offsetYaw = 0;
  float mejor = 0, mejorYaw = 0, mejorSd = 1e9f;
  for (int intento = 0; intento < 10; intento++) {
    float suma = 0, suma2 = 0, sumaYaw = 0, a, g;
    int n = 0;
    for (int i = 0; i < 400; i++) {
      if (mpuLeer(a, g)) { suma += g; suma2 += g * g; sumaYaw += giroArriba; n++; }
      delay(2);
    }
    if (!n) break;
    float media = suma / n, sd = sqrtf(max(0.0f, suma2 / n - media * media));
    if (sd < mejorSd) { mejorSd = sd; mejor = media; mejorYaw = sumaYaw / n; }
    if (sd < GIRO_QUIETO) break;
    out("  se esta moviendo (%.1f °/s de ruido), repito\n", sd);
  }
  offsetGiro = mejor;
  offsetYaw = mejorYaw;
  out("Offset giroscopio: %.2f °/s%s\n", offsetGiro, mejorSd < GIRO_QUIETO ? "" : " (con movimiento: se corregira cuando este caido y quieto)");
}

// Caído y quieto, el giroscopio debe marcar 0: corrige el offset poco a poco con lo que mida.
// Así se arregla una mala calibración al encender y la deriva por temperatura.
float calSuma = 0, calSuma2 = 0, calSumaYaw = 0;
int calN = 0;
void recalibrarGiroCaido(float g) {
  calSuma += g; calSuma2 += g * g; calSumaYaw += giroArriba;
  if (++calN < 400) return;                  // ventanas de 2 s
  float media = calSuma / calN, sd = sqrtf(max(0.0f, calSuma2 / calN - media * media));
  float mediaYaw = calSumaYaw / calN;
  calSuma = calSuma2 = calSumaYaw = 0; calN = 0;
  if (sd >= GIRO_QUIETO) return;             // se mueve: no vale
  offsetGiro += media;
  offsetYaw += mediaYaw;
  if (fabsf(media) > 1) out("Giroscopio recalibrado: offset %.2f °/s (corregido %.2f)\n", offsetGiro, media);
}

// ============================================================
//  Control de equilibrio
// ============================================================
enum Estado { CAIDO, EQUILIBRIO, PRUEBA, LEVANTANDO };
#define ANG_LEVANTADO 15.0f    // al levantarse, por debajo de este ángulo pasa a equilibrar
Estado estado = CAIDO;
bool armado = false;      // arranca desarmado: "on" o botón 3 del mando para equilibrar
bool telemetria = false;

float angulo = 0, giroActual = 0, anguloObjetivo = 0;
float velMotor = 0, velFiltrada = 0, integralVel = 0;
// marchaObj y giroObj: orden del mando de -1 a 1; el perfil la convierte en pasos/s
float marcha = 0, marchaObj = 0, giroCmd = 0, giroObj = 0;
volatile int perfilMarcha = PF_SPORT;  // perfil en marcha: PF_NORMAL o PF_SPORT
float mezclaPerfil = 0;                // 0 = perfil reposo, 1 = perfil de marcha
bool marchaConMando = false;           // en marcha por el mando (hasta que se para del todo)
float giroD = 0;                       // giroscopio filtrado para el término D
float trimAuto = 0;                    // inclinación aprendida en reposo (peso, rampa): se suma al objetivo
enum { MOV_NADA, MOV_AVANZA, MOV_GIRA };   // movimientos automaticos (avanza / gira)
int movTipo = MOV_NADA, movInforme = MOV_NADA;
// Ruta programada ("ruta a2 g90 p1 a-1"): pasos que se ejecutan uno tras otro
#define RUTA_MAX_PASOS 40
#define RUTA_PAUSA     500       // ms entre pasos, para que se asiente
char rutaTipo[RUTA_MAX_PASOS];   // 'a' avanza (m), 'g' gira (°), 'p' pausa (s)
float rutaValor[RUTA_MAX_PASOS];
int rutaN = 0, rutaI = 0;
volatile bool rutaActiva = false;
uint32_t rutaSiguiente = 0;
float rutaWX = 0, rutaWY = 0, rutaWH = 0;   // dónde debería estar el robot según la ruta (m, m, rad)
volatile bool grabando = false;  // Grabacion.ino: guardando el recorrido conducido a mano
volatile bool pedirGrabar = false;
uint32_t derechoDesde = 0, finPrueba = 0, inicioLevantar = 0;
volatile bool pedirLevantar = false;   // "levantar": lo arranca la tarea de control
// vtest: escalones de velocidad con las ruedas en el aire para encontrar el tope del motor
bool vtest = false;
volatile bool pararPrueba = false;     // "x" o "off" durante una prueba
float vtestObj = 0, vtestVel = 0, vtestMax = 0;
uint32_t vtestCambio = 0;
bool giroCaido = false;                // girando sobre sí mismo estando caído
#define VTEST_PASO     1000.0f         // pasos/s por escalón
#define VTEST_ESPERA   1500            // ms en cada escalón
#define VTEST_RAMPA    3000.0f         // pasos/s² entre escalones
#define GIRO_CAIDO_MAX 1500.0f         // velocidad máxima de las ruedas al girar caído
volatile bool pedirAutotrim = false;   // "autotrim": lo aplica la tarea de control
uint32_t lazoMaxUs = 0;        // mayor separación entre dos ciclos de control en los últimos 2 s
// Duración máxima de cada parte del bucle (µs) en los últimos 2 s: control, serie+BLE, red, drivers
uint32_t tParte[4] = {0}, tParteVentana[4] = {0};
const char* motivoReinicio = "";

void motoresActivos(bool on) { digitalWrite(PIN_EN, on ? LOW : HIGH); }

const char* textoEstado() {
  switch (estado) {
    case EQUILIBRIO: return "equilibrando";
    case PRUEBA:     return "prueba";
    case LEVANTANDO: return "levantando";
    default:         return "caido";
  }
}

void pararMotores() {
  velocidadMotores(0, 0);
  motoresActivos(false);
  velMotor = velFiltrada = integralVel = 0;
  marcha = giroCmd = 0;
  giroCaido = false;
  movTipo = MOV_NADA;
  rutaActiva = false;
  marchaConMando = false;
  trimAuto = 0;
}

// Se llama desde la tarea de control: no toca el UART de los drivers (eso se hace solo
// desde loop(), con 'tmc' o la comprobación periódica) para no usarlo desde dos tareas.
void arrancar() {
  if (!tmcOk) {
    out("No arranco: los drivers no estan configurados (da 12 V y usa 'tmc')\n");
    armado = false;
    return;
  }
  velMotor = velFiltrada = integralVel = marcha = giroCmd = 0;
  marchaConMando = false;
  giroD = giroActual;
  trimAuto = 0;
  motoresActivos(true);
  estado = EQUILIBRIO;
  out("Equilibrando\n");
}

// ============================================================
//  Odometría: posición en el suelo desde que se puso a cero ("odo 0")
// ============================================================
// Distancia: los pasos de cada rueda (los motores paso a paso no pierden pasos salvo que
// patinen). Rumbo: el giroscopio vertical. Con las dos ruedas a la misma velocidad el robot
// no puede girar, así que entonces no se integra el giroscopio y se aprende su offset.
// Ejes: x hacia donde miraba al ponerla a cero, y hacia su izquierda; rumbo positivo = izquierda.
float odoX = 0, odoY = 0, odoRumbo = 0, odoDist = 0;   // m, m, rad, m recorridos
float odoDifRuedas = 0;          // recorrido de la rueda derecha menos el de la izquierda (mm)
#define VIA_DIF_MAX  600.0f      // pasos/s: diferencia entre ruedas hasta la que no patinan al girar
float odoGiro = 0;               // giro acumulado sin dar la vuelta a ±180° (rad), para "gira" 
#define RUTA_MAX   1000          // puntos guardados del recorrido (cada 5 cm)
#define RUTA_PASO  0.05f
#define INT_ERROR_MAX 1500.0f    // pasos/s: con más error de velocidad, el integral no acumula
#define TA_VEL_MAX   1000.0f     // pasos/s: por encima, el trim automático no aprende
#define GIRO_EXTERNO 15.0f       // °/s: por encima, giro real aunque las ruedas vayan iguales (empujón)
int16_t rutaX[RUTA_MAX], rutaY[RUTA_MAX];   // cm
volatile uint32_t rutaTotal = 0;           // puntos añadidos desde que se puso a cero
volatile bool pedirOdoCero = false;
float rutaUltX = 0, rutaUltY = 0;

void odometria(float vi, float vd, float dt, bool conRumbo) {
  if (pedirOdoCero) {
    pedirOdoCero = false;
    odoX = odoY = odoRumbo = odoDist = odoGiro = rutaUltX = rutaUltY = 0;
    rutaTotal = 0;
  }
  float mmPaso = PI * P.rueda / (200.0f * MICROPASOS);
  odoDifRuedas += (vd - vi) * mmPaso * dt;
  if (conRumbo) {
    float gz = giroArriba;
    // Giro según las ruedas (°/s): muy fiable con diferencias pequeñas, porque no patinan
    float gzRuedas = (vd - vi) * mmPaso / P.via * RAD_TO_DEG;
    if (vi == vd && fabsf(gz) < GIRO_EXTERNO) offsetYaw += 0.002f * gz;   // no gira: es offset
    else {
      // Siguiendo una línea (correcciones pequeñas), las ruedas dicen cuánto gira de verdad:
      // la diferencia con el giroscopio es su deriva. Sin esto, la deriva se integraba en cada
      // tramo recto y el robot se torcía unos grados por minuto
      if (fabsf(vd - vi) < VIA_DIF_MAX && fabsf(gz * P.kyaw - gzRuedas) < GIRO_EXTERNO)
        offsetYaw += 0.002f * (gz - gzRuedas / P.kyaw);
      float d = gz * P.kyaw * dt * DEG_TO_RAD;
      odoRumbo += d;
      odoGiro += d;
    }
    if (odoRumbo > PI) odoRumbo -= 2 * PI;
    else if (odoRumbo < -PI) odoRumbo += 2 * PI;
  }
  float ds = (vi + vd) * 0.5f * dt * (PI * P.rueda / 1000) / (200.0f * MICROPASOS);
  odoX += ds * cosf(odoRumbo);
  odoY += ds * sinf(odoRumbo);
  odoDist += fabsf(ds);
  grabarPunto();
  float dx = odoX - rutaUltX, dy = odoY - rutaUltY;
  if (rutaTotal == 0 || dx * dx + dy * dy > RUTA_PASO * RUTA_PASO) {
    uint32_t i = rutaTotal % RUTA_MAX;
    rutaX[i] = (int16_t)constrain(lroundf(odoX * 100), -32000, 32000);
    rutaY[i] = (int16_t)constrain(lroundf(odoY * 100), -32000, 32000);
    rutaUltX = odoX; rutaUltY = odoY;
    rutaTotal = rutaTotal + 1;
  }
}

// ============================================================
//  Movimientos automáticos: "avanza <m>" y "gira <grados>"
// ============================================================
// Los hace la tarea de control con la odometría, ciclo a ciclo, sin depender de la WiFi.
// Sustituyen a la orden del mando; si se toca el mando o llega "x", se cancelan.
// Velocidades: parámetros avel, aacel y agiro
// Al girar se mantiene en el punto de partida: el error de posición (x, y) proyectado en la
// dirección a la que mira se corrige avanzando o retrocediendo. Lo lateral se corrige solo al
// girar. Sin esto, el lazo de equilibrio (que solo conoce la distancia en línea recta) lo
// hace "pasear" durante varias vueltas.
#define GIRA_KPOS  2.0f          // pasos/s de corrección por paso de error (1/s)
#define GIRA_VPOS  400.0f        // pasos/s máximos de corrección
// Al avanzar sigue la línea recta: corrige el rumbo y la distancia lateral a la línea con un
// ligero giro (apunta a un punto AVZ_MIRA por delante sobre la línea)
#define AVZ_MIRA    0.3f         // m
#define AVZ_KRUMBO  30.0f        // pasos/s de giro por grado de error
#define AVZ_GMAX    300.0f       // pasos/s máximos de corrección de giro
volatile int pedirMov = MOV_NADA;
volatile float pedirMovValor = 0;
volatile bool cancelarMov = false;
float movObj = 0, movX0 = 0, movY0 = 0, movRumbo0 = 0, movGiro0 = 0, movDif0 = 0;
uint32_t movFin = 0;

// Avance en la dirección inicial (m) o giro (°) desde que empezó el movimiento
float movProgreso(int tipo) {
  if (tipo == MOV_AVANZA) return (odoX - movX0) * cosf(movRumbo0) + (odoY - movY0) * sinf(movRumbo0);
  return (odoGiro - movGiro0) * RAD_TO_DEG;
}

// vm y vg llegan con la orden del mando (pasos/s) y salen con la del movimiento automático
void movimientoAuto(float& vm, float& vg) {
  bool cancelar = cancelarMov;
  cancelarMov = false;
  // Ruta programada: "x" o tocar el mando la cancelan (también durante una pausa)
  if (rutaActiva && (cancelar || vm != 0 || vg != 0)) {
    rutaActiva = false;
    out("Ruta cancelada en el paso %d de %d\n", rutaI, rutaN);
  }
  if (rutaActiva && movTipo == MOV_NADA && pedirMov == MOV_NADA && (int32_t)(millis() - rutaSiguiente) >= 0) {
    if (rutaI == 0) { rutaWX = odoX; rutaWY = odoY; rutaWH = odoRumbo; }   // la ruta parte de aquí
    if (rutaI >= rutaN) {
      rutaActiva = false;
      out("Ruta terminada: x %.2f m  y %.2f m  rumbo %.0f° (debia ser x %.2f  y %.2f  rumbo %.0f°)\n",
          odoX, odoY, odoRumbo * RAD_TO_DEG, rutaWX, rutaWY, rutaWH * RAD_TO_DEG);
    } else {
      char t = rutaTipo[rutaI];
      float v = rutaValor[rutaI];
      rutaI++;
      out("Ruta %d/%d: %c%g\n", rutaI, rutaN, t, v);
      if (t == 'p') {
        rutaSiguiente = millis() + (uint32_t)(v * 1000);
      } else {
        // Cada paso parte de la posición y el rumbo ideales, no de donde quedó el anterior:
        // así los errores de un paso se corrigen en el siguiente en vez de acumularse
        movX0 = rutaWX; movY0 = rutaWY; movGiro0 = odoGiro; movDif0 = odoDifRuedas; movFin = 0;
        if (t == 'a') {
          movTipo = MOV_AVANZA;
          movObj = v;
          movRumbo0 = rutaWH;
          rutaWX += v * cosf(rutaWH);
          rutaWY += v * sinf(rutaWH);
        } else {
          float g = v * DEG_TO_RAD;
          float falta = remainderf(rutaWH - odoRumbo, 2 * PI) * RAD_TO_DEG;   // error del paso anterior
          movTipo = MOV_GIRA;
          movObj = v + falta;
          if (movObj != 0) movObj += copysignf(P.gcomp, movObj);
          rutaWH = remainderf(rutaWH + g, 2 * PI);
          movRumbo0 = rutaWH;
        }
      }
    }
  }
  if (pedirMov != MOV_NADA) {
    movTipo = pedirMov;
    movObj = pedirMovValor;
    if (movTipo == MOV_GIRA && movObj != 0) movObj += copysignf(P.gcomp, movObj);   // compensación fija
    pedirMov = MOV_NADA;
    movX0 = odoX; movY0 = odoY; movRumbo0 = odoRumbo; movGiro0 = odoGiro;
    movDif0 = odoDifRuedas;
    movFin = 0;
  }
  // 1,5 s después de llegar, ya asentado: el valor que hay que comparar con el metro
  if (movFin && millis() - movFin > 1500) {
    movFin = 0;
    if (movInforme == MOV_AVANZA) out("avanza: parado a %.3f m del inicio\n", movProgreso(MOV_AVANZA));
    else out("gira: parado a %.1f grados del inicio\n", movProgreso(MOV_GIRA));
  }
  if (movTipo == MOV_NADA) return;
  if (cancelar || vm != 0 || vg != 0) {
    movTipo = MOV_NADA;
    out("Movimiento automatico cancelado\n");
    return;
  }
  float resto = movObj - movProgreso(movTipo), r = fabsf(resto), s = resto >= 0 ? 1 : -1;
  bool llegado = movTipo == MOV_AVANZA ? r < 0.003f : r < 0.3f;
  if (llegado) {
    out("%s: llegado\n", movTipo == MOV_AVANZA ? "avanza" : "gira");
    // Distancia entre ruedas: lo que han recorrido de más una que otra ÷ ángulo girado
    float girado = (odoGiro - movGiro0);
    if (movTipo == MOV_GIRA && fabsf(girado) > PI) {
      float via = (odoDifRuedas - movDif0) / girado;
      if (via > 80 && via < 400) {
        P.via = P.via + 0.5f * (via - P.via);
        out("Distancia entre ruedas: medida %.1f mm, uso %.1f mm (save para guardarla)\n", via, P.via);
      }
    }
    movInforme = movTipo;
    movTipo = MOV_NADA;
    movFin = millis();
    rutaSiguiente = millis() + RUTA_PAUSA;
    return;
  }
  if (movTipo == MOV_AVANZA) {
    float pasos = r * 1000 / (PI * P.rueda) * 200 * MICROPASOS;
    float vTope = min(P.avel, P.vmax * VEL_MANDO_MAX);   // deja margen para equilibrar
    vm = s * max(80.0f, min(vTope, sqrtf(2 * P.aacel * pasos)));
    // Seguir la línea: lateral > 0 = desviado a la izquierda. Marcha atrás, la corrección cambia
    // de sentido. vg > 0 gira a la derecha (baja el rumbo)
    float lateral = -(odoX - movX0) * sinf(movRumbo0) + (odoY - movY0) * cosf(movRumbo0);
    float deseado = movRumbo0 - s * atanf(lateral / AVZ_MIRA);
    float error = remainderf(deseado - odoRumbo, 2 * PI) * RAD_TO_DEG;
    vg = constrain(-AVZ_KRUMBO * error, -AVZ_GMAX, AVZ_GMAX);
  } else {
    // Frena en los últimos 30° hasta un 5 % de agiro: llega despacio y para a menos de 0,3°
    vg = -s * P.agiro * constrain(r / 30, 0.05f, 1.0f);   // giroCmd > 0 gira a la derecha
    float delante = (odoX - movX0) * cosf(odoRumbo) + (odoY - movY0) * sinf(odoRumbo);   // m
    float pasos = delante * 1000 / (PI * P.rueda) * 200 * MICROPASOS;
    vm = constrain(-GIRA_KPOS * pasos, -GIRA_VPOS, GIRA_VPOS);
  }
}

static float acercar(float v, float obj, float paso) {
  return v + constrain(obj - v, -paso, paso);
}

void control(float dt) {
  float angAcel, g;
  if (!mpuLeer(angAcel, g)) {
    if (estado != CAIDO) { pararMotores(); estado = CAIDO; out("Error leyendo el MPU6050\n"); }
    return;
  }
  giroActual = g;
  angulo = 0.98f * (angulo + g * dt) + 0.02f * angAcel;   // filtro complementario
  float a = angulo - P.trim;

  if (estado == PRUEBA) {
    if (vtest) {
      bool enEscalon = fabsf(vtestVel - vtestObj) < 1;
      if (pararPrueba || (enEscalon && millis() - vtestCambio > VTEST_ESPERA && vtestObj >= vtestMax)) {
        pararPrueba = vtest = false;
        pararMotores();
        estado = CAIDO;
        out("vtest terminado en %.0f pasos/s (%.1f vueltas/s)\n", vtestVel, vtestVel / (200.0f * MICROPASOS));
        return;
      }
      if (enEscalon && millis() - vtestCambio > VTEST_ESPERA) {
        vtestObj = min(vtestObj + VTEST_PASO, vtestMax);
        vtestCambio = millis();
        out("vtest: %.0f pasos/s (%.1f vueltas/s)\n", vtestObj, vtestObj / (200.0f * MICROPASOS));
      }
      if (!enEscalon) vtestCambio = millis();     // el tiempo cuenta desde que llega al escalón
      vtestVel = acercar(vtestVel, vtestObj, VTEST_RAMPA * dt);
      velocidadMotores(vtestVel, vtestVel);
      return;
    }
    if (pararPrueba || millis() > finPrueba) {
      pararPrueba = false;
      pararMotores();
      estado = CAIDO;
      out("Fin de la prueba\n");
    }
    return;
  }

  // Levantarse solo: acelerar las ruedas hacia el lado de la caída para que el cuerpo
  // gire hacia arriba, y pasar a equilibrar en cuanto baje de ANG_LEVANTADO
  if (pedirLevantar) {
    pedirLevantar = false;
    if (fabsf(a) > P.lmax) {
      out("No lo intento: estoy tumbado %.0f grados y lmax es %.0f\n", fabsf(a), P.lmax);
    } else if (estado == CAIDO && armado && tmcOk) {
      velMotor = velFiltrada = integralVel = marcha = giroCmd = 0;
      motoresActivos(true);
      estado = LEVANTANDO;
      inicioLevantar = millis();
      out("Levantandose (%s)\n", a > 0 ? "caido hacia delante" : "caido hacia atras");
    }
  }
  if (estado == LEVANTANDO) {
    if (fabsf(a) < ANG_LEVANTADO) {               // ya está arriba: que siga el equilibrio
      velFiltrada = velMotor;
      integralVel = marcha = giroCmd = 0;
      marchaConMando = true;     // frena con el perfil de marcha, como antes
      giroD = giroActual;
      trimAuto = 0;
      estado = EQUILIBRIO;
      out("Levantado en %lu ms\n", millis() - inicioLevantar);
    } else if (millis() - inicioLevantar > P.lt || !armado) {
      pararMotores();
      estado = CAIDO;
      out("No se ha levantado: sube lacel o pon un tope para que caiga menos inclinado\n");
      return;
    } else {
      velMotor = constrain(velMotor + copysignf(P.lacel, a) * dt, -P.vmax, P.vmax);
      velocidadMotores(velMotor, velMotor);
      odometria(velMotor, velMotor, dt, false);   // tumbado, el giroscopio vertical no vale
      return;
    }
  }

  if (estado == CAIDO) {
    if (!giroCaido) recalibrarGiroCaido(g);
    else calN = 0, calSuma = calSuma2 = calSumaYaw = 0;
    // Girar sobre sí mismo estando caído, para apartarse de una pared antes de levantarse
    const Perfil& M = PF[perfilMarcha];
    float objGiro = (armado && tmcOk) ? giroObj * min(M.vgiro, GIRO_CAIDO_MAX) : 0;
    giroCmd = acercar(giroCmd, objGiro, M.rampa * dt);
    if (giroCmd != 0) {
      if (!giroCaido) { motoresActivos(true); giroCaido = true; }
      velocidadMotores(giroCmd, -giroCmd);
    } else if (giroCaido) {
      velocidadMotores(0, 0);
      motoresActivos(false);
      giroCaido = false;
    }

    // Arranca solo cuando lo sujetas derecho medio segundo
    if (armado && fabsf(a) < 5) {
      if (!derechoDesde) derechoDesde = millis();
      else if (millis() - derechoDesde > 500) { derechoDesde = 0; arrancar(); }
    } else {
      derechoDesde = 0;
    }
    return;
  }

  if (fabsf(a) > ANG_CAIDA || !armado) {
    pararMotores();
    estado = CAIDO;
    out(armado ? "Caido\n" : "Motores apagados\n");
    return;
  }

  // autotrim: lo que el integral compensa en reposo es el error del trim. Pasarlo al trim
  // deja igual (a - anguloObjetivo), así que el robot no nota el cambio.
  if (pedirAutotrim) {
    pedirAutotrim = false;
    float d = integralVel + trimAuto;
    P.trim += d;
    a -= d;
    out("Trim ajustado a %.2f (era %.2f). Usa save para guardarlo\n", P.trim, P.trim - d);
    integralVel = trimAuto = 0;
  }

  // Perfil de marcha (normal o sport): velocidades y rampas del mando
  const Perfil& M = PF[perfilMarcha];
  float vMando = P.vmax * VEL_MANDO_MAX;
  float objMarcha = constrain(marchaObj * M.vmarcha, -vMando, vMando);
  float objGiro = giroObj * M.vgiro;
  movimientoAuto(objMarcha, objGiro);
  bool acelerando = fabsf(objMarcha) > fabsf(marcha) && objMarcha * marcha >= 0;
  marcha  = acercar(marcha,  objMarcha, (acelerando ? M.rampa : M.frenada) * dt);
  giroCmd = acercar(giroCmd, objGiro, M.rampa * dt);

  // Ganancias: mezcla entre el perfil reposo y el de marcha. Pasa a reposo despacio
  // (~0,7 s) cuando ya se ha parado, y al de marcha casi al instante (~50 ms) al tocar el mando.
  // Solo el mando lo pone en marcha: un empujón o soltarlo de la mano no cambia de perfil
  velFiltrada = 0.95f * velFiltrada + 0.05f * velMotor;
  if (marchaObj != 0 || fabsf(marcha) > 1) marchaConMando = true;
  else if (fabsf(velFiltrada) < 300) marchaConMando = false;
  bool enMarcha = marchaConMando;
  float mezclaAntes = mezclaPerfil;
  mezclaPerfil = acercar(mezclaPerfil, enMarcha ? 1 : 0, dt / (enMarcha ? 0.05f : 0.7f));
  // Al acabar una marcha (mando, avanza, ruta), el sitio donde se ha parado pasa a ser la
  // referencia del reposo. El integral se acumuló con el si de la marcha (mucho menor) y,
  // al volver al si del reposo, tiraba del robot varios cm hacia un punto que no era el de
  // llegada. Se pasa al trimAuto: misma inclinación (sin tirón), pero sin desplazamiento.
  // Solo con el robot ya quieto: si se traspasa mientras aún se mueve, el trimAuto se queda
  // con una inclinación de paso y el robot se va hacia delante después de parar
  static bool traspasoPendiente = false;
  static uint32_t quietoDesde = 0;
  if (mezclaAntes > 0 && mezclaPerfil == 0) traspasoPendiente = true;
  if (mezclaPerfil > 0) traspasoPendiente = false;
  if (traspasoPendiente) {
    if (fabsf(velFiltrada) > 80) quietoDesde = millis();
    else if (millis() - quietoDesde > 300) {
      traspasoPendiente = false;
      if (P.ta > 0) {
        trimAuto = constrain(trimAuto + integralVel, -PF[PF_REPOSO].angmax, PF[PF_REPOSO].angmax);
        integralVel = 0;
      }
    }
  }
  const Perfil& R = PF[PF_REPOSO];
  float m = mezclaPerfil;
  float kp     = R.kp     + (M.kp     - R.kp)     * m;
  float kd     = R.kd     + (M.kd     - R.kd)     * m;
  float sp     = R.sp     + (M.sp     - R.sp)     * m;
  float si     = R.si     + (M.si     - R.si)     * m;
  float angLim = R.angmax + (M.angmax - R.angmax) * m;

  // Filtro paso bajo del giroscopio para el término D: quita la vibración de los motores
  // que el kd convertiría en zumbido. Se mezcla el coeficiente, no la frecuencia (0 = sin filtro)
  auto coefFd = [dt](float hz) { return hz > 0 ? dt / (dt + 1 / (2 * PI * hz)) : 1.0f; };
  float alfa = coefFd(R.fd) + (coefFd(M.fd) - coefFd(R.fd)) * m;
  giroD += alfa * (g - giroD);

  // Lazo de velocidad: decide cuánto inclinarse para ir a la velocidad pedida
  float error = marcha - velFiltrada;
  // Anti-saturación: si el robot va muy por detrás de lo pedido (más velocidad de la que puede
  // dar), no acumula: esa "deuda" lo hacía seguir avanzando al terminar una ruta rápida
  if (fabsf(error) < INT_ERROR_MAX) integralVel = constrain(integralVel + si * error * dt, -angLim, angLim);
  // Trim automático: en reposo, la inclinación que sostiene el integral (peso añadido, rampa)
  // pasa poco a poco a trimAuto. El robot sigue igual de inclinado, pero el integral, que es
  // la distancia que se ha desplazado, vuelve a 0: así regresa despacio a su sitio
  // No aprende con las ruedas rápidas (cogido en brazos con las ruedas en el aire, empujones):
  // ahí el integral no mide el equilibrio y llevaba trimAuto al tope con las ruedas a fondo
  if (P.ta > 0 && fabsf(velFiltrada) < TA_VEL_MAX)
    trimAuto = constrain(trimAuto + integralVel * (1 - m) * dt / P.ta, -angLim, angLim);
  float obj = sp * error + integralVel + trimAuto;
  // Limitador: cerca de vmax, inclinarse hacia atrás para frenar antes de tocar el tope
  float exceso = fabsf(velMotor) - P.vmax * VEL_FRENO;
  if (exceso > 0) obj -= copysignf(exceso * FRENO_GRADOS, velMotor);
  anguloObjetivo = constrain(obj, -angLim, angLim);

  // Lazo de ángulo: acelera las ruedas hacia donde cae el robot
  float acel = kp * (a - anguloObjetivo) + kd * giroD;
  acel = constrain(acel, -ACEL_MAX, ACEL_MAX);
  velMotor = constrain(velMotor + acel * dt, -P.vmax, P.vmax);

  velocidadMotores(velMotor + giroCmd, velMotor - giroCmd);
  odometria(velMotor + giroCmd, velMotor - giroCmd, dt, true);
}

// ============================================================
//  Comandos (USB, BLE y web)
// ============================================================
const int TAM_BLE = 128;
QueueHandle_t colaBle;

class ServidorCb : public BLEServerCallbacks {
  void onConnect(BLEServer*) override { bleConectado = true; }
  void onDisconnect(BLEServer*) override { bleConectado = false; bleDesconectado = true; }
};

class RxCb : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic* c) override {
    String v = c->getValue();
    char buf[TAM_BLE];
    strlcpy(buf, v.c_str(), sizeof buf);
    xQueueSend(colaBle, buf, 0);
  }
};

void listarParametros() {
  out("Estado: %s | armado: %s | drivers: %s\n",
      textoEstado(),
      armado ? "si" : "no", tmcOk ? "OK" : "FALLO");
  if (bateriaV > 0) out("Bateria: %.2f V%s\n", bateriaV, bateriaBaja ? " (BAJA: desarmado)" : "");
  else out("Bateria: sin medida (divisor en GPIO5 sin conectar, o solo USB)\n");
  out("Ultimo reinicio: %s | lazo de control: max %.1f ms entre ciclos (deberia ser ~5)\n",
      motivoReinicio, lazoMaxUs / 1000.0f);
  out("Duracion max (ms): control %.1f | serie+BLE %.1f | red %.1f | drivers %.1f\n",
      tParte[0] / 1000.0f, tParte[1] / 1000.0f, tParte[2] / 1000.0f, tParte[3] / 1000.0f);
  rcEstado();
  out("Perfil de marcha: %s | mezcla reposo->marcha: %.0f%%\n", NOMBRE_PERFIL[perfilMarcha], mezclaPerfil * 100);
  out("Comunes:\n");
  for (auto& t : TABLA) out("  %s = %g\n", t.nombre, P.*(t.campo));
  out("Perfiles (r.<param> / n.<param> / s.<param>):   reposo | normal | sport\n");
  for (auto& t : TABLA_PF)
    out("  %-8s %10g %10g %10g\n", t.nombre, PF[0].*(t.campo), PF[1].*(t.campo), PF[2].*(t.campo));
}

void guardar() {
  prefs.putBytes("g", &P, sizeof P);
  prefs.putBytes("pf", PF, sizeof PF);
}

// Carga lo guardado. Si solo existe el formato antiguo (un bloque "p"), lo reparte:
// los tres perfiles copian el ajuste de entonces y el reposo toma su sp de "spr".
// Los perfiles se cargan por prefijo: si se guardaron con menos campos (versión anterior),
// los campos nuevos se quedan con su valor por defecto.
void cargar() {
  size_t npf = prefs.getBytesLength("pf"), paso = npf / NUM_PERFILES;
  if (npf > 0 && npf % NUM_PERFILES == 0 && paso <= sizeof(Perfil) && paso % sizeof(float) == 0) {
    uint8_t buf[sizeof PF];
    prefs.getBytes("pf", buf, npf);
    for (int i = 0; i < NUM_PERFILES; i++) memcpy(&PF[i], buf + i * paso, paso);
    size_t n = prefs.getBytesLength("g");
    if (n > 0 && n <= sizeof P && n % sizeof(float) == 0) prefs.getBytes("g", &P, n);
    return;
  }
  size_t n = prefs.getBytesLength("p");
  if (n == 0 || n > sizeof(ParamsAntiguos) || n % sizeof(float)) return;
  ParamsAntiguos v = {DEFECTO_PF[PF_SPORT].kp, DEFECTO_PF[PF_SPORT].kd, DEFECTO_PF[PF_SPORT].sp,
                      DEFECTO_PF[PF_SPORT].si, DEFECTO.trim, DEFECTO.vmax, DEFECTO_PF[PF_SPORT].vmarcha,
                      DEFECTO_PF[PF_SPORT].vgiro, DEFECTO.ma, DEFECTO.invi, DEFECTO.invd,
                      DEFECTO_PF[PF_SPORT].rampa, DEFECTO_PF[PF_SPORT].frenada, DEFECTO_PF[PF_SPORT].angmax,
                      DEFECTO_PF[PF_REPOSO].sp, 10, 0.004f, DEFECTO.lacel, DEFECTO.lt, DEFECTO.lmax};
  prefs.getBytes("p", &v, n);
  P = {v.trim, v.vmax, v.ma, v.invi, v.invd, v.lacel, v.lt, v.lmax};
  for (int i = 0; i < NUM_PERFILES; i++)
    PF[i] = {v.kp, v.kd, v.sp, v.si, v.angmax, v.vmarcha, v.vgiro, v.rampa, v.frenada, DEFECTO_PF[i].fd};
  PF[PF_REPOSO].sp = v.spr;
  migrado = true;
}

void elegirPerfil(int p) {
  perfilMarcha = p;
  out("Perfil %s\n", NOMBRE_PERFIL[p]);
}

void ayuda() {
  // out() admite 160 caracteres por llamada: una línea en cada una
  out("Comandos: <param> <valor> | ? | save | reset | on | off | tel | autotrim | levantar | test | testi | testd | vtest [max] | tmc | uart\n");
  out("Perfiles: r.kp 3000 (reposo) | n.kp (normal) | s.kp (sport) | copiar <r|n|s> <r|n|s>\n");
  out("Marcha: w a s d (adelante, izq, atras, der), x parar | normal | sport\n");
  out("Odometria: odo (posicion) | odo 0 (poner a cero aqui) | avanza <m> | gira <grados> (+ izquierda)\n");
  out("Ruta: ruta a2 g90 a1 g-45 p2 a-0.5 (a = metros, g = grados, p = pausa en s) | ruta (estado) | x cancela\n");
  out("Grabar: grabar (empieza) | grabar fin (la convierte en ruta y la guarda) | repetir\n");
  out("Zumbador: pita (prueba) | zumb 0/1/2 (silencio / activo / pasivo)\n");
  out("WiFi: ssid <nombre> | clave <contrasena> | wifi (estado / reconectar) | otaclave <clave>\n");
}

// Mando de Bluefruit Connect: "!B" + botón + '1'/'0' (pulsado/soltado) + CRC
void botonMando(char boton, bool pulsado) {
  switch (boton) {
    case '5': marchaObj = pulsado ?  1 : 0; break;   // arriba
    case '6': marchaObj = pulsado ? -1 : 0; break;   // abajo
    case '7': giroObj   = pulsado ? -1 : 0; break;   // izquierda
    case '8': giroObj   = pulsado ?  1 : 0; break;   // derecha
    case '1': if (pulsado) elegirPerfil(PF_NORMAL); break;
    case '2': if (pulsado) elegirPerfil(PF_SPORT); break;
    case '3': if (pulsado) { armado = !armado; out(armado ? "Armado\n" : "Desarmado\n"); } break;
    case '4': if (pulsado) accionCanal7(); break;   // como el CH7: levantarse o autotrim + save
  }
}

void comando(char* s) {
  while (*s == ' ') s++;
  for (int n = strlen(s); n && (s[n - 1] == ' ' || s[n - 1] == '\r' || s[n - 1] == '\n'); n--) s[n - 1] = 0;
  if (!*s) return;

  if (s[0] == '!' && s[1] == 'B' && strlen(s) >= 4) { botonMando(s[2], s[3] == '1'); return; }
  if (comandoRed(s)) return;    // ssid, clave, wifi, otaclave (Red.ino)

  if (!strcmp(s, "w")) { marchaObj =  1; giroObj = 0; return; }
  if (!strcmp(s, "s")) { marchaObj = -1; giroObj = 0; return; }
  if (!strcmp(s, "a")) { giroObj = -1; return; }
  if (!strcmp(s, "d")) { giroObj =  1; return; }
  if (!strcmp(s, "x")) { marchaObj = giroObj = 0; cancelarMov = true; if (estado == PRUEBA) pararPrueba = true; return; }
  if (!strcmp(s, "?")) { listarParametros(); return; }
  if (!strcmp(s, "help") || !strcmp(s, "h")) { ayuda(); return; }
  if (!strcmp(s, "on"))  { armado = true;  out("Armado: sujeta el robot derecho para que arranque\n"); return; }
  if (!strcmp(s, "off")) { armado = false; if (estado == PRUEBA) pararPrueba = true; return; }
  if (!strncmp(s, "vtest", 5) && (s[5] == 0 || s[5] == ' ')) {
    if (estado != CAIDO) { out("vtest: tumba el robot o usa off primero\n"); return; }
    if (!tmcOk) { out("vtest: los drivers no estan configurados (tmc)\n"); return; }
    vtestMax = s[5] ? constrain(atof(s + 6), VTEST_PASO, VEL_MAX_PASOS) : VEL_MAX_PASOS;
    out("vtest con las RUEDAS EN EL AIRE: escalones de %.0f hasta %.0f pasos/s. Para con x\n", VTEST_PASO, vtestMax);
    vtestObj = VTEST_PASO;
    vtestVel = 0;
    vtestCambio = millis();
    pararPrueba = false;
    vtest = true;
    motoresActivos(true);
    estado = PRUEBA;
    out("vtest: %.0f pasos/s (%.1f vueltas/s)\n", vtestObj, vtestObj / (200.0f * MICROPASOS));
    return;
  }
  if (!strcmp(s, "tel")) { telemetria = !telemetria; return; }
  if (!strcmp(s, "pita")) { pitarPrueba(); return; }
  if (!strcmp(s, "grabar")) {
    pedirGrabar = true;
    out("Grabando el recorrido: conduce con la emisora o el movil y termina con grabar fin\n");
    return;
  }
  if (!strcmp(s, "grabar fin")) { grabarFin(); return; }
  if (!strcmp(s, "repetir")) { repetirRuta(); return; }
  if (!strcmp(s, "ruta") || !strncmp(s, "ruta ", 5)) {
    if (!s[4]) {
      if (rutaActiva) out("Ruta: paso %d de %d\n", rutaI, rutaN);
      else out("Ruta: ninguna en marcha. Ejemplo: ruta a2 g90 a1 g-90 p2 a-1\n");
      return;
    }
    if (estado != EQUILIBRIO) { out("ruta: solo mientras equilibra\n"); return; }
    rutaActiva = false;
    char tipos[RUTA_MAX_PASOS];
    float vals[RUTA_MAX_PASOS];
    int n = 0;
    char* p = s + 5;
    while (*p) {
      while (*p == ' ' || *p == ',' || *p == ';') p++;
      if (!*p) break;
      char t = tolower(*p++);
      if (t != 'a' && t != 'g' && t != 'p') { out("ruta: '%c' no vale (a<metros>, g<grados>, p<segundos>)\n", t); return; }
      while (*p == ' ') p++;
      char* fin;
      float v = strtof(p, &fin);
      if (fin == p) { out("ruta: falta el numero tras '%c'\n", t); return; }
      p = fin;
      if (n >= RUTA_MAX_PASOS) { out("ruta: como mucho %d pasos\n", RUTA_MAX_PASOS); return; }
      if ((t == 'a' && fabsf(v) > 20) || (t == 'g' && fabsf(v) > 3600) || (t == 'p' && (v < 0 || v > 60))) {
        out("ruta: %c%g fuera de rango (a hasta 20 m, g hasta 3600, p hasta 60 s)\n", t, v);
        return;
      }
      tipos[n] = t; vals[n] = v; n++;
    }
    if (!n) { out("ruta: vacia\n"); return; }
    memcpy(rutaTipo, tipos, n);
    memcpy(rutaValor, vals, n * sizeof(float));
    rutaN = n; rutaI = 0;
    rutaSiguiente = millis();
    rutaActiva = true;
    out("Ruta de %d pasos en marcha (x para cancelar)\n", n);
    return;
  }
  if (!strncmp(s, "avanza ", 7) || !strncmp(s, "gira ", 5)) {
    rutaActiva = false;
    bool av = s[0] == 'a';
    float v = atof(s + (av ? 7 : 5));
    if (estado != EQUILIBRIO) { out("%s: solo mientras equilibra\n", av ? "avanza" : "gira"); return; }
    if (av ? fabsf(v) > 20 : fabsf(v) > 3600) { out("Fuera de rango (avanza hasta 20 m, gira hasta 3600 grados)\n"); return; }
    pedirMovValor = v;
    pedirMov = av ? MOV_AVANZA : MOV_GIRA;
    out(av ? "avanza %.3f m\n" : "gira %.0f grados\n", v);
    return;
  }
  if (!strcmp(s, "odo 0")) { pedirOdoCero = true; out("Odometria a cero: aqui es (0, 0) mirando a +x\n"); return; }
  if (!strcmp(s, "odo")) {
    out("Posicion x %.2f m  y %.2f m  rumbo %.0f°  recorrido %.2f m  (offset giro vertical %.2f °/s)\n",
        odoX, odoY, odoRumbo * RAD_TO_DEG, odoDist, offsetYaw);
    return;
  }
  if (!strcmp(s, "levantar")) {
    if (estado != CAIDO) { out("levantar: solo con el robot caido\n"); return; }
    if (!armado) { out("levantar: primero arma el robot (on)\n"); return; }
    if (!tmcOk) { out("levantar: los drivers no estan configurados (tmc)\n"); return; }
    pedirLevantar = true;
    return;
  }
  if (!strcmp(s, "normal") || !strcmp(s, "lento")) { elegirPerfil(PF_NORMAL); return; }
  if (!strcmp(s, "sport")) { elegirPerfil(PF_SPORT); return; }
  if (!strncmp(s, "copiar ", 7)) {     // copiar <origen> <destino>: r, n o s
    const char* pos = strchr(PREFIJO_PERFIL, s[7]);
    const char* pdes = strlen(s) >= 10 ? strchr(PREFIJO_PERFIL, s[9]) : nullptr;
    if (!s[7] || !pos || !pdes || !s[9]) { out("Uso: copiar <r|n|s> <r|n|s>  (p. ej. copiar s n)\n"); return; }
    PF[pdes - PREFIJO_PERFIL] = PF[pos - PREFIJO_PERFIL];
    out("Perfil %s copiado en %s (usa save para guardarlo)\n",
        NOMBRE_PERFIL[pos - PREFIJO_PERFIL], NOMBRE_PERFIL[pdes - PREFIJO_PERFIL]);
    return;
  }
  if (!strcmp(s, "autotrim")) {
    if (estado != EQUILIBRIO) { out("autotrim: solo mientras equilibra, quieto y sin tocar el mando\n"); return; }
    if (marchaObj != 0 || giroObj != 0) { out("autotrim: suelta el mando primero\n"); return; }
    pedirAutotrim = true;
    return;
  }
  if (!strcmp(s, "tmc")) { tmcIniciar(); return; }
  if (!strcmp(s, "uart")) { tmcDiagnostico(); return; }
  if (!strcmp(s, "save")) { guardar(); out("Guardado\n"); return; }
  if (!strcmp(s, "reset")) {
    P = DEFECTO;
    for (int i = 0; i < NUM_PERFILES; i++) PF[i] = DEFECTO_PF[i];
    aplicarInversion();
    tmcIniciar();
    out("Valores por defecto (usa save para guardarlos)\n");
    return;
  }
  if (!strcmp(s, "test") || !strcmp(s, "testi") || !strcmp(s, "testd")) {
    if (estado == EQUILIBRIO) { out("Primero tumba el robot o usa off\n"); return; }
    if (!tmcOk && !tmcIniciar()) return;
    bool izq = s[4] != 'd', der = s[4] != 'i';
    out("Prueba: %s debe%s girar hacia delante\n",
        izq && der ? "las dos ruedas" : izq ? "la rueda izquierda" : "la rueda derecha", izq && der ? "n" : "");
    motoresActivos(true);
    velocidadMotores(izq ? 800 : 0, der ? 800 : 0);
    estado = PRUEBA;
    finPrueba = millis() + 1500;
    return;
  }

  // <param> <valor> o <param>=<valor>; los de perfil con prefijo: r.kp, n.kp, s.kp
  char* nombre = strtok(s, " =");
  char* valor = strtok(nullptr, " =");
  for (auto& t : TABLA) {
    if (strcmp(nombre, t.nombre)) continue;
    if (valor) {
      P.*(t.campo) = constrain((float)atof(valor), t.min, t.max);
      if (t.campo == &Params::invi || t.campo == &Params::invd) aplicarInversion();
      if (t.campo == &Params::ma) tmcIniciar();
    }
    out("%s = %g\n", t.nombre, P.*(t.campo));
    return;
  }
  const char* pp = nombre[0] && nombre[1] == '.' ? strchr(PREFIJO_PERFIL, nombre[0]) : nullptr;
  for (auto& t : TABLA_PF) {
    if (strcmp(pp ? nombre + 2 : nombre, t.nombre)) continue;
    if (!pp) { out("%s es de perfil: usa r.%s, n.%s o s.%s\n", t.nombre, t.nombre, t.nombre, t.nombre); return; }
    Perfil& perfil = PF[pp - PREFIJO_PERFIL];
    if (valor) perfil.*(t.campo) = constrain((float)atof(valor), t.min, t.max);
    out("%s = %g\n", nombre, perfil.*(t.campo));
    return;
  }
  out("Comando desconocido: %s (escribe help)\n", s);
}

// Junta los caracteres en líneas. Si no llega fin de línea (monitor sin ajuste de línea,
// o BLE que parte el texto en trozos de 20 bytes), procesa tras un rato sin recibir nada.
void lineaCaracter(Linea& l, char c) {
  l.t = millis();
  if (c == '\n' || c == '\r') {
    if (l.n) { l.b[l.n] = 0; comando(l.b); l.n = 0; }
  } else if (l.n < sizeof l.b - 1) {
    l.b[l.n++] = c;
  }
}

void lineaEspera(Linea& l, uint32_t ms) {
  if (l.n && millis() - l.t > ms) { l.b[l.n] = 0; comando(l.b); l.n = 0; }
}

void leerSerie() {
  static Linea l;
  while (Serial.available()) lineaCaracter(l, Serial.read());
  lineaEspera(l, 50);
}

void leerBle() {
  static Linea l;
  char buf[TAM_BLE];
  while (xQueueReceive(colaBle, buf, 0) == pdTRUE) {
    if (buf[0] == '!' && buf[1] == 'B' && !l.n) { comando(buf); continue; }   // botón del mando
    for (char* c = buf; *c; c++) lineaCaracter(l, *c);
  }
  lineaEspera(l, 150);
}

// ============================================================
const char* textoReinicio(esp_reset_reason_t r) {
  switch (r) {
    case ESP_RST_POWERON:  return "encendido";
    case ESP_RST_SW:       return "reinicio por software (OTA, restart)";
    case ESP_RST_PANIC:    return "FALLO DEL PROGRAMA (panic)";
    case ESP_RST_INT_WDT:  return "PERRO GUARDIAN de interrupciones";
    case ESP_RST_TASK_WDT: return "PERRO GUARDIAN de tareas";
    case ESP_RST_WDT:      return "PERRO GUARDIAN";
    case ESP_RST_BROWNOUT: return "CAIDA DE TENSION (brownout)";
    case ESP_RST_EXT:      return "pin de reset / USB";
    default:               return "otro";
  }
}

void setup() {
  mutexOut = xSemaphoreCreateMutex();
  Serial.begin(115200);
  motivoReinicio = textoReinicio(esp_reset_reason());
  pinMode(PIN_EN, OUTPUT);
  motoresActivos(false);
  for (auto& m : motores) {
    pinMode(m.step, OUTPUT);
    pinMode(m.dir, OUTPUT);
  }

  prefs.begin("robot");
  cargar();
  aplicarInversion();

  // BLE: servicio UART de Nordic (lo reconoce Bluefruit Connect)
  colaBle = xQueueCreate(8, TAM_BLE);
  BLEDevice::init("Equilibrista");
  BLEServer* srv = BLEDevice::createServer();
  srv->setCallbacks(new ServidorCb());
  BLEService* svc = srv->createService("6E400001-B5A3-F393-E0A9-E50E24DCCA9E");
  bleTx = svc->createCharacteristic("6E400003-B5A3-F393-E0A9-E50E24DCCA9E", BLECharacteristic::PROPERTY_NOTIFY);
  // NimBLE añade solo el descriptor 2902 de las notificaciones
  BLECharacteristic* rx = svc->createCharacteristic("6E400002-B5A3-F393-E0A9-E50E24DCCA9E",
      BLECharacteristic::PROPERTY_WRITE | BLECharacteristic::PROPERTY_WRITE_NR);
  rx->setCallbacks(new RxCb());
  svc->start();
  BLEAdvertising* adv = BLEDevice::getAdvertising();
  adv->addServiceUUID("6E400001-B5A3-F393-E0A9-E50E24DCCA9E");
  adv->setScanResponse(true);
  BLEDevice::startAdvertising();

  TMC.begin(115200, SERIAL_8N1, PIN_TMC_RX, PIN_TMC_TX);
  delay(100);
  tmcIniciar();

  Wire.begin(PIN_SDA, PIN_SCL, 400000);
  if (!mpuIniciar()) out("No encuentro el MPU6050 en 0x68: revisa SDA/SCL y alimentacion\n");
  delay(100);
  calibrarGiro();
  float g;
  mpuLeer(angulo, g);

  hw_timer_t* t = timerBegin(1000000);
  timerAttachInterrupt(t, &onTimer);
  timerAlarm(t, 1000000 / ISR_HZ, true, 0);

  // El control va en su propia tarea, con más prioridad que loop() (1) y que la pila de red
  // lwIP (18): así la web, el BLE o el puerto serie no lo retrasan, porque se interrumpen
  // cada 5 ms para él. Solo ocupa ~1 ms de cada 5, así que no ahoga a la red.
  xTaskCreate(tareaControl, "control", 4096, nullptr, 20, nullptr);

  redIniciar();
  rcIniciar();

  ayuda();
  if (migrado) out("Configuracion anterior repartida en los perfiles reposo/normal/sport. Usa save para guardarla\n");
  listarParametros();
}

void tareaControl(void*) {
  TickType_t siguiente = xTaskGetTickCount();
  uint32_t tPrev = micros(), maxVentana = 0, tVentana = millis();
  for (;;) {
    vTaskDelayUntil(&siguiente, pdMS_TO_TICKS(PERIODO_US / 1000));
    uint32_t ahora = micros();
    maxVentana = max(maxVentana, ahora - tPrev);
    float dt = min((ahora - tPrev) * 1e-6f, 0.02f);
    tPrev = ahora;
    control(dt);
    tParteVentana[0] = max(tParteVentana[0], micros() - ahora);
    if (millis() - tVentana > 2000) {
      lazoMaxUs = maxVentana; maxVentana = 0; tVentana = millis();
      for (int i = 0; i < 4; i++) { tParte[i] = tParteVentana[i]; tParteVentana[i] = 0; }
    }
  }
}

// ============================================================
//  Batería (divisor 100 kΩ / 20 kΩ en GPIO5)
// ============================================================
// Avisa 0,6 V antes de vbmin y, por debajo de vbmin durante 10 s, desarma (si equilibraba,
// se cae) y no deja volver a armar hasta que suba 0,5 V. Así no se descarga la LiPo hasta
// estropearla. Por debajo de BAT_MIN_MEDIDA entiende que no hay batería (solo USB).
#define BAT_DIVISOR    ((100.0f + 20.0f) / 20.0f)
#define BAT_MIN_MEDIDA 6.0f

void bateriaLoop() {
  static uint32_t tLeer = 0, bajoDesde = 0, avisoDesde = 0, tAviso = 0;
  static float filtrada = 0;
  if (millis() - tLeer < 50) return;
  tLeer = millis();
  float v = analogReadMilliVolts(PIN_BAT) / 1000.0f * BAT_DIVISOR * P.kbat;
  if (v < BAT_MIN_MEDIDA) { filtrada = bateriaV = 0; bajoDesde = avisoDesde = 0; bateriaBaja = bateriaAviso = false; return; }
  filtrada = filtrada == 0 ? v : filtrada + 0.05f * (v - filtrada);   // ~1 s: ignora los picos de los motores
  bateriaV = filtrada;

  if (bateriaV < P.vbmin) { if (!bajoDesde) bajoDesde = millis(); }
  else bajoDesde = 0;
  if (!bateriaBaja && bajoDesde && millis() - bajoDesde > 10000) {
    bateriaBaja = true;
    out("BATERIA AGOTADA (%.2f V): desarmado. Cargala o cambiala\n", bateriaV);
  }
  if (bateriaBaja && bateriaV > P.vbmin + 0.5f) { bateriaBaja = false; out("Bateria recuperada (%.2f V)\n", bateriaV); }
  if (bateriaBaja && armado) { armado = false; out("No se puede armar: bateria agotada (%.2f V)\n", bateriaV); }

  if (bateriaV < P.vbmin + 0.6f) { if (!avisoDesde) avisoDesde = millis(); }
  else avisoDesde = 0;
  bateriaAviso = avisoDesde && millis() - avisoDesde > 5000;
  if (!bateriaBaja && bateriaAviso && millis() - tAviso > 30000) {
    tAviso = millis();
    out("Bateria baja: %.2f V (se desarma a %.1f V)\n", bateriaV, P.vbmin);
  }
}

void loop() {
  uint32_t t0 = micros();
  leerSerie();
  leerBle();
  rcLoop();
  uint32_t t1 = micros();
  redLoop();
  uint32_t t2 = micros();
  tParteVentana[1] = max(tParteVentana[1], t1 - t0);
  tParteVentana[2] = max(tParteVentana[2], t2 - t1);

  if (bleDesconectado) {   // por seguridad, al perder el mando se para
    bleDesconectado = false;
    if (!rcActivo) {       // con la emisora encendida manda ella: el Bluetooth no importa
      marchaObj = giroObj = 0;
      if (armado) {
        desarmarAlCaer = true;
        out(estado == CAIDO ? "Bluetooth desconectado\n" : "Bluetooth desconectado: robot parado (se desarma al caer)\n");
      }
    }
    BLEDevice::startAdvertising();
  }
  if (desarmarAlCaer && estado == CAIDO) {   // caído: que no arranque solo al levantarlo
    desarmarAlCaer = false;
    if (armado) { armado = false; out("Mando perdido: desarmado\n"); }
  }

  bateriaLoop();
  zumbadorLoop();

  static uint32_t tTel = 0;
  if (telemetria && millis() - tTel > 100) {
    tTel = millis();
    out("ang %.1f  obj %.1f  giro %.0f  vel %.0f\n", angulo - P.trim, anguloObjetivo, giroActual, velMotor);
  }

  if (millis() - ultimaComprobacionTmc > 1000) {   // ~1 ms de lectura, no afecta al equilibrio
    ultimaComprobacionTmc = millis();
    uint32_t t3 = micros();
    if (tmcOk) tmcComprobar();
    tParteVentana[3] = max(tParteVentana[3], micros() - t3);
  }

  vTaskDelay(1);   // cede la CPU a las tareas de menor prioridad (IDLE, perro guardián)
}
