// ============================================================
//  Zumbador: avisos sonoros (armado, desarmado, caída, mando perdido, batería)
// ============================================================
// Conexión (un zumbador de 5 V pide más corriente de la que da un GPIO):
//   GPIO22 --[1 kΩ]-- base de un NPN (2N2222, BC547, S8050...)
//   5V -- (+) zumbador (-) -- colector;   emisor -- GND
//   Con un zumbador pasivo o magnético, un diodo 1N4148 en paralelo con el zumbador
//   (cátodo al 5V).
// Parámetro zumb: 0 = silencio, 1 = zumbador activo (suena con tensión continua),
// 2 = pasivo (necesita una frecuencia: permite tonos distintos).
// Los sonidos no bloquean: se tocan desde loop() nota a nota.
#define PIN_ZUMB 22   // no usar GPIO14: con carga, el ESP32-C6 de la Super Mini no arranca

// Sonidos: pares {frecuencia Hz, duración ms}; 0 Hz = silencio; termina en {0, 0}.
// Con un zumbador activo la frecuencia no cuenta: solo suena o calla.
const uint16_t SON_INICIO[]    = {2000, 80, 0, 60, 2700, 80, 0, 0};
const uint16_t SON_ARMADO[]    = {2700, 250, 0, 0};
const uint16_t SON_DESARMADO[] = {2700, 80, 0, 80, 2000, 80, 0, 0};
const uint16_t SON_EQUILIBRA[] = {3200, 40, 0, 0};
const uint16_t SON_CAIDO[]     = {1500, 400, 0, 0};
const uint16_t SON_PERDIDO[]   = {3000, 60, 0, 60, 3000, 60, 0, 60, 3000, 60, 0, 60, 3000, 60, 0, 0};
const uint16_t SON_BAT_BAJA[]  = {2000, 150, 0, 150, 2000, 150, 0, 150, 2000, 150, 0, 0};
const uint16_t SON_BAT_AGOTADA[] = {1500, 800, 0, 200, 1500, 800, 0, 0};

const uint16_t* zSonando = nullptr;
int zPaso = 0, zModo = -1;
uint32_t zHasta = 0;

void pitar(const uint16_t* son) {
  if (P.zumb == 0) return;
  zSonando = son;
  zPaso = 0;
  zHasta = millis();
}

void zSalida(uint16_t hz) {
  if (zModo == 1) digitalWrite(PIN_ZUMB, hz ? HIGH : LOW);
  else if (zModo == 2) ledcWriteTone(PIN_ZUMB, hz);
}

// Prepara el pin según zumb (también si se cambia en marcha)
void zConfigurar() {
  int m = (int)P.zumb;
  if (m == zModo) return;
  if (zModo == 2) ledcDetach(PIN_ZUMB);
  zModo = m;
  if (m == 2) {
    ledcAttach(PIN_ZUMB, 2700, 8);
    ledcWriteTone(PIN_ZUMB, 0);
  } else {
    pinMode(PIN_ZUMB, OUTPUT);
    digitalWrite(PIN_ZUMB, LOW);
  }
  zSonando = nullptr;
}

void zumbadorLoop() {
  zConfigurar();

  // Eventos: se detectan por cambio de estado, así no hay que tocar el resto del código
  static bool primera = true, armadoAntes = false, perdidoAntes = false, agotadaAntes = false;
  static int estadoAntes = CAIDO;
  static uint32_t tBateria = 0;
  if (primera) {
    primera = false;
    armadoAntes = armado;
    estadoAntes = estado;
    pitar(SON_INICIO);
  }
  if (armado != armadoAntes) {
    pitar(armado ? SON_ARMADO : SON_DESARMADO);
  } else if (estado != estadoAntes) {
    if (estado == CAIDO && estadoAntes == EQUILIBRIO && armado) pitar(SON_CAIDO);
    else if (estado == EQUILIBRIO && estadoAntes != PRUEBA) pitar(SON_EQUILIBRA);
  }
  if (desarmarAlCaer && !perdidoAntes) pitar(SON_PERDIDO);   // mando perdido equilibrando
  if (bateriaBaja && (!agotadaAntes || millis() - tBateria > 30000)) {
    tBateria = millis();
    pitar(SON_BAT_AGOTADA);
  } else if (!bateriaBaja && bateriaAviso && millis() - tBateria > 30000) {
    tBateria = millis();
    pitar(SON_BAT_BAJA);
  }
  armadoAntes = armado;
  estadoAntes = estado;
  perdidoAntes = desarmarAlCaer;
  agotadaAntes = bateriaBaja;

  // Reproducción nota a nota
  if (zSonando && (int32_t)(millis() - zHasta) >= 0) {
    uint16_t hz = zSonando[zPaso * 2], ms = zSonando[zPaso * 2 + 1];
    if (ms == 0) {
      zSalida(0);
      zSonando = nullptr;
    } else {
      zSalida(hz);
      zHasta = millis() + ms;
      zPaso++;
    }
  }
}

// "pita": toca el sonido de inicio para comprobar el zumbador
void pitarPrueba() {
  if (P.zumb == 0) { out("El zumbador esta en silencio: zumb 1 (activo) o zumb 2 (pasivo)\n"); return; }
  pitar(SON_INICIO);
}
