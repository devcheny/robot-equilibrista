// ============================================================
//  Emisora RC: receptor FlySky FS-A8S (i-BUS) o cualquiera con S.BUS, en GPIO20
// ============================================================
// Se detecta solo el protocolo: si no llegan tramas i-BUS, prueba S.BUS y viceversa.
// Con la emisora encendida, sus sticks mandan sobre la app del móvil.

#define PIN_RC          20
#define RC_CH_MARCHA    2      // stick derecho adelante/atrás (elevador)
#define RC_CH_GIRO      1      // stick derecho izquierda/derecha (alerón)
#define RC_CH_ARMAR     5      // interruptor: arriba = armado
#define RC_CH_MODO      6      // interruptor: abajo = perfil normal, resto = sport
#define RC_CH_AUTOTRIM  7      // al pasar a arriba (p. ej. SH, de muelle): equilibrando = autotrim + save,
                               // caído y armado = levantarse
#define RC_ZONA_MUERTA  0.05f  // fracción del recorrido del stick que se ignora en el centro
#define RC_TIMEOUT_MS   500    // sin tramas durante este tiempo = sin señal

HardwareSerial& RC = Serial0;  // UART0: libre, porque Serial va por el USB
enum RcProto { RC_IBUS, RC_SBUS };
RcProto rcProto = RC_IBUS;
uint16_t rcCanal[16];          // µs: 1000..2000, centro 1500
uint32_t rcUltimaTrama = 0, rcCambioProto = 0;
bool rcActivo = false;
uint8_t rcBuf[32];
uint8_t rcN = 0;
bool rcGuardarTrim = false;    // guardar cuando la tarea de control haya aplicado el autotrim

// bool y no RcProto: Arduino declara las funciones antes que el enum
void rcAbrir(bool sbus) {
  RC.end();
  rcProto = sbus ? RC_SBUS : RC_IBUS;
  rcN = 0;
  if (sbus) RC.begin(100000, SERIAL_8E2, PIN_RC, -1, true);    // S.BUS va invertido
  else      RC.begin(115200, SERIAL_8N1, PIN_RC, -1, false);
  rcCambioProto = millis();
}

void rcIniciar() {
  for (auto& c : rcCanal) c = 1500;
  rcAbrir(false);
}

// i-BUS: 0x20 0x40, 14 canales de 16 bits (little endian), suma de control = 0xFFFF - suma
bool rcTramaIbus(uint8_t c) {
  if (rcN == 0 && c != 0x20) return false;
  if (rcN == 1 && c != 0x40) { rcN = 0; return false; }
  rcBuf[rcN++] = c;
  if (rcN < 32) return false;
  rcN = 0;
  uint16_t suma = 0xFFFF;
  for (int i = 0; i < 30; i++) suma -= rcBuf[i];
  if (suma != (rcBuf[30] | rcBuf[31] << 8)) return false;
  for (int i = 0; i < 14; i++) rcCanal[i] = rcBuf[2 + 2 * i] | (rcBuf[3 + 2 * i] & 0x0F) << 8;
  return true;
}

// S.BUS: 0x0F, 16 canales de 11 bits, banderas, 0x00
bool rcTramaSbus(uint8_t c) {
  if (rcN == 0 && c != 0x0F) return false;
  rcBuf[rcN++] = c;
  if (rcN < 25) return false;
  rcN = 0;
  if (rcBuf[24] != 0x00 && (rcBuf[24] & 0x0F) != 0x04) return false;
  if (rcBuf[23] & 0x08) return false;           // el receptor indica failsafe: como sin señal
  uint32_t bits = 0;
  int nb = 0, ch = 0;
  for (int i = 1; i < 23 && ch < 16; i++) {
    bits |= (uint32_t)rcBuf[i] << nb;
    nb += 8;
    while (nb >= 11 && ch < 16) {
      int v = bits & 0x7FF;
      bits >>= 11;
      nb -= 11;
      rcCanal[ch++] = (v - 992) * 5 / 8 + 1500;  // 172..1811 -> ~1000..2000
    }
  }
  return true;
}

// Canal (1..16) como -1..1, con zona muerta en el centro
float rcNorm(int ch) {
  float v = constrain((rcCanal[ch - 1] - 1500) / 500.0f, -1.0f, 1.0f);
  if (fabsf(v) < RC_ZONA_MUERTA) return 0;
  return (v - copysignf(RC_ZONA_MUERTA, v)) / (1 - RC_ZONA_MUERTA);
}

void rcAplicar() {
  static int8_t armarAntes = -1, modoAntes = -1, trimAntes = -1;
  if (!rcActivo) {
    rcActivo = true;
    if (desarmarAlCaer) {                       // vuelve la señal tras perderla armado
      desarmarAlCaer = false;
      if (rcCanal[RC_CH_ARMAR - 1] <= 1600 && armado) {
        armado = false;
        out("Emisora: interruptor en desarmar, desarmado\n");
      }
    }
    armarAntes = modoAntes = trimAntes = -1;
    out("Emisora conectada (%s)\n", rcProto == RC_IBUS ? "i-BUS" : "S.BUS");
  }
  marchaObj = rcNorm(RC_CH_MARCHA);   // -1..1: el perfil lo convierte en velocidad
  giroObj   = rcNorm(RC_CH_GIRO);

  // Armar solo con el cambio del interruptor: al conectar la emisora con el interruptor
  // ya arriba no se arma, y la web o la app pueden armar/desarmar sin que la emisora lo pise
  int8_t armar = rcCanal[RC_CH_ARMAR - 1] > 1600;
  if (armarAntes >= 0 && armar != armarAntes) {
    armado = armar;
    out(armar ? "Emisora: armado (sujetalo derecho)\n" : "Emisora: desarmado\n");
  }
  armarAntes = armar;

  int8_t modo = rcCanal[RC_CH_MODO - 1] > 1300;  // 1 = sport
  if (modo != modoAntes) elegirPerfil(modo ? PF_SPORT : PF_NORMAL);
  modoAntes = modo;

  // Autotrim solo con el paso de abajo a arriba (no al conectar con el interruptor ya arriba)
  int8_t trim = rcCanal[RC_CH_AUTOTRIM - 1] > 1600;
  if (trimAntes == 0 && trim == 1) accionCanal7();
  trimAntes = trim;
}

// CH7 de la emisora y botón 4 de la app: caído y armado se levanta; equilibrando, autotrim + save
void accionCanal7() {
  if (estado == CAIDO && armado) {
    char c[] = "levantar";
    comando(c);
  } else {
    char c[] = "autotrim";
    comando(c);                                  // comprueba que equilibra y que el mando está quieto
    rcGuardarTrim = pedirAutotrim;               // solo si se ha aceptado
  }
}

void rcLoop() {
  static uint32_t ultimoByte = 0;
  while (RC.available()) {
    uint8_t c = RC.read();
    uint32_t ahora = micros();
    if (ahora - ultimoByte > 2000) rcN = 0;     // hueco entre tramas: empezar de nuevo
    ultimoByte = ahora;
    if (rcProto == RC_IBUS ? rcTramaIbus(c) : rcTramaSbus(c)) {
      rcUltimaTrama = millis();
      rcAplicar();
    }
  }
  if (rcGuardarTrim && !pedirAutotrim) {         // la tarea de control ya lo ha aplicado
    rcGuardarTrim = false;
    guardar();
    out("Emisora: trim %.2f guardado\n", P.trim);
  }

  if (millis() - rcUltimaTrama > RC_TIMEOUT_MS) {
    if (rcActivo) {
      rcActivo = false;
      marchaObj = giroObj = 0;                  // se para en el sitio, sin dejar de equilibrar
      if (armado) {
        desarmarAlCaer = true;
        out(estado == CAIDO ? "Emisora: sin senal\n" : "Emisora: sin senal, robot parado (se desarma al caer)\n");
      } else {
        out("Emisora: sin senal\n");
      }
    }
    if (millis() - rcCambioProto > 1000) rcAbrir(rcProto == RC_IBUS);   // probar el otro
  }
}

const char* rcTexto() {
  return !rcActivo ? "sin senal" : rcProto == RC_IBUS ? "i-BUS" : "S.BUS";
}

void rcEstado() {
  out("Emisora: %s | CH1 %d CH2 %d CH3 %d CH4 %d CH5 %d CH6 %d CH7 %d\n", rcTexto(),
      rcCanal[0], rcCanal[1], rcCanal[2], rcCanal[3], rcCanal[4], rcCanal[5], rcCanal[6]);
}
