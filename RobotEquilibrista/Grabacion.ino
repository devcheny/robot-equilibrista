// ============================================================
//  Grabar un recorrido conducido a mano y convertirlo en una ruta repetible
// ============================================================
// "grabar": guarda la posición (odometría) mientras se conduce con la emisora o el móvil.
// "grabar fin": simplifica el recorrido en tramos rectos (Douglas-Peucker) y lo convierte
// en pasos de ruta (giro + avance). Los tramos hechos marcha atrás se repiten marcha atrás.
// La ruta se guarda en la placa (prefs "rutaG"). "repetir" la ejecuta: hay que colocar el
// robot en el punto de salida mirando igual que al empezar a grabar.
// Se graba lo que hace el robot, no los movimientos del mando: así la repetición no acumula
// los errores de reproducir los sticks.
#define GRAB_MAX      300        // puntos grabados (uno cada 5 cm o 10° de giro)
#define GRAB_PASO     0.05f
#define GRAB_ANGULO   (10 * DEG_TO_RAD)
#define GRAB_TOL      0.03f      // tolerancia inicial de la simplificación (m)

float grabX[GRAB_MAX], grabY[GRAB_MAX], grabH[GRAB_MAX];
volatile int grabN = 0;
String rutaGrabada;              // "a1.20 g-35 ..." (sin "ruta ")

// Lo llama la odometría (tarea de control) en cada ciclo
void grabarPunto() {
  if (pedirGrabar) {
    pedirGrabar = false;
    grabN = 0;
    grabando = true;
  }
  if (!grabando) return;
  if (grabN > 0) {
    float dx = odoX - grabX[grabN - 1], dy = odoY - grabY[grabN - 1];
    float dh = fabsf(remainderf(odoRumbo - grabH[grabN - 1], 2 * PI));
    if (dx * dx + dy * dy < GRAB_PASO * GRAB_PASO && dh < GRAB_ANGULO) return;
  }
  if (grabN >= GRAB_MAX) {
    grabando = false;
    out("Grabacion llena (%d puntos): usa grabar fin\n", GRAB_MAX);
    return;
  }
  grabX[grabN] = odoX; grabY[grabN] = odoY; grabH[grabN] = odoRumbo;
  grabN = grabN + 1;
}

// Douglas-Peucker: marca en "usar" los puntos que se quedan
void simplificar(int a, int b, float tol, bool* usar) {
  if (b <= a + 1) return;
  float dx = grabX[b] - grabX[a], dy = grabY[b] - grabY[a], l = sqrtf(dx * dx + dy * dy);
  int peor = -1;
  float dmax = 0;
  for (int i = a + 1; i < b; i++) {
    float px = grabX[i] - grabX[a], py = grabY[i] - grabY[a];
    float d = l > 1e-4f ? fabsf(px * dy - py * dx) / l : sqrtf(px * px + py * py);
    if (d > dmax) { dmax = d; peor = i; }
  }
  if (dmax > tol) {
    usar[peor] = true;
    simplificar(a, peor, tol, usar);
    simplificar(peor, b, tol, usar);
  }
}

// Convierte los puntos en pasos; devuelve cuántos pasos salen (o -1 si no caben)
int construirRuta(float tol, String& r) {
  static bool usar[GRAB_MAX];
  int n = grabN;
  for (int i = 0; i < n; i++) usar[i] = false;
  usar[0] = usar[n - 1] = true;
  // Los puntos donde cambia el sentido de la marcha (adelante <-> atrás) se conservan siempre:
  // si no, ir y volver por la misma línea se simplificaría en un solo tramo
  int sentidoAntes = 0;
  for (int i = 1; i < n; i++) {
    float dx = grabX[i] - grabX[i - 1], dy = grabY[i] - grabY[i - 1];
    if (dx * dx + dy * dy < 1e-6f) continue;                       // solo ha girado
    int sentido = cosf(atan2f(dy, dx) - grabH[i]) >= 0 ? 1 : -1;
    if (sentidoAntes && sentido != sentidoAntes) usar[i - 1] = true;
    sentidoAntes = sentido;
  }
  for (int a = 0, i = 1; i < n; i++)
    if (usar[i]) { simplificar(a, i, tol, usar); a = i; }
  r = "";
  int pasos = 0, prev = 0;
  float rumbo = grabH[0];
  char b[24];
  for (int i = 1; i < n; i++) {
    if (!usar[i]) continue;
    float dx = grabX[i] - grabX[prev], dy = grabY[i] - grabY[prev], l = sqrtf(dx * dx + dy * dy);
    if (l >= 0.02f) {
      float dir = atan2f(dy, dx);
      float hMedio = grabH[(prev + i) / 2];                        // hacia dónde miraba en el tramo
      bool atras = cosf(dir - hMedio) < 0;
      float objetivo = atras ? dir + PI : dir;
      float giro = remainderf(objetivo - rumbo, 2 * PI) * RAD_TO_DEG;
      if (fabsf(giro) >= 2) { snprintf(b, sizeof b, "g%.0f ", giro); r += b; pasos++; }
      snprintf(b, sizeof b, "a%.2f ", atras ? -l : l); r += b; pasos++;
      rumbo = objetivo;
    }
    prev = i;
  }
  float giroFinal = remainderf(grabH[n - 1] - rumbo, 2 * PI) * RAD_TO_DEG;   // mirar como al final
  if (fabsf(giroFinal) >= 5) { snprintf(b, sizeof b, "g%.0f ", giroFinal); r += b; pasos++; }
  r.trim();
  return pasos <= RUTA_MAX_PASOS ? pasos : -1;
}

void grabarFin() {
  if (!grabando && grabN == 0) { out("No hay grabacion: empieza con grabar\n"); return; }
  grabando = false;
  delay(10);                                    // que la tarea de control suelte el buffer
  if (grabN < 2) { out("Grabacion vacia: conduce el robot entre grabar y grabar fin\n"); grabN = 0; return; }
  String r;
  float tol = GRAB_TOL;
  int pasos;
  while ((pasos = construirRuta(tol, r)) < 0 && tol < 1) tol *= 1.5f;   // si no cabe, simplifica más
  if (pasos <= 0) { out("El recorrido no se ha podido convertir en ruta\n"); return; }
  rutaGrabada = r;
  prefs.putString("rutaG", rutaGrabada);
  out("Grabado: %d puntos -> %d pasos (tolerancia %.0f cm). Guardado: usa repetir\n", (int)grabN, pasos, tol * 100);
  // out() admite 160 caracteres: la ruta en trozos
  for (unsigned i = 0; i < r.length(); i += 120) out("%s%s\n", i ? "  " : "ruta ", r.substring(i, i + 120).c_str());
}

void repetirRuta() {
  if (!rutaGrabada.length()) rutaGrabada = prefs.getString("rutaG", "");
  if (!rutaGrabada.length()) { out("No hay ruta grabada: usa grabar y grabar fin\n"); return; }
  static char c[RUTA_MAX_PASOS * 10 + 8];
  snprintf(c, sizeof c, "ruta %s", rutaGrabada.c_str());
  comando(c);
}
