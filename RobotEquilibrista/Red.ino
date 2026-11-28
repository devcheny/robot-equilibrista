// ============================================================
//  WiFi: conexión a la red de casa, actualización OTA y página web de ajuste
// ============================================================
// - Red: "ssid <nombre>" y "clave <contraseña>" por USB o BLE (se guardan en la placa).
// - OTA: ArduinoOTA. Desde arduino-cli/VS Code se usa la IP del robot como puerto.
// - Web: http://equilibrista.local (o la IP) con telemetría, parámetros y consola.

#include <WiFi.h>
#include <WebServer.h>
#include <ESPmDNS.h>
#include <ArduinoOTA.h>
#include "pagina.h"

#define NOMBRE_RED "equilibrista"

WebServer web(80);
String wifiSsid, wifiClave, otaClave;
bool redLista = false;          // OTA y web arrancados (tras la primera conexión)

void wifiConectar() {
  if (!wifiSsid.length()) {
    out("WiFi sin configurar: usa 'ssid <nombre>' y 'clave <contrasena>'\n");
    return;
  }
  WiFi.disconnect();
  WiFi.begin(wifiSsid.c_str(), wifiClave.c_str());
  out("WiFi: conectando a %s...\n", wifiSsid.c_str());
}

void wifiEstado() {
  if (WiFi.status() == WL_CONNECTED)
    out("WiFi: conectado a %s | http://%s.local | IP %s | senal %d dBm | OTA %s\n", wifiSsid.c_str(), NOMBRE_RED,
        WiFi.localIP().toString().c_str(), WiFi.RSSI(), otaClave.length() ? "con clave" : "sin clave");
  else
    out("WiFi: sin conexion (red '%s')\n", wifiSsid.c_str());
}

// ---------------- OTA ----------------
void otaIniciar() {
  ArduinoOTA.setHostname(NOMBRE_RED);
  if (otaClave.length()) ArduinoOTA.setPassword(otaClave.c_str());
  ArduinoOTA.onStart([]() {
    armado = false;               // nunca actualizar con los motores en marcha
    pararMotores();
    estado = CAIDO;
    out("OTA: actualizando, motores apagados\n");
  });
  ArduinoOTA.onEnd([]() { out("OTA: terminado, reiniciando\n"); });
  ArduinoOTA.onError([](ota_error_t e) { out("OTA: error %u\n", (unsigned)e); });
  ArduinoOTA.begin();             // también arranca mDNS con NOMBRE_RED
}

// ---------------- Web ----------------
void webEstado() {
  char b[480];
  snprintf(b, sizeof b,
           "{\"estado\":\"%s\",\"armado\":%s,\"drivers\":%s,\"ang\":%.2f,\"obj\":%.2f,\"giro\":%.1f,\"vel\":%.0f,"
           "\"rssi\":%d,\"lazo\":%.1f,\"reinicio\":\"%s\",\"perfil\":\"%s\",\"mezcla\":%.2f,\"ta\":%.2f,"
           "\"x\":%.3f,\"y\":%.3f,\"rumbo\":%.1f,\"dist\":%.2f,\"ruta\":%lu,\"bat\":%.2f,\"batbaja\":%s,\"grabando\":%s,"
           "\"rc\":\"%s\",\"ch\":[%d,%d,%d,%d,%d,%d,%d],\"g\":{",
           textoEstado(),
           armado ? "true" : "false", tmcOk ? "true" : "false",
           angulo - P.trim, anguloObjetivo, giroActual, velMotor, WiFi.RSSI(), lazoMaxUs / 1000.0f, motivoReinicio,
           NOMBRE_PERFIL[perfilMarcha], mezclaPerfil, trimAuto,
           odoX, odoY, odoRumbo * RAD_TO_DEG, odoDist, (unsigned long)rutaTotal,
           bateriaV, bateriaBaja ? "true" : "false", grabando ? "true" : "false", rcTexto(),
           rcCanal[0], rcCanal[1], rcCanal[2], rcCanal[3], rcCanal[4], rcCanal[5], rcCanal[6]);
  String j = b;
  bool primero = true;
  for (auto& t : TABLA) {
    snprintf(b, sizeof b, "%s\"%s\":%g", primero ? "" : ",", t.nombre, P.*(t.campo));
    j += b;
    primero = false;
  }
  j += "},\"pf\":{";                    // perfiles: {"r":{...},"n":{...},"s":{...}}
  for (int i = 0; i < NUM_PERFILES; i++) {
    snprintf(b, sizeof b, "%s\"%c\":{", i ? "," : "", PREFIJO_PERFIL[i]);
    j += b;
    primero = true;
    for (auto& t : TABLA_PF) {
      snprintf(b, sizeof b, "%s\"%s\":%g", primero ? "" : ",", t.nombre, PF[i].*(t.campo));
      j += b;
      primero = false;
    }
    j += "}";
  }
  j += "}}";
  web.send(200, "application/json", j);
}

// Puntos del recorrido desde el número d, en cm: "x,y;x,y;..."; el total va en X-Total.
// Si d es mayor que el total, la odometría se ha puesto a cero: se manda todo otra vez.
void webRuta() {
  uint32_t total = rutaTotal;
  uint32_t d = web.hasArg("d") ? strtoul(web.arg("d").c_str(), nullptr, 10) : 0;
  if (d > total) d = 0;
  if (total - d > RUTA_MAX) d = total - RUTA_MAX;
  String r;
  r.reserve((total - d) * 12);
  char b[16];
  for (uint32_t i = d; i < total; i++) {
    snprintf(b, sizeof b, "%d,%d;", rutaX[i % RUTA_MAX], rutaY[i % RUTA_MAX]);
    r += b;
  }
  web.sendHeader("X-Total", String(total));
  web.send(200, "text/plain", r);
}

void webComando() {
  char buf[200];
  strlcpy(buf, web.arg("c").c_str(), sizeof buf);
  comando(buf);
  web.send(200, "text/plain", "ok");
}

// Mensajes nuevos desde la posición d (contada desde el arranque); la nueva posición va en X-Total
void webLog() {
  xSemaphoreTake(mutexOut, portMAX_DELAY);    // la tarea de control puede estar escribiendo
  uint32_t total = logTotal;
  uint32_t inicio = total - logWeb.length();
  uint32_t d = web.hasArg("d") ? strtoul(web.arg("d").c_str(), nullptr, 10) : inicio;
  if (d < inicio || d > total) d = inicio;
  String nuevo = logWeb.substring(d - inicio);
  xSemaphoreGive(mutexOut);
  web.sendHeader("X-Total", String(total));
  web.sendHeader("Access-Control-Expose-Headers", "X-Total");
  web.send(200, "text/plain; charset=utf-8", nuevo);
}

void webIniciar() {
  web.on("/", []() { web.send_P(200, "text/html; charset=utf-8", PAGINA); });
  web.on("/estado", webEstado);
  web.on("/cmd", webComando);
  web.on("/log", webLog);
  web.on("/ruta", webRuta);
  web.onNotFound([]() { web.send(404, "text/plain", "No encontrado"); });
  web.begin();
  MDNS.addService("http", "tcp", 80);
}

// ---------------- Comandos de red ----------------
bool comandoRed(char* s) {
  if (!strncmp(s, "ssid ", 5)) {
    wifiSsid = s + 5;
    prefs.putString("ssid", wifiSsid);
    out("Red guardada: %s\n", wifiSsid.c_str());
    wifiConectar();
    return true;
  }
  if (!strcmp(s, "clave") || !strncmp(s, "clave ", 6)) {
    wifiClave = s[5] ? s + 6 : "";          // "clave" sola = red abierta
    prefs.putString("clave", wifiClave);
    out("Contrasena guardada\n");
    wifiConectar();
    return true;
  }
  if (!strcmp(s, "wifi")) {
    wifiEstado();
    if (WiFi.status() != WL_CONNECTED) wifiConectar();
    return true;
  }
  if (!strcmp(s, "otaclave") || !strncmp(s, "otaclave ", 9)) {
    otaClave = s[8] ? s + 9 : "";
    prefs.putString("ota", otaClave);
    out(otaClave.length() ? "Clave OTA guardada, se aplica al reiniciar\n" : "OTA sin clave al reiniciar\n");
    return true;
  }
  return false;
}

// ---------------- Arranque y bucle ----------------
void redIniciar() {
  wifiSsid  = prefs.getString("ssid", "");
  wifiClave = prefs.getString("clave", "");
  otaClave  = prefs.getString("ota", "");
  WiFi.setHostname(NOMBRE_RED);
  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  wifiConectar();
}

void redLoop() {
  static bool antes = false;
  bool conectado = WiFi.status() == WL_CONNECTED;
  if (conectado && !antes) {
    if (!redLista) { otaIniciar(); webIniciar(); redLista = true; }
    wifiEstado();
  } else if (!conectado && antes) {
    out("WiFi desconectado, reintentando...\n");
  }
  antes = conectado;
  if (redLista) {
    ArduinoOTA.handle();
    web.handleClient();
  }
}
