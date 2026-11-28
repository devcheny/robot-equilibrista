# CLAUDE.md · Robot equilibrista

Contexto para Claude Code: cómo trabajar en este repo, qué se ha decidido y por qué, y lo que queda pendiente.
La documentación para personas es [README.md](README.md) (parámetros, comandos, cableado, canales). Este archivo no la repite: recoge reglas de trabajo, decisiones y lecciones aprendidas durante el desarrollo.

Idioma: el usuario habla español. Responder, comentar el código y escribir los commits en español.

---

## 1. Reglas de trabajo

### Publicar cambios
- Este repo es el único sitio del proyecto. La carpeta antigua `Arduino/RobotEquilibrista` se borró. El sketch auxiliar `MPU_Ejes` sigue fuera del repo, en `Arduino/MPU_Ejes`.
- Cuando un cambio funciona (compila y, si toca, se ha probado en el robot), hacer commit con un mensaje claro en español y `git push origin main`. El usuario quiere que GitHub esté siempre al día sin pedirlo.
- Cada cambio de parámetros, comandos, canales o web también actualiza `README.md`, en el mismo commit.
- **El repo es público.** No subir contraseñas, correos, archivos de compilación (`build/`, `.bin`, `.elf`) ni fotos sueltas. Las fotos van optimizadas en `docs/img/`. La WiFi se guarda en la placa (prefs), nunca en el código.
- Antes de tocar nada, `git pull` por si el usuario editó en GitHub.

### Compilar
```
arduino-cli compile --fqbn esp32:esp32:esp32c6:CDCOnBoot=cdc,PartitionScheme=min_spiffs --build-path <scratchpad>/build RobotEquilibrista
```
- El firmware ocupa ~1,6 MB y **no cabe sin `min_spiffs`**.
- El repo está en una ruta UNC del NAS. CMD no la admite, así que usa `--build-path` en una carpeta temporal y, si hace falta, el cwd en `$env:TEMP`.
- Trampa del preprocesador de Arduino: si un `enum` o `struct` propio aparece en la firma de una función, el prototipo automático se genera antes que el tipo y no compila. Define el tipo arriba del todo o usa `int`/`bool`.
- Las variables globales que usan varios `.ino` se declaran en `RobotEquilibrista.ino`, antes de su primer uso. Ya falló con `movTipo`, `bateriaV` y `pedirGrabar`.
- Si encadenas compilar → commit en Bash, usa `set -e`. Ya se subió código roto porque un `;` ocultó el error.

### Subir por WiFi (OTA)
- `powershell -File .vscode/ota.ps1 <carpeta> <fqbn> 192.168.1.228 ""` compila y sube con espota en ~45 s.
- El usuario usa la tarea de VS Code "Arduino: compilar y subir por WiFi (OTA)", que va con `${fileDirname}`. Funciona abriendo el `.ino` de este repo.
- `arduino-cli upload -l network` no funciona en este PC.
- **Antes de subir:**
  1. `GET http://192.168.1.228/estado`. Sube solo si `estado` es `caido` o el robot está desarmado: la OTA reinicia la placa y, si está equilibrando, se cae.
  2. Si está equilibrando, compila solo y pide al usuario que lo tumbe o que diga "súbelo".
  3. Si hay ajustes en vivo sin guardar, manda `save` (`/cmd?c=save`) antes de la OTA.

### Consultar y mandar comandos sin USB
- `GET /estado`: JSON con estado, ang, obj, vel, lazo, reinicio, perfil, mezcla, rc, ch, g, pf, ta, x, y, rumbo, dist, ruta, bat, batbaja y grabando.
- `GET /cmd?c=<comando>` (buffer de 200 caracteres) y `GET /log` (consola).
- `GET /ruta?d=` devuelve el recorrido de la odometría para el mapa.
- **No mandes comandos de movimiento mientras el usuario hace una prueba.** Mira antes `/estado` (`ruta`, `estado`). Ya interrumpí una ruta suya.
- Para analizar comportamientos, graba `/estado` a ~10 Hz en CSV desde un script en el scratchpad y analízalo. Así se encontraron casi todos los fallos de abajo.

### USB (ESP32-C6, HWCDC)
- Abrir o cerrar el puerto con pyserial puede reiniciar la placa o dejarla en modo descarga (`boot:0x10`). Abre con `dtr=False` y `rts=False` fijados **antes** de `open()`. Si se queda en descarga: `esptool --chip esp32c6 -p COMx --after hard-reset read-mac`, espera ~4 s y vuelve a abrir.
- No dejes monitores abiertos durante las pruebas del usuario.

### Scripts de edición
- No escribas scripts de Python con heredoc de Bash: `\\n` y las rutas UNC con barras invertidas se rompen. Usa la herramienta Write y, en rutas, `//192.168.1.100/...`.

### Añadir parámetros
- Ponlos siempre **al FINAL** de `Params P` (prefs "g") o de `Perfil PF[3]` (prefs "pf"). La carga es por prefijo: un registro guardado más corto conserva los campos nuevos con su valor por defecto. Nunca reordenes.
- Cada parámetro nuevo lleva su límite en `TABLA`/`TABLA_PF`, su texto de ayuda en `AYUDA` (pagina.h) y su fila en el README.

---

## 2. Hardware (validado)

- **Placa:** ESP32-C6 Super Mini con arduino-esp32 3.3.x.
- **Pines:**
  - STEP/DIR del izquierdo en 0/1 y del derecho en 2/3; EN en 4;
  - batería en `PIN_BAT` 5; MPU en SDA 6 / SCL 7;
  - UART de los TMC en TX 18 y RX 19; receptor i-BUS en GPIO20 (Serial0);
  - zumbador en GPIO22.
- **MPU6050 (GY-521):** +Z hacia arriba y −X hacia delante, ya puesto en los `#define`. El sketch `MPU_Ejes` sirve para detectar la orientación.
- **TMC2209 genéricos:** PDN/RX y PDN/TX no están unidos, así que GPIO18 (por 1 kΩ) y GPIO19 van los dos a PDN/RX. Direcciones 0 (izquierdo) y 1 (derecho). Llevan 100 µF/50 V por driver.
- **Motores:** NEMA17 a 8 micropasos (1600 pasos/vuelta) con intpol; tope de 20000 pasos/s.
  - Una vez se conectaron las ruedas cruzadas (izquierda por derecha); se arregló con `invi`/`invd` y con las pruebas `testi`/`testd` con las ruedas en el aire.
- **Ruedas:** 90 mm (calibre 90,3). El parámetro `rueda` es 90.
- **Batería:** LiPo 3S.
  - Divisor 100k/20k a GPIO5 (`BAT_DIVISOR` = 120/20) con `kbat` ≈ 1,015 calibrado frente al polímetro.
  - Aviso a 10,5 V; desarma a `vbmin` 9,9 V.
  - Motivo: una LiPo murió a 6,6 V y se hinchó porque el firmware no vigilaba la batería. Antes de eso causaba brownouts y medidas de odometría erróneas.
- **Zumbador de 5 V:** lo conmuta un NPN PN2222A (base por resistencia desde GPIO22).
  - **Nunca uses GPIO14:** con carga, el C6 Super Mini no arranca (ni WiFi ni BLE). Comprobado dos veces.
  - GPIO13 tampoco se usó. Se eligió el 22.
- **Emisora:** Taranis X9D Plus (OpenTX 2.2.2), módulo iRangeX IRX4 con protocolo FS 2A (PWM,IBUS) y receptor FS-A8S. CH2 está invertido en la emisora. Para el bind, separa la emisora ≥0,5 m.
- **Chasis impreso:** 156×52×47 mm (diseño en `3d/`). El peso está muy centrado: se levanta solo desde ±115–125° en ~330 ms.

---

## 3. Arquitectura del firmware

| Archivo | Qué hace |
|---|---|
| `RobotEquilibrista.ino` | Control, parámetros, perfiles, odometría, movimientos automáticos, rutas, batería, comandos serie |
| `Red.ino` | WiFi, servidor web (/estado, /cmd, /log, /ruta), OTA |
| `Radio.ino` | i-BUS, canales, `accionCanal7()`, failsafe |
| `Zumbador.ino` | Patrones de sonido no bloqueantes; los eventos se detectan por cambio de estado |
| `Grabacion.ino` | Grabar el recorrido conducido a mano y convertirlo en ruta repetible |
| `pagina.h` | Página web: mapa, rutas, batería, ayuda de los parámetros |

- **Control:** tarea de FreeRTOS de prioridad 20 (por encima de lwIP, que tiene 18) con periodo de 5 ms; ≤7 ms con la web abierta.
  - `loop()` atiende serie, BLE, emisora, red y TMC. Solo `loop()` toca el UART de los TMC, y `out()` lleva mutex.
- **Pasos:** interrupción a 40 kHz con acumulador de 31 bits y dedge en el TMC.
- **Lazo en cascada:** PI de velocidad → ángulo objetivo → PD de ángulo.
  - Las ganancias se mezclan entre los perfiles reposo / normal / sport (`mezclaPerfil`): ~50 ms al pasar a marcha y ~0,7 s al volver a reposo.
  - Solo el mando activa la marcha (`marchaConMando`).
- **Estados:** CAIDO, EQUILIBRIO, PRUEBA, LEVANTANDO. Arranca desarmado.
- **Parámetros comunes, en orden:** trim, vmax, ma, invi, invd, lacel, lt, lmax, ta, rueda, kyaw, kbat, vbmin, zumb, avel, aacel, agiro, gcomp, via.
- **Perfil, en orden:** kp, kd, sp, si, angmax, vmarcha, vgiro, rampa, frenada, fd.
- **Mando:**
  - Emisora:
    - CH1 giro; CH2 marcha; CH5 armar (por flanco); CH6 normal o sport;
    - CH7 por flanco: equilibrando, hace autotrim y save; caído y armado, se levanta.
  - App Bluefruit: el botón 4 hace lo mismo que CH7 (llama a `accionCanal7()`).

---

## 4. Decisiones y lecciones (por qué el código es así)

### Ruido de "ralentí" parado → `fd`
- **Síntoma:** parado hacía un ruidito, como un coche al ralentí.
- **Diagnósticos descartados:** primero se culpó al lazo de velocidad y después a que deambulaba. Los dos eran falsos.
- **Causa real (medida):** vibración de ~10 Hz realimentada por kd; giro de ±6 °/s con un ángulo de solo ±0,08°.
- **Solución:** `fd`, un paso bajo del giroscopio solo para el término D (Hz; 0 = sin filtro). Vale 20 en reposo y 0 en normal y sport.
- **Lección:** medir con datos de `/estado` antes de proponer PIDs.

### El robot "caminaba" con empujones, rampas o peso
- Antes bastaba `velFiltrada > 300` para pasar al perfil de marcha, y un empujón lo dejaba caminando. Ahora solo el mando activa la marcha (`marchaConMando`).
- **Trim automático `ta` (15 s):** en reposo pasa la inclinación del integral a `trimAuto`, para que vuelva a su sitio con peso o en rampa. Se resetea al caer.
  - Con `ta` = 4 oscilaba ±30 cm cada 15–20 s.
  - No aprende con |velFiltrada| > 1000, para que no acumule windup al levantarlo.
- **Traspaso del integral de velocidad a `trimAuto` al acabar una marcha:** solo cuando ya está quieto, y con anti-windup `INT_ERROR_MAX` 1500.
  - Sin eso, con avel 10000 el integral acumulaba ~7° y el robot avanzaba ~30 cm después de parar.

### Calibración del giroscopio
- **Fallo:** una calibración hecha con el robot moviéndose dejó +45 °/s de error. El ángulo quedó ~10° desviado, el robot avanzaba solo y el autotrim aprendió un trim de 23–25°. Parecía un "autotrim roto".
- **Ahora:**
  - Al encender, la calibración se repite si hay movimiento (sd > 1,5 °/s).
  - Caído y quieto, recalibra el offset en ventanas de 2 s (`recalibrarGiroCaido`).
- **Síntoma a reconocer:** un `giro` fijo distinto de 0 con el robot quieto.

### Failsafe
- Si se pierde la emisora o el BLE estando armado, `desarmarAlCaer` actúa así:
  - caído: se desarma al momento;
  - equilibrando: se para y se desarma al caer.
- El BLE no cuenta mientras la emisora esté activa (`rcActivo`).
- **Motivo:** apagando la emisora, el robot caído seguía armado y al levantarlo arrancaron los motores.

### Odometría (fase 1 de "localización en casa")
- **Cálculo:** pasos de rueda para la distancia; giroscopio vertical para el rumbo, con ZUPT.
- **Corrección de la deriva del giroscopio:**
  - parado: ZUPT;
  - en marcha: el bias se aprende contra la diferencia de ruedas, usando `via` (distancia entre ruedas, aprendida en `gira` ≈ 190 mm).
- **Calibración vigente:** rueda 90, **kyaw 1.026**, **gcomp 0**.
  - El error de los giros era de **escala**, no de compensación. Con gcomp 4.5 los giros de 90° se pasaban, y el mapa lo confirmó.
  - kyaw 1.026 sale de una ruta de 12 m que debía acabar a 20 cm de la salida y acababa justo en la salida.
- **`avanza <m>`:** sigue la línea con una mira de 0,3 m (`AVZ_MIRA`) y corrige rumbo y desvío lateral. Precisión ~1 cm en 2 m.
- **`gira <grados>`:** mantiene el punto en x,y (`GIRA_KPOS`). 5 vueltas con 1,2 cm de desvío; agiro óptimo 2000–2500.
- **`ruta a2 g90 p2 …`:** hasta 40 pasos. Usa una pose ideal (`rutaWX/WY/WH`) para no acumular errores entre tramos. Una ruta de 12 m acaba a ~6 cm y el robot se queda quieto.
- **Velocidades de movimiento automático recomendadas:** `avel`/`aacel` 4000.
- **Grabar y repetir:** `grabar` → conducir a mano → `grabar fin` → `repetir`.
  - El recorrido se simplifica con Douglas–Peucker (3 cm) conservando los cambios de sentido, y se guarda en prefs "rutaG".
- **Fallo de medida a recordar:** las pruebas de 2 m daban 1,3 m o 2,15 m mientras la LiPo se moría. Con la batería buena, clavado.

### Varios
- Los "Host inaccesible" del ping los contestaba el propio PC, no el robot.
- Las pérdidas de conexión coincidían con la batería baja o con brownouts.

---

## 5. Ajuste vigente (guardado en la placa y como valores por defecto)

- **Comunes:**
  - trim ~2.1 (cambia con el montaje; usa autotrim), vmax 15000, ma 1100, invi 1, invd 0;
  - lacel 20000, lt 800, lmax 150, ta 15;
  - rueda 90, kyaw 1.026, kbat ≈1.015, vbmin 9.9, zumb 1;
  - avel 1200 por defecto (recomendado 4000), aacel 1500 (recomendado 4000), agiro 500 (el usuario usa 2000–2500);
  - gcomp 0, via ≈175–190 (se aprende).
- **Perfiles (los tres parten del mismo ajuste):** kp 3000, kd 260, si 0.0005, angmax 20, vmarcha 9000, vgiro 2000, rampa 12000, frenada 26000.
  - sp: reposo 0.003; normal y sport 0.012.
  - fd: reposo 20; normal y sport 0.
- Lee siempre el estado real con `/estado` antes de proponer cambios: el usuario ajusta en vivo.

---

## 6. Pendiente

- **Fase 2 de localización** (el usuario la dejó "para otro día"):
  - Montaje: su Xiaomi 12X viejo (176 g) como cámara, con la app IP Webcam, en un soporte impreso centrado arriba (después, autotrim).
  - En el PC: Python + OpenCV + marcadores ArUco.
  - Por preparar: PDF de marcadores, calibración con tablero y un script de prueba de distancia y ángulo.
  - Alternativa: XIAO ESP32-S3 Sense.
- **Mejora de rumbo:** BNO085 en el mismo I2C (6/7), sin magnetómetro.
- **Fase 3 (idea):** LiDAR LD06 + Raspberry Pi 5 + ROS 2.
- Comprobar físicamente que kyaw 1.026 deja la ruta larga a ~20 cm de la salida.
- Diferenciar los perfiles normal (suave) y sport.
- El usuario aún no ha pasado `vtest` (tope real del motor). Para más velocidad punta haría falta VM a 4S/6S.
- Sin confirmar que la ▲ de la app Bluefruit va hacia delante.
- El 2026-10-16 se colgó una vez sin causa conocida. Vigila "Último reinicio" en `/estado`.
