# Robot equilibrista · cheny3d

Robot de dos ruedas que se mantiene de pie solo y **se levanta solo cuando se cae**. Diseñado en Fusion, impreso en 3D y programado con ayuda de Claude (IA).

<p align="center"><img src="docs/img/robot.jpg" width="420" alt="Robot equilibrista"></p>

📹 Míralo en acción en Instagram: [@cheny3d](https://www.instagram.com/cheny3d/)

## Qué hace

- **Equilibrio a 200 Hz**: un MPU6050 mide la inclinación y el ESP32-C6 mueve dos NEMA 17 (TMC2209 por UART) hacia donde cae.
- **Se levanta solo**: el cuerpo está diseñado para que, al caer, quede apoyado en un ángulo desde el que un impulso de las ruedas lo vuelve a poner de pie.
- **Tres formas de manejarlo**: app *Bluefruit Connect* (Bluetooth LE), emisora RC con receptor i-BUS o S.BUS (detección automática) y página web por WiFi.
- **Página web** en `http://equilibrista.local`: telemetría en vivo, mapa del recorrido, todos los parámetros y consola.
- **Odometría**: `avanza`, `gira`, rutas programadas y **grabar un recorrido conducido a mano y repetirlo**.
- **Actualización por WiFi (OTA)**, protección de la batería LiPo y avisos con zumbador.
- Sin librerías externas: solo el core de ESP32 para Arduino.

## Material

| Pieza | Notas |
|---|---|
| ESP32-C6 (Super Mini) | Placa de control |
| GY-521 (MPU6050) | Giroscopio y acelerómetro |
| 2 × NEMA 17 | Uno por rueda |
| 2 × TMC2209 | Configurados por UART, con disipador |
| LiPo 3S (12 V) | Alimentación de los motores |
| Convertidor buck a 5 V (MP1584, mini-360…) | Alimentación del ESP32, con 470–1000 µF a la entrada |
| 2 × condensador de 100 µF | Uno junto a cada driver |
| Resistencias 1 kΩ, 100 kΩ y 20 kΩ | UART de los drivers y divisor de la batería |
| Zumbador de 5 V + transistor NPN + 1 kΩ | Opcional |
| Receptor FlySky FS-A8S (i-BUS) o S.BUS | Opcional, para la emisora |
| Piezas impresas en 3D | Ver [`3d/`](3d/) |

<p align="center">
<img src="docs/img/placa_delantera.jpg" width="260" alt="Placa"> <img src="docs/img/chasis_motores.jpg" width="260" alt="Chasis con los motores"> <img src="docs/img/diseno_3d.png" width="260" alt="Diseño 3D">
</p>

## Contenido del repositorio

```
RobotEquilibrista/       firmware (abre RobotEquilibrista.ino con el IDE de Arduino)
  RobotEquilibrista.ino  control de equilibrio, motores, sensor, comandos
  Radio.ino              emisora RC (i-BUS / S.BUS)
  Red.ino                WiFi, página web y OTA
  Grabacion.ino          grabar y repetir recorridos
  Zumbador.ino           avisos sonoros
  pagina.h               página web (autocontenida)
3d/                      diseño del cuerpo (STEP)
docs/img/                fotos
```

> La contraseña del WiFi **no** está en el código: se configura con los comandos `ssid` y `clave` y se guarda en la placa.

---

## Compilar y cargar

Compilar con placa *ESP32C6 Dev Module*, *USB CDC On Boot: Enabled* y *Partition Scheme: Minimal SPIFFS (1.9MB APP with OTA)*:
```
arduino-cli compile --fqbn esp32:esp32:esp32c6:CDCOnBoot=cdc,PartitionScheme=min_spiffs
```
- El firmware ocupa unos 1,6 MB y no cabe en la partición por defecto, de 1,2 MB.
- La primera carga con esta partición tiene que ser por USB.
- No necesita librerías externas.

## Cableado

| ESP32-C6 | Conecta a |
|---|---|
| GPIO0 / GPIO1 | STEP / DIR del driver izquierdo |
| GPIO2 / GPIO3 | STEP / DIR del driver derecho |
| GPIO4 | EN de los dos drivers |
| GPIO6 / GPIO7 | SDA / SCL del GY-521 |
| GPIO18 (TX) | 1 kΩ → PDN_UART de los dos drivers |
| GPIO19 (RX) | PDN_UART de los dos drivers (directo) |
| GPIO5 | Divisor de la batería (ver abajo) |
| GPIO22 | Zumbador, a través de un transistor (ver abajo) |
| 3V3 | VIO de los drivers y VCC del GY-521 |
| GND | GND común (ESP32, drivers, GY-521, batería) |

```
GPIO18 ──[1kΩ]──┬── PDN_UART driver izquierdo
GPIO19 ─────────┼── PDN_UART driver derecho
                └─ (los dos PDN_UART unidos)
```

Dirección UART de cada driver (pines MS1/MS2):

| Driver | MS1 | MS2 | Dirección |
|---|---|---|---|
| Izquierdo | GND | GND | 0 |
| Derecho | 3V3 | GND | 1 |

Alimentación:
- **VM** de los drivers: batería de 12 V (LiPo 3S), con un condensador de 100 µF junto a cada driver.
- **ESP32**: desde un regulador de 5 V conectado a la batería. Mejor un convertidor buck (MP1584, mini-360…) que un lineal (7805, AMS1117), con 470–1000 µF a su entrada: con un lineal, las caídas de la batería al acelerar pueden reiniciar el ESP32 ("CAIDA DE TENSION (brownout)" en el último reinicio).

Medida de la batería (divisor de tensión):

```
LiPo + ──[100 kΩ]──┬──[20 kΩ]── GND
                   └── GPIO5
```

- Con 12,6 V llegan unos 2,1 V al GPIO5, dentro del rango del ADC. Sin el divisor, la web indica "batería sin medida" y no hay protección.
- Ajusta la lectura con `kbat` (valor del polímetro ÷ valor de la web × `kbat` actual).
- **Protección:** avisa a `vbmin` + 0,6 V. Si pasa 10 s por debajo de `vbmin` (9,9 V por defecto, 3,3 V por celda), **desarma** el robot (si estaba equilibrando, se cae) y no deja volver a armar hasta que la batería suba 0,5 V. Una LiPo por debajo de 3 V por celda se estropea y puede hincharse.

Sin VM los TMC2209 no responden por UART. Si conectas la batería después del USB, usa el comando `tmc`.

Con la configuración por UART:
- el potenciómetro (Vref) del driver deja de tener efecto: la corriente se fija con `ma`;
- los micropasos los pone el sketch (8, con interpolación a 256).

**No conectes ni desconectes un motor con el driver alimentado.**

Si tu placa no tiene alguno de estos GPIO en los pines, cambia los `#define PIN_...` del principio del sketch. Evita GPIO8, GPIO9 y GPIO15, que son pines de arranque, y GPIO12 y GPIO13, que son el USB.

## Puesta en marcha

1. **Montaje del sensor.** En `#define IMU_DELANTE / IMU_ARRIBA` va qué eje del GY-521 apunta hacia delante y cuál hacia arriba. Ahora está así: +Z hacia arriba (placa horizontal) y −X hacia delante. Si cambias el montaje, el sketch auxiliar MPU_Ejes (se publicará en este repo) detecta los ejes y te da los valores.
2. **Comprobar el sensor.** Sube el sketch, abre el monitor a 115200 y escribe `off` y luego `tel`.
   - Con el robot derecho, `ang` debe marcar cerca de 0.
   - Al inclinarlo hacia delante, `ang` debe subir y `giro` debe ser positivo mientras lo mueves.
   - Si sale al revés, cambia el signo de `IMU_SIGNO_...`.
3. **Comprobar los motores.** Con el robot tumbado o en el aire, escribe `test`: las dos ruedas deben girar hacia delante. Con `testi` o `testd` se prueba solo la rueda izquierda o la derecha. Si alguna gira al revés, usa `invi 1` / `invi 0` o `invd 1` / `invd 0`, y luego `save`.
4. **Calibración del giroscopio.** Al encender, el robot mide el giroscopio parado durante ~1 s: no lo muevas. Si detecta movimiento, repite la medida (hasta 10 veces). Además, cada vez que está caído y quieto, corrige el offset solo; si corrige más de 1 °/s lo indica en la consola. Un giroscopio mal calibrado hace que `giro` marque un valor fijo con el robot quieto, que el ángulo salga desplazado varios grados y que el autotrim aprenda un `trim` erróneo.
5. **Arrancar.** Al encender está desarmado y no mueve los motores. Escribe `on` (o botón 3 del mando) y sujeta el robot derecho: tras medio segundo empieza a equilibrar. Si se inclina más de 45° se para y desactiva los motores.

## Ajuste

Los valores se cambian en caliente con `<parametro> <valor>`, por USB, desde el terminal UART de la app o desde la web, y se guardan con `save`.

### Perfiles de estabilización

Hay tres juegos de parámetros:

| Perfil | Cuándo actúa |
|---|---|
| **reposo** (`r.`) | Parado y sin tocar el mando |
| **normal** (`n.`) | En marcha, con CH6 abajo, botón 1 de la app o comando `normal` |
| **sport** (`s.`) | En marcha, con CH6 arriba, botón 2 o comando `sport` |

- **Cambio entre perfiles:** el paso del de reposo al de marcha es gradual. Al tocar el mando cambia en unos 50 ms; al pararse, vuelve al de reposo en unos 0,7 s. Solo el mando pasa al perfil de marcha: un empujón o soltarlo de la mano no lo cambia.
- **Cómo se escriben:** con el prefijo del perfil, por ejemplo `s.kp 3200`, `r.sp 0.002` o `n.vmarcha 5000`.
- **Copiar un perfil en otro:** `copiar s n` copia sport en normal.

| Parámetro de perfil | Por defecto (r / n / s) | Qué hace |
|---|---|---|
| `kp` | 3000 / 3000 / 3000 | Fuerza con la que corrige la inclinación |
| `kd` | 260 / 260 / 260 | Amortiguación (frena las oscilaciones) |
| `sp` / `si` | 0.003 / 0.012 / 0.012 · 0.0005 | Lazo de velocidad: cuánto se inclina para ir a la velocidad pedida. Un `sp` alto frena en seco pero vibra parado; por eso el reposo tiene el suyo |
| `angmax` | 20 | Inclinación máxima que el lazo de velocidad puede pedir para acelerar o frenar (°, de 1 a 20) |
| `vmarcha` / `vgiro` | 9000 / 2000 | Velocidad de avance y de giro con el mando a fondo. No se usan en reposo |
| `rampa` / `frenada` | 12000 / 26000 | Aceleración al pulsar el mando y deceleración al soltarlo (pasos/s²). No se usan en reposo |
| `fd` | 20 / 0 / 0 | Filtro paso bajo del giroscopio para el término D (Hz; 0 = sin filtro). Quita el zumbido que la vibración de los motores provoca a través de `kd`. Más bajo filtra más pero retrasa la amortiguación: entre 10 y 30 |

### Parámetros comunes

| Parámetro | Por defecto | Qué hace |
|---|---|---|
| `trim` | 1.55 | Ángulo de equilibrio real (centro de gravedad) |
| `vmax` | 15000 | Velocidad máxima de las ruedas (pasos/s; 1600 = 1 vuelta/s; tope 20000). La marcha con el mando se limita sola al 75 % de `vmax`, porque el resto queda para equilibrar. Por encima del 85 %, el robot se inclina atrás para frenar |
| `lacel` / `lt` / `lmax` | 20000 / 800 / 150 | Levantarse solo: aceleración del impulso de las ruedas hacia el lado de la caída, tiempo máximo en ms, y ángulo máximo desde el que lo intenta. Pasa a equilibrar por debajo de 15° |
| `ta` | 15 | Trim automático en reposo (s; 0 = apagado). **No bajar de ~10:** con 4 entra en oscilación (vaivén de ~30 cm cada 15–20 s estando quieto). Si le pones peso o lo dejas en una rampa, se desplaza un poco para inclinarse y compensar, y luego vuelve despacio a su sitio manteniendo esa inclinación. Es el tiempo aproximado de esa vuelta: más bajo vuelve antes, pero si es demasiado bajo se balancea. Lo aprendido (`ta` en /estado) se olvida al caer; `autotrim` lo pasa al `trim` |
| `ma` | 1100 | Corriente de los motores en mA RMS |
| `avel` / `aacel` / `agiro` | 1200 / 1500 / 500 | `avanza` y `gira`: velocidad (pasos/s; 1600 ≈ 0,28 m/s), frenada al acercarse al destino (pasos/s²) y velocidad de giro. `avel` se limita sola al 75 % de `vmax`. Con más velocidad o frenada, más vaivén al llegar |
| `via` | 175 | Odometría: distancia efectiva entre ruedas (mm). Se aprende sola en cada `gira` de más de media vuelta (la consola lo indica; `save` para guardarla). Sirve para que, al ir recto corrigiendo la línea, las ruedas corrijan la deriva del giroscopio |
| `gcomp` | 0 | `gira`: grados que se añaden a cada giro, en su sentido. Para cuando se queda corto (o se pasa, con valor negativo) siempre lo mismo, sea 1 vuelta o 10. Si el error crece con el número de vueltas, es `kyaw` |
| `zumb` | 1 | Zumbador: 0 = silencio, 1 = activo, 2 = pasivo. Ver [Zumbador](#zumbador) |
| `kbat` / `vbmin` | 1 / 9.9 | Batería: corrección de la lectura y tensión a la que desarma (V). Para una 4S, `vbmin` 13.2 |
| `rueda` / `kyaw` | 90 / 1.026 | Odometría: diámetro de la rueda en mm y corrección de escala del giro. Ver [Odometría y mapa](#odometría-y-mapa) |
| `invi` / `invd` | 1 / 0 | Invertir el motor izquierdo / derecho |

Orden recomendado:
1. **Empieza por el perfil reposo** (`r.`): es el que actúa parado. Pon `r.sp 0` y `r.si 0`, y sube `r.kp` hasta que aguante derecho unos segundos aunque se vaya desplazando.
2. Si oscila lento y amplio, sube `r.kd` o `r.kp`. Si hace un zumbido continuo parado (ruido de ralentí), baja `r.fd` (20 → 15 → 10) antes que `r.kd`.
3. Ajusta el `trim` con **`autotrim`**, o con el botón *Autotrim* de la web:
   - Hazlo con el robot equilibrando, quieto y sin tocar el mando, y luego `save`.
   - Corrige el trim al punto de equilibrio real sin dar tirones.
   - Repítelo si mueves la batería o los cables.
   - Si en reposo la web marca un **Objetivo** lejos de 0, el trim está mal. El robot avanzará despacio hacia ese lado, porque el objetivo está limitado a ±8°.
4. Sube `r.sp` y luego `r.si` poco a poco hasta que se quede quieto en el sitio.
5. **Perfiles de marcha:** copia el reposo con `copiar r n` y `copiar r s`, y ajusta en cada uno:
   - `sp` más alto, para que acelere y frene con decisión;
   - `vmarcha`, `rampa` y `frenada` a tu gusto.

   Normal suave y sport agresivo.
6. **Si pierde pasos** (ruido seco y se cae): sube `ma` sin pasar del valor nominal del motor, o baja `vmax`.
7. **Tope real del motor: `vtest`.**
   - Con el robot tumbado y las **ruedas en el aire**, sube la velocidad en escalones de 1000 pasos/s, de 1,5 s cada uno. `vtest 12000` para en 12 000, y `x` corta la prueba.
   - La consola indica cada escalón. El último en el que el motor gira limpio es el tope **sin carga**.
   - Para `vmax`, usa como mucho un **70–80 %** de ese valor, porque equilibrando el motor necesita fuerza de sobra.

## Zumbador

Avisos sonoros con un zumbador de 5 V en el GPIO22. **No uses el GPIO14:** en esta placa, con algo conectado, el ESP32 no arranca. Un GPIO no da corriente suficiente, así que va con un transistor NPN (2N2222, BC547, S8050…):

```
GPIO22 ──[1 kΩ]── base (B)
5V ── (+) zumbador (−) ── colector (C)
GND ── emisor (E)
```

Con un zumbador **pasivo** o magnético, añade un diodo 1N4148 en paralelo con el zumbador, con el cátodo (la raya) hacia el 5V.

**Activo o pasivo:** el activo suena solo con aplicarle 5 V (suele llevar una pegatina y el fondo cerrado con resina). El pasivo solo hace "clic" con tensión continua y necesita una frecuencia (fondo abierto, se ve la placa). Pon `zumb 1` para un activo, `zumb 2` para un pasivo o `zumb 0` para silenciarlo; el botón *Probar zumbador* de la web (o `pita`) lo comprueba.

| Sonido | Cuándo |
|---|---|
| Dos pitidos cortos, subiendo | Arranque |
| Un pitido largo | Armado |
| Dos pitidos cortos, bajando | Desarmado |
| Un pitido muy corto | Empieza a equilibrar |
| Un pitido grave | Se cae estando armado |
| Cuatro pitidos rápidos | Se pierde el mando (emisora o Bluetooth) mientras equilibra |
| Tres pitidos, cada 30 s | Batería baja (`vbmin` + 0,6 V) |
| Dos pitidos largos y graves, cada 30 s | Batería agotada: se ha desarmado |

Con un zumbador activo todos suenan con el mismo tono; se distinguen por el ritmo.

## Odometría y mapa

El robot calcula su posición en el suelo desde el punto en que se puso a cero:
- **Distancia:** los pasos de cada rueda. Los motores paso a paso no pierden pasos salvo que las ruedas patinen, así que la distancia es muy exacta.
- **Rumbo:** el giroscopio vertical del MPU6050. Cuando las dos ruedas van a la misma velocidad el robot no puede girar, así que en esos momentos no lo integra y aprende su deriva. Así el rumbo apenas se desvía estando parado o yendo recto.

En la web, la tarjeta **Mapa** muestra x, y, rumbo y metros recorridos, y dibuja el recorrido con una cuadrícula de 0,5 m:
- arriba es hacia donde miraba al ponerlo a cero; la flecha es el robot;
- el robot guarda los últimos 1000 puntos (uno cada 5 cm, unos 50 m de recorrido), así que el mapa se ve aunque abras la página después.

| Comando | Qué hace |
|---|---|
| `odo` | Muestra la posición, el rumbo y los metros recorridos |
| `odo 0` | Pone a cero la posición y el rumbo (también el botón *Poner a cero aquí*) |
| `avanza <m>` | Avanza esa distancia (negativa = atrás) a la velocidad `avel` y frena él solo al llegar (con `aacel`). Lo controla el propio robot con la odometría, sin depender de la WiFi. Al llegar dice `llegado` y, 1,5 s después ya asentado, la distancia final: esa es la que hay que comparar con el metro |
| `gira <grados>` | Gira en el sitio esos grados (positivo = izquierda), a la velocidad `agiro`. Mientras gira, corrige con la odometría para quedarse en el punto de partida. Igual que `avanza`, da el valor final ya asentado |

Tocar el mando o mandar `x` cancela `avanza` y `gira`.

`avanza` va en línea recta: si se desvía (una rueda patina más, el suelo no es uniforme), corrige el rumbo y vuelve a la línea con un ligero giro. En una `ruta`, cada paso parte de donde el robot *debería* estar según la ruta (posición y rumbo ideales), no de donde quedó el paso anterior: si un giro se pasa 2°, el siguiente gira 2° menos, y si un tramo se queda corto, el siguiente lo recupera. Al terminar, la consola muestra la posición final y la que debía tener.

**Grabar un recorrido y repetirlo:**
1. Coloca el robot en el punto de salida y marca hacia dónde mira.
2. `grabar` (o *Grabar recorrido* en la web) y condúcelo con la emisora o el móvil.
3. `grabar fin` (el mismo botón, que ahora dice *Terminar grabación*). El robot simplifica el recorrido en tramos rectos (curvas incluidas, con una tolerancia de ~3 cm), lo convierte en pasos de ruta, lo guarda en la placa y lo muestra en la consola (`ruta a1.20 g-35 ...`), por si quieres copiarlo y editarlo.
4. Vuelve a ponerlo en el punto de salida, mirando igual, y `repetir` (*Repetir grabado*).

Los tramos conducidos marcha atrás se repiten marcha atrás, y al final gira para mirar como cuando terminaste de grabar. Las curvas se repiten como tramos rectos con giros en el sitio, y el robot para en cada vértice. Si el recorrido es largo y salen más de 40 pasos, simplifica más (la consola indica la tolerancia usada). Graba hasta 300 puntos (uno cada 5 cm o 10° de giro).

**Rutas programadas:** `ruta` seguido de los pasos, que el robot ejecuta uno tras otro (con 0,5 s entre pasos para asentarse), sin depender de la WiFi. También hay un campo *Ruta* en la tarjeta Mapa de la web.

| Paso | Qué hace | Ejemplo |
|---|---|---|
| `a<metros>` | Avanza (negativo = atrás) | `a2`, `a-0.5` |
| `g<grados>` | Gira en el sitio (positivo = izquierda) | `g90`, `g-45` |
| `p<segundos>` | Pausa quieto | `p2` |

Ejemplo, un cuadrado de 1 m: `ruta a1 g90 a1 g90 a1 g90 a1 g90`. Hasta 40 pasos; pueden ir separados por espacios o comas, y con o sin espacio entre la letra y el número (`a 0.5`). `ruta` sin nada dice por qué paso va; `x` o tocar el mando la cancelan, y también se cancela si se cae. Al terminar indica la posición final.

También está en `/estado` (`x`, `y` en metros, `rumbo` en grados, positivo a la izquierda, y `dist`), y el recorrido en `/ruta?d=<desde>` (puntos en cm).

**Calibración** (una vez):
1. **`rueda`:** con el robot equilibrando junto a un metro, manda `avanza 2`. Cuando diga `parado a X m`, mide la distancia real que ha recorrido. Luego: `rueda` nuevo = `rueda` × distancia real ÷ X.
2. **`kyaw`:** marca hacia dónde mira y manda `gira 1800` (5 vueltas a la izquierda). Si al acabar no mira exactamente igual, estima cuántos grados le faltan para completar las 5 vueltas (negativo si se ha pasado): `kyaw` nuevo = `kyaw` × (1800 − faltan) ÷ 1800.

**Límites:**
- El error se acumula con el recorrido: cuenta con unos centímetros por cada metro, y más si patina o choca.
- Cuando está caído no sigue el rumbo (tumbado, el giroscopio no mide el giro vertical). Si lo giras estando caído, el rumbo se pierde: ponlo a cero de nuevo.
- Para corregir la posición en una casa grande hará falta una referencia externa (marcadores ArUco con cámara o LiDAR).

## Mando (Bluefruit Connect)

Conéctate a **Equilibrista** → *Controller* → *Control Pad*:

| Botón | Acción |
|---|---|
| ▲ ▼ | Adelante / atrás mientras se mantienen pulsadas |
| ◀ ▶ | Girar |
| 1 / 2 | Perfil normal / sport |
| 3 | Armar / desarmar los motores |
| 4 | Como el CH7 de la emisora: caído y armado, se levanta; equilibrando y quieto, autotrim + `save` |

En *UART* puedes escribir los mismos comandos que por USB:
- `?` muestra el estado y los parámetros;
- `w a s d x` mueven el robot o lo paran;
- `help` lista todos los comandos.

Si se pierde la conexión, el robot se para en el sitio sin dejar de mantener el equilibrio y se desarma en cuanto se cae (si ya está caído, al momento). Para volver a armarlo, pulsa el botón 3. Con la emisora encendida, desconectar el Bluetooth no hace nada: manda la emisora.

## Emisora RC (Taranis + iRangeX IRX4 + FS-A8S)

El receptor FlySky FS-A8S va conectado así:

| FS-A8S | Conecta a |
|---|---|
| Señal | GPIO20 |
| 5V | 5V |
| GND | GND |

El firmware detecta solo si llega **i-BUS** o **S.BUS**.

| Canal | Mando | Función |
|---|---|---|
| CH1 | Stick derecho, izquierda/derecha | Girar (proporcional, hasta `vgiro`). Con el robot caído y armado, lo gira sobre sí mismo para apartarlo de una pared antes de levantarlo |
| CH2 | Stick derecho, adelante/atrás | Avanzar/retroceder (proporcional, hasta `vmarcha`) |
| CH5 | Interruptor (por ejemplo SF) | Arriba = armar, abajo = desarmar. Solo actúa al moverlo |
| CH6 | Interruptor (por ejemplo SB) | Abajo = perfil normal, resto = sport |
| CH7 | Interruptor de muelle (por ejemplo SH) | Al pasar a arriba, depende del estado:<br>• **equilibrando** y con los sticks centrados: `autotrim` + `save`<br>• **caído y armado**: intenta levantarse (`levantar`) |

Para cambiar los canales, edita los `#define RC_CH_...` al principio de `Radio.ino`.

**Cómo convive con el resto:**
- Con la emisora encendida, sus sticks mandan sobre la app del móvil.
- Si se pierden las tramas durante 0,5 s (por ejemplo, al apagar la emisora):
  - **caído:** se desarma, así que no arranca solo al levantarlo;
  - **equilibrando:** se para en el sitio sin dejar de equilibrar, y se desarma en cuanto se cae;
  - si vuelve la señal con CH5 en desarmar, se desarma. Para volver a armar, pasa CH5 a abajo y otra vez a arriba, o usa la web.
- **Configura también el failsafe en la Taranis** con los sticks centrados, porque algunos receptores siguen enviando tramas al perder la señal.

**Para comprobarlo:** `?` y la web muestran el protocolo y los valores de CH1 a CH6.

## WiFi: página web y actualización por OTA

**Conectarlo a tu red.** Usa el monitor USB o el terminal UART de la app y escribe:
```
ssid NombreDeTuRed
clave TuContraseña
```
- Se guarda en la placa y se reconecta sola en cada arranque.
- `wifi` muestra el estado y la IP.
- Si la red no tiene contraseña, escribe `clave` sola.

**Página web.** Abre `http://equilibrista.local` (o la IP) desde el PC o el móvil. Tiene:
- telemetría en vivo con gráfica del ángulo;
- todos los parámetros editables (se aplican al salir del campo; *Guardar en la placa* los hace permanentes);
- botones para armar y desarmar, y para probar los motores;
- una consola con los mismos comandos que por USB.

El control de equilibrio corre en su propia tarea de alta prioridad, así que la web no lo retrasa. Medido con la página abierta, pasan como mucho unos 7 ms entre ciclos, cuando lo ideal son 5 ms. Arriba, la página muestra:
- **lazo**: el retraso máximo del control en los últimos 2 s;
- **motivo del último reinicio**: si pone FALLO o PERRO GUARDIAN, el programa se colgó.

**Actualizar por WiFi.** En VS Code ejecuta la tarea **Arduino: compilar y subir por WiFi (OTA)**:
- placa: `esp32:esp32:esp32c6:CDCOnBoot=cdc,PartitionScheme=min_spiffs`;
- dirección: `equilibrista.local` o la IP;
- clave: vacía, salvo que hayas puesto una.

La tarea compila y sube el firmware con `espota`, la herramienta del core del ESP32. Usa un script de PowerShell propio (`ota.ps1`, se publicará en este repo), porque `arduino-cli upload -l network` no encuentra la placa en la red de este PC. Tarda unos 45 s.

La primera vez, Windows puede pedir permiso en el cortafuegos para `espota.exe`. Hay que permitirlo, o la subida falla con "No response from the ESP".

Notas sobre la actualización:
- Al empezar, el robot apaga los motores y se desarma.
- Para protegerla con clave, escribe `otaclave <clave>` y reinicia la placa.
