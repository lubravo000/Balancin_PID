# Robot balancín seguidor de línea (ESP32) — contexto del proyecto

Laboratorio N°2 de Fundamentos de Robótica (USACH, 2.º semestre 2026). Robot de dos ruedas que se
equilibra solo (péndulo invertido sobre ruedas) con control PID, y que después debe seguir una
línea negra y manejarse desde una app Android por Bluetooth.

Habla siempre en **español**, en lenguaje simple y paso a paso: quien trabaja aquí está aprendiendo
electrónica y control. Antes de pedir que se energice el robot, explica qué se va a probar y qué
debería verse.

## Estado actual (20-12-2026)

- **Equilibrio + PI de velocidad funcionando**: récord 219,6 s (ensayo G) y cuatro ensayos de más
  de 60 s sin tocar el robot (H2, H3, H6 e I): **meta de 60 s cumplida**.
- **Problema abierto**: con el firmware REV 2026-12-20 y el robot solo por USB, aparece
  `FALLO lectura IMU` a los ~7 s de encender. Hipótesis y plan en `docs/Bitacora_seguidor_linea.md`
  (primero: desconectar VCC e IR del sensor de línea y repetir STATUS).
- Firmware actual: `src/balancin/main.cpp` (antes `Balancin_32mm_Final.ino`). Incluye `BUSCAR 1/0`
  (ubicar el punto de equilibrio antes de CAL) y `AUTOTRIM 1/0` (aprende el TRIM mientras equilibra).
- **Firmware REV 2026-12-20** (cargado; el seguimiento de línea aún no se prueba): seguimiento de línea integrado y
  ganancias afinadas como valores de arranque (PID 16,5/450/0,03, VPI 9/3,14, MAXANG 2, DEAD 18 27;
  CPR y ESIGN se siguen enviando a mano). Comandos nuevos: `LINEA 1/0`, `LMON 1/0` (monitor),
  `LCAL` (recalibrar 3 s, sin armar), `LPD kp kd max` (por defecto 3 4.5 0.5, del informe; la
  posición ya se corrige por ganancia y desfase en el firmware), `LSIGN 1/-1` (sentido de giro,
  sin verificar). Telemetría agrega `Linea_mm`, `LineaVe`, `LineaU`, `LineaOn`.
- **Seguimiento de línea**: curva del sensor medida el 20-12-2026
  con `src/pruebas/curva_sensor_linea/` (datos en `docs/datos/`, gráficos en `docs/figuras/`):
  rango lineal −16 a +20 mm, ganancia 1,38 mm medidos por mm real, desfase −4,1 mm (error cero con
  la línea a +3 mm), satura en ±25–30 mm y pierde la línea más allá de ±30 mm. Contraste bajo:
  blanco ≈ 3500–3600 y negro ≈ 4095 cuentas (los 6 LED IR encienden); muy sensible a la altura.
  Calibración usada: `calBlanco = {3485, 3519, 3577, 3626, 3617, 3573}`, `calNegro = 4095` en los 6.
  El firmware divide por 1,375 y resta el desfase, así que `LPD` usa las unidades del informe (V/m).
- La app Android no existe todavía; se prueba con "Serial Bluetooth Terminal" (Android).
- **Pista**: línea negra sobre superficie mate, con curva en "S" (según el informe). Faltan sus medidas
  (ancho de cinta, radios, largo): anotarlas en `docs/Parametros_y_calibraciones.md`, sección 4.

## Hardware

| Elemento | Detalle |
|---|---|
| Microcontrolador | ESP32 clásico de 30 pines (placa tipo HW-394, ESP32 Dev Module). Bluetooth clásico SPP "Balancin_PID" |
| IMU | MPU-6050 (I2C 0x68, respaldo 0x69). Montaje invertido; rotación sobre X |
| Driver | TB6612FNG. VM = 6 V (buck-boost), VCC lógica = 3,3 V |
| Motores | 2 × N20 6 V 300 RPM con encoder magnético (placa H949). Torque de bloqueo ≈ 0,0403 N·m c/u |
| Encoders | Cuadratura ×4: **1440 cuentas por vuelta de rueda** (medido 1438–1442) |
| Ruedas | **32 mm** de diámetro, 3,06 g y 3,07 g |
| Sensor de línea | HY-S301 (8 sensores IR reflectivos, NO son TCRT5000). Se usan los 6 centrales D2–D7, analógicos. D1 y D8 sin conexión |
| Alimentación | LiPo 2S 7,4 V → interruptor → buck-boost (6,0 V → VM) y step-down MINI-360 (5,0 V → VIN del ESP32). GND común |
| Masa | Robot completo 274 g; cuerpo ≈ 268 g. Altura del centro de masa estimada 6 cm (falta medir) |
| Chasis | Torre impresa en PLA, 4 niveles de 96 × 66 mm, apernada con M3. Batería arriba. Sensor de línea en porta-sensor flotante con patines |

### Pines (fuente de verdad: `Manual_Balancin_32mm`)

| Señal | Izquierdo (A) | Derecho (B) |
|---|---|---|
| PWM | 25 | 14 |
| IN1 | 26 | 13 |
| IN2 | 27 | 4 |
| Encoder A | 16 | 18 |
| Encoder B | 19 | 17 |
| STBY (común) | 23 | 23 |

MPU-6050: SDA 21, SCL 22. Sensor de línea (cuando se integre): D2→36 (VP), D3→39 (VN), D4→34,
D5→35, D6→32, D7→33. Todos los sensores, encoders y la lógica del puente H van a **3,3 V**.

Pines que NO se deben usar: 6–11 (flash), 12 (arranque), 1 y 3 (USB/TX0-RX0). D2 también es de
arranque: evitar cargas que lo fuercen al encender.

### Constantes de signo verificadas

```
MOTOR_L_SIGN = -1; MOTOR_R_SIGN = -1;
ESIGN -1 1   (encoder izquierdo cuenta al revés por el montaje en espejo)
FWD_AXIS = 0; FWD_SIGN = 1; UP_AXIS = 2; UP_SIGN = 1;   (19-12-2026, medido con IMU 1 y TEST)
```

La IMU cambió de montaje respecto de la corrida de 35,8 s (antes FWD_AXIS = 1, UP_SIGN = -1,
invertida): ahora Z apunta hacia arriba y el giro de inclinación es sobre Y. Es un clon
(WHO_AM_I = 0x72) y su |a| en reposo es ≈ 0,9 g, cerca del límite 0,85 g de CAL y del filtro.
Con FWD_SIGN = -1, TEST 60 60 hacía girar las ruedas hacia el lado de ángulo negativo (al revés):
se cambió a +1 para no tocar los signos de motor/encoder ya verificados. Convención: ángulo
positivo = inclinado hacia donde avanzan las ruedas con PWM positivo. **Confirmado con TEST
(19-12-2026)**: las ruedas avanzan hacia el lado de ángulo positivo, que es el "adelante" físico.
Cualquier TRIM anotado antes del remontaje de la IMU ya no sirve: aprender uno nuevo.

Si se cambia un cable o un motor, rehacer el diagnóstico (TEST / ENC) antes de tocar ganancias.

## Arquitectura de control

- **Lazo interno, PID angular** (200 Hz, Ts = 5 ms): `e = θ − θ_ref` (rad);
  `u = Kp·e + Ki·∫e dt + Kd·ω_filtrada`. Derivada sobre la medición (giroscopio) con filtro N = 100 s⁻¹.
  Salida en voltios, saturada a ±6 V, anti-windup por sujeción, compensación de zona muerta (PWM mínimo 30).
- **Lazo externo, PI de velocidad** (cada 20 ms): `e_v = v_ref − v` → corrección de referencia en
  grados, limitada por MAXANG (0,6°). Velocidad desde encoders, filtrada con τ = 60 ms.
- **Estimación del ángulo**: filtro complementario α = 0,98 (acelerómetro + giroscopio), con CAL que
  mide offset y sesgo del giroscopio con el robot quieto en su equilibrio.
- **Seguridad**: caída > 30° desarma; ARM solo si está a menos de 6° de TRIM y quieto; si se armó por
  Bluetooth, la desconexión desarma; STOP manual; fallo de periodo de control o de IMU → fallo fatal.
- **Pendiente (línea)**: PD de seguimiento de línea (sugerido en el informe Kp = 3 V/m, Kd = 4,5 V·s/m,
  salida ±0,5 V, filtro N = 30) que se suma/resta a cada motor: `u_izq = u + u_d`, `u_der = u − u_d`.
  Error de línea por promedio ponderado de los 6 sensores normalizados (separación 12 mm entre
  sensores). Sobre blanco la lectura es baja y sobre negro alta. El pin IR del HY-S301 va a **+3,3 V**
  (con IR a GND la salida queda fija). Pérdida de línea > 300 ms ⇒ detener avance sin desarmar.

## Ganancias finales (valores de arranque del firmware REV 2026-12-20)

Mejor resultado al 20-12-2026 (ensayo G, VPI 11,5): **219,6 s**, RMS 0,12–0,30° en reposo, 12 empujones
de hasta 15,5° recuperados. Con VPI 11,5 aparecieron rachas espontáneas (H2, H3), por eso quedó VPI 9
(ensayo I: 75 s, sin registro). Historia y razonamiento en `docs/Bitacora_sintonizacion_PID.md`; todos
los valores y calibraciones juntos en `docs/Parametros_y_calibraciones.md`.

| Lazo | Kp | Ki | Kd | Otros |
|---|---|---|---|---|
| Angular (PID) | 16,5 | 450 | 0,03 (útil 0,03–0,05; ≥ 0,1 falla) | salida ±6 V |
| Velocidad (PI) | 9 (6 deriva, 11,5 provoca rachas) | 3,14 | — | MAXANG 2° (0,6° no compensa el error de CAL) |
| Zona muerta | — | — | — | DEAD 18 27 (medida con TEST, ruedas al aire) |
| Línea (PD) | 3 V/m | — | 4,5 V·s/m | ±0,5 V, LSIGN 1; del informe, **sin ajustar** |

Ki = 300 empeoró (bamboleo lento): no bajar Ki sin revisar el lazo de velocidad.

Ajustes por comando quedan en RAM. Cambiar **una ganancia por ensayo** y registrar telemetría.

## Puesta en marcha (comandos por Monitor Serie 115200 LF o Bluetooth)

Con el firmware REV 2026-12-20 las ganancias ya vienen cargadas; CPR y ESIGN se envían a mano.

```
STOP
TELEM 0
BUSCAR 1        (ubicar el punto de equilibrio, quieto=SI)
CAL             (robot quieto en su equilibrio)
BUSCAR 0
ESIGN -1 1
CPR 1440 1440
VEL 0
AUTOTRIM 1
STATUS          (Kd=0.030 VPI=9.00,3.14 MAXANG=2.00 DEAD=18,27; armar con el ángulo entre -1 y +1)
TELEM 1
ARM
```

Seguimiento de línea, ya equilibrando: `LINEA 1` y luego `VEL 0.05`. Monitor del sensor sin armar: `LMON 1`.

CAL vuelve TRIM a 0: después de cada CAL, enviar `TRIM <valor aprendido>`.

## Cómo trabajar en este proyecto

- Compilar: `pio run -e balancin`. Subir: `pio run -e balancin -t upload`.
  Si `pio` no está en el PATH, usar `%USERPROFILE%\.platformio\penv\Scripts\pio.exe`.
- El monitor serie es interactivo: pídele a la persona que lo abra (`pio device monitor -e balancin`
  o el botón de PlatformIO). Los registros quedan en `logs/` (filtro `log2file`): léelos para
  analizar telemetría (ángulo, referencia, P/I/D, voltaje, velocidades).
- Datos de telemetría: una línea cada 40 ms con campos `nombre:valor` separados por tabulación.
- No bajar protecciones (FALL_LIMIT, ARM_LIMIT, watchdog) para "hacer que funcione".
- Seguridad eléctrica: **nunca USB y batería alimentando el ESP32 a la vez**. Para ver el monitor con
  motores, desconectar MINI-360 OUT+ de VIN (ESP32 por USB, batería solo al buck-boost), o usar
  Bluetooth. Pruebas de motores primero con las ruedas en el aire.
- Guiarse siempre por la serigrafía de las placas, no por el color de los cables (los colores del
  cable del encoder no siguen el orden esperado: M1 blanco, GND azul, C1 verde, C2 amarillo, VCC negro, M2 rojo).
- Si la placa no aparece como puerto COM: instalar el driver USB del conversor de la placa (CH340 o CP210x).

## Informe

El informe (Laboratorio_N_2.pdf) tiene: Introducción, Objetivos, Marco teórico (modelo del péndulo,
PID y cascada, fusión de sensores, seguimiento de línea, PWM y puente H), Presentación del problema,
Solución (simulación Simulink, diseño mecánico, electrónica y mapa de pines), Conclusiones,
Referencias, Anexo I (código) y Anexo II (modelo dinámico y sintonización). Falta: resultados
experimentales, gráficos de sintonización, Conclusiones y Resumen. Guardar PDFs de referencia en `docs/`.