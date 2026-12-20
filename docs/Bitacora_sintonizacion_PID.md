# Robot balancín: bitácora de cambios y sintonización del PID

19-12-2026 · Versión editable: Claude Docs (enlace en la conversación de trabajo)

## Resumen

Al 20-12-2026, el robot equilibra **219,6 s** y se recupera de 12 empujones de hasta 15,5° (sección "Sesión del 20-12-2026"). Al cierre del 19-12-2026, el robot equilibraba **96 s seguidos** con PID angular Kp = 16,5, Ki = 450, Kd = 0,05, con ángulo RMS 0,76° e inclinación máxima 2,8°. El ensayo de referencia anterior, con la IMU en su montaje original, había logrado 35,8 s.

El resultado se logró en tres pasos. Primero se corrigió la orientación de la IMU, que había cambiado de montaje: se identificó el eje correcto y se verificó el signo. Después se subió Kd de 0,005 a 0,05, porque los registros mostraron que la acción derivativa era prácticamente nula. Por último se hizo más robusta la calibración (CAL) frente al ruido del acelerómetro.

Con el lazo de velocidad y AUTOTRIM activos, el robot equilibró 62,8 s y luego 29,6 s. Esta segunda corrida terminó en caída al chocar una rueda con un cartón. Quedan pendientes la respuesta ante perturbaciones, la asimetría entre motores y la verificación de Kd = 0,1.

## Entorno de trabajo y repositorio

El proyecto quedó versionado en GitHub y se puede compilar desde este computador con PlatformIO.

| Cambio | Detalle |
| --- | --- |
| Repositorio en GitHub | [lubravo000/Balancin_PID](https://github.com/lubravo000/Balancin_PID), público, rama `main`. Se agregaron el informe, el manual y el firmware `.ino` anterior |
| Autoría de commits | Todos los commits a nombre de lubravo000, con su correo `noreply` de GitHub. Se reescribieron los dos primeros commits |
| PlatformIO | Instalado en `%USERPROFILE%\.platformio`. La primera compilación descarga la plataforma ESP32 de pioarduino (core Arduino 3.x) |
| Rutas largas en Windows | Se activó `LongPathsEnabled`, necesario para instalar las librerías del ESP32 (rutas de más de 260 caracteres) |
| Registros | El monitor de PlatformIO guarda cada sesión en `logs/` (filtro `log2file`). La pestaña "Serial Monitor" de VS Code no guarda registros |

Comandos de uso: compilar con `pio run -e balancin`, subir con `pio run -e balancin -t upload` y abrir el monitor con `pio device monitor -e balancin`. Para subir el programa hay que cerrar antes cualquier monitor serie (Arduino IDE o VS Code), porque ocupan el puerto COM3.

## Cambios en el firmware (`src/balancin/main.cpp`)

Se hicieron cinco cambios. Ninguno modifica las protecciones de seguridad: caída > 30°, ARM solo a menos de 6°, watchdog de comunicación y fallo de IMU.

| # | Cambio | Motivo | Evidencia |
| --- | --- | --- | --- |
| 1 | `btOK = static_cast<bool>(BT.begin(...))` | En el core Arduino 3.x, `BT.begin()` devuelve `BTStatus` y no `bool`, por lo que el firmware no compilaba | Compila: RAM 13,7 %, flash 36,6 % |
| 2 | Nuevo comando `IMU 1/0` | Muestra los ejes crudos ax, ay, az [g] y gx, gy, gz [°/s] cada 200 ms, sin intervenir en el control | Permitió identificar la orientación real de la IMU |
| 3 | `FWD_AXIS` de 1 a 0 y `UP_SIGN` de −1 a +1 | La IMU quedó montada de otra forma: Z hacia arriba (no invertida) y la inclinación se ve en el eje X | De pie: az = +0,89 g. Inclinado: ax entre −0,69 y +0,92 mientras ay casi no cambia (0,00 a 0,13) |
| 4 | `FWD_SIGN` de −1 a +1 | Con −1, en `TEST 60 60` las ruedas giraban hacia el lado de ángulo negativo: el PID habría empujado el robot hacia su caída | Verificado con ruedas al aire: ahora avanzan hacia el lado de ángulo positivo |
| 5 | CAL: límite de movimiento de 2° aplicado a un ángulo suavizado (τ ≈ 50 ms) | El ruido del acelerómetro, un clon con `WHO_AM_I = 0x72`, superaba 2° pico a pico en 400 muestras aunque el robot estuviera quieto | En reposo: 0,3–0,5° por segundo. Sujeto a mano: 0,8–1,7° por segundo |

Se eligió cambiar el signo del ángulo (cambio 4) y no el de los motores, porque los signos de motor y encoder (`MOTOR_L/R_SIGN = −1`, `ESIGN −1 1`) ya estaban verificados y el lazo de velocidad depende de ellos. La escala del giroscopio se comprobó integrando su lectura: 34° frente a 37° del acelerómetro y 60° frente a 63°, coherente con muestreo a 5 Hz.

Todos los cambios de signo y orientación también quedaron registrados en `CLAUDE.md`.

## Cómo se obtuvieron las ganancias del PID

Las ganancias se obtuvieron en tres etapas: diseño con modelo y Simulink, ajuste experimental inicial y ajuste guiado por telemetría (esta sesión). En cada ensayo se cambió **una sola ganancia** y se midió el efecto en los registros.

### Estructura del controlador

El lazo interno corre a 200 Hz (Ts = 5 ms). Con el error e = θ − θref en radianes, la salida es un voltaje común para ambos motores, saturado a ±6 V:

```latex
u = K_p\,e + K_i \int e\,dt + K_d\,\omega_f, \qquad \omega_f = \frac{N}{s+N}\,\omega,\quad N = 100\ \mathrm{s^{-1}}
```

La derivada se calcula sobre la medición del giroscopio (ω), no sobre el error, para evitar saltos cuando cambia la referencia. Un lazo externo PI de velocidad, cada 20 ms, corrige θref hasta ±0,6° (MAXANG). AUTOTRIM ajusta lentamente el ángulo de equilibrio. Cada término tiene un papel físico:

- **P** empuja según cuánto está inclinado el robot.
- **I** acumula el error en el tiempo y compensa sesgos, como un CAL imperfecto o un piso inclinado.
- **D** frena según la velocidad de caída: es la amortiguación.

### Etapa 1: diseño con modelo (informe, Anexo II)

El péndulo invertido sobre ruedas tiene un polo real positivo en lazo abierto, s = +√(c/q): es inestable sin control. Con el modelo linealizado se obtuvo el polinomio característico del lazo angular con el PID. El criterio de Routh-Hurwitz exige **Ki > 63,14** para que a0 > 0. Se ensayaron 7 combinaciones en Simulink, partiendo de θ0 = 5°, y se eligió **Kp = 25, Ki = 100, Kd = 0,05**: establecimiento cercano a 0,4 s, sin saturación y con sobreimpulso del 7 %. Para el PI de velocidad se eligió Kp,v = 0,2 y Ki,v = 0,1, porque elimina el error estacionario ante una fuerza de 0,05 N y se recupera en 4–5 s.

Se descartó el método de Ziegler-Nichols porque exige llevar el robot al límite de estabilidad, y eso provoca caídas antes de poder medir la oscilación.

### Etapa 2: ajuste experimental inicial

Sobre el robot real, las ganancias pasaron a **Kp = 16,5, Ki = 450, Kd = 0,005** (velocidad: 6 y 3,14, MAXANG 0,6°). Con ellas el robot equilibró 35,8 s (RMS 0,64°, máximo 1,84°), con la IMU en su montaje anterior. El repositorio no registra cómo se llegó de la etapa 1 a estos valores. Conviene documentarlo con las notas del equipo.

### Etapa 3: ajuste guiado por telemetría (19-12-2026)

La telemetría registra cada 40 ms el ángulo, la referencia, las componentes P, I y D en voltios, el voltaje total, el giro y los encoders. Con ella se puede ver **qué término domina** y comprobar qué ganancia está usando realmente el robot.

1. **Ensayo base: Kd = 0,005, sin lazo de velocidad.** El robot equilibró 72,5 s. Hubo cuatro sacudidas de ±10° a ±22°, en parte por choques, y una oscilación constante de unos 4,5 Hz. La telemetría mostró P con 0,73 V RMS, I con 1,12 V RMS y **D con 0,00 V RMS**. Explicación: con el robot girando a 50 °/s (0,87 rad/s), D = 0,005 × 0,87 = 0,004 V, contra unos 0,3 V de P. La razón Kd/Kp = 0,0003 s es un tiempo derivativo despreciable frente al período de oscilación (~0,2 s). **Conclusión: el controlador funcionaba en la práctica como PI, sin amortiguación.**
2. **Kd = 0,05 (10 veces más), sin lazo de velocidad.** El robot equilibró **96 s, hasta un STOP manual**, con RMS de 0,76°, máximo de 2,8° y 0,34 V RMS. Desaparecieron las sacudidas grandes y el voltaje nunca llegó al límite de 6 V. Este valor coincide con el Kd elegido en Simulink (etapa 1).
3. **Intento de Kd = 0,1.** El comando `PID` fue rechazado (`ERROR: comando o valor invalido`, probablemente por usar coma decimal), así que el robot siguió con Kd = 0,05. Se comprobó con los registros: P/θ = 16,5, D/ω = 0,048 y ΔI/(e·Δt) ≈ 450–500. El robot cayó a los 3,3 s. El ángulo quedó fijo en −1,5°, el término I se acumuló hasta −5,4 V y el motor llegó a 6 V. Causa: un CAL desplazado unos 1,5° respecto del equilibrio real, sin lazo de velocidad que lo corrija. El robot aceleró continuamente hasta quedarse sin margen de voltaje. **El Kd = 0,1 sigue sin probar.**
4. **Kd = 0,05 con lazo de velocidad (VPI 6 3,14) y AUTOTRIM.** Hubo dos corridas: 62,8 s (STOP manual, RMS 1,21°) y 29,6 s (RMS 0,5–0,9° en los tramos tranquilos). En la segunda, el robot cayó tras chocar con un cartón: el término I se saturó en −5,8 V y el voltaje total llegó a −6 V. AUTOTRIM se estabilizó cerca de **TRIM = +0,1°**, lo que indica que el CAL quedó bien centrado.

La verificación de las ganancias efectivas desde la telemetría (P/θ, D/ω, ΔI/(e·Δt)) se puede usar en el informe como método de validación. Muestra que lo programado coincide con lo que el robot ejecuta.

### Verificación con el modelo (Routh-Hurwitz del Anexo II)

Las ganancias reales se evaluaron con el mismo polinomio del Anexo II, P(s) = a4·s⁴ + a3·s³ + a2·s² + a1·s + a0. Todas son estables. Sin embargo, el modelo predice un par de polos poco amortiguados, que coincide con la oscilación observada:

| Kp | Ki | Kd | Par oscilatorio predicho | Amortiguamiento ζ | Observado en el robot |
| --- | --- | --- | --- | --- | --- |
| 25 | 100 | 0,05 | ninguno (polos reales) | 1,0 | no probado |
| 16,5 | 450 | 0,005 | 3,5 Hz | 0,19 | ~4,5 Hz, sacudidas grandes |
| 16,5 | 450 | 0,05 | 3,4 Hz | 0,20 | ~4,3–5,8 Hz, ±1–2° |
| 16,5 | 450 | 0,1 | 3,3 Hz | 0,21 | no probado |
| 16,5 | 300 | 0,05 | 2,7 Hz | 0,34 | no probado |
| 16,5 | 200 | 0,05 | 2,1 Hz | 0,53 | no probado |

Según el modelo, la oscilación residual se debe sobre todo a **Ki = 450**, 4,5 veces el valor de diseño. Subir Kd mejora poco el amortiguamiento (0,19 a 0,21), mientras que bajar Ki a 200–300 lo duplica. En la práctica, en cambio, Kd = 0,05 sí mejoró mucho el comportamiento, probablemente por efectos no modelados: ruido, zona muerta y fricción.

El modelo tiene limitaciones. Usa r = 0,021 m, mientras las ruedas actuales miden 32 mm de diámetro (r = 0,016 m). Además, la altura del centro de masa es una estimación (6 cm) y el modelo no incluye zona muerta ni fricción. Por eso se usa como guía de dirección y no como valor exacto.

## Sesión del 20-12-2026: ajuste de los lazos externos

Con **Kp 16,5 / Ki 450 / Kd 0,03, DEAD 18/27, VPI 11,5/3,14 y MAXANG 2°**, el robot equilibró **219,6 s** y se recuperó de **12 empujones de hasta 15,5°**. En reposo, el ángulo RMS fue de 0,12–0,30°. En esta sesión se ajustaron sobre todo los elementos que rodean al PID: límite del lazo de velocidad, zona muerta y ganancia de velocidad. Cada ensayo cambió una sola cosa.

| Ensayo | Cambio respecto del anterior | Duración | Resultado y diagnóstico |
| --- | --- | --- | --- |
| 6 | Kd 0,1 (MAXANG 0,6) | 9,4 s y 1,8 s | Escape: CAL desplazado más de 0,6°; el lazo de velocidad llegó a su tope (0,60), I saturó en ~1 s y el robot alcanzó 0,49 m/s, el máximo físico (~0,50 m/s) |
| 7 | Kd 0,75 | 4,1 s | El mismo escape. Kd 0,75 multiplicó D por 15 (0,39 V RMS); no es concluyente |
| A | Kd 0,05 y **MAXANG 2°** | 107,2 s | Sin escape. RMS 0,3–0,5° en reposo, pero con ráfagas crecientes de 3,2–4,2 Hz; la cuarta lo botó |
| B | **Ki 300** | 17,5 s | Peor: bamboleo lento. El ángulo no sigue la referencia del lazo de velocidad, que satura en 2° |
| C | Kd 0,1 (Ki 450) | 2,4 s | Escape hacia adelante al inicio |
| D | Kd 0,04 | 31,4 s | Detenido a mano, RMS 0,55° |
| E | **Kd 0,03** | 138,8 s | No cayó; se recuperó de ±12°. Tambaleo pequeño con el robot quieto |
| F | **DEAD 18 27** (zona muerta medida) | 106,3 s | **RMS 0,50°** sin ráfagas. Vaivén de avance y retroceso (período 1,9 s, ±0,26 m/s), deriva de 0,9 m |
| G | **VPI 11,5 3,14** | **219,6 s** | RMS 0,12–0,30° en reposo. 12 empujones recuperados; posición entre −0,51 y +0,26 m |

El intento de Kd 0,1 previo al ensayo C se descartó: el comando `PID` fue rechazado y el robot siguió con Ki 300 / Kd 0,05. Desde esta sesión, el firmware acepta coma decimal y muestra el texto del comando que rechaza.

### Razonamiento de cada cambio

1. **MAXANG de 0,6° a 2°.** Un CAL hecho a mano deja 1–2° de error respecto del equilibrio real. Con un límite de 0,6°, el lazo de velocidad no podía compensarlo, y con Ki = 450 el término I crece unos 6 V/s con 0,8° de error. El diseño en Simulink usaba ±5°.
2. **Ki 300 se descartó.** El modelo del Anexo II predecía más amortiguamiento (ζ de 0,20 a 0,34). En el robot empeoró, porque ese modelo solo incluye el lazo angular: el término I es el que hace que el ángulo siga rápido la referencia del lazo de velocidad. El resultado muestra el límite del modelo reducido.
3. **Kd: rango útil 0,03–0,05.** Los dos intentos con Kd ≥ 0,1 fallaron en segundos. Entre 0,03 y 0,05, el término D aporta solo 0,01–0,02 V RMS, así que una sola corrida no distingue entre ambos.
4. **Zona muerta medida, no supuesta.** Con `DEAD 0 0` y las ruedas en el aire, `TEST` a PWM 15, 20, 25 y 30 mostró que la rueda izquierda arranca entre 15 y 20 (342 cuentas a PWM 20) y la derecha entre 25 y 30 (585 cuentas a PWM 30). `DEAD 30 30` sobrecompensaba la izquierda en ~0,3 V. Con el robot quieto, cada corrección chica se convertía en un golpe de PWM de ±30–40, y eso producía el tambaleo.
5. **VPI de 6 a 11,5.** En la tabla de Simulink del PI de velocidad, Kp,v = 0,1 rad/(m/s) (≈ 6 °/(m/s), el valor que se usaba) daba 64 % de sobreimpulso, y Kp,v = 0,2 (≈ 11,5 °/(m/s)) daba 37 %. Con el valor de diseño, el vaivén de avance y retroceso se redujo y la posición quedó dentro de ±0,5 m.

### Respuesta a empujones (ensayo G)

| Inicio [s] | Pico [°] | Recuperación a ±1° [s] | Tiempo con voltaje saturado [s] |
| --- | --- | --- | --- |
| 96,5 | −3,2 | 1,6 | 0 |
| 115,3 | −4,8 | 2,1 | 0 |
| 121,3 | −12,9 | 8,2 | 0,16 |
| 134,1 | −3,5 | 0,9 | 0 |
| 138,3 | −4,6 | 2,2 | 0 |
| 146,0 | −9,3 | 3,0 | 0,12 |
| 156,5 | +15,5 | 10,9 | 0,08 |
| 176,1 | −5,1 | 1,5 | 0 |
| 179,6 | −8,0 | 2,3 | 0 |
| 188,1 | −5,0 | 1,9 | 0 |
| 192,7 | +7,4 | 2,6 | 0,04 |
| 197,1 | +14,2 | 16,6 | 0,24 |
| 218,5 | +30,8 | — | 0,72 (caída) |

Los empujones de hasta 8° se recuperan en 1–3 s. Los de 12–15° también se recuperan, pero oscilan durante 8–17 s antes de calmarse. El último pasó los 30° con el voltaje saturado 0,7 s y desarmó el robot.

### Ensayos de repetibilidad (configuración G, sin tocar el robot)

| Ensayo | Duración | Qué pasó |
| --- | --- | --- |
| H1 | 1,7 s | ARM con −4,6° de inclinación: oscilación de ±10° desde el inicio y caída |
| H2 | 120,8 s | 78 s en calma (RMS 0,12–0,45°); luego oscilación espontánea de ±14° durante 22 s, se recuperó y cayó a los 120 s |
| H3 | 76,9 s | 52 s en calma; luego oscilación espontánea de ±14° hasta el final |
| H4 | 7,1 s | No válido: robot sostenido en el aire con el control armado (ruedas al máximo; AUTOTRIM llevó TRIM a ~3°) |
| H5 | 5,0 s | ARM con −3,6° y el robot en movimiento: caída |
| H6 | 69,7 s | En calma todo el tiempo (RMS 0,12–0,30°); detenido con STOP |

**Resultado:** tres ensayos superaron 60 s sin tocar el robot (H2, H3 y H6), lo que cumple la meta de duración. Pero en dos de ellos apareció una oscilación grande que se sostiene sola.

**Diagnóstico de la oscilación espontánea.** En su inicio no hay ningún golpe: la oscilación crece de ±0,5° a ±4° en ~1,5 s. La referencia que entrega el lazo de velocidad oscila hasta ±2° **en fase con el ángulo**. Por ejemplo, cuando el ángulo llega a +4,5°, la referencia sube a +3,2°, así que el lazo angular ve un error de solo 1,3° y corrige poco. Con VPI 11,5, el lazo de velocidad le quita amortiguamiento al lazo angular. Con VPI 6 (ensayo F) no aparecían estas rachas, pero el robot derivaba. El paso siguiente es un valor intermedio, VPI 9.

**Diagnóstico de las caídas cortas.** Ocurren cuando se arma con el robot inclinado más de 3° o en movimiento (H1, H5). El firmware permite armar hasta 6°, y ese límite no se cambia; el procedimiento es armar con el ángulo dentro de ±1° y el robot quieto. Si hay que levantar el robot, primero se envía STOP: armado y en el aire, las ruedas van al máximo y AUTOTRIM aprende un TRIM falso (H4).

**Ensayo I (VPI 9 3,14).** El robot equilibró 1 min 15 s (75 s), según lo informado por la persona. No hay registro de telemetría, así que no se puede saber si aparecieron rachas. Con este ensayo hay cuatro corridas de más de 60 s sin tocar el robot (H2, H3, H6 e I), y se da por cumplida la meta de equilibrio. Falta un ensayo registrado con VPI 9 para elegir entre 9 y 11,5.

**Valores finales (20-12-2026).** Quedaron como valores de arranque del firmware REV 2026-12-20: **PID 16,5 / 450 / 0,03, VPI 9 / 3,14, MAXANG 2° y DEAD 18 27**. VPI 9 es el punto medio entre 6 (vaivén y deriva, ensayo F) y 11,5 (rachas espontáneas, H2 y H3). Falta un ensayo grabado con VPI 9 para confirmarlo con telemetría. La tabla completa de parámetros y calibraciones está en `Parametros_y_calibraciones.md`.

## Registro de ensayos de equilibrio

El mejor resultado es el ensayo 2 (Kd = 0,05): 96 s, RMS 0,76°, máximo 2,8°. Los registros principales están copiados en `docs/datos/registros/` (índice en su `README.md`); la carpeta `logs/` es local.

| # | Hora y registro | Kp / Ki / Kd | Lazo vel. / AUTOTRIM | Superficie | Duración | RMS ángulo | Máx. abs. | V RMS | Final |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| 5 | 22:55 `…225546.log` | 16,5 / 450 / 0,05 | sí / sí | piso flotante | 29,6 s | 1,88° (0,5–0,9° en tramos tranquilos) | 29° | 0,96 V | Caída al chocar con un cartón |
| 4 | 22:44 `…224419.log` | 16,5 / 450 / 0,05 | sí / sí | piso flotante | 62,8 s | 1,21° | 12,2° | 1,27 V | STOP manual |
| 3 | 22:37 `…223659.log` | 16,5 / 450 / 0,05 (intento de 0,1 rechazado) | no / no | piso flotante | 3,3 s | 3,93° | 24° | 2,59 V | Caída: CAL desplazado 1,5° e I saturado |
| 2 | 22:30 `…223018.log` | 16,5 / 450 / 0,05 | no / no | piso flotante | **95,9 s** | **0,76°** | **2,8°** | 0,34 V | STOP manual |
| 1 | 22:12 `…221204.log` | 16,5 / 450 / 0,005 | no / no | escritorio de melamina | 72,5 s | 2,53° | 22° | 1,39 V | Caída tras choques e intervenciones |
| ref. | antes del 19-12 | 16,5 / 450 / 0,005 | sí / no | — | 35,8 s | 0,64° (2,8–25,5 s) | 1,84° | — | IMU en el montaje anterior |

RMS ángulo = raíz del error cuadrático medio de θ − θref durante todo el tramo armado. Las superficies de los ensayos 2 y 3 se suponen iguales a la del ensayo 4: el cambio a piso flotante se informó después del ensayo 3.

En todos los ensayos con Kd = 0,05, el término D aportó apenas 0,02 V RMS, frente a 0,2–0,5 V de P. Aún queda margen para subir Kd.

## Pendientes y próximos ensayos

La próxima sesión apunta a mejorar la respuesta ante perturbaciones, como el choque con el cartón. El orden propuesto cambia una sola cosa por ensayo, siempre con el lazo de velocidad y AUTOTRIM activos, y en piso despejado.

- [ ] **Kd = 0,1**: `PID 16.5 450 0.1`, con punto decimal. Confirmar `OK: comando recibido` y revisar con `STATUS`. Se espera menos oscilación; si aparece un zumbido en los motores, volver a 0,05.
- [ ] **Ki = 300**, con el mejor Kd: el modelo predice que el amortiguamiento sube de 0,20 a 0,34. Si mejora, probar Ki = 200.
- [ ] **Prueba de perturbación controlada**: un empujón suave y repetible con el robot equilibrado, para comparar cuántos grados se desvía y en cuánto tiempo se recupera con cada juego de ganancias.
- [ ] **Compensar la asimetría entre motores**: con el mismo PWM, la rueda izquierda gira ~12 % más rápido (1500 contra 1336 cuentas por segundo). En el ensayo 2, el robot avanzó 4,2 vueltas con la rueda izquierda y 0,6 con la derecha. Probar `GAIN 0.89 1`.
- [ ] **Anotar el TRIM aprendido** por AUTOTRIM, cerca de +0,1° en el piso flotante, y enviarlo con `TRIM` después de cada CAL.
- [ ] **Actualizar el modelo del Anexo II** con las ruedas de 32 mm (r = 0,016 m) y la altura del centro de masa medida.
- [ ] **Documentar la etapa 2**: cómo se pasó de (25; 100; 0,05) a (16,5; 450; 0,005).

Un choque que bloquea una rueda siempre puede botar a un robot balancín: las ruedas son su única forma de corregir. Las ganancias pueden reducir cuánto se desvía y cuánto tarda en recuperarse, pero no eliminan ese riesgo. Por eso la meta medible es la recuperación ante empujones, y los ensayos de duración se hacen en piso despejado.
