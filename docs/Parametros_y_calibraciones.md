# Robot balancín: parámetros finales y calibraciones

Estado al 20-12-2026. Firmware `src/balancin/main.cpp`, REV 2026-12-20. Este documento reúne en un
solo lugar todos los valores con que quedó el robot. El razonamiento de cada valor está en
`Bitacora_sintonizacion_PID.md` (equilibrio) y `Bitacora_seguidor_linea.md` (línea).

## 1. Ganancias finales del control

Todas son **valores de arranque** del firmware REV 2026-12-20, así que no hay que escribirlas al
encender el robot.

| Lazo | Parámetro | Valor | Unidad | Comando | Cómo se obtuvo |
| --- | --- | --- | --- | --- | --- |
| Angular (PID, 200 Hz) | Kp | 16,5 | V/rad | `PID 16.5 450 0.03` | Corrida de referencia de 35,8 s; se mantuvo |
| | Ki | 450 | V/(rad·s) | | Ki = 300 empeoró (ensayo B: bamboleo lento) |
| | Kd | 0,03 | V·s/rad | | Barrido: 0,005 → 0,05 → 0,1 y 0,75 (fallan) → 0,04 → **0,03** |
| | Filtro derivativo N | 100 | 1/s | (constante) | Diseño del informe |
| | Salida máxima | ±6 | V | (constante) | Voltaje de los motores |
| Velocidad (PI, cada 20 ms) | Kp,v | 9 | °/(m/s) | `VPI 9 3.14` | 6 deriva; 11,5 provoca rachas espontáneas; 9 es el intermedio |
| | Ki,v | 3,14 | °/m | | Diseño del informe |
| | MAXANG | 2 | ° | `MAXANG 2` | 0,6 no compensaba el error de CAL (1–2°) |
| Zona muerta | DEAD izquierdo / derecho | 18 / 27 | PWM (0–255) | `DEAD 18 27` | Medida con `TEST` (sección 3) |
| Línea (PD) | Kp | 3 | V/m | `LPD 3 4.5 0.5` | Informe; **sin ajustar** |
| | Kd | 4,5 | V·s/m | | Informe; **sin ajustar** |
| | Máximo | ±0,5 | V | | Informe |
| | Filtro derivativo N | 30 | 1/s | (constante) | Informe |
| | Sentido del giro | 1 | — | `LSIGN 1` | **Sin verificar** |

**Mejores resultados de equilibrio:**
- Ensayo G (VPI 11,5): **219,6 s**, RMS 0,12–0,30° en reposo, 12 empujones de hasta 15,5° recuperados.
- Ensayos sin tocar el robot de más de 60 s: H2 (120,8 s), H3 (76,9 s), H6 (69,7 s) e I (75 s, con
  VPI 9, informado sin registro).

## 2. Constantes de signo y orientación (verificadas)

| Constante | Valor | Verificado con |
| --- | --- | --- |
| `MOTOR_L_SIGN`, `MOTOR_R_SIGN` | −1, −1 | `TEST` con ruedas al aire |
| `ESIGN` (encoders izquierdo, derecho) | −1, 1 | `TEST` y `ENC`; el izquierdo cuenta al revés por el montaje en espejo |
| `FWD_AXIS`, `FWD_SIGN` | 0 (X), +1 | `IMU 1` y `TEST 60 60` (19-12-2026) |
| `UP_AXIS`, `UP_SIGN` | 2 (Z), +1 | `IMU 1`: de pie, az ≈ +0,9 g |
| Convención del ángulo | Positivo = inclinado hacia donde avanzan las ruedas con PWM positivo | `TEST` |

## 3. Calibraciones

### Encoders

| Parámetro | Valor | Comando |
| --- | --- | --- |
| Cuentas por vuelta de rueda (cuadratura ×4) | **1440** (medido 1438–1442) | `CPR 1440 1440` |
| Avance por vuelta (rueda de 32 mm) | 100,5 mm | — |
| Velocidad máxima del robot | ≈ 0,50 m/s (300 RPM) | — |

`CPR` y `ESIGN` se siguen enviando a mano en cada arranque. Es una verificación de seguridad: el
lazo de velocidad queda bloqueado hasta confirmarlos.

### Zona muerta de los motores (20-12-2026, ruedas al aire, `DEAD 0 0`)

| PWM | Rueda izquierda (cuentas en 1 s) | Rueda derecha (cuentas en 1 s) |
| --- | --- | --- |
| 15 | 0 | 0 |
| 20 | **342** (arranca) | 1 |
| 25 | 493 | 0 |
| 30 | 631 | **585** (arranca) |

La rueda izquierda arranca entre 15 y 20, y la derecha entre 25 y 30: de ahí `DEAD 18 27`. Con
`DEAD 30 30` la izquierda recibía ~0,3 V de más y el robot tambaleaba al estar quieto.
Diferencia de motores: con el mismo PWM, el izquierdo gira ~12 % más rápido (1500 contra 1336 cuentas/s).

### IMU (MPU-6050, clon WHO_AM_I = 0x72)

`CAL` mide, con el robot quieto en su equilibrio, el ángulo de reposo (Offset) y el sesgo del
giroscopio. **El Offset cambia en cada CAL**, porque depende de cómo se sostiene el robot. Por eso
no se fija un valor, y `AUTOTRIM 1` aprende la corrección fina mientras el robot equilibra.

| Medida | Valor observado (19 y 20-12-2026) |
| --- | --- |
| Offset de CAL (ángulo bruto en el equilibrio) | entre −2,8° y −5,2° según el ensayo |
| TRIM aprendido por AUTOTRIM | entre −0,1° y +1,7°; en los mejores ensayos ≈ 0,1–0,3° |
| Módulo de la aceleración en reposo | ≈ 0,9 g (clon; el límite de CAL es 0,85 g) |
| Requisito de CAL | quieto y con el ángulo suavizado dentro de 2° durante 400 muestras (2 s) |

Procedimiento: `BUSCAR 1`, sostener el robot donde casi se equilibra solo (`quieto=SI`), `CAL`,
`BUSCAR 0`. Armar solo con el ángulo entre −1° y +1°.

### Sensor de línea HY-S301 (20-12-2026)

Calibración en uso (valores de arranque del firmware; se pueden rehacer con `LCAL`):

| Sensor | D2 | D3 | D4 | D5 | D6 | D7 |
| --- | --- | --- | --- | --- | --- | --- |
| Pin ESP32 | 36 (VP) | 39 (VN) | 34 | 35 | 32 | 33 |
| Blanco (cuentas ADC) | 3485 | 3519 | 3577 | 3626 | 3617 | 3573 |
| Negro (cuentas ADC) | 4095 | 4095 | 4095 | 4095 | 4095 | 4095 |
| Contraste | 610 | 576 | 518 | 469 | 478 | 522 |

Curva medida (`datos/curva_sensor_linea_20-12-2026.csv`, gráficos en `figuras/`):

| Parámetro | Valor |
| --- | --- |
| Ajuste lineal | error medido = 1,375 · posición real − 4,07 mm |
| Rango lineal | −16 a +20 mm (residuo máximo 1,8 mm) |
| Saturación | ±25–30 mm entre 20 y 28 mm (conserva el signo) |
| Pérdida de línea | más allá de ±30 mm |
| Umbral por sensor | lectura normalizada < 0,15 cuenta como blanco |
| Umbral "ve la línea" | suma de lecturas normalizadas > 0,5 |
| Separación entre sensores | 12 mm (extremos a ±30 mm) |

El firmware corrige la curva: posición real = (error medido + 4,07 mm) / 1,375.

## 4. Pista

### Pista de evaluación (según el informe, Laboratorio N°2)

- Línea negra sobre superficie **mate**, recorrida en **modo autónomo** a una velocidad de crucero fija.
- Incluye una **curva en "S"** y cambios de curvatura: es el caso más exigente para que el giro no
  desestabilice el equilibrio.
- Requisitos ligados a la pista: detener el avance si se pierde la línea, y registrar el error de
  línea para graficarlo.
- Simulación del informe: rampa de velocidad de 0 a 0,1 m/s para el inicio de la marcha de crucero.

**Falta registrar:** ancho de la cinta, radio de las curvas, largo total, material y color de la
superficie, y dimensiones de la curva en S. La tabla de características de la pista del informe no
quedó en el texto extraído del PDF.

### Hoja de prueba usada para la curva del sensor

- Hoja blanca con cinta negra recta y rayitas cada 4 mm, de −40 a +40 mm desde la cinta.
- La posición se mide desde una marca en el porta-sensor, al medio entre D4 y D5.
- Guía ilustrada de cómo poner el robot: `guia_curva_sensor.html`.

## 5. Puesta en marcha con el firmware REV 2026-12-20

Por Monitor Serie (115200, LF) o Bluetooth "Balancin_PID". Las ganancias ya vienen cargadas.

```
STOP
TELEM 0
BUSCAR 1        (ubicar el equilibrio; quieto=SI)
CAL
BUSCAR 0
ESIGN -1 1
CPR 1440 1440
VEL 0
AUTOTRIM 1
STATUS          (revisar Kd=0.030 VPI=9.00,3.14 MAXANG=2.00 DEAD=18,27 y ángulo entre -1 y +1)
TELEM 1
ARM
```

Seguimiento de línea, una vez equilibrando: `LINEA 1` (girar hacia la línea), después `VEL 0.05`
(avanzar). Monitor del sensor sin armar: `LMON 1`.

Seguridad eléctrica: nunca USB y batería alimentando el ESP32 a la vez.

## 6. Problema abierto al 20-12-2026

Con el firmware REV 2026-12-20 y el robot alimentado solo por USB, aparece `FALLO lectura IMU` a los
~7 s. La causa no está confirmada. El diagnóstico y el plan están en `Bitacora_seguidor_linea.md`.
