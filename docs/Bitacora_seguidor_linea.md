# Seguidor de línea: bitácora y diagnóstico

20-12-2026 · Versión editable: Claude Docs (enlace en la conversación de trabajo)

## Resumen y estado actual

El firmware con seguimiento de línea (REV 2026-12-20) compila y está cargado en el robot. Todavía no se ha podido probar, porque **el robot entra en falla `FALLO lectura IMU` a los pocos segundos de encenderse**. Esa falla es lo primero que hay que resolver en la próxima sesión.

| Parte | Estado |
| --- | --- |
| Equilibrio (PID + PI de velocidad) | Funciona: 4 ensayos de más de 60 s sin tocar el robot; récord 219,6 s |
| Sensor de línea: conexiones y LED IR | Funciona: los 6 LED encienden (revisado con la cámara del celular) |
| Calibración del sensor | Funciona, pero con contraste bajo (≈ 500 cuentas entre blanco y negro) |
| Curva del sensor | Medida: rango lineal −16 a +20 mm, ganancia 1,375, desfase −4,07 mm |
| Firmware de seguimiento de línea | Programado, compilado y cargado; sin probar |
| Lectura de la IMU con el firmware nuevo | **Falla** a los ~7 s de encender (causa sin confirmar) |
| Ganancias del PD de línea | Las del informe (Kp 3 V/m, Kd 4,5 V·s/m, ±0,5 V); sin ajustar |
| Sentido de giro hacia la línea (LSIGN) | Sin verificar |

## Hardware y conexiones del sensor HY-S301

El sensor tiene 8 sensores infrarrojos reflectivos; se usan los 6 centrales (D2 a D7) como entradas analógicas. D1 y D8 quedan sin conectar. La separación entre sensores vecinos es de 12 mm, así que los extremos (D2 y D7) quedan a ±30 mm del centro.

| Pin del sensor | Va a | Nota |
| --- | --- | --- |
| VCC | 3,3 V del ESP32 | Nunca 5 V: las salidas van directo a pines del ESP32 |
| IR | 3,3 V del ESP32 | Enciende los LED infrarrojos; con IR a GND la salida queda fija |
| GND | GND | Común con el resto del robot |
| D2 | GPIO 36 (VP) | ADC1 |
| D3 | GPIO 39 (VN) | ADC1 |
| D4 | GPIO 34 | ADC1 |
| D5 | GPIO 35 | ADC1 |
| D6 | GPIO 32 | ADC1 |
| D7 | GPIO 33 | ADC1 |

Todos los pines son del ADC1, que funciona aunque el Bluetooth esté activo (el ADC2 no). Ninguno choca con motores, encoders ni con la IMU (SDA 21, SCL 22).

**Punto a revisar:** el sensor y la IMU comparten el mismo 3,3 V del ESP32. Los LED infrarrojos consumen bastante corriente, y con el robot alimentado solo por USB eso puede hacer caer el voltaje (ver "Falla abierta").

## Calibración: contraste bajo entre blanco y negro

El sensor distingue blanco de negro, pero con poca diferencia: unas 500 cuentas, cuando lo normal en estos sensores es 1500 o más. Los LED infrarrojos sí encienden, así que la causa no es un LED apagado.

| Sensor | 1.ª calibración (blanco / negro) | 2.ª calibración, tira pegada al papel (blanco / negro) | Diferencia en la 2.ª |
| --- | --- | --- | --- |
| D2 | 3696 / 4095 | 3485 / 4095 | 610 |
| D3 | 3707 / 4095 | 3519 / 4095 | 576 |
| D4 | 3911 / 4111 | 3577 / 4095 | 518 |
| D5 | 3675 / 4095 | 3626 / 4095 | 469 |
| D6 | 3624 / 4095 | 3617 / 4095 | 478 |
| D7 | 3568 / 3818 | 3573 / 4095 | 522 |

Escala del ADC: 0 a 4095 (12 bits). El blanco debería leer bajo (≈ 500–2000) y lee ≈ 3500. El negro llega al tope (4095).

- En la 1.ª calibración, D4 y D7 tuvieron menos de 200 cuentas de diferencia, y el programa les impuso el mínimo de 200.
- Acercar la tira al papel mejoró todos los sensores, en especial D4 (de 200 a 518) y D7 (de 250 a 522).
- Diagnóstico de los LED: con la cámara del celular se ven los 6 encendidos.

**Consecuencia:** como el margen es chico, **la lectura es muy sensible a la altura**. Si la tira se levanta unos milímetros, todos los sensores suben hacia "negro". Esto apareció varias veces durante la curva (lecturas descartadas en P = 4, 28 y 32).

**Causas posibles, sin confirmar:**

- La tira queda demasiado alta cuando el robot está derecho (falta medir la altura real de los patines).
- Los LED alimentados con 3,3 V dan menos luz que con 5 V.
- La resistencia de carga del fototransistor en el módulo hace que la salida quede cerca de 3,3 V.

## Curva del sensor: resultados

El sensor sirve para seguir la línea: entre −16 y +20 mm el error medido es proporcional a la posición real, con ganancia 1,375 y un desfase de −4,07 mm.

![Curva de calibración del sensor de línea](figuras/curva_sensor_linea.png)

**Procedimiento:** con el programa `curva_sensor_linea`, se calibró con `C` y se movió el robot de lado sobre una hoja con la cinta y rayitas cada 4 mm. En cada rayita se envió `P=<mm>`, que promedia 50 lecturas. La posición se mide desde una marca en el porta-sensor, entre D4 y D5 (guía: `guia_curva_sensor.html`).

**Cómo leerlo:**

- **Rango útil, −16 a +20 mm:** el error crece en proporción a la posición; es la zona donde el PD de línea trabaja bien.
- **Ganancia, 1,375:** el sensor marca 1,375 mm por cada mm real. Exagera un poco porque la cinta es más ancha que la separación entre sensores.
- **Desfase, −4,07 mm:** el error vale cero con la línea a +3 mm. Puede venir de la marca o de diferencias entre sensores.
- **Saturación y pérdida:** entre 20 y 28 mm el error se aplana en ±25–30 mm, pero conserva el signo. Más allá de ±30 mm el sensor ya no ve la línea.
- **Asimetría:** del lado negativo, la curva se aplana antes (desde −16 mm) que del lado positivo (desde +20 mm).

![Respuesta de cada sensor](figuras/respuesta_sensores_linea.png)

La respuesta de cada sensor muestra bajadas en −4 y +20 mm en varios sensores a la vez, que son señal de que la tira se levantó en esas mediciones.

## Firmware REV 2026-12-20: qué se programó

El seguimiento de línea se agregó sobre el equilibrio sin cambiarlo. El PD de línea calcula una diferencia de voltaje u_d que se suma a una rueda y se resta a la otra, así que el empuje promedio que mantiene el equilibrio queda igual:

```
u_izq = u + u_d        u_der = u - u_d
u_d = LSIGN · (Kp · x + Kd · dx/dt filtrada),   |u_d| <= u_max
```

Aquí u es la salida del PID de equilibrio y x es la posición real de la línea en metros. La posición se corrige con la curva medida: x = (error medido + 4,07 mm) / 1,375. La derivada de x pasa por un filtro de N = 30 s⁻¹.

| Comando | Qué hace | Valor por defecto |
| --- | --- | --- |
| `LINEA 1` / `LINEA 0` | Activa o desactiva el giro hacia la línea | Apagado |
| `LMON 1` / `LMON 0` | Muestra 5 veces por segundo los 6 sensores (0 = blanco, 1 = negro), la línea en mm y u_d | Apagado |
| `LCAL` | Recalibra el sensor en 3 s (robot sin armar; deslizar sobre blanco y línea) | Calibración del 20-12 |
| `LPD kp kd max` | Ganancias del PD de línea, en V/m, V·s/m y V | 3, 4,5 y 0,5 (informe) |
| `LSIGN 1` / `LSIGN -1` | Invierte el sentido del giro | 1 (sin verificar) |

Otras decisiones:

- **Línea perdida más de 0,3 s** con VEL activo: la velocidad objetivo pasa a 0 y el robot **sigue equilibrando**. Para seguir, se envía `VEL` de nuevo.
- **Lectura del sensor:** en cada ciclo de control (200 Hz), antes de los comandos. Los 6 `analogRead` toman bastante menos que el ciclo de 5 ms.
- **Telemetría:** agrega `Linea_mm`, `LineaVe` (1 = ve la línea), `LineaU` (u_d en V) y `LineaOn`.
- **STATUS:** agrega una segunda línea con LINEA, LPD, LSIGN y la calibración blanco/negro de cada sensor.
- **Valores de arranque nuevos:** PID 16,5 / 450 / 0,03, VPI 9 / 3,14, MAXANG 2 y DEAD 18 27. CPR y ESIGN se siguen enviando a mano, por seguridad.
- **Memoria:** la pila de la tarea de comunicaciones subió de 4096 a 8192 bytes, por las líneas de texto más largas. RAM 13,8 % y flash 37,0 %.

La posición positiva significa la línea hacia D7, y la negativa hacia D2. Qué lado del robot es D7 no está verificado: por eso existe LSIGN.

## Falla abierta: FALLO lectura IMU

Con el firmware nuevo cargado y el robot alimentado solo por USB, el ESP32 detecta la IMU al arrancar, pero **deja de poder leerla a los ~7 s** y entra en falla. En falla, el programa detiene el control y congela todos los valores, incluido el sensor de línea. Por eso `LMON` mostraba siempre `linea = −2,6 mm`.

**Evidencia en los registros** (copias en `datos/registros/`):

| Registro | Qué muestra |
| --- | --- |
| `device-monitor-261220-045928.log` | Desde t = 146 s, todos los valores idénticos: `Fallo:1`, `IMU_OK:0`, Ángulo 8,721°, `Linea_mm:-2.62`. La falla ya existía al abrir el monitor |
| `device-monitor-261220-050333.log` | Tras presionar EN, a t = 7 s: STATUS dice `IMU=0 … FALLO lectura IMU`; ángulo bruto 28° (robot acostado) |

Al arrancar no apareció `FALLO IMU: revisar 0x68/0x69`. O sea, la IMU responde al principio y falla después.

**Qué cambió respecto de cuando funcionaba:**

- **Firmware:** ahora se leen 6 entradas analógicas en cada ciclo.
- **Alimentación:** los ensayos de equilibrio se hicieron con batería (MINI-360 → VIN). Ahora el robot está solo con USB **y** con el sensor de línea conectado al 3,3 V.
- **Manipulación:** durante la curva, el robot se sostuvo e inclinó muchas veces, y un cable de la IMU pudo soltarse.
- El programa de prueba de la curva (sin IMU y sin Bluetooth) funcionó bien con el sensor conectado.

**Hipótesis y cómo descartarlas**, en el orden en que conviene probarlas:

| # | Hipótesis | Prueba | Si es esta causa |
| --- | --- | --- | --- |
| 1 | Caída del 3,3 V: LED IR + Bluetooth + IMU con solo USB | Sin USB, desconectar VCC e IR del sensor. Conectar USB, esperar 20 s, `TELEM 0`, `STATUS` | STATUS muestra `IMU=1` y sin FALLO |
| 2 | Cable de la IMU suelto (SDA 21, SCL 22, VCC, GND) | Revisar y presionar cada conector de la IMU. Reiniciar y repetir STATUS | Deja de fallar tras ajustar los cables |
| 3 | Firmware nuevo (lectura analógica) | Cargar el firmware anterior (commit `2abea07`) con el mismo cableado | El anterior funciona y el nuevo falla |

La hipótesis 3 es la menos probable: el ADC y el bus I2C de la IMU son periféricos distintos, y las lecturas se hacen una después de la otra.

**Si la causa es la 1, hay dos soluciones posibles:**

- Hacer las pruebas con batería (MINI-360 → VIN) y el monitor por Bluetooth, que es como funcionó el equilibrio.
- Alimentar el sensor desde una fuente de 3,3 V aparte, con GND común, en vez de usar el regulador del ESP32.

**Nota sobre la protección:** hoy, una sola lectura fallida de la IMU produce una falla permanente. Se podría tolerar 2 o 3 lecturas fallidas seguidas antes de declarar la falla, pero eso solo esconde el síntoma. Es mejor encontrar la causa primero, y no bajar las protecciones.

## Otros problemas del día

| Problema | Causa | Solución |
| --- | --- | --- |
| La primera carga del programa de la curva falló: "specify upload_port" | El cable USB no estaba bien conectado; el PC no veía ningún puerto | Reconectar el USB; volvió a aparecer COM3 (CH340) |
| El monitor serie dejó de abrir | Se escribió un "0" al inicio de `platformio.ini` (un comando tecleado con el archivo activo en el editor) y se guardó | Se restauró el archivo con git. Cerrar la pestaña `platformio.ini` y hacer clic en la terminal antes de escribir comandos |
| La extensión de PlatformIO borra `logs/` del `.gitignore` | La extensión reescribe el archivo | Se restauró varias veces; revisar `git status` antes de cada commit |
| Mediciones de la curva con valores raros (P = 4, 28 y 32) | La tira se levantó del papel al sostener el robot | Se repitieron esos puntos y se descartaron las lecturas malas |
| Filas mal escritas (`P=-3` en vez de `P=-28`, un `P=0` de más) | Errores de tipeo | Se descartaron al hacer los gráficos |
| Al abrir el monitor no aparece el mensaje de inicio | El ESP32 ya estaba encendido: el mensaje solo sale al arrancar | Presionar EN, o enviar `HELP` |

## Ventajas y limitaciones del enfoque

**Ventajas**

- **El equilibrio no se toca.** El giro es una diferencia de voltaje entre ruedas (u_izq = u + u_d, u_der = u − u_d), así que el PID de equilibrio y el lazo de velocidad siguen trabajando igual que en los 219,6 s.
- **Unidades del informe.** El firmware corrige la ganancia y el desfase medidos, así que `LPD` usa las mismas unidades del diseño (V/m y V·s/m) y se puede comparar con la simulación.
- **Seguro al perder la línea.** Deja de avanzar, pero sigue equilibrando: no se cae ni se escapa.
- **Se ajusta sin recargar el programa.** `LPD`, `LSIGN` y `LCAL` cambian todo por comando, igual que se hizo con el PID.
- **Se puede medir.** La telemetría trae el error de línea y u_d, para analizar cada ensayo con gráficos.
- **Hay señal fuera del rango lineal.** Entre 20 y 28 mm el error se satura en ±25–30 mm, pero conserva el signo: el robot sabe hacia qué lado está la línea.

**Limitaciones**

- **Contraste bajo** (≈ 500 cuentas): la lectura cambia mucho con la altura de la tira. Andando, los patines deberían mantener la altura, pero falta comprobarlo.
- **Rango lineal corto** (−16 a +20 mm, unos 36 mm). Más allá de ±30 mm se pierde la línea, así que las curvas cerradas pueden sacar al robot.
- **Desfase de −4 mm**, corregido en el firmware. Si se recalibra con `LCAL` o cambia la altura, el desfase puede cambiar.
- **Ganancias del informe probablemente suaves.** Kp = 3 V/m da 0,06 V con la línea a 20 mm, poco frente a la zona muerta de los motores. Probablemente habrá que subirlas.
- **Sentido de giro sin verificar** (`LSIGN`).
- **La línea perdida detiene el avance, pero no la busca.** Para seguir hay que enviar `VEL` de nuevo.

## Plan para la próxima sesión, paso a paso

Primero hay que resolver la falla de la IMU; sin eso, nada más se puede probar. Cada paso cambia una sola cosa.

1. **Hipótesis 1, alimentación** (solo USB, batería apagada): sin USB, desconectar VCC e IR del sensor. Conectar USB, abrir el monitor, esperar 20 s, `TELEM 0`, `STATUS`.
    - `IMU=1` y sin FALLO → la causa es la alimentación. Seguir en el paso 4 con batería y Bluetooth, o con 3,3 V aparte para el sensor.
    - Sigue fallando → paso 2.
2. **Hipótesis 2, cables de la IMU:** revisar y presionar SDA (21), SCL (22), VCC y GND en la IMU y en el ESP32. Reiniciar con EN y repetir `STATUS`. Con `IMU 1` se ven los ejes crudos: deben cambiar al inclinar el robot.
3. **Hipótesis 3, firmware:** cargar el firmware anterior (commit `2abea07`) sin cambiar el cableado. Si ese funciona, el problema está en el código nuevo y hay que revisarlo.
4. **Lectura del sensor con el firmware nuevo** (sin armar): `TELEM 0`, `LMON 1` y mover el robot de lado sobre la hoja. El valor `linea=` debe cambiar de signo al cruzar la cinta y estar cerca de 0 con la marca sobre ella.
5. **Recalibrar en la pista:** `LCAL` con el robot derecho y la tira a su altura real, deslizando sobre blanco y línea durante 3 s. Revisar con `STATUS` que la diferencia blanco/negro sea parecida a la de hoy.
6. **Sentido de giro, equilibrando sin avanzar:** secuencia normal (`CAL`, `ESIGN -1 1`, `CPR 1440 1440`, `VEL 0`, `ARM`). Con la línea unos 10 mm a un lado, enviar `LINEA 1`.
    - El robot gira hacia la línea → `LSIGN` está bien.
    - Gira alejándose → `LINEA 0`, `LSIGN -1` y repetir.
7. **Fuerza del giro:** si apenas gira, subir Kp de a poco (`LPD 6 4.5 0.5`, después 10…). Una ganancia por ensayo, registrando telemetría.
8. **Línea recta:** `VEL 0.05` con `LINEA 1`. Después, curvas suaves y más velocidad.
9. **Pendientes:** un ensayo de equilibrio grabado con VPI 9; anotar los resultados en la bitácora del PID; medir y anotar las dimensiones de la pista en `Parametros_y_calibraciones.md`.

**Seguridad:** nunca USB y batería alimentando el ESP32 a la vez. Para usar la batería con el monitor por USB, desconectar el MINI-360 OUT+ de VIN, o usar Bluetooth.

## Archivos y registros

| Qué | Dónde |
| --- | --- |
| Firmware con seguimiento de línea (REV 2026-12-20) | `src/balancin/main.cpp` |
| Firmware anterior, sin línea (para la hipótesis 3) | commit `2abea07` |
| Programa de prueba de la curva | `src/pruebas/curva_sensor_linea/main.cpp` (`pio run -e curva_sensor_linea -t upload`) |
| Datos de la curva (21 puntos, ya filtrados) | `docs/datos/curva_sensor_linea_20-12-2026.csv` |
| Gráficos para el informe | `docs/figuras/curva_sensor_linea.png` y `docs/figuras/respuesta_sensores_linea.png` |
| Registros de telemetría de los ensayos | `docs/datos/registros/` (índice en su `README.md`) |
| Todos los valores finales y calibraciones | `docs/Parametros_y_calibraciones.md` |
| Bitácora de sintonización del PID | `docs/Bitacora_sintonizacion_PID.md` |

Lecturas descartadas en la curva: la fila 3 (`P=-3`, era −28), las filas 12 y 13 (P = 4 con la tira levantada), de la 21 a la 24 (tira levantada) y la 25 (un `P=0` mal escrito).
