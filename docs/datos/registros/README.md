# Registros de telemetría (monitor serie)

Copias de los registros más importantes de `logs/` (esa carpeta es local y no se sube). Cada
línea de telemetría trae campos `nombre:valor` separados por tabulación, cada 40 ms; las líneas de
`STATUS` muestran las ganancias en uso. El nombre del archivo es `AAMMDD-HHMMSS` de la hora de inicio.

| Registro | Ensayo | Ganancias | Tramo armado más largo | Qué muestra |
| --- | --- | --- | --- | --- |
| `device-monitor-261219-221204.log` | 19-12, ensayo 1 (IMU remontada) | Kd 0,005, sin lazo de velocidad | 72,5 s | Primer equilibrio largo tras el remontaje |
| `device-monitor-261219-223018.log` | 19-12, ensayo 2 | Kd 0,05, sin lazo de velocidad | 95,9 s | RMS 0,76°, máximo 2,8° |
| `device-monitor-261219-224419.log` | 19-12, ensayo 4 | Kd 0,05, VPI 6, MAXANG 0,6, DEAD 30 30 | 62,8 s | Configuración de partida de la sesión del 20-12 |
| `device-monitor-261220-005756.log` | Ensayo 6 | Kd 0,1, MAXANG 0,6 | 9,4 s | Escape: el lazo de velocidad llega a su tope |
| `device-monitor-261220-011015.log` | Ensayo A | Kd 0,05, **MAXANG 2** | 107,2 s | Sin escape; ráfagas de 3–4 Hz |
| `device-monitor-261220-011943.log` | Ensayo B | **Ki 300** | 17,5 s | Peor: bamboleo lento |
| `device-monitor-261220-013442.log` | Ensayos D y E | Kd 0,04 → **0,03** | 138,8 s (E) | Kd 0,03 no cae y aguanta ±12° |
| `device-monitor-261220-014837.log` | Medición de zona muerta | `DEAD 0 0`, `TEST` con ruedas al aire | — | Origen de DEAD 18 27 |
| `device-monitor-261220-015611.log` | Ensayo F | Kd 0,03, VPI 6, DEAD 18 27 | 106,3 s | Vaivén lento de 1,9 s (VPI bajo) |
| `device-monitor-261220-020254.log` | **Ensayo G (récord)** | Kd 0,03, VPI 11,5, DEAD 18 27 | **219,6 s** | 12 empujones de hasta 15,5° recuperados |
| `device-monitor-261220-022146.log` | Repetibilidad H1–H5 | Kd 0,03, VPI 11,5 | 120,8 s (H2) | Rachas espontáneas con VPI alto |
| `device-monitor-261220-023851.log` | Repetibilidad H6 | Kd 0,03, VPI 11,5 | 69,7 s | Ídem |
| `device-monitor-261220-041818.log` | Curva del sensor de línea | programa `curva_sensor_linea` | — | Todas las lecturas `P=`, incluidas las descartadas |
| `device-monitor-261220-045928.log` | Falla IMU (firmware REV 2026-12-20) | valores de arranque | — | `Fallo:1`, `IMU_OK:0`, valores congelados |
| `device-monitor-261220-050333.log` | Falla IMU tras reiniciar con EN | valores de arranque | — | `FALLO lectura IMU` a los ~7 s |

El ensayo I (VPI 9, 75 s) no quedó grabado.

Análisis de cada ensayo: `../../Bitacora_sintonizacion_PID.md` y `../../Bitacora_seguidor_linea.md`.
