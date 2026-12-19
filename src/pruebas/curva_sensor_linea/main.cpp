#include <Arduino.h>

/*
  CURVA DE CALIBRACION DEL SENSOR DE LINEA HY-S301 (6 sensores centrales)
  ----------------------------------------------------------------------
  Sirve para obtener la grafica "posicion real de la linea vs error medido"
  y la respuesta de cada sensor, para analizar y ajustar el control de linea.

  Conexiones: VCC e IR -> 3V3, GND -> GND
              D2 -> VP, D3 -> VN, D4 -> D34, D5 -> D35, D6 -> D32, D7 -> D33
  Monitor Serie a 115200, con "Nueva linea".

  Comandos:
    C        calibrar 5 s: pasar la tira sobre blanco y sobre la linea
    P=-30    medir con la linea a -30 mm del centro de la tira (promedia 50 lecturas)
             y escribir una fila del CSV
    L        modo en vivo para el Serial Plotter (6 sensores + error)
    X        salir del modo en vivo

  Procedimiento de la curva:
    1. C y calibrar.
    2. Pegar una regla bajo la tira. Poner la linea en -40 mm, enviar P=-40.
    3. Mover la linea de a 4 mm: P=-36, P=-32, ... hasta P=40.
    4. Copiar las filas "CSV," a Excel y graficar:
         - posicion_mm (eje x) vs error_mm (eje y)  -> curva de calibracion
         - posicion_mm vs s2..s7                     -> respuesta de cada sensor
*/

const int PIN_SENS[6] = {36, 39, 34, 35, 32, 33};   // D2..D7
const float SEP_MM = 12.0;                           // distancia entre sensores vecinos [mm]

int calBlanco[6] = {1500, 1500, 1500, 1500, 1500, 1500};
int calNegro[6]  = {3500, 3500, 3500, 3500, 3500, 3500};
bool enVivo = false;
String buf = "";

// lee los 6 sensores normalizados (0 blanco, 1 negro) y devuelve el error en mm
float medir(float s[6], int crudo[6]) {
  float suma = 0, pond = 0;
  for (int i = 0; i < 6; i++) {
    crudo[i] = analogRead(PIN_SENS[i]);
    float v = (float)(crudo[i] - calBlanco[i]) / (calNegro[i] - calBlanco[i]);
    if (v < 0.15) v = 0;
    if (v > 1) v = 1;
    s[i] = v;
    pond += (i - 2.5) * SEP_MM * v;
    suma += v;
  }
  return suma > 0.5 ? pond / suma : NAN;   // NAN = no ve la linea
}

void calibrar() {
  for (int i = 0; i < 6; i++) { calBlanco[i] = 4095; calNegro[i] = 0; }
  Serial.println("Calibrando 5 s: pasa la tira sobre blanco y sobre la linea...");
  unsigned long fin = millis() + 5000;
  while (millis() < fin) {
    for (int i = 0; i < 6; i++) {
      int v = analogRead(PIN_SENS[i]);
      if (v < calBlanco[i]) calBlanco[i] = v;
      if (v > calNegro[i])  calNegro[i]  = v;
    }
    delay(2);
  }
  String r = "Calibracion (blanco/negro):";
  for (int i = 0; i < 6; i++) {
    if (calNegro[i] - calBlanco[i] < 200) calNegro[i] = calBlanco[i] + 200;
    r += " D" + String(i + 2) + "=" + String(calBlanco[i]) + "/" + String(calNegro[i]);
  }
  Serial.println(r);
  Serial.println("Codigo para el programa final:");
  Serial.print("int calBlanco[6] = {"); for (int i = 0; i < 6; i++) { Serial.print(calBlanco[i]); Serial.print(i < 5 ? ", " : "};\n"); }
  Serial.print("int calNegro[6]  = {"); for (int i = 0; i < 6; i++) { Serial.print(calNegro[i]);  Serial.print(i < 5 ? ", " : "};\n"); }
}

void medirPunto(float posMm) {
  float acS[6] = {0}, s[6]; int crudo[6];
  float acE = 0; int validas = 0;
  for (int k = 0; k < 50; k++) {
    float e = medir(s, crudo);
    for (int i = 0; i < 6; i++) acS[i] += s[i];
    if (!isnan(e)) { acE += e; validas++; }
    delay(4);
  }
  String r = "CSV," + String(posMm, 1);
  for (int i = 0; i < 6; i++) r += "," + String(acS[i] / 50.0, 3);
  r += validas > 25 ? "," + String(acE / validas, 2) : String(",sin_linea");
  Serial.println(r);
}

void setup() {
  Serial.begin(115200);
  analogReadResolution(12);
  delay(500);
  Serial.println("Curva del sensor de linea. Comandos: C, P=<mm>, L, X");
  Serial.println("CSV,posicion_mm,s2,s3,s4,s5,s6,s7,error_mm");
}

void procesar(String c) {
  c.trim(); c.toUpperCase();
  if (c == "C") calibrar();
  else if (c.startsWith("P=")) medirPunto(c.substring(2).toFloat());
  else if (c == "L") { enVivo = true; Serial.println("Modo en vivo: abre el Serial Plotter"); }
  else if (c == "X") enVivo = false;
}

void loop() {
  while (Serial.available()) {
    char ch = Serial.read();
    if (ch == '\n' || ch == '\r' || ch == ';') { if (buf.length()) procesar(buf); buf = ""; }
    else if (buf.length() < 20) buf += ch;
  }
  if (enVivo) {
    float s[6]; int crudo[6];
    float e = medir(s, crudo);
    for (int i = 0; i < 6; i++) { Serial.print("D"); Serial.print(i + 2); Serial.print(":"); Serial.print(s[i] * 100); Serial.print(","); }
    Serial.print("error_mm:"); Serial.println(isnan(e) ? 0 : e);
    delay(20);
  }
}