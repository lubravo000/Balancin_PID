// REV 2026-12-20: seguimiento de linea (sensor HY-S301, 6 sensores centrales).
//   LINEA 1/0 -> PD de linea: u_izq = u + u_d, u_der = u - u_d (no cambia el equilibrio)
//   LPD kp kd max, LSIGN 1/-1, LCAL (recalibrar sobre la pista), LMON 1/0 (monitor)
//   Linea perdida > 300 ms con VEL activo: avance a cero sin desarmar.
//   Valores de arranque = ganancias afinadas el 20-12-2026 (PID 16.5 450 0.03,
//   VPI 9 3.14, MAXANG 2, DEAD 18 27). CPR y ESIGN se siguen confirmando a mano.
// REV 2026-12-19b: ayudas para encontrar el equilibrio:
//   BUSCAR 1/0  -> monitor del angulo para ubicar el punto de equilibrio antes de CAL
//   AUTOTRIM 1/0 -> con ARM, ajusta TRIM lentamente hasta el punto de equilibrio real
// Diagnostico A/B individual: ENC, EZERO, TELEM 0/1.
// Balancin 32 mm: diagnostico de motores y encoders.
// PID angular X + PI de velocidad en cascada; sin sensores de linea.
// Lazo de velocidad bloqueado hasta CPR y ESIGN confirmados.
// TEST PWM_L PWM_R ms: prueba limitada, robot sujeto y ruedas suspendidas.
// Bluetooth en el arranque, sin calibracion automatica.
// CAL/CALIBRAR inicia o repite la calibracion, ARM solo despues de CAL OK.
// Revision de entrega 2026-12-19: pines, orientacion y ganancias reconstruidos
// de las ultimas pruebas. Es obligatorio verificar sentidos antes de ARM.
// Telemetria 25 Hz, control 200 Hz; USB 115200 / BT Balancin_PID.
// RPM validas solo tras calibrar cuentas por vuelta con CPR.
#include <Arduino.h>
#include <Wire.h>
#include <BluetoothSerial.h>
#include <esp_arduino_version.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <freertos/task.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>
#include <ctype.h>

// ==================================================
// CONFIGURACION DE PINES
// ==================================================

constexpr int PWMA = 25, AIN1 = 26, AIN2 = 27;
constexpr int PWMB = 14, BIN1 = 13, BIN2 = 4;
constexpr int STBY = 23;

constexpr int EA_L = 16, EB_L = 19;
constexpr int EA_R = 18, EB_R = 17;

constexpr int SDA_PIN = 21;
constexpr int SCL_PIN = 22;

// Preferir la direccion detectada recientemente, con respaldo 0x69.
uint8_t MPU = 0x68;

// Sentidos de motores y encoders
constexpr int MOTOR_L_SIGN = -1;
constexpr int MOTOR_R_SIGN = -1;

int ENC_L_SIGN = -1;
int ENC_R_SIGN = 1;

// Orientacion MPU6050 (medida con IMU 1 el 19-12-2026): de pie az=+0.9 g (Z hacia arriba,
// ya NO invertido); la inclinacion se ve en ax y la rotacion en gy.
// FWD_SIGN=+1: verificado con TEST 60 60 (ruedas al aire): angulo positivo = inclinado
// hacia el lado al que avanzan las ruedas con PWM positivo (asi el PID las mete debajo).
// Antes (montaje invertido, rotacion en X): FWD_AXIS=1, FWD_SIGN=-1, UP_SIGN=-1.
constexpr int FWD_AXIS = 0;
constexpr int FWD_SIGN = 1;

constexpr int UP_AXIS = 2;
constexpr int UP_SIGN = 1;

// ==================================================
// PARAMETROS DEL ROBOT
// ==================================================

constexpr float VM = 6.0f;
constexpr float V_LIMIT = 6.0f;

constexpr float WHEEL_DIAMETER = 0.032f;
constexpr float DEG = 0.017453292519943295f;

constexpr float TS = 0.005f;
constexpr float COMP_A = 0.98f;
constexpr float N = 100.0f;

constexpr uint32_t PERIOD_US = 5000;
constexpr int PWM_MAX = 255;

constexpr float FALL_LIMIT = 30 * DEG;
constexpr float ARM_LIMIT = 6 * DEG;

// ==================================================
// GANANCIAS INICIALES DEL PID
// ==================================================

constexpr float KP_DEFAULT = 16.5f;
constexpr float KI_DEFAULT = 450.0f;
constexpr float KD_DEFAULT = 0.03f;   // afinado 20-12-2026 (util 0.03-0.05)
float kp = KP_DEFAULT;
float ki = KI_DEFAULT;
float kd = KD_DEFAULT;

float trimDeg = 0.0f;
float refDeg = 0.0f;
// Lazo externo: error de velocidad (m/s) -> inclinacion (grados).
bool velMode = false, encConfirmed = false, speedValid = false;
float velTarget = 0, velRamp = 0, speedL = 0, speedR = 0, speedMean = 0;
float velKp = 9.0f, velKi = 3.14f, velI = 0, velTilt = 0;   // afinado 20-12-2026
float maxTilt = 2.0f;   // 0.6 no alcanzaba a compensar el error de CAL
constexpr float SPEED_RAMP = 0.25f; // m/s^2
constexpr uint32_t SPEED_US = 20000;
uint32_t speedLast = 0;
int32_t speedCountL = 0, speedCountR = 0;
bool speedSeeded = false;
uint8_t badSpeed = 0;
// Compensacion de friccion, ganancia por rueda y rampa de PWM.
int deadL = 18, deadR = 27, slewPWM = 255;   // zona muerta medida con TEST el 20-12-2026
float gainL = 1, gainR = 1;
int rampPWM_L = 0, rampPWM_R = 0;
bool testing = false;
uint32_t testUntil = 0;
int testL = 0, testR = 0;

// ==================================================
// VARIABLES
// ==================================================

float angle = 0;
float omega = 0;
float zeroAngle = 0;
float gyroBias = 0;
float rawAngle = 0;
bool imuValid = false;
bool calibrated = false;
bool calibrating = false;
constexpr int CAL_SAMPLES = 400;
int calCount = 0;
float calSumA = 0, calSumG = 0, calMinA = 0, calMaxA = 0;
float calFiltA = 0;   // angulo suavizado (~50 ms) solo para detectar movimiento en CAL

float iOut = 0;
float dFilt = 0;
float motorV = 0;
// Orden PWM firmada (no medicion electrica).
int pwmL = 0, pwmR = 0;
// CPR de rueda en cuadratura x4: 1440 medido. Confirmar con CPR 1440 1440
// en cada arranque; cero bloquea el PI hasta configurar.
float cprL = 0.0f, cprR = 0.0f;
constexpr uint32_t TELEMETRY_MS = 40;

bool armed = false;
bool hardFault = false;
bool armViaBT = false;

char reason[56] = "INICIO";

BluetoothSerial BT;

portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;

volatile int32_t encL = 0;
volatile int32_t encR = 0;

volatile uint8_t prevL = 0;
volatile uint8_t prevR = 0;

// Contadores diagnosticos: no modifican la estimacion de velocidad.
struct EncoderDiag {
  uint32_t edgeA, edgeB, invalid, same, plus, minus;
  uint8_t states;
};
volatile EncoderDiag diagL{}, diagR{};
int32_t diagBaseL=0, diagBaseR=0;
bool telemetryOn=true; // Solo tarea de comunicaciones.
bool searchOn=false;   // BUSCAR: monitor de angulo (solo tarea de comunicaciones).
// AUTOTRIM: aprende el angulo de equilibrio real mientras el robot esta armado.
bool autoTrim=false;
constexpr float AUTOTRIM_TAU = 6.0f;       // [s] con VEL: traspaso lento de la correccion de velocidad al TRIM
constexpr float AUTOTRIM_RATE = 0.4f;      // [grados/s] sin VEL, con la salida saturada
float trimLearned = 0;                      // ultimo TRIM aprendido (informativo)

// ==================================================
// SEGUIMIENTO DE LINEA (HY-S301, sensores D2..D7)
// ==================================================
// Curva medida el 20-12-2026 (docs/datos/curva_sensor_linea_20-12-2026.csv):
// error_medido = 1.375 * posicion_real - 4.07 mm, lineal entre -16 y +20 mm.
const int LINE_PINS[6] = {36, 39, 34, 35, 32, 33};   // D2..D7 (todos ADC1)
constexpr float LINE_SEP_MM = 12.0f;      // distancia entre sensores vecinos
constexpr float LINE_THRESH = 0.15f;      // bajo esto, el sensor cuenta como blanco
constexpr float LINE_SUM_MIN = 0.5f;      // suma minima para decir que ve la linea
constexpr float LINE_GAIN = 1.375f;       // mm medidos por mm reales
constexpr float LINE_OFFSET_MM = -4.07f;  // error medido con la linea en el centro
constexpr float LINE_LOST_S = 0.3f;       // linea perdida -> avance a cero
constexpr float LINE_N = 30.0f;           // filtro de la derivada [1/s]
constexpr int LCAL_SAMPLES = 600;         // 3 s a 200 Hz
int lineWhite[6] = {3485, 3519, 3577, 3626, 3617, 3573};
int lineBlack[6] = {4095, 4095, 4095, 4095, 4095, 4095};
int lineRaw[6] = {0};
float lineS[6] = {0};                     // 0 = blanco, 1 = negro
bool lineOn = false, lineSeen = false, lineHasPrev = false;
float linePos = 0, linePrev = 0, lineDer = 0, lineU = 0, lineLost = 0;   // m, m/s, V, s
float lineKp = 3.0f, lineKd = 4.5f, lineMax = 0.5f;   // informe: 3 V/m, 4.5 V*s/m, +-0.5 V
int lineSign = 1;
bool lcalActive = false;
int lcalCount = 0, lcalMin[6], lcalMax[6];


DRAM_ATTR static int8_t qtab[16] = {
   0,  1, -1,  0,
  -1,  0,  0,  1,
   1,  0,  0, -1,
   0, -1,  1,  0
};

struct Snapshot {
  float p, i, d, trim, ang, gyro, v;
  float up, ui, ud, rawAng, offsetAng;
  float cprLeft, cprRight, speedLeft, speedRight, speedAvg, target, ramp, tilt;
  float vkp, vki, maxAng, trimBase;
  float gainLeft, gainRight;
  int minLeft, minRight, slew, signL, signR;
  bool test, vel, encOK, speedOK, autoT;
  int32_t l, r;
  int pwmL, pwmR;
  uint32_t timeUs;
  bool arm, fatal, imuOK, calOK, calActive;
  float acc[3], gyr[3];   // lectura cruda MPU: g y grados/s (diagnostico IMU)
  // Seguimiento de linea
  float lineS[6], linePosMm, lineDer, lineU, lineKp, lineKd, lineMax;
  int lineRaw[6], lineWhite[6], lineBlack[6], lineSign;
  bool lineOn, lineSeen, lcal;
  char status[56];
};

struct IMU {
  float a[3];
  float g[3];
};
IMU lastImu{};          // ultima lectura valida (solo tarea de control)
bool imuRawOn=false;    // IMU 1/0: monitor de ejes crudos (solo tarea de comunicaciones)
bool lineMonOn=false;   // LMON 1/0: monitor del sensor de linea (solo tarea de comunicaciones)

enum Kind {
  ARM, CAL, P, I, D, PID, TRIM, RESET_PID,
  CPR_CFG, ESIGN, VEL, VOFF, VPI, MAXANG, DEAD, GAIN, RAMP, TEST, ATRIM,
  LINE, LCAL, LPD, LSIGN
};

struct Command {
  Kind kind;
  float a, b, c;
  bool viaBT;
};

struct Input {
  char buf[80];
  size_t len = 0;
  bool overflow = false;
};

Snapshot snap{};

bool stopRequest = false;
bool btConnected = false;
bool btOK = false;

uint32_t commAlive = 0;
uint32_t nextTick = 0;
uint32_t lastTick = 0;

QueueHandle_t commandQueue = nullptr;

// ==================================================
// FUNCIONES AUXILIARES
// ==================================================

float clip(float x, float lo, float hi) {
  return fminf(hi, fmaxf(lo, x));
}

// ==================================================
// ENCODERS
// ==================================================

uint8_t IRAM_ATTR encState(int a, int b) {
  return (digitalRead(a) << 1) | digitalRead(b);
}

void IRAM_ATTR isrL() {

  portENTER_CRITICAL_ISR(&mux);

  uint8_t n = encState(EA_L, EB_L);

  uint8_t changed = prevL ^ n;
  if (changed & 2) ++diagL.edgeA;
  if (changed & 1) ++diagL.edgeB;
  if (changed==3) ++diagL.invalid;
  if (!changed) ++diagL.same;
  diagL.states |= (1U << n);
  int8_t step = qtab[(prevL << 2) | n];
  if (step>0) ++diagL.plus;
  if (step<0) ++diagL.minus;
  encL += step;
  prevL = n;

  portEXIT_CRITICAL_ISR(&mux);
}

void IRAM_ATTR isrR() {

  portENTER_CRITICAL_ISR(&mux);

  uint8_t n = encState(EA_R, EB_R);

  uint8_t changed = prevR ^ n;
  if (changed & 2) ++diagR.edgeA;
  if (changed & 1) ++diagR.edgeB;
  if (changed==3) ++diagR.invalid;
  if (!changed) ++diagR.same;
  diagR.states |= (1U << n);
  int8_t step = qtab[(prevR << 2) | n];
  if (step>0) ++diagR.plus;
  if (step<0) ++diagR.minus;
  encR += step;
  prevR = n;

  portEXIT_CRITICAL_ISR(&mux);
}

// ==================================================
// VELOCIDAD POR ENCODERS (cada 20 ms, usando dt medido)
// ==================================================
void resetSpeedEstimate() {
  speedSeeded = false;
  speedValid = false;
  speedL = speedR = speedMean = 0;
  badSpeed = 0;
}

void updateSpeed(uint32_t now) {
  if (speedSeeded && now - speedLast < SPEED_US) return;
  int32_t l, r;
  portENTER_CRITICAL(&mux);
  l = encL * ENC_L_SIGN;
  r = encR * ENC_R_SIGN;
  portEXIT_CRITICAL(&mux);
  if (!speedSeeded) {
    speedCountL = l; speedCountR = r; speedLast = now;
    speedSeeded = true;
    return;
  }
  float dt = (now - speedLast) * 1e-6f;
  int64_t dl = (int64_t)l - speedCountL, dr = (int64_t)r - speedCountR;
  speedLast = now; speedCountL = l; speedCountR = r;
  if (cprL <= 0 || cprR <= 0) {
    speedValid = false;
    return;
  }
  constexpr float wheelCirc = 3.14159265358979323846f * WHEEL_DIAMETER;
  float left = wheelCirc * dl / (cprL * dt);
  float right = wheelCirc * dr / (cprR * dt);
  // Rechazar picos fisicamente sospechosos (300 rpm nominal ~0.50 m/s).
  if (!isfinite(left) || !isfinite(right) || fabsf(left)>1.2f || fabsf(right)>1.2f || dt>0.15f) {
    if (badSpeed < 255) ++badSpeed;
    speedValid = false;
    return;
  }
  badSpeed = 0;
  // Filtro de primer orden; constante de tiempo 60 ms.
  float a = dt/(0.06f+dt);
  speedL += a*(left-speedL);
  speedR += a*(right-speedR);
  speedMean = 0.5f*(speedL+speedR);
  speedValid = true;
}

void resetVelocityControl() {
  velRamp = velI = velTilt = 0;
  velTarget = 0;
  refDeg = trimDeg;
}

void updateVelocityControl(float dt) {
  if (!velMode) {
    refDeg = trimDeg;
    velTilt = 0;
    return;
  }
  // Rampa de velocidad objetivo, no de la correccion de equilibrio.
  velRamp += clip(velTarget-velRamp, -SPEED_RAMP*dt, SPEED_RAMP*dt);
  if (speedValid) {
    float err = velRamp-speedMean;
    float lo = fmaxf(-maxTilt, -5.0f-trimDeg);
    float hi = fminf(maxTilt, 5.0f-trimDeg);
    float dI = velKi*err*dt;
    float cand = clip(velI+dI,-maxTilt,maxTilt);
    float req = velKp*err+cand;
    if (!((req>hi && dI>0) || (req<lo && dI<0))) velI=cand;
    velTilt=clip(velKp*err+velI,lo,hi);
  }
  refDeg = clip(trimDeg+velTilt,-5.0f,5.0f);
}

// ==================================================
// SENSOR DE LINEA
// ==================================================

void resetLineFilter() {
  lineHasPrev = false;
  lineDer = 0;
  lineU = 0;
  lineLost = 0;
}

// Lee los 6 sensores, los normaliza con la calibracion y calcula la posicion
// real de la linea [m] respecto del centro del sensor (corrigiendo ganancia y desfase).
void readLine(float dt) {
  float sum = 0, weighted = 0;
  for (int i = 0; i < 6; i++) {
    int raw = analogRead(LINE_PINS[i]);
    lineRaw[i] = raw;
    int span = lineBlack[i] - lineWhite[i];
    float v = span > 0 ? (float)(raw - lineWhite[i]) / span : 0;
    v = clip(v, 0, 1);
    if (v < LINE_THRESH) v = 0;
    lineS[i] = v;
    weighted += (i - 2.5f) * LINE_SEP_MM * v;
    sum += v;
  }
  lineSeen = sum > LINE_SUM_MIN;
  if (!lineSeen) {
    lineHasPrev = false;
    lineDer = 0;
    lineLost += dt;
    return;
  }
  float measured = weighted / sum;
  float x = (measured - LINE_OFFSET_MM) / LINE_GAIN * 0.001f;
  if (lineHasPrev) {
    float a = dt * LINE_N / (1 + dt * LINE_N);
    lineDer += a * ((x - linePrev) / dt - lineDer);
  } else {
    lineDer = 0;
  }
  linePrev = x;
  linePos = x;
  lineHasPrev = true;
  lineLost = 0;
}

// LCAL: 3 s con el robot sostenido, deslizando la tira sobre blanco y sobre la linea.
void lineCalibrationStep() {
  for (int i = 0; i < 6; i++) {
    lcalMin[i] = min(lcalMin[i], lineRaw[i]);
    lcalMax[i] = max(lcalMax[i], lineRaw[i]);
  }
  if (++lcalCount < LCAL_SAMPLES) return;
  lcalActive = false;
  int weakest = 4095;
  for (int i = 0; i < 6; i++) {
    weakest = min(weakest, lcalMax[i] - lcalMin[i]);
    lineWhite[i] = lcalMin[i];
    lineBlack[i] = max(lcalMax[i], lcalMin[i] + 200);
  }
  resetLineFilter();
  snprintf(reason, sizeof(reason), weakest < 200 ? "LCAL debil: algun sensor no vio la linea"
                                                 : "LCAL OK: ver STATUS");
}

// ==================================================
// COMUNICACION MPU6050
// ==================================================

bool writeReg(uint8_t reg, uint8_t val) {

  Wire.beginTransmission(MPU);

  Wire.write(reg);
  Wire.write(val);

  return Wire.endTransmission() == 0;
}

bool readRegs(uint8_t reg, uint8_t *data, size_t n) {

  Wire.beginTransmission(MPU);
  Wire.write(reg);

  if (Wire.endTransmission(false) != 0) {
    return false;
  }

  if (Wire.requestFrom((uint8_t)MPU, n, true) != n) {
    return false;
  }

  for (size_t j = 0; j < n; j++) {

    int v = Wire.read();

    if (v < 0) {
      return false;
    }

    data[j] = (uint8_t)v;
  }

  return true;
}

int16_t raw16(uint8_t *p) {

  return (int16_t)(
    (uint16_t(p[0]) << 8) | p[1]
  );
}

bool readIMU(IMU &m) {

  uint8_t b[14];

  if (!readRegs(0x3B, b, 14)) {
    return false;
  }

  for (int j = 0; j < 3; j++) {

    m.a[j] =
      raw16(b + 2 * j) / 16384.0f;

    m.g[j] =
      raw16(b + 8 + 2 * j) / 65.5f * DEG;
  }

  return true;
}

float norm3(const float *v) {

  return sqrtf(
    v[0] * v[0] +
    v[1] * v[1] +
    v[2] * v[2]
  );
}

float accelAngle(const IMU &m) {

  return atan2f(
    -FWD_SIGN * m.a[FWD_AXIS],
    UP_SIGN * m.a[UP_AXIS]
  );
}

float pitchGyro(const IMU &m) {

  const int axis = 3 - FWD_AXIS - UP_AXIS;

  const int crossSign =
    ((UP_AXIS + 1) % 3 == FWD_AXIS) ? 1 : -1;

  return
    crossSign *
    UP_SIGN *
    FWD_SIGN *
    m.g[axis];
}

bool initIMU() {

  if (!Wire.begin(SDA_PIN, SCL_PIN, 100000)) {
    return false;
  }

  Wire.setTimeOut(3);

  uint8_t id = 0;
  bool found = false;
  const uint8_t addresses[] = {0x68, 0x69};
  for (uint8_t addr : addresses) {
    MPU = addr;
    if (readRegs(0x75, &id, 1) &&
        (id == 0x68 || id == 0x72)) {
      found = true;
      break;
    }
  }
  if (!found) return false;
  Serial.printf("MPU detectado en 0x%02X; WHO_AM_I = 0x%02X\n", MPU, id);

  if (!writeReg(0x6B, 1)) {
    return false;
  }

  delay(100);

  return
    writeReg(0x1A, 3) &&
    writeReg(0x19, 4) &&
    writeReg(0x1B, 0x08) &&
    writeReg(0x1C, 0);
}

// ==================================================
// CALIBRACION MPU6050
// ==================================================

// Una muestra por ciclo de control: sigue enviando telemetria durante CAL.
void resetCalibrationSamples() {
  calCount = 0;
  calSumA = calSumG = 0;
  calMinA = 10;
  calMaxA = -10;
}

void calibrationStep(const IMU &m) {
  float a = accelAngle(m);
  float n = norm3(m.a);
  if (n < 0.85f || n > 1.15f || norm3(m.g) > 0.15f ||
      fabsf(a) > 15 * DEG) {
    calibrating = false;
    calibrated = false;
    snprintf(reason, sizeof(reason), "CAL fallida: vertical e inmovil; repetir CAL");
    return;
  }
  calSumA += a;
  calSumG += pitchGyro(m);
  // El ruido del acelerometro (clon 0x72) supera 2 deg pico a pico en 400 muestras crudas
  // aunque el robot este quieto: el limite de 2 deg se aplica a un angulo suavizado
  // (tau ~50 ms), que sigue detectando cualquier movimiento real de la mano.
  calFiltA = (calCount == 0) ? a : calFiltA + 0.1f * (a - calFiltA);
  calMinA = fminf(calMinA, calFiltA);
  calMaxA = fmaxf(calMaxA, calFiltA);
  if (calMaxA - calMinA > 2 * DEG) {
    calibrating = false;
    calibrated = false;
    snprintf(reason, sizeof(reason), "CAL fallida: movimiento; repetir CAL");
    return;
  }
  if (++calCount >= CAL_SAMPLES) {
    zeroAngle = calSumA / CAL_SAMPLES;
    gyroBias = calSumG / CAL_SAMPLES;
    angle = a - zeroAngle;
    omega = pitchGyro(m) - gyroBias;
    trimDeg = 0;
    refDeg = 0;
    dFilt = 0;
    calibrating = false;
    calibrated = true;
    snprintf(reason, sizeof(reason), "CAL OK; enviar ARM");
  }
}

// ==================================================
// PWM
// ==================================================

bool initPWM() {

#if ESP_ARDUINO_VERSION_MAJOR >= 3

  bool a = ledcAttach(PWMA, 20000, 8);
  bool b = ledcAttach(PWMB, 20000, 8);

  return a && b;

#else

  if (
    ledcSetup(0, 20000, 8) <= 0 ||
    ledcSetup(1, 20000, 8) <= 0
  ) {
    return false;
  }

  ledcAttachPin(PWMA, 0);
  ledcAttachPin(PWMB, 1);

  return true;

#endif
}

void pwm(int pin, int duty) {

#if ESP_ARDUINO_VERSION_MAJOR >= 3

  ledcWrite(pin, duty);

#else

  ledcWrite(pin == PWMA ? 0 : 1, duty);

#endif
}

// ==================================================
// CONTROL DE MOTORES
// ==================================================

void motor(
  int p,
  int a,
  int b,
  float v,
  int sign
) {

  v = clip(v * sign, -VM, VM);

  int duty = lroundf(
    fabsf(v) / VM * PWM_MAX
  );

  static int oldA = 0;
  static int oldB = 0;

  int &old = p == PWMA ? oldA : oldB;

  int dir = duty == 0 ? 0 : (v > 0 ? 1 : -1);

  if (dir != old) {

    pwm(p, 0);

    digitalWrite(a, dir > 0);
    digitalWrite(b, dir < 0);

    old = dir;
  }

  pwm(p, duty);
  if (p == PWMA) pwmL = dir * duty;
  else pwmR = dir * duty;
}

// El comando TEST usa PWM crudo, sin compensacion.
void driveRaw(int l, int r) {
  motor(PWMA, AIN1, AIN2, VM*l/PWM_MAX, MOTOR_L_SIGN);
  motor(PWMB, BIN1, BIN2, VM*r/PWM_MAX, MOTOR_R_SIGN);
}

int pwmCompensado(float v, int minimo, float ganancia) {
  float mag = clip(fabsf(v)/VM*PWM_MAX*ganancia,0,PWM_MAX);
  if (mag < 0.5f) return 0;
  int duty = lroundf(minimo + (PWM_MAX-minimo)*mag/PWM_MAX);
  return v>0 ? duty : -duty;
}

int stepPWM(int actual,int objetivo) {
  if (slewPWM>=255) return objetivo;
  int paso=slewPWM;
  if ((actual>0 && objetivo<0)||(actual<0 && objetivo>0)) paso=(paso>2?paso/3:1);
  int diff=objetivo-actual;
  if (diff>paso) return actual+paso;
  if (diff<-paso) return actual-paso;
  return objetivo;
}

// vl, vr: voltaje de cada rueda. Para girar: vl = u + u_d, vr = u - u_d.
void drive(float vl, float vr) {
  if (!armed) { rampPWM_L=rampPWM_R=0; driveRaw(0,0); return; }
  rampPWM_L=stepPWM(rampPWM_L,pwmCompensado(vl,deadL,gainL));
  rampPWM_R=stepPWM(rampPWM_R,pwmCompensado(vr,deadR,gainR));
  driveRaw(rampPWM_L,rampPWM_R);
}

// ==================================================
// PROTECCIONES
// ==================================================

void disarm(const char *why) {

  digitalWrite(STBY, LOW);

  armed = false;
  testing = false;
  rampPWM_L = rampPWM_R = 0;
  driveRaw(0,0);
  resetVelocityControl();
  resetLineFilter();

  motorV = 0;
  iOut = 0;
  dFilt = 0;

  snprintf(reason, sizeof(reason), "%s", why);
}

void fault(const char *why) {

  disarm(why);

  hardFault = true;
  calibrating = false;
}

void publish() {

  portENTER_CRITICAL(&mux);

  snap.p = kp;
  snap.i = ki;
  snap.d = kd;
  snap.trim = refDeg;
  snap.trimBase = trimDeg;
  snap.cprLeft = cprL; snap.cprRight = cprR;
  snap.signL = ENC_L_SIGN; snap.signR = ENC_R_SIGN;
  snap.speedLeft = speedL; snap.speedRight = speedR; snap.speedAvg = speedMean;
  snap.target = velTarget; snap.ramp = velRamp; snap.tilt = velTilt;
  snap.vkp = velKp; snap.vki = velKi; snap.maxAng = maxTilt;
  snap.minLeft=deadL; snap.minRight=deadR; snap.slew=slewPWM;
  snap.gainLeft=gainL; snap.gainRight=gainR;
  snap.test=testing; snap.vel=velMode; snap.encOK=encConfirmed; snap.speedOK=speedValid;
  snap.autoT=autoTrim;

  snap.ang = angle / DEG;
  snap.rawAng = rawAngle / DEG;
  snap.offsetAng = calibrated ? zeroAngle / DEG : 0;
  snap.imuOK = imuValid;
  snap.calOK = calibrated;
  snap.calActive = calibrating;
  snap.gyro = omega / DEG;
  snap.v = motorV;
  for (int j = 0; j < 3; j++) {
    snap.acc[j] = lastImu.a[j];
    snap.gyr[j] = lastImu.g[j] / DEG;
  }
  for (int j = 0; j < 6; j++) {
    snap.lineS[j] = lineS[j];
    snap.lineRaw[j] = lineRaw[j];
    snap.lineWhite[j] = lineWhite[j];
    snap.lineBlack[j] = lineBlack[j];
  }
  snap.linePosMm = linePos * 1000;
  snap.lineDer = lineDer;
  snap.lineU = lineU;
  snap.lineKp = lineKp; snap.lineKd = lineKd; snap.lineMax = lineMax;
  snap.lineSign = lineSign;
  snap.lineOn = lineOn; snap.lineSeen = lineSeen; snap.lcal = lcalActive;

  snap.l = encL * ENC_L_SIGN;
  snap.r = encR * ENC_R_SIGN;
  snap.pwmL = (armed || testing) ? pwmL : 0;
  snap.pwmR = (armed || testing) ? pwmR : 0;
  snap.timeUs = micros();

  snap.arm = armed;
  snap.fatal = hardFault;

  memcpy(snap.status, reason, sizeof(reason));

  snap.up = armed ? kp * (angle - refDeg * DEG) : 0;

  snap.ui = armed ? iOut : 0;

  snap.ud = armed ? kd * dFilt : 0;
  portEXIT_CRITICAL(&mux);
}

// ==================================================
// APLICAR COMANDOS PID
// ==================================================

void applyCommand(const Command &c) {
  if (c.kind == CPR_CFG || c.kind == ESIGN || c.kind == DEAD || c.kind == GAIN || c.kind == RAMP) {
    if (armed || testing || calibrating) {
      snprintf(reason,sizeof(reason),"CONFIG rechazada: enviar STOP"); return;
    }
    if(c.kind==CPR_CFG){ cprL=c.a; cprR=c.b; resetSpeedEstimate(); velMode=false; }
    if(c.kind==ESIGN){ ENC_L_SIGN=(int)c.a; ENC_R_SIGN=(int)c.b; encConfirmed=true; resetSpeedEstimate(); velMode=false; }
    if(c.kind==DEAD){deadL=(int)c.a; deadR=(int)c.b;}
    if(c.kind==GAIN){gainL=c.a; gainR=c.b;}
    if(c.kind==RAMP){slewPWM=(int)c.a;}
    snprintf(reason,sizeof(reason),"CONFIG OK");
    return;
  }
  if (c.kind == VEL) {
    if (!encConfirmed || cprL<=0 || cprR<=0 || !speedValid || testing || calibrating) {
      snprintf(reason,sizeof(reason),"VEL rechazado: CPR, ESIGN y encoders validos"); return;
    }
    if (!armed && fabsf(c.a)>0.0001f) {
      snprintf(reason,sizeof(reason),"VEL no cero: enviar ARM primero"); return;
    }
    if (!velMode) { resetVelocityControl(); iOut=0; }
    velMode=true; velTarget=c.a;
    snprintf(reason,sizeof(reason),"VEL OK");
    return;
  }
  if (c.kind == LINE) {
    lineOn = c.a > 0.5f;
    resetLineFilter();
    snprintf(reason,sizeof(reason), lineOn ? "LINEA ON: siguiendo la linea" : "LINEA OFF");
    return;
  }
  if (c.kind == LPD) {
    lineKp=c.a; lineKd=c.b; lineMax=c.c;
    snprintf(reason,sizeof(reason),"LINEA PD: Kp=%.2f Kd=%.2f max=%.2f V",lineKp,lineKd,lineMax);
    return;
  }
  if (c.kind == LSIGN) {
    lineSign=(int)c.a;
    snprintf(reason,sizeof(reason),"LINEA signo=%d",lineSign);
    return;
  }
  if (c.kind == LCAL) {
    if (armed || testing || calibrating) {
      snprintf(reason,sizeof(reason),"LCAL rechazada: enviar STOP"); return;
    }
    for (int i = 0; i < 6; i++) { lcalMin[i] = 4095; lcalMax[i] = 0; }
    lcalCount = 0;
    lcalActive = true;
    snprintf(reason,sizeof(reason),"LCAL: deslizar sobre blanco y linea (3 s)");
    return;
  }
  if (c.kind == VOFF) {
    velMode=false; resetVelocityControl(); iOut=0;
    snprintf(reason,sizeof(reason),"VEL OFF: solo PID angular");
    return;
  }
  if (c.kind == VPI || c.kind == MAXANG) {
    if (c.kind==VPI){velKp=c.a; velKi=c.b; velI=0;}
    else maxTilt=c.a;
    snprintf(reason,sizeof(reason),"VELOCIDAD configurada");
    return;
  }
  if (c.kind == ATRIM) {
    autoTrim = c.a > 0.5f;
    snprintf(reason,sizeof(reason), autoTrim ? "AUTOTRIM ON: TRIM se ajusta solo"
                                             : "AUTOTRIM OFF: TRIM=%.2f", trimDeg);
    return;
  }
  if (c.kind == TEST) {
    if (armed || testing || calibrating || !calibrated || !imuValid ||
        fabsf(angle)>ARM_LIMIT || fabsf(omega)>0.3f) {
      snprintf(reason,sizeof(reason),"TEST rechazado: STOP, CAL, vertical"); return;
    }
    bool connected;
    portENTER_CRITICAL(&mux); connected=btConnected; portEXIT_CRITICAL(&mux);
    if(c.viaBT && !connected) return;
    armViaBT=c.viaBT;
    testing=true; testL=(int)c.a; testR=(int)c.b;
    testUntil=millis()+(uint32_t)c.c;
    digitalWrite(STBY,HIGH);
    driveRaw(testL,testR);
    snprintf(reason,sizeof(reason),"TEST activo: ruedas suspendidas");
    return;
  }
  if (c.kind == CAL) {
    if (hardFault || !imuValid) {
      snprintf(reason, sizeof(reason), "CAL rechazada: IMU o sistema no disponible");
      return;
    }
    disarm("CAL: mantener vertical e inmovil");
    calibrated = false;
    calibrating = true;
    zeroAngle = 0;
    gyroBias = 0;
    angle = rawAngle;
    resetCalibrationSamples();
    return;
  }

  if (c.kind == ARM) {

    if (hardFault) {

      snprintf(
        reason, sizeof(reason),
        "FALLO: reiniciar"
      );

      return;
    }

    if (armed) return;
    if (testing) {
      snprintf(reason,sizeof(reason),"ARM rechazado: TEST activo"); return;
    }
    if (lcalActive) {
      snprintf(reason,sizeof(reason),"ARM rechazado: LCAL activo"); return;
    }
    if (velMode && (!encConfirmed || !speedValid || cprL<=0 || cprR<=0)) {
      snprintf(reason,sizeof(reason),"ARM rechazado: velocidad no valida"); return;
    }
    if (!calibrated || calibrating || !imuValid) {
      snprintf(reason, sizeof(reason), "ARM rechazado: enviar CAL primero");
      return;
    }

    if (
      fabsf(angle - trimDeg * DEG) > ARM_LIMIT ||
      fabsf(omega) > 0.3f
    ) {

      snprintf(
        reason, sizeof(reason),
        "ARM rechazado: vertical e inmovil"
      );

      return;
    }

    bool connected;

    portENTER_CRITICAL(&mux);
    connected = btConnected;
    portEXIT_CRITICAL(&mux);

    if (c.viaBT && !connected) {
      return;
    }

    iOut = 0;
    dFilt = omega;
    motorV = 0;
    resetVelocityControl();

    armViaBT = c.viaBT;
    armed = true;

    digitalWrite(STBY, HIGH);

    snprintf(
      reason, sizeof(reason),
      "EQUILIBRIO"
    );

    return;
  }

  switch (c.kind) {

    case P:
      kp = c.a;
      break;

    case I:
      ki = c.a;

      if (ki == 0) {
        iOut = 0;
      }
      break;

    case D:
      kd = c.a;
      break;

    case PID:

      kp = c.a;
      ki = c.b;
      kd = c.c;

      if (ki == 0) {
        iOut = 0;
      }

      break;

    case TRIM:
      trimDeg = c.a;
      if (!velMode || !armed) refDeg=trimDeg;
      break;

    case RESET_PID:

      kp = KP_DEFAULT;
      ki = KI_DEFAULT;
      kd = KD_DEFAULT;
      iOut = 0;
      trimDeg = 0;
      resetVelocityControl();
      break;

    default:
      break;
  }

  if (!hardFault) {

    snprintf(
      reason, sizeof(reason),
      "PID actualizado"
    );
  }
}

// ==================================================
// VALIDACION DE COMANDOS
// ==================================================

bool inRange(float v, float lo, float hi) {

  return isfinite(v) && v >= lo && v <= hi;
}

bool parseFloat(char *s, float &v) {

  if (!s) {
    return false;
  }

  char *end;

  v = strtof(s, &end);

  return end != s &&
         *end == '\0' &&
         isfinite(v);
}

// ==================================================
// AYUDA
// ==================================================

void help(Stream &s) {

  s.println("========== COMANDOS ==========");

  s.println("CAL o CALIBRAR: calibrar cuando este vertical e inmovil");
  s.println("ARM: activar equilibrio solo tras CAL OK");
  s.println("STOP: detener motores");

  s.println("P 16.5: cambiar proporcional");
  s.println("I 450: cambiar integral");
  s.println("D 0.03: cambiar derivativo");

  s.println("PID 16.5 450 0.03: cambiar los tres");

  s.println("TRIM 0.0: ajustar angulo");
  s.println("RESET: ganancias iniciales");
  s.println("STATUS: mostrar estado");
  s.println("CPR n [nR]: cuentas por vuelta de rueda; STOP");
  s.println("ESIGN -1 1: confirmar signos respecto al PWM positivo; STOP");
  s.println("VEL 0: activar PI velocidad a cero; VEL 0.05: avance m/s");
  s.println("VOFF: desactivar PI velocidad; VPI 9 3.14: ganancias externas");
  s.println("MAXANG 2: limite inclinacion externa (grados)");
  s.println("DEAD 18 27: PWM minimo L/R; GAIN 1 1: factor L/R");
  s.println("RAMP 255: sin rampa; 25: limitar pasos PWM por 5 ms");
  s.println("TEST 60 60 1000: PWM crudo L/R, ms; STOP, CAL, ruedas al aire");
  s.println("Sin CPR, usar CPS_L/R; RPMValidas=0");
  s.println("ENC: diagnostico de canales A/B e invalidos");
  s.println("EZERO: reiniciar solo contadores de diagnostico");
  s.println("TELEM 0: pausar graficas; TELEM 1: reanudar");
  s.println("BUSCAR 1: monitor de angulo para ubicar el equilibrio; BUSCAR 0: salir");
  s.println("IMU 1: ejes crudos del MPU (orientacion); IMU 0: salir");
  s.println("AUTOTRIM 1: con ARM, TRIM se ajusta solo al equilibrio real; AUTOTRIM 0: fijar");
  s.println("LINEA 1: seguir la linea (girar hacia ella); LINEA 0: apagar");
  s.println("LMON 1: monitor del sensor de linea; LMON 0: salir");
  s.println("LCAL: recalibrar sensor 3 s (STOP; deslizar sobre blanco y linea)");
  s.println("LPD 3 4.5 0.5: Kp [V/m], Kd [V*s/m], maximo [V] del PD de linea");
  s.println("LSIGN 1 o -1: invertir el sentido de giro hacia la linea");
  s.println("HELP: mostrar comandos");

  s.println("Rango P: 0 a 60");
  s.println("Rango I: 0 a 750");
  s.println("Rango D: 0 a 1");

  s.println("TRIM: -5 a 5 grados");

  s.println("Ajustes en RAM; reiniciar vuelve a valores de entrega.");
  s.println("Confirmar CAL, ESIGN -1 1, CPR 1440 1440 y VEL 0 antes de ARM.");
}

// ==================================================
// TELEMETRIA
// ==================================================

Snapshot getSnapshot() {
  Snapshot x;
  portENTER_CRITICAL(&mux);
  x = snap;
  portEXIT_CRITICAL(&mux);
  return x;
}

void reportStatus(Stream &s) {
  Snapshot x = getSnapshot();
  char b[620];
  snprintf(b, sizeof(b),
    "Kp=%.2f Ki=%.2f Kd=%.3f TRIM=%.2f | Angulo=%.3f Vorden=%.3f | "
    "L=%ld R=%ld PWM_L=%d PWM_R=%d CPR_L=%.1f CPR_R=%.1f | "
    "Bruto=%.3f Offset=%.3f IMU=%d CAL=%d | ESIGN=%d,%d EncOK=%d "
    "VEL=%d VPI=%.2f,%.2f MAXANG=%.2f DEAD=%d,%d GAIN=%.2f,%.2f RAMP=%d AUTOTRIM=%d | %s | %s",
    x.p, x.i, x.d, x.trimBase, x.ang, x.v,
    (long)x.l, (long)x.r, x.pwmL, x.pwmR, x.cprLeft, x.cprRight,
    x.rawAng, x.offsetAng, (int)x.imuOK, (int)x.calOK,
    x.signL,x.signR,(int)x.encOK,(int)x.vel,x.vkp,x.vki,x.maxAng,
    x.minLeft,x.minRight,x.gainLeft,x.gainRight,x.slew,(int)x.autoT,
    x.arm ? "ARMADO" : (x.test ? "TEST" : "PARADO"), x.status);
  s.println(b);
  snprintf(b, sizeof(b),
    "LINEA=%d LPD=%.2f,%.2f,%.2f LSIGN=%d | blanco=%d,%d,%d,%d,%d,%d negro=%d,%d,%d,%d,%d,%d",
    (int)x.lineOn, x.lineKp, x.lineKd, x.lineMax, x.lineSign,
    x.lineWhite[0], x.lineWhite[1], x.lineWhite[2], x.lineWhite[3], x.lineWhite[4], x.lineWhite[5],
    x.lineBlack[0], x.lineBlack[1], x.lineBlack[2], x.lineBlack[3], x.lineBlack[4], x.lineBlack[5]);
  s.println(b);
}

void report(Stream &s, const Snapshot &x, float cpsL, float cpsR) {
  // CPS: cuentas de cuadratura por segundo, con dt real.
  // Confirmar que los signos correspondan al sentido fisico de avance.
  bool rpmValidas = x.cprLeft > 0 && x.cprRight > 0;
  float rpmL = rpmValidas ? 60.0f * cpsL / x.cprLeft : 0.0f;
  float rpmR = rpmValidas ? 60.0f * cpsR / x.cprRight : 0.0f;
  char b[800];
  snprintf(b, sizeof(b),
    "Angulo:%.3f\tReferencia:%.3f\tP:%.3f\tI:%.3f\tD:%.3f"
    "\tVoltaje:%.3f\tGiro:%.3f\tPWM_L:%d\tPWM_R:%d"
    "\tCuenta_L:%ld\tCuenta_R:%ld\tCPS_L:%.1f\tCPS_R:%.1f"
    "\tRPM_L:%.2f\tRPM_R:%.2f\tRPMValidas:%d\tArm:%d\tFallo:%d\tt_ms:%lu"
    "\tAnguloBruto:%.3f\tOffset:%.3f\tIMU_OK:%d\tCalibrado:%d\tCalibrando:%d"
    "\tVel_L:%.3f\tVel_R:%.3f\tVel:%.3f\tVelRef:%.3f\tVelCmd:%.3f\tInclinacionVel:%.3f"
    "\tVelOn:%d\tVelOK:%d\tTest:%d"
    "\tLinea_mm:%.2f\tLineaVe:%d\tLineaU:%.3f\tLineaOn:%d",
    x.ang, x.trim, x.up, x.ui, x.ud, x.v, x.gyro,
    x.pwmL, x.pwmR, (long)x.l, (long)x.r, cpsL, cpsR,
    rpmL, rpmR, (int)rpmValidas, (int)x.arm, (int)x.fatal,
    (unsigned long)(x.timeUs / 1000UL),
    x.rawAng, x.offsetAng, (int)x.imuOK, (int)x.calOK, (int)x.calActive,
    x.speedLeft,x.speedRight,x.speedAvg,x.ramp,x.target,x.tilt,
    (int)x.vel,(int)x.speedOK,(int)x.test,
    x.lineSeen ? x.linePosMm : 0.0f, (int)x.lineSeen, x.lineU, (int)x.lineOn);
  s.println(b);
}

// Diagnostico independiente de los canales A/B.
void resetEncoderDiag() {
  portENTER_CRITICAL(&mux);
  diagL.edgeA=diagL.edgeB=diagL.invalid=diagL.same=diagL.plus=diagL.minus=0;
  diagR.edgeA=diagR.edgeB=diagR.invalid=diagR.same=diagR.plus=diagR.minus=0;
  diagL.states=1U<<prevL; diagR.states=1U<<prevR;
  diagBaseL=encL; diagBaseR=encR;
  portEXIT_CRITICAL(&mux);
}

void reportEncoderDiag(Stream &s) {
  EncoderDiag l{},r{};
  int32_t dl,dr;
  uint8_t pl,pr;
  portENTER_CRITICAL(&mux);
  l={diagL.edgeA,diagL.edgeB,diagL.invalid,diagL.same,diagL.plus,diagL.minus,diagL.states};
  r={diagR.edgeA,diagR.edgeB,diagR.invalid,diagR.same,diagR.plus,diagR.minus,diagR.states};
  dl=(int32_t)((int64_t)encL-diagBaseL);
  dr=(int32_t)((int64_t)encR-diagBaseR);
  pl=prevL; pr=prevR;
  portEXIT_CRITICAL(&mux);
  char b[220];
  snprintf(b,sizeof(b),
    "ENC_L A=%u B=%u invalid=%u same=%u +%u -%u estados=0x%X AB=%u%u delta=%ld",
    (unsigned)l.edgeA,(unsigned)l.edgeB,(unsigned)l.invalid,(unsigned)l.same,
    (unsigned)l.plus,(unsigned)l.minus,(unsigned)l.states,(unsigned)(pl>>1),(unsigned)(pl&1),(long)dl);
  s.println(b);
  snprintf(b,sizeof(b),
    "ENC_R A=%u B=%u invalid=%u same=%u +%u -%u estados=0x%X AB=%u%u delta=%ld",
    (unsigned)r.edgeA,(unsigned)r.edgeB,(unsigned)r.invalid,(unsigned)r.same,
    (unsigned)r.plus,(unsigned)r.minus,(unsigned)r.states,(unsigned)(pr>>1),(unsigned)(pr&1),(long)dr);
  s.println(b);
}

// ==================================================
// INTERPRETACION DE COMANDOS
// ==================================================

void parseCommand(
  char *line,
  Stream &s,
  bool viaBT
) {

  char *save = nullptr;

  // Copia del texto recibido, para mostrarlo si el comando se rechaza.
  char orig[64];
  snprintf(orig, sizeof(orig), "%s", line);

  // Aceptar coma decimal (teclado en espanol): "PID 16,5 450 0,1" = "PID 16.5 450 0.1".
  // Los argumentos se separan solo con espacios, asi que la coma no tiene otro uso.
  for (char *j = line; *j; j++) {
    if (*j == ',') *j = '.';
  }

  char *op = strtok_r(line, " \t", &save);

  if (!op) {
    return;
  }

  for (char *j = op; *j; j++) {

    *j = toupper((unsigned char)*j);
  }

  char *a = strtok_r(nullptr, " \t", &save);
  char *b = strtok_r(nullptr, " \t", &save);
  char *c = strtok_r(nullptr, " \t", &save);

  if (strtok_r(nullptr, " \t", &save)) {

    s.println("ERROR: demasiados argumentos");

    return;
  }

  if (!a && !strcmp(op, "STOP")) {

    xQueueReset(commandQueue);

    portENTER_CRITICAL(&mux);

    stopRequest = true;

    portEXIT_CRITICAL(&mux);

    s.println("STOP solicitado");

    return;
  }

  if (!a && !strcmp(op, "HELP")) {

    help(s);

    return;
  }

  if (!a && !strcmp(op, "STATUS")) {
    reportStatus(s);
    return;
  }
  if (!a && !strcmp(op,"ENC")) {
    reportEncoderDiag(s);
    return;
  }
  if (!a && !strcmp(op,"EZERO")) {
    Snapshot x=getSnapshot();
    if(x.arm || x.test){s.println("ERROR: enviar STOP antes de EZERO");return;}
    resetEncoderDiag();
    s.println("OK: diagnostico encoder reiniciado");
    return;
  }
  if (!b && a && !strcmp(op,"TELEM") && (!strcmp(a,"0") || !strcmp(a,"1"))) {
    telemetryOn=strcmp(a,"1")==0;
    s.println(telemetryOn?"TELEM ON":"TELEM OFF");
    return;
  }
  if (!b && a && !strcmp(op,"BUSCAR") && (!strcmp(a,"0") || !strcmp(a,"1"))) {
    searchOn=strcmp(a,"1")==0;
    if (searchOn) {
      telemetryOn=false;
      s.println("BUSCAR ON: sostener el robot sobre sus ruedas e inclinarlo de a poco.");
      s.println("El punto de equilibrio es donde casi se sostiene solo y 'quieto=SI'.");
      s.println("Antes de CAL: mantenerlo ahi y enviar CAL. Despues de CAL, el angulo ahi debe ser ~0.");
    } else s.println("BUSCAR OFF");
    return;
  }
  if (!b && a && !strcmp(op,"IMU") && (!strcmp(a,"0") || !strcmp(a,"1"))) {
    imuRawOn=strcmp(a,"1")==0;
    if (imuRawOn) {
      telemetryOn=false;
      s.println("IMU ON: ejes crudos. ax/ay/az en g (quieto: el eje vertical marca ~1), gx/gy/gz en grados/s.");
    } else s.println("IMU OFF");
    return;
  }
  if (!b && a && !strcmp(op,"LMON") && (!strcmp(a,"0") || !strcmp(a,"1"))) {
    lineMonOn=strcmp(a,"1")==0;
    if (lineMonOn) {
      telemetryOn=false;
      s.println("LMON ON: sensores 0=blanco 1=negro; linea en mm (+ hacia D7, - hacia D2).");
    } else s.println("LMON OFF");
    return;
  }
  if (getSnapshot().fatal) {
    s.println("FALLO: revisar hardware y reiniciar");
    return;
  }

  Command cmd{};
  cmd.viaBT = viaBT;

  bool ok = false;

  if (!a && !strcmp(op, "ARM")) {

    cmd.kind = ARM;
    ok = true;

  } else if (!a && (!strcmp(op, "CAL") || !strcmp(op, "CALIBRAR") || !strcmp(op, "CALIBRATE"))) {
    cmd.kind = CAL;
    ok = true;
  } else if (!a && !strcmp(op,"VOFF")) {
    cmd.kind=VOFF; ok=true;
  } else if (!strcmp(op,"CPR") && !c && parseFloat(a,cmd.a)) {
    cmd.kind=CPR_CFG;
    ok=inRange(cmd.a,1,100000) && (!b || (parseFloat(b,cmd.b) && inRange(cmd.b,1,100000)));
    if (!b) cmd.b=cmd.a;
  } else if ((!strcmp(op,"ESIGN") || !strcmp(op,"DEAD") || !strcmp(op,"GAIN") || !strcmp(op,"VPI")) &&
             !c && parseFloat(a,cmd.a) && parseFloat(b,cmd.b)) {
    if (!strcmp(op,"ESIGN")) {cmd.kind=ESIGN;ok=fabsf(cmd.a)==1 && fabsf(cmd.b)==1;}
    else if (!strcmp(op,"DEAD")) {cmd.kind=DEAD;ok=inRange(cmd.a,0,120)&&inRange(cmd.b,0,120);}
    else if (!strcmp(op,"GAIN")) {cmd.kind=GAIN;ok=inRange(cmd.a,0.5f,1.0f)&&inRange(cmd.b,0.5f,1.0f);}
    else {cmd.kind=VPI;ok=inRange(cmd.a,0,20)&&inRange(cmd.b,0,20);}
  } else if (!strcmp(op,"TEST") && parseFloat(a,cmd.a) && parseFloat(b,cmd.b) && parseFloat(c,cmd.c)) {
    cmd.kind=TEST;ok=inRange(cmd.a,-150,150)&&inRange(cmd.b,-150,150)&&inRange(cmd.c,100,2000);
  } else if (!b && parseFloat(a,cmd.a) && (!strcmp(op,"VEL")||!strcmp(op,"MAXANG")||!strcmp(op,"RAMP"))) {
    if (!strcmp(op,"VEL")){cmd.kind=VEL;ok=inRange(cmd.a,-0.20f,0.20f);}
    else if (!strcmp(op,"MAXANG")){cmd.kind=MAXANG;ok=inRange(cmd.a,0.1f,3);}
    else {cmd.kind=RAMP;ok=inRange(cmd.a,1,255);}
  } else if (!b && a && !strcmp(op,"AUTOTRIM") && (!strcmp(a,"0") || !strcmp(a,"1"))) {
    cmd.kind = ATRIM; cmd.a = strcmp(a,"1")==0 ? 1 : 0; ok = true;
  } else if (!b && a && !strcmp(op,"LINEA") && (!strcmp(a,"0") || !strcmp(a,"1"))) {
    cmd.kind = LINE; cmd.a = strcmp(a,"1")==0 ? 1 : 0; ok = true;
  } else if (!a && !strcmp(op,"LCAL")) {
    cmd.kind = LCAL; ok = true;
  } else if (!b && !strcmp(op,"LSIGN") && parseFloat(a,cmd.a)) {
    cmd.kind = LSIGN; ok = fabsf(cmd.a)==1;
  } else if (!strcmp(op,"LPD") && parseFloat(a,cmd.a) && parseFloat(b,cmd.b) && parseFloat(c,cmd.c)) {
    cmd.kind = LPD; ok = inRange(cmd.a,0,100) && inRange(cmd.b,0,20) && inRange(cmd.c,0,2);
  } else if (!a && !strcmp(op, "RESET")) {

    cmd.kind = RESET_PID;
    ok = true;

  } else if (
    !strcmp(op, "PID") &&
    parseFloat(a, cmd.a) &&
    parseFloat(b, cmd.b) &&
    parseFloat(c, cmd.c)
  ) {

    cmd.kind = PID;

    ok =
      inRange(cmd.a, 0, 60) &&
      inRange(cmd.b, 0, 750) &&
      inRange(cmd.c, 0, 1);

  } else if (!b && parseFloat(a, cmd.a)) {

    if (
      !strcmp(op, "P") ||
      !strcmp(op, "KP")
    ) {

      cmd.kind = P;
      ok = inRange(cmd.a, 0, 60);

    } else if (
      !strcmp(op, "I") ||
      !strcmp(op, "KI")
    ) {

      cmd.kind = I;
      ok = inRange(cmd.a, 0, 750);

    } else if (
      !strcmp(op, "D") ||
      !strcmp(op, "KD")
    ) {

      cmd.kind = D;
      ok = inRange(cmd.a, 0, 1);

    } else if (!strcmp(op, "TRIM")) {

      cmd.kind = TRIM;
      ok = inRange(cmd.a, -5, 5);
    }
  }

  if (!ok) {

    s.print("ERROR: comando o valor invalido: '");
    s.print(orig);
    s.println("'");

    return;
  }

  if (
    xQueueSend(commandQueue, &cmd, 0) == pdTRUE
  ) {

    s.println("OK: comando recibido");

  } else {

    s.println("ERROR: cola llena");
  }
}

// ==================================================
// LECTURA SERIAL Y BLUETOOTH
// ==================================================

void readCommands(
  Stream &s,
  Input &in,
  bool viaBT
) {

  for (int j = 0; j < 64 && s.available(); j++) {

    char ch = (char)s.read();

    if (ch == '\r' || ch == '\n') {

      if (in.overflow) {

        s.println("ERROR: linea demasiado larga");

      } else if (in.len) {

        in.buf[in.len] = '\0';

        parseCommand(in.buf, s, viaBT);
      }

      in.len = 0;
      in.overflow = false;

    } else if (
      in.len < sizeof(in.buf) - 1 &&
      !in.overflow
    ) {

      in.buf[in.len++] = ch;

    } else {

      in.overflow = true;
    }
  }
}

// ==================================================
// TAREA DE COMUNICACION
// ==================================================

void commTask(void *) {

  Input usb;
  Input bt;

  uint32_t last = 0;
  Snapshot previous{};
  bool hasPrevious = false;
  bool prevBT = false;

  for (;;) {

    bool connected = btOK && BT.hasClient();

    portENTER_CRITICAL(&mux);

    btConnected = connected;
    commAlive = millis();

    portEXIT_CRITICAL(&mux);

    if (!connected) {

      bt.len = 0;
      bt.overflow = false;
    }

    if (connected && !prevBT) {

      help(BT);
    }

    prevBT = connected;

    readCommands(Serial, usb, false);

    if (connected) {

      readCommands(BT, bt, true);
    }

    if (millis() - last >= TELEMETRY_MS) {
      last = millis();
      Snapshot x = getSnapshot();
      float cpsL = 0.0f, cpsR = 0.0f;
      if (hasPrevious && x.signL==previous.signL && x.signR==previous.signR) {
        uint32_t deltaUs = x.timeUs - previous.timeUs;
        if (deltaUs > 0) {
          float seconds = deltaUs * 1e-6f;
          cpsL = (float)((int64_t)x.l - previous.l) / seconds;
          cpsR = (float)((int64_t)x.r - previous.r) / seconds;
        }
      }
      // Aviso unico para que el operador vea el resultado de CAL o ARM.
      if ((!hasPrevious || strcmp(x.status, previous.status) != 0) &&
          (!strncmp(x.status,"CAL",3)||!strncmp(x.status,"ARM rechazado",13)||
           !strncmp(x.status,"TEST",4)||!strncmp(x.status,"VEL",3)||!strncmp(x.status,"CONFIG",6)||
           !strncmp(x.status,"AUTOTRIM",8)||!strncmp(x.status,"LINEA",5)||
           !strncmp(x.status,"LCAL",4))) {
        Serial.println(x.status);
        if (connected) BT.println(x.status);
      }
      // Al terminar TEST, resumen acumulado desde EZERO.
      if (hasPrevious && previous.test && !x.test) {
        reportEncoderDiag(Serial);
        if(connected) reportEncoderDiag(BT);
      }
      // BUSCAR: linea corta y legible para ubicar el punto de equilibrio
      static uint32_t lastSearch = 0, lastTrimMsg = 0;
      if (searchOn && millis() - lastSearch >= 200) {
        lastSearch = millis();
        bool quieto = fabsf(x.gyro) < 3.0f;
        float shown = x.calOK ? x.ang : x.rawAng;
        char g[140];
        snprintf(g, sizeof(g), "BUSCAR %s=%+6.2f deg | giro=%+6.1f deg/s | quieto=%s | %s",
                 x.calOK ? "angulo" : "bruto", shown, x.gyro, quieto ? "SI" : "no",
                 fabsf(shown) < 0.5f ? "<< cerca del cero" : (shown > 0 ? "inclinado adelante" : "inclinado atras"));
        Serial.println(g);
        if (connected) BT.println(g);
      }
      // IMU: ejes crudos para revisar la orientacion del sensor
      static uint32_t lastRaw = 0;
      if (imuRawOn && millis() - lastRaw >= 200) {
        lastRaw = millis();
        char g[140];
        snprintf(g, sizeof(g), "IMU ax=%+5.2f ay=%+5.2f az=%+5.2f g | gx=%+7.1f gy=%+7.1f gz=%+7.1f deg/s",
                 x.acc[0], x.acc[1], x.acc[2], x.gyr[0], x.gyr[1], x.gyr[2]);
        Serial.println(g);
        if (connected) BT.println(g);
      }
      // LMON: sensores normalizados y posicion de la linea, 5 veces por segundo
      static uint32_t lastLine = 0;
      if (lineMonOn && millis() - lastLine >= 200) {
        lastLine = millis();
        char g[160];
        if (x.lineSeen) {
          snprintf(g, sizeof(g), "LMON D2..D7= %.2f %.2f %.2f %.2f %.2f %.2f | linea=%+6.1f mm | u_d=%+.3f V%s",
                   x.lineS[0], x.lineS[1], x.lineS[2], x.lineS[3], x.lineS[4], x.lineS[5],
                   x.linePosMm, x.lineU, x.lcal ? " | LCAL" : "");
        } else {
          snprintf(g, sizeof(g), "LMON D2..D7= %.2f %.2f %.2f %.2f %.2f %.2f | SIN LINEA | crudo D4=%d D5=%d%s",
                   x.lineS[0], x.lineS[1], x.lineS[2], x.lineS[3], x.lineS[4], x.lineS[5],
                   x.lineRaw[2], x.lineRaw[3], x.lcal ? " | LCAL" : "");
        }
        Serial.println(g);
        if (connected) BT.println(g);
      }
      // LCAL OK: mostrar la nueva calibracion
      if (hasPrevious && previous.lcal && !x.lcal) {
        reportStatus(Serial);
        if (connected) reportStatus(BT);
      }
      // AUTOTRIM: informar el TRIM aprendido cada 2 s
      if (x.autoT && x.arm && millis() - lastTrimMsg >= 2000) {
        lastTrimMsg = millis();
        char g[80];
        snprintf(g, sizeof(g), "AUTOTRIM: TRIM=%.2f deg (correccion vel=%.2f)", x.trimBase, x.tilt);
        Serial.println(g);
        if (connected) BT.println(g);
      }
      previous = x;
      hasPrevious = true;
      if(telemetryOn){
        report(Serial, x, cpsL, cpsR);
        if (connected) report(BT, x, cpsL, cpsR);
      }
    }

    vTaskDelay(pdMS_TO_TICKS(5));
  }
}

// ==================================================
// SETUP
// ==================================================

void setup() {

  pinMode(STBY, OUTPUT);

  digitalWrite(STBY, LOW);

  int pins[] = {
    AIN1, AIN2, BIN1, BIN2
  };

  for (int p : pins) {

    pinMode(p, OUTPUT);
    digitalWrite(p, LOW);
  }

  Serial.begin(115200);
  btOK = static_cast<bool>(BT.begin("Balancin_PID"));  // core 3.x devuelve BTStatus
  Serial.println(btOK ? "Bluetooth: Balancin_PID" : "Bluetooth no disponible; USB activo");

  Serial.println("=========================");
  Serial.println("BALANCIN 32 MM - REV 2026-12-20 (seguimiento de linea)");
  analogReadResolution(12);   // sensor de linea: 0..4095
  Serial.println("RUEDAS 32 MM");
  Serial.println("=========================");

  bool pwmOK = initPWM();
  if (!pwmOK) {
    digitalWrite(STBY, LOW);
    snprintf(reason, sizeof(reason), "FALLO PWM");
    hardFault = true;
  } else {
    disarm("INICIO SIN CALIBRAR");
  }

  int encPins[] = {
    EA_L, EB_L, EA_R, EB_R
  };

  for (int p : encPins) {

    pinMode(p, INPUT_PULLUP);
  }

  prevL = encState(EA_L, EB_L);
  prevR = encState(EA_R, EB_R);
  resetEncoderDiag();

  attachInterrupt(
    digitalPinToInterrupt(EA_L), isrL, CHANGE
  );

  attachInterrupt(
    digitalPinToInterrupt(EB_L), isrL, CHANGE
  );

  attachInterrupt(
    digitalPinToInterrupt(EA_R), isrR, CHANGE
  );

  attachInterrupt(
    digitalPinToInterrupt(EB_R), isrR, CHANGE
  );

  if (!initIMU()) {
    hardFault = true;
    snprintf(reason, sizeof(reason), "FALLO IMU: revisar 0x68/0x69");
  } else if (pwmOK) {
    snprintf(reason, sizeof(reason), "SIN CALIBRAR: enviar CAL");
  }
  digitalWrite(STBY, LOW);
  commandQueue = xQueueCreate(8, sizeof(Command));
  if (!commandQueue) {
    hardFault = true;
    Serial.println("FALLO memoria cola");
    return;
  }
  publish();

  help(Serial);

  if (
    xTaskCreatePinnedToCore(
      commTask,
      "Comunicacion",
      8192,
      nullptr,
      1,
      nullptr,
      0
    ) != pdPASS
  ) {

    digitalWrite(STBY, LOW);
    hardFault = true;
    snprintf(reason, sizeof(reason), "FALLO tarea comunicacion");

    Serial.println(reason);

    return;
  }

  lastTick = micros();

  nextTick = lastTick + PERIOD_US;
}

// ==================================================
// LOOP PRINCIPAL
// ==================================================

void loop() {

  if (hardFault) {

    digitalWrite(STBY, LOW);

    publish();

    delay(10);

    return;
  }

  // Temporizacion a 200 Hz
  uint32_t now = micros();

  if ((int32_t)(now - nextTick) < 0) {

    delayMicroseconds(100);

    return;
  }

  uint32_t elapsed = now - lastTick;

  lastTick = now;

  nextTick += PERIOD_US;

  if (
    elapsed > 2 * PERIOD_US ||
    (int32_t)(now - nextTick) >= 0
  ) {

    if (armed || testing) {

      fault("FALLO periodo de control");

      publish();

      return;
    }

    nextTick = now + PERIOD_US;
  }

  // Revisar comunicacion y paro manual
  bool stop;
  bool connected;

  uint32_t alive;

  portENTER_CRITICAL(&mux);

  stop = stopRequest;
  stopRequest = false;

  connected = btConnected;

  alive = commAlive;

  portEXIT_CRITICAL(&mux);

  if (stop) {

    disarm("PARO MANUAL");
    lcalActive = false;
    if (calibrating) {
      calibrating = false;
      calibrated = false;
      snprintf(reason, sizeof(reason), "CAL cancelada: enviar CAL");
    }

    publish();

    return;
  }

  if (
    (armed || testing) &&
    (
      (armViaBT && !connected) ||
      millis() - alive > 700
    )
  ) {

    disarm("PARO comunicacion");

    publish();

    return;
  }

  // Lectura MPU6050
  IMU m;

  if (!readIMU(m)) {

    imuValid = false;
    calibrating = false;
    calibrated = false;
    fault("FALLO lectura IMU");

    publish();

    return;
  }

  float dt = clip(
    elapsed * 1e-6f,
    0.001f,
    0.010f
  );

  imuValid = true;
  lastImu = m;
  rawAngle = accelAngle(m);
  omega = pitchGyro(m) - (calibrated ? gyroBias : 0);

  // Antes de CAL, mostrar el angulo absoluto del acelerometro sin offset.
  // Despues de CAL se conserva el filtro complementario original.
  if (!calibrated) {
    angle = rawAngle;
  } else {
    float na = norm3(m.a);
    float pred = angle + omega * dt;
    if (na > 0.85f && na < 1.15f) {
      angle = COMP_A * pred + (1 - COMP_A) * (rawAngle - zeroAngle);
    } else {
      angle = pred;
    }
  }

  if (!isfinite(angle) || !isfinite(omega)) {

    imuValid = false;
    calibrated = false;
    calibrating = false;
    fault("FALLO datos IMU");

    publish();

    return;
  }

  updateSpeed(now);
  readLine(dt);

  // Aplicar nuevos valores PID
  Command cmd;

  if (
    xQueueReceive(commandQueue, &cmd, 0) == pdTRUE
  ) {

    applyCommand(cmd);
  }

  if (lcalActive) {
    lineCalibrationStep();
  }

  if (calibrating) {
    calibrationStep(m);
    publish();
    return;
  }

  if (testing) {
    if ((int32_t)(millis()-testUntil)>=0 || fabsf(angle)>15*DEG) {
      disarm("TEST terminado");
    }
    publish();
    return;
  }

  if (!armed) {
    refDeg=trimDeg;
    publish();
    return;
  }

  if (velMode && badSpeed>=3) {
    disarm("VEL: lecturas encoder fuera de rango");
    publish();
    return;
  }

  // Proteccion frente a caidas
  if (fabsf(angle) > FALL_LIMIT) {

    disarm("CAIDA: levantar y enviar ARM");

    publish();

    return;
  }

  // ================================================
  // CONTROL PID ANGULAR
  // ================================================

  updateVelocityControl(dt);

  // AUTOTRIM: buscar el angulo de equilibrio real (centro de masa sobre el eje).
  //  - Con VEL activo: la correccion del lazo de velocidad (velTilt) indica cuanto
  //    hay que inclinar el robot para que no se desplace. Se traspasa lentamente
  //    desde el integrador de velocidad al TRIM, sin cambiar la referencia actual.
  //  - Sin VEL: si la salida queda cargada a un lado, el robot acelera hacia ese
  //    lado; la referencia se corre en sentido contrario de a poco.
  if (autoTrim && fabsf(angle) < 10 * DEG) {
    float dTrim;
    if (velMode && speedValid) {
      dTrim = velTilt * dt / AUTOTRIM_TAU;
      velI = clip(velI - dTrim, -maxTilt, maxTilt);
    } else {
      dTrim = -(motorV / V_LIMIT) * AUTOTRIM_RATE * dt;
    }
    trimDeg = clip(trimDeg + dTrim, -5.0f, 5.0f);
    if (!velMode) refDeg = trimDeg;
    trimLearned = trimDeg;
  }

  float e = angle - refDeg * DEG;

  // Filtro derivativo
  float alpha = expf(-N * TS);

  dFilt =
    alpha * dFilt +
    (1 - alpha) * omega;

  // Componentes del controlador
  float p = kp * e;
  float d = kd * dFilt;
  float di = ki * e * TS;

  // Anti-windup
  float candidate = clip(
    iOut + di,
    -V_LIMIT,
    V_LIMIT
  );

  float u = p + d + candidate;

  if (!(
    (u > V_LIMIT && di > 0) ||
    (u < -V_LIMIT && di < 0)
  )) {

    iOut = candidate;
  }

  // Voltaje de control
  motorV = clip(
    p + d + iOut,
    -V_LIMIT,
    V_LIMIT
  );

  // ================================================
  // SEGUIMIENTO DE LINEA (PD): diferencia de voltaje entre ruedas
  // ================================================
  float ud = 0;
  if (lineOn && lineSeen) {
    ud = clip(lineSign * (lineKp * linePos + lineKd * lineDer), -lineMax, lineMax);
  }
  // Linea perdida: dejar de avanzar, sin desarmar (sigue equilibrando).
  if (lineOn && !lineSeen && lineLost > LINE_LOST_S && velMode && velTarget != 0) {
    velTarget = 0;
    snprintf(reason, sizeof(reason), "LINEA perdida: avance a cero; VEL para seguir");
  }
  lineU = ud;

  // Aplicar control a los dos motores
  drive(motorV + ud, motorV - ud);

  publish();
}