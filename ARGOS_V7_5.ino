// =========================================================================
// ARGOS V7.5 - PATRULLA 180/190 + ALARMA DE GAS + RADAR 180° + GRABADO PRECISO
// Cambios V7.5:
//  · Patrulla más tranquila: avanza a 180 y dobla a 190 (manual y repetición siguen en 200).
//  · Barrido de patrulla más ancho: 45°–135° (antes 60°–120°), servo un poco más rápido.
//  · Alarma de gas (MQ-135) en 3 niveles con histéresis:
//      1 MEDIO   -> aviso en la web
//      2 ALTO    -> alerta grande en la web
//      3 EXTREMO -> alerta + el buzzer chilla (sirena) hasta que baje
//    Línea nueva:  # GAS n,valor   (al cambiar de nivel)
//    La telemetría S suma un campo: S,mq,temp,hum,pir,r,g,b,buzz,nivelGas
//
// Base V7.4 - POTENCIA 200 + RADAR 180° + GRABADO PRECISO + SENSORES
// Cambios V7.4:
//  · Potencia estándar 200 para avanzar y 200 para girar (antes 255).
//    Con 55 de margen hasta 255, el corrector de rumbo vuelve a ser simétrico:
//    una oruga sube y la otra baja lo mismo, sin perder velocidad.
//  · Giro preciso a potencia fija (VEL_GIRO): gira a 200 y suelta antes según la
//    inercia aprendida; las correcciones son toques de duración aprendida.
//    Empujón automático: si el robot casi no gira (rozamiento, peso, piso), sube
//    la potencia de a poco hasta 255 y vuelve a 200 cuando gira bien; si un toque
//    no lo mueve, el siguiente sale con más fuerza.
//    (#define POTENCIA_FIJA 0 vuelve al giro con velocidad controlada de V7.2)
// V7.3: potencia máxima, radar 180° con barrido adaptativo.
//  · Radar: rango completo del servo 0°–180° en 13 sectores, 90° = frente.
//    Barrido adaptativo: quieto o en manual barre los 180°; avanzando solo
//    (patrulla/repetición) barre 60°–120° para mirar el frente más seguido, y
//    antes de elegir hacia dónde doblar hace un barrido completo.
//
// Base V7.2 - GRABADO PRECISO + SENSORES
// Núcleo: V7 (giro a lazo cerrado, rumbos absolutos, escala Q en EEPROM,
//         bias automático ZUPT, programa de 100 tramos en EEPROM, esperar()).
// Sensores (de la V6.2): MQ-135 (A2), DHT11 (D2), PIR (D6), Buzzer (D7),
//         LED RGB (D9 / D10 / A3).
//
// Cambios respecto de la V6.2 "NuevaVersion":
//  1. Vuelve el giro preciso de V7. La web V7 manda giros a rumbo absoluto sin
//     compensar inercia: el repetidor viejo se pasaba de largo en cada giro.
//  2. El DHT11 apaga las interrupciones ~4 ms al leer: si justo llegaban bytes
//     por Bluetooth se perdían (líneas de programa corruptas que el robot
//     aceptaba igual). Ahora solo se lee si no está llegando nada por serie
//     y el robot no está girando.
//  3. L y Z (LED y buzzer) ya no cortan la repetición ni la patrulla.
//  4. MQ-135 y PIR se leen cada 100 ms (antes el MQ en cada vuelta del loop).
//  5. Escala Q guardada en EEPROM; al arrancar avisa "CAL" o "SIN CAL".
//  6. Programa en EEPROM (100 tramos) y tramos numerados E,n,...
//
// TECLAS: W A S D X (manejo) · G/H grabar · I repetir · C borrar · U patrulla
//         K servo · Q calibrar giro · L color LED · Z buzzer
// TELEMETRÍA: T,pitch,roll,yaw,vi,vd,estado (200 ms)
//             S,mq,temp,hum,pir,r,g,b,buzz,nivelGas (2 s)
//
// REQUIERE: librería "DHT sensor library" de Adafruit
// ATENCIÓN: si el driver es el Arduino Motor Shield R3, D9 es el FRENO del
//           motor A (izquierdo) y D8 el freno del B. Ver manual.
// =========================================================================

#include <Wire.h>
#include <Servo.h>
#include <EEPROM.h>
#include <DHT.h>

// Pines de Motores
const int pinPWM_Izq = 3;
const int pinPWM_Der = 11;
const int pinDir_Izq = 12;
const int pinDir_Der = 13;

// Pines de Radar (Servo + Ultrasonido)
const int pinServo   = 8;
const int pinTrigger = 5;
const int pinEcho    = 4;

// Sensores
const int pinMQ135  = A2;
const int pinDHT11  = 2;
const int pinPIR    = 6;
const int pinBuzzer = 7;
const int pinLedR   = 9;
const int pinLedG   = 10;
const int pinLedB   = A3;
// 0 = cátodo común (HIGH = encendido), 1 = ánodo común (LOW = encendido)
#define RGB_INVERTIDO 0

// Velocidades de marcha (el robot es pesado: no bajar de ~170)
#define POTENCIA_FIJA 1
const int VEL_RECTO = 200;
const int VEL_GIRO  = 200;
const int VEL_PATRULLA      = 180;   // patrulla: avanza un poco más lento
const int VEL_GIRO_PATRULLA = 190;   // patrulla: dobla un poco más lento
const int TRIM_IZQ  = 0;

// Radar: rango completo del servo. 90° = frente, más de 90° = izquierda.
// Si el sensor no apunta al frente con el servo en 90°, volvé a montar el brazo
// del servo (o cambiá SERVO_CENTRO al ángulo que mira al frente).
#define SERVO_MIN    0
#define SERVO_MAX    180
#define SERVO_CENTRO 90
#define SERVO_PASO   15
#define N_SECT       ((SERVO_MAX - SERVO_MIN) / SERVO_PASO + 1)   // 13 sectores
#define ANGOSTO      45     // avanzando solo: barre SERVO_CENTRO ± 45° (45°–135°)
#define T_PASO_SERVO 75     // ms entre lecturas del radar
Servo servoRadar;
int anguloServo = SERVO_MIN;
int pasoServo = SERVO_PASO;
unsigned long tServo = 0;
bool radarActivo = true;
float distSectores[N_SECT]; // 0°, 15°, 30° ... 180°

// MPU-9250 y Filtro Madgwick
#define MPU_ADDR 0x68
#define BETA 0.04f
float gbx = 0, gby = 0, gbz = 0;
float q0 = 1, q1 = 0, q2 = 0, q3 = 0;
float P = 0, R = 0, Y = 0;
float rateY = 0, gzRaw = 0, yawAcum = 0;

// Escala del giróscopo y bias automático
float escalaGiro = 1.0f;
bool escalaCalibrada = false;
unsigned long tMotoresOff = 0;
bool calibrandoEscala = false;
float yawCal0 = 0;

int vi = 0, vd = 0;
char estado = 'M'; // M Manual · G Grabando · R Repitiendo · U Patrulla · Q Calibrando

// Rumbo en recta (PID)
const float KP_RECTO = 5.0f, KD_RECTO = 0.25f, KI_RECTO = 3.0f;
const float INTEGRAL_MAX = 25.0f;
const int CORR_MAX = 40;
float integralRumbo = 0;
unsigned long tPID = 0;
float signoRumbo = -1.0f;

// Giro preciso (lazo cerrado)
const float TOL_GIRO    = 1.5f;
const float VEL_ANG_MAX = 110.0f;
const float VEL_ANG_MIN = 28.0f;
const float K_APROX     = 3.0f;
const int   PWM_GIRO_MIN = 70;
float coastK = 0.08f;
int   pwmArranque = 110;
float gananciaToque = 0.05f;   // grados que gira por cada ms de toque (se aprende)
float pwmToque = 0;            // fuerza extra de los toques (sube sola si no alcanzan)

struct Giro {
  float objetivo, yawSuelta, rateSuelta, pwm;
  int8_t dir, kSube;
  uint8_t fase, intentos, maxIntentos;
  bool movio;
  int potencia;                     // PWM base de este giro (200 repetición, 190 patrulla)
  unsigned long t0, tFase, tCtl, limite, tToque;
  float yawToque0;
} giro;

// Patrulla
float rumboPatrulla = 0;
bool esquivando = false;
unsigned long tiemposGiros[3] = {0, 0, 0};

// Programa en EEPROM
struct Seg { int16_t vi, vd; uint16_t ms; int16_t yS, yE; };
#define EE_MAGIC_PROG 0
#define EE_NSEG       2
#define EE_ESCALA     4
#define EE_MAGIC_ESC  8
#define EE_COAST      10
#define EE_SEGS       16
#define MAX_SEG       ((1024 - EE_SEGS) / (int)sizeof(Seg))   // 100 tramos
const uint16_t MAGIC = 0xA7C7;
uint8_t nSeg = 0;
Seg segAct;

// Manual y repetición
uint8_t manModo = 0;
int manBaseVi = 0, manBaseVd = 0;
float rumboManual = 0;
unsigned long tKickManual = 0;
float yawIniGiro = 0;

bool modoAuto = false;
uint8_t segIdx = 0;
unsigned long tSeg = 0;
float yawBase = 0;
bool segIniciado = false;
unsigned long tPausaObst = 0, msPausadoObst = 0, tLibre = 0;
bool esperandoObst = false;
const bool  PARAR_SI_OBSTACULO = true;
const float DIST_SEGURIDAD = 15.0f;

bool grabando = false, recPrimero = true;
int recVi = 0, recVd = 0;
unsigned long recT0 = 0;
float recYS = 0, yawRef0 = 0;
uint8_t recN = 0;

char linea[40];
uint8_t lineaLen = 0;
bool leyendoLinea = false;
unsigned long tUltimoRx = 0;

// Estado de sensores
DHT dht(pinDHT11, DHT11);
int   mqValue = 0;
float dhtTemp = 0, dhtHum = 0;
bool  pirState = false;
bool  buzzerState = false;
uint8_t rgbColor = 0;   // bits: 1=R, 2=G, 4=B
unsigned long tSensores = 0, tDHT = 0, tLectura = 0;
bool mqIniciado = false;

// Alarma de gas (valor crudo del MQ-135, 0..1023). Ajustalos mirando "AIRE" en la web:
// en aire limpio suele dar 100–250; con un marcador de alcohol cerca sube mucho.
const int GAS_MEDIO   = 350;
const int GAS_ALTO    = 500;
const int GAS_EXTREMO = 650;
const int GAS_HISTERESIS = 30;     // para bajar de nivel tiene que bajar 30 por debajo del umbral
uint8_t nivelGas = 0;              // 0 normal · 1 medio · 2 alto · 3 extremo
unsigned long tSirena = 0;
bool sirenaOn = false;

// -------------------------------------------------------------------------
void wReg(uint8_t dev, uint8_t reg, uint8_t val) {
  Wire.beginTransmission(dev); Wire.write(reg); Wire.write(val); Wire.endTransmission();
}

bool rBytes(uint8_t dev, uint8_t reg, uint8_t n, uint8_t *b) {
  Wire.beginTransmission(dev); Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(dev, n) != n) return false;
  for (uint8_t i = 0; i < n; i++) b[i] = Wire.read();
  return true;
}

float invSqrt(float x) {
  if (x <= 1e-12f) return 0.0f;
  return 1.0f / sqrt(x);
}

void madgwick6(float gx, float gy, float gz, float ax, float ay, float az, float dt) {
  float recipNorm, s0, s1, s2, s3, qDot1, qDot2, qDot3, qDot4;
  float _2q0=2*q0, _2q1=2*q1, _2q2=2*q2, _2q3=2*q3, _4q0=4*q0, _4q1=4*q1, _4q2=4*q2, _8q1=8*q1, _8q2=8*q2;
  float q0q0=q0*q0, q1q1=q1*q1, q2q2=q2*q2, q3q3=q3*q3;
  recipNorm = invSqrt(ax*ax + ay*ay + az*az); ax *= recipNorm; ay *= recipNorm; az *= recipNorm;
  s0 = _4q0*q2q2 + _2q2*ax + _4q0*q1q1 - _2q1*ay;
  s1 = _4q1*q3q3 - _2q3*ax + 4*q0q0*q1 - _2q0*ay - _4q1 + _8q1*q1q1 + _8q1*q2q2 + _4q1*az;
  s2 = 4*q0q0*q2 + _2q0*ax + _4q2*q3q3 - _2q3*ay - _4q2 + _8q2*q1q1 + _8q2*q2q2 + _4q2*az;
  s3 = 4*q1q1*q3 - _2q1*ax + 4*q2q2*q3 - _2q2*ay;
  recipNorm = invSqrt(s0*s0 + s1*s1 + s2*s2 + s3*s3); s0 *= recipNorm; s1 *= recipNorm; s2 *= recipNorm; s3 *= recipNorm;
  qDot1 = 0.5f*(-q1*gx - q2*gy - q3*gz) - BETA*s0;
  qDot2 = 0.5f*(q0*gx + q2*gz - q3*gy) - BETA*s1;
  qDot3 = 0.5f*(q0*gy - q1*gz + q3*gx) - BETA*s2;
  qDot4 = 0.5f*(q0*gz + q1*gy - q2*gx) - BETA*s3;
  q0 += qDot1 * dt; q1 += qDot2 * dt; q2 += qDot3 * dt; q3 += qDot4 * dt;
  recipNorm = invSqrt(q0*q0 + q1*q1 + q2*q2 + q3*q3); q0 *= recipNorm; q1 *= recipNorm; q2 *= recipNorm; q3 *= recipNorm;
}

float wrap180(float a) {
  while (a > 180) a -= 360;
  while (a < -180) a += 360;
  return a;
}

void actualizarIMU() {
  static unsigned long lastS = 0;
  unsigned long now = micros();
  if (now - lastS < 10000UL) return;
  float dt = (now - lastS) * 1e-6f;
  lastS = now;
  if (dt > 0.05f) dt = 0.05f;

  uint8_t b[14];
  if (!rBytes(MPU_ADDR, 0x3B, 14, b)) return;

  float ax = (int16_t)((b[0]<<8)|b[1])/16384.0, ay = (int16_t)((b[2]<<8)|b[3])/16384.0, az = (int16_t)((b[4]<<8)|b[5])/16384.0;
  float gxd = (int16_t)((b[8]<<8)|b[9])/131.0;
  float gyd = (int16_t)((b[10]<<8)|b[11])/131.0;
  gzRaw     = (int16_t)((b[12]<<8)|b[13])/131.0;

  // ZUPT: quieto (motores apagados hace >0.5 s y casi sin giro) -> re-aprende el bias Z
  if (vi == 0 && vd == 0 && !calibrandoEscala && millis() - tMotoresOff > 500 && fabs(gzRaw - gbz) < 0.8f) {
    gbz += 0.003f * (gzRaw - gbz);
  }

  float gx = (gxd - gbx) * 0.0174533f;
  float gy = (gyd - gby) * 0.0174533f;
  float gz = (gzRaw - gbz) * escalaGiro * 0.0174533f;
  madgwick6(gx, gy, gz, ax, ay, az, dt);

  R = atan2(2*(q0*q1 + q2*q3), 1 - 2*(q1*q1 + q2*q2)) * 57.2958;
  float aV = constrain(2*(q0*q2 - q3*q1), -1.0, 1.0);
  P = asin(aV) * 57.2958;
  float Yn = wrap180(-atan2(2*(q0*q3 + q1*q2), 1 - 2*(q2*q2 + q3*q3)) * 57.2958);
  yawAcum += wrap180(Yn - Y);
  Y = Yn;
  rateY = -(gzRaw - gbz) * escalaGiro;
}

// Espera SIN dejar de medir el MPU
void esperar(unsigned long ms) {
  unsigned long t0 = millis();
  while (millis() - t0 < ms) actualizarIMU();
}

void frenar() {
  manModo = 0;
  if (vi != 0 || vd != 0) tMotoresOff = millis();
  vi = 0; vd = 0;
  analogWrite(pinPWM_Izq, 0);
  analogWrite(pinPWM_Der, 0);
}

void controlMotores(int velIzq, int velDer) {
  int vIzqCompensado = constrain(velIzq + TRIM_IZQ, -255, 255);
  velDer = constrain(velDer, -255, 255);
  if (vIzqCompensado == 0 && velDer == 0 && (vi != 0 || vd != 0)) tMotoresOff = millis();
  vi = vIzqCompensado; vd = velDer;
  digitalWrite(pinDir_Izq, vIzqCompensado >= 0 ? LOW : HIGH);
  digitalWrite(pinDir_Der, velDer >= 0 ? HIGH : LOW);
  analogWrite(pinPWM_Izq, abs(vIzqCompensado));
  analogWrite(pinPWM_Der, abs(velDer));
}

void rectoConRumbo(int bVi, int bVd, float objetivo) {
  unsigned long now = millis();
  float dt = (now - tPID) * 0.001f;
  tPID = now;
  if (dt > 0.1f) dt = 0.1f;
  float err = objetivo - yawAcum;
  if (fabs(err) < 15.0f)
    integralRumbo = constrain(integralRumbo + KI_RECTO * err * dt, -INTEGRAL_MAX, INTEGRAL_MAX);
  int corr = constrain((int)(KP_RECTO * err - KD_RECTO * rateY + integralRumbo), -CORR_MAX, CORR_MAX);
  int dif = (int)(signoRumbo * corr);
  // corrección simétrica: una oruga sube y la otra baja lo mismo
  int h = dif / 2;
  int l = bVi - h, r = bVd + (dif - h);
  // a potencia máxima no se puede subir más: se corre la corrección hacia abajo
  // (se mantiene la diferencia entre orugas, baja la que tiene que ir más lenta)
  int mayor = max(l, r), menor = min(l, r);
  if (mayor > 255)  { l -= mayor - 255;  r -= mayor - 255; }
  if (menor < -255) { l += -255 - menor; r += -255 - menor; }
  controlMotores(l, r);
}

// ---------------- GIRO PRECISO A LAZO CERRADO ----------------
// fase 0: gira con velocidad controlada y suelta antes del objetivo (inercia aprendida)
// fase 1: se asienta, aprende la inercia real y corrige con toques finos (±1.5°)
// kSube: +1 si (izq adelante, der atrás) hace SUBIR el yaw en este robot
void giroIniciar(float objetivo, int8_t kSube, uint8_t maxIntentos, int potencia) {
  giro.objetivo = objetivo;
  giro.kSube = kSube;
  giro.fase = 0; giro.intentos = 0; giro.maxIntentos = maxIntentos;
  giro.potencia = potencia;
  giro.pwm = potencia; giro.movio = true;
  float e = objetivo - yawAcum;
  giro.dir = (e >= 0) ? 1 : -1;
  giro.t0 = giro.tFase = giro.tCtl = millis();
  giro.limite = 2500UL + (unsigned long)(60.0f * fabs(e));
}

#if POTENCIA_FIJA
// Giro a potencia fija (VEL_GIRO):
//  fase 0, intento 0: gira a VEL_GIRO y suelta cuando |error| <= inercia aprendida.
//  fase 0, correcciones: toque a VEL_GIRO durante  error / gananciaToque  ms.
//  fase 1: espera que se asiente, aprende inercia (o ganancia del toque) y decide.
bool giroPaso() {
  unsigned long now = millis();
  float err = giro.objetivo - yawAcum;
  int k = giro.dir * giro.kSube;

  if (giro.fase == 0) {
    float vel = fabs(rateY);
    if (giro.intentos == 0) {
      bool sePaso = (giro.dir > 0) ? (err <= 0) : (err >= 0);
      if (sePaso || fabs(err) <= coastK * vel + 0.3f || now - giro.t0 > giro.limite) {
        frenar();
        giro.yawSuelta = yawAcum; giro.rateSuelta = vel;
        giro.fase = 1; giro.tFase = now;
        return false;
      }
      // empujón: si casi no gira, más potencia (hasta 255); si ya gira bien, vuelve a VEL_GIRO
      if (now - giro.tCtl >= 50) {
        giro.tCtl = now;
        if (now - giro.t0 > 250 && vel < 30.0f) giro.pwm = min(255.0f, giro.pwm + 10.0f);
        else if (vel > 60.0f && giro.pwm > giro.potencia) giro.pwm = max((float)giro.potencia, giro.pwm - 5.0f);
      }
    } else if (now - giro.tFase >= giro.tToque) {
      frenar();
      giro.rateSuelta = 0;                       // en los toques se aprende la ganancia
      giro.fase = 1; giro.tFase = now;
      return false;
    }
    int p = (giro.intentos == 0) ? (int)giro.pwm : (int)max(pwmToque, (float)giro.potencia);
    controlMotores(p * k, -p * k);
    return false;
  }

  if ((now - giro.tFase > 120 && fabs(rateY) < 2.0f) || now - giro.tFase > 700) {
    if (giro.intentos == 0) {
      if (giro.rateSuelta > 15.0f) {
        float real = fabs(yawAcum - giro.yawSuelta) / giro.rateSuelta;
        coastK = constrain(0.6f * coastK + 0.4f * real, 0.02f, 0.40f);
      }
    } else {
      float movido = fabs(yawAcum - giro.yawToque0);
      if (movido < 0.3f) pwmToque = min(255.0f, max(pwmToque, (float)giro.potencia) + 25.0f);   // no lo movió: más fuerza
      else if (giro.tToque > 0) gananciaToque = constrain(0.6f * gananciaToque + 0.4f * movido / giro.tToque, 0.005f, 0.5f);
    }
    if (fabs(err) <= TOL_GIRO || giro.intentos >= giro.maxIntentos || now - giro.t0 > giro.limite) return true;
    giro.intentos++;
    giro.dir = (err >= 0) ? 1 : -1;
    giro.tToque = (unsigned long)constrain(fabs(err) / gananciaToque, 20.0f, 300.0f);
    giro.yawToque0 = yawAcum;
    giro.fase = 0; giro.tFase = now;
  }
  return false;
}
#else
bool giroPaso() {
  unsigned long now = millis();
  float err = giro.objetivo - yawAcum;

  if (giro.fase == 0) {
    float vel = fabs(rateY);
    bool sePaso = (giro.dir > 0) ? (err <= 0) : (err >= 0);
    if (sePaso || fabs(err) <= coastK * vel + 0.3f || now - giro.t0 > giro.limite) {
      frenar();
      giro.yawSuelta = yawAcum; giro.rateSuelta = vel;
      giro.fase = 1; giro.tFase = now;
      return false;
    }
    if (now - giro.tCtl >= 20) {
      giro.tCtl = now;
      float vObj = constrain(fabs(err) * K_APROX, VEL_ANG_MIN, VEL_ANG_MAX);
      if (giro.intentos > 0) vObj = VEL_ANG_MIN;
      if (!giro.movio) {
        if (vel > 8.0f) { giro.movio = true; pwmArranque = (int)(0.7f * pwmArranque + 0.3f * giro.pwm); }
        else giro.pwm += 8;
      } else {
        giro.pwm += constrain((vObj - vel) * 0.35f, -6.0f, 10.0f);
      }
      giro.pwm = constrain(giro.pwm, (float)PWM_GIRO_MIN, 255.0f);
    }
    int p = (int)giro.pwm;
    if (giro.intentos == 0 && now - giro.t0 < 100) p = min(255, p + 60);
    int k = giro.dir * giro.kSube;
    controlMotores(p * k, -p * k);
    return false;
  }

  if ((now - giro.tFase > 120 && fabs(rateY) < 2.0f) || now - giro.tFase > 700) {
    if (giro.rateSuelta > 15.0f) {
      float real = fabs(yawAcum - giro.yawSuelta) / giro.rateSuelta;
      coastK = constrain(0.6f * coastK + 0.4f * real, 0.02f, 0.30f);
    }
    if (fabs(err) <= TOL_GIRO || giro.intentos >= giro.maxIntentos || now - giro.t0 > giro.limite) return true;
    giro.intentos++;
    giro.dir = (err >= 0) ? 1 : -1;
    giro.pwm = pwmArranque * 0.85f; giro.movio = false;
    giro.fase = 0; giro.tFase = giro.tCtl = now;
  }
  return false;
}
#endif

// ---------------- RADAR ----------------
float medirDistancia() {
  digitalWrite(pinTrigger, LOW);
  delayMicroseconds(2);
  digitalWrite(pinTrigger, HIGH);
  delayMicroseconds(10);
  digitalWrite(pinTrigger, LOW);
  long dur = pulseIn(pinEcho, HIGH, 18000UL);
  if (dur == 0) return 300.0f;
  return dur * 0.0343f / 2.0f;
}

void reiniciarSectores() {
  for (int i = 0; i < N_SECT; i++) distSectores[i] = 300.0f;
}

// distancia mínima en un abanico de ángulos de servo [a0, a1]
float distEntre(int a0, int a1) {
  float m = 300.0f;
  for (int i = 0; i < N_SECT; i++) {
    int a = SERVO_MIN + i * SERVO_PASO;
    if (a >= a0 && a <= a1 && distSectores[i] < m) m = distSectores[i];
  }
  return m;
}
// promedio en un abanico (para elegir hacia dónde hay más lugar)
float promEntre(int a0, int a1) {
  float s = 0; int n = 0;
  for (int i = 0; i < N_SECT; i++) {
    int a = SERVO_MIN + i * SERVO_PASO;
    if (a >= a0 && a <= a1) { s += distSectores[i]; n++; }
  }
  return n ? s / n : 300.0f;
}
float distFrente() { return distEntre(SERVO_CENTRO - 15, SERVO_CENTRO + 15); }

// ¿el robot avanza solo? (patrulla en recta o tramo recto de la repetición)
bool avanzandoSolo() {
  if (estado == 'U' && !esquivando) return true;
  if (modoAuto && segAct.vi != 0 && (segAct.vi > 0) == (segAct.vd > 0)) return true;
  return false;
}

void registrarLectura(int ang, float dist) {
  int idx = (ang - SERVO_MIN) / SERVO_PASO;
  if (idx >= 0 && idx < N_SECT) distSectores[idx] = dist;
  Serial.print(F("R,"));
  Serial.print(ang);
  Serial.print(F(","));
  Serial.println(dist, 1);
}

void actualizarRadar() {
  if (!radarActivo) return;
  if (millis() - tServo < T_PASO_SERVO) return;
  tServo = millis();

  int lo = SERVO_MIN, hi = SERVO_MAX;
  if (avanzandoSolo()) { lo = SERVO_CENTRO - ANGOSTO; hi = SERVO_CENTRO + ANGOSTO; }
  anguloServo += pasoServo;
  if (anguloServo >= hi) { anguloServo = hi; pasoServo = -SERVO_PASO; }
  if (anguloServo <= lo) { anguloServo = lo; pasoServo = SERVO_PASO; }

  if (!servoRadar.attached()) servoRadar.attach(pinServo);
  servoRadar.write(anguloServo);
  registrarLectura(anguloServo, medirDistancia());
}

// Barrido completo 0°–180° con el robot quieto (el MPU sigue midiendo)
void escaneoCompleto() {
  if (!radarActivo) return;
  if (!servoRadar.attached()) servoRadar.attach(pinServo);
  servoRadar.write(SERVO_MIN);
  esperar(250);                                   // el servo vuelve al borde
  for (int a = SERVO_MIN; a <= SERVO_MAX; a += SERVO_PASO) {
    servoRadar.write(a);
    esperar(70);
    registrarLectura(a, medirDistancia());
  }
  anguloServo = SERVO_MAX; pasoServo = -SERVO_PASO;
  tServo = millis();
}

void apagarRadar() {
  radarActivo = false;
  anguloServo = SERVO_CENTRO;
  if (servoRadar.attached()) {
    servoRadar.write(SERVO_CENTRO);
    esperar(150);
    servoRadar.detach();
  }
}

void encenderRadar() {
  radarActivo = true;
  if (!servoRadar.attached()) servoRadar.attach(pinServo);
  servoRadar.write(anguloServo);
}

// ---------------- PATRULLA ----------------
int8_t kSubePorSigno() { return (signoRumbo < 0) ? 1 : -1; }

void iniciarPatrulla() {
  if (grabando) pararGrabacion();
  frenar();
  encenderRadar();
  reiniciarSectores();
  tiemposGiros[0] = 0; tiemposGiros[1] = 0; tiemposGiros[2] = 0;
  estado = 'U';
  rumboPatrulla = yawAcum;
  integralRumbo = 0;
  tPID = millis();
  esquivando = false;
  Serial.println(F("# PATRULLA RADAR INICIADA"));
}

// Con el robot pesado y rápido frena más largo: reacciona antes (35 cm al frente)
// y también mira las diagonales (60° y 120°), por donde roza columnas y esquinas.
const float DIST_PATRULLA_FRENTE = 35.0f;
const float DIST_PATRULLA_DIAG   = 22.0f;

void ejecutarPatrulla() {
  bool obstaculo = distFrente() < DIST_PATRULLA_FRENTE ||
                   distEntre(SERVO_CENTRO - ANGOSTO, SERVO_CENTRO + ANGOSTO) < DIST_PATRULLA_DIAG;
  if (obstaculo && !esquivando) {
    frenar();
    esperar(100);
    controlMotores(-VEL_PATRULLA, -VEL_PATRULLA);   // retroceso de seguridad
    esperar(400);
    frenar();
    esperar(150);
    escaneoCompleto();                         // mira los 180° antes de decidir

    unsigned long ahora = millis();
    tiemposGiros[0] = tiemposGiros[1];
    tiemposGiros[1] = tiemposGiros[2];
    tiemposGiros[2] = ahora;

    if (tiemposGiros[0] > 0 && (tiemposGiros[2] - tiemposGiros[0] < 5000UL)) {
      rumboPatrulla += 180.0f;
      tiemposGiros[0] = 0; tiemposGiros[1] = 0; tiemposGiros[2] = 0;
      Serial.println(F("# ATASCO DETECTADO: GIRO 180"));
    } else {
      float promIzq = promEntre(SERVO_CENTRO + 30, SERVO_MAX);   // lado izquierdo
      float promDer = promEntre(SERVO_MIN, SERVO_CENTRO - 30);   // lado derecho
      if (promIzq > promDer) rumboPatrulla -= 90.0f;
      else                   rumboPatrulla += 90.0f;
    }
    esquivando = true;
    giroIniciar(rumboPatrulla, kSubePorSigno(), 1, VEL_GIRO_PATRULLA);
  }

  if (esquivando) {
    if (giroPaso()) {
      frenar();
      esquivando = false;
      reiniciarSectores();
      integralRumbo = 0;
      tPID = millis();
    }
  } else {
    rectoConRumbo(VEL_PATRULLA, VEL_PATRULLA, rumboPatrulla);
  }
}

// ---------------- MANUAL Y GRABACIÓN ----------------
void actualizarManual() {
  if (manModo == 1) {
    rectoConRumbo(manBaseVi, manBaseVd, rumboManual);
  } else if (manModo == 2) {
    int extra = (millis() - tKickManual < 120) ? 60 : 0;
    controlMotores(manBaseVi + (manBaseVi > 0 ? extra : -extra),
                   manBaseVd + (manBaseVd > 0 ? extra : -extra));
  }
}

void emitirSeg() {
  Serial.print(F("E,")); Serial.print((int)recN++);
  Serial.print(F(","));  Serial.print(recVi);
  Serial.print(F(","));  Serial.print(recVd);
  Serial.print(F(","));  Serial.print(millis() - recT0);
  Serial.print(F(","));  Serial.print(recYS, 1);
  Serial.print(F(","));  Serial.println(yawAcum - yawRef0, 1);
}

void comando(int nvi, int nvd) {
  if (manModo == 2) {
    float dY = yawAcum - yawIniGiro;
    if (fabs(dY) > 20.0f) {
      signoRumbo = (((manBaseVd - manBaseVi) > 0) == (dY > 0)) ? 1.0f : -1.0f;
    }
  }
  if (nvi == 0 && nvd == 0) {
    frenar();
  } else if (nvi == nvd) {
    manModo = 1; manBaseVi = nvi; manBaseVd = nvd;
    rumboManual = yawAcum; integralRumbo = 0; tPID = millis();
    rectoConRumbo(nvi, nvd, rumboManual);
  } else {
    manModo = 2; manBaseVi = nvi; manBaseVd = nvd;
    tKickManual = millis();
    yawIniGiro = yawAcum;
    controlMotores(nvi + (nvi > 0 ? 60 : -60), nvd + (nvd > 0 ? 60 : -60));
  }
  if (!grabando) return;
  if (nvi == recVi && nvd == recVd) return;
  if (!recPrimero) emitirSeg();
  recPrimero = false;
  recVi = nvi; recVd = nvd;
  recT0 = millis();
  recYS = yawAcum - yawRef0;
}

void iniciarGrabacion() {
  if (modoAuto) return;
  frenar();
  grabando = true; recPrimero = true; recN = 0;
  recVi = 0; recVd = 0; recT0 = millis();
  yawRef0 = yawAcum; recYS = 0;
  estado = 'G';
  Serial.println(F("# REC INICIO"));
}

void pararGrabacion() {
  if (!grabando) return;
  frenar();
  if (!recPrimero) emitirSeg();
  grabando = false;
  estado = 'M';
  Serial.print(F("# REC FIN ")); Serial.println((int)recN);
}

// ---------------- CALIBRACIÓN DE ESCALA (tecla Q) ----------------
// 1) Alineá el robot con una baldosa y apretá Q.
// 2) Giralo a mano, apoyado en el piso, 1, 2 o 3 vueltas completas y volvé a alinearlo.
// 3) Apretá Q otra vez: calcula la escala y la guarda en EEPROM.
void calibrarEscala() {
  if (!calibrandoEscala) {
    frenar(); modoAuto = false;
    calibrandoEscala = true; estado = 'Q';
    yawCal0 = yawAcum;
    Serial.println(F("# CAL ESCALA: gira el robot a mano N vueltas, alinea y apreta Q"));
    return;
  }
  calibrandoEscala = false; estado = 'M';
  float medido = fabs(yawAcum - yawCal0);
  int vueltas = (int)(medido / 360.0f + 0.5f);
  if (vueltas < 1 || fabs(medido - 360.0f * vueltas) > 0.08f * 360.0f * vueltas) {
    Serial.print(F("# CAL ESCALA FALLO, medido ")); Serial.println(medido, 1);
    return;
  }
  escalaGiro = constrain(escalaGiro * (360.0f * vueltas) / medido, 0.9f, 1.1f);
  EEPROM.put(EE_ESCALA, escalaGiro);
  EEPROM.put(EE_MAGIC_ESC, MAGIC);
  escalaCalibrada = true;
  Serial.print(F("# ESCALA ")); Serial.print(escalaGiro, 4);
  Serial.print(F(" CAL (")); Serial.print(vueltas); Serial.println(F(" vueltas)"));
}

// ---------------- REPETICIÓN ----------------
void terminarRepeticion(bool ok) {
  frenar();
  modoAuto = false;
  estado = 'M';
  EEPROM.put(EE_COAST, coastK);
  if (ok) Serial.println(F("# REPETICION FIN"));
  else Serial.println(F("# REPETICION CORTADA"));
}

void cargarSeg(uint8_t i) {
  EEPROM.get(EE_SEGS + (int)i * (int)sizeof(Seg), segAct);
}

void iniciarRepeticion() {
  if (grabando) { Serial.println(F("# PARA LA GRABACION PRIMERO (H)")); return; }
  if (nSeg == 0) { Serial.println(F("# SIN PROGRAMA: envialo desde la PC")); return; }
  frenar();
  esperar(400);
  yawBase = yawAcum;
  segIdx = 0;
  cargarSeg(0);
  segIniciado = false;
  tSeg = millis();
  integralRumbo = 0; tPID = tSeg;
  modoAuto = true;
  estado = 'R';
  Serial.print(F("# REPETIR ")); Serial.print((int)nSeg); Serial.println(F(" tramos"));
}

void siguienteSeg() {
  Serial.print(F("# S,")); Serial.print((int)segIdx);
  Serial.print(F(","));   Serial.print(yawAcum - yawBase, 1);
  Serial.print(F(","));   Serial.println(segAct.yE / 10.0f, 1);
  segIdx++;
  tSeg = millis();
  segIniciado = false;
  integralRumbo = 0; tPID = tSeg;
  if (segIdx >= nSeg) { terminarRepeticion(true); return; }
  cargarSeg(segIdx);
}

bool girandoAhora() {
  if (modoAuto && segAct.vi != 0 && (segAct.vi > 0) != (segAct.vd > 0)) return true;
  if (estado == 'U' && esquivando) return true;
  if (manModo == 2) return true;
  return false;
}

void ejecutarRepeticion() {
  Seg &s = segAct;
  float yS = s.yS / 10.0f, yE = s.yE / 10.0f;

  if (s.vi == 0 && s.vd == 0) {                       // PAUSA
    frenar();
    unsigned long dur = s.ms;
    if (dur < 400) dur = 400;
    if (dur > 1500) dur = 1500;
    if (millis() - tSeg >= dur) siguienteSeg();
  }
  else if ((s.vi > 0) == (s.vd > 0)) {                // RECTO por tiempo
    if (!segIniciado) { segIniciado = true; msPausadoObst = 0; esperandoObst = false; reiniciarSectores(); }
    float dFrente = distFrente();
    if (PARAR_SI_OBSTACULO && s.vi > 0) {
      if (!esperandoObst && dFrente < DIST_SEGURIDAD) {
        esperandoObst = true; tPausaObst = millis(); tLibre = 0; frenar();
        Serial.println(F("# OBSTACULO: ESPERO"));
      }
      if (esperandoObst) {
        frenar();
        if (dFrente > DIST_SEGURIDAD + 5.0f) { if (tLibre == 0) tLibre = millis(); }
        else tLibre = 0;
        if (tLibre != 0 && millis() - tLibre > 600) {
          esperandoObst = false; msPausadoObst += millis() - tPausaObst;
          integralRumbo = 0; tPID = millis();
        }
        return;
      }
    }
    if (millis() - tSeg - msPausadoObst >= s.ms) { siguienteSeg(); return; }
    rectoConRumbo(s.vi, s.vd, yawBase + yS);
  }
  else {                                              // GIRO PRECISO a rumbo absoluto
    if (!segIniciado) {
      segIniciado = true;
      int8_t kSube = ((s.vi > 0) == (yE >= yS)) ? 1 : -1;
      giroIniciar(yawBase + yE, kSube, 4, VEL_GIRO);
    }
    if (giroPaso()) {
      Serial.print(F("# G,")); Serial.print((int)segIdx); Serial.print(F(","));
      Serial.print(yawAcum - (yawBase + yE), 2); Serial.print(F(","));
      Serial.println(coastK, 3);
      frenar();
      siguienteSeg();
    }
  }
}

// ---------------- RECEPCIÓN DEL PROGRAMA ----------------
void guardarNSeg() { EEPROM.put(EE_NSEG, nSeg); EEPROM.put(EE_MAGIC_PROG, MAGIC); }

void parsearLinea() {
  linea[lineaLen] = 0;
  char *t[5];
  uint8_t n = 0;
  char *tok = strtok(linea, ",");
  while (tok && n < 5) { t[n++] = tok; tok = strtok(NULL, ","); }
  if (n != 5 || nSeg >= MAX_SEG) { Serial.println(F("# ERR PROG")); return; }
  Seg s;
  s.vi = atoi(t[0]);
  s.vd = atoi(t[1]);
  s.ms = (uint16_t)atol(t[2]);
  s.yS = (int16_t)(atof(t[3]) * 10.0f);
  s.yE = (int16_t)(atof(t[4]) * 10.0f);
  EEPROM.put(EE_SEGS + (int)nSeg * (int)sizeof(Seg), s);
  nSeg++;
  guardarNSeg();
  Serial.print(F("# OK ")); Serial.println((int)nSeg);
}

// ---------------- SENSORES ----------------
void updateRGBColor() {
  bool rOn = (rgbColor & 1) != 0;
  bool gOn = (rgbColor & 2) != 0;
  bool bOn = (rgbColor & 4) != 0;
#if RGB_INVERTIDO
  digitalWrite(pinLedR, rOn ? LOW : HIGH);
  digitalWrite(pinLedG, gOn ? LOW : HIGH);
  digitalWrite(pinLedB, bOn ? LOW : HIGH);
#else
  digitalWrite(pinLedR, rOn ? HIGH : LOW);
  digitalWrite(pinLedG, gOn ? HIGH : LOW);
  digitalWrite(pinLedB, bOn ? HIGH : LOW);
#endif
}

void cycleRGB() {
  rgbColor = (rgbColor + 1) & 0x07;
  updateRGBColor();
  Serial.print(F("# RGB ")); Serial.println(rgbColor);
}

void toggleBuzzer() {
  buzzerState = !buzzerState;
  if (nivelGas < 3) digitalWrite(pinBuzzer, buzzerState ? HIGH : LOW);   // en alarma extrema manda la sirena
  Serial.print(F("# BUZZER ")); Serial.println(buzzerState ? F("ON") : F("OFF"));
}

// El DHT11 apaga las interrupciones ~4 ms: solo se lee cuando no llega nada por
// Bluetooth (ni línea de programa a medias) y el robot no está girando.
bool dhtSeguro() {
  if (leyendoLinea || Serial.available()) return false;
  if (millis() - tUltimoRx < 400) return false;
  if (girandoAhora() || calibrandoEscala) return false;
  return true;
}

void actualizarSensores() {
  unsigned long now = millis();
  if (now - tLectura >= 100) {            // PIR y MQ-135 cada 100 ms
    tLectura = now;
    pirState = digitalRead(pinPIR);
    int raw = analogRead(pinMQ135);
    if (!mqIniciado) { mqValue = raw; mqIniciado = true; }
    else mqValue = (mqValue * 3 + raw) / 4;
    actualizarAlarmaGas();
  }
  sirenaGas();
  if (now - tDHT >= 2500 && dhtSeguro()) { // DHT11 cada 2.5 s, solo en momento seguro
    tDHT = now;
    float t = dht.readTemperature();
    float h = dht.readHumidity();
    if (!isnan(t)) dhtTemp = t;
    if (!isnan(h)) dhtHum = h;
  }
}

// Calcula el nivel de gas con histéresis y maneja la sirena del buzzer
void actualizarAlarmaGas() {
  const int umbral[4] = {0, GAS_MEDIO, GAS_ALTO, GAS_EXTREMO};
  uint8_t n = nivelGas;
  while (n < 3 && mqValue >= umbral[n + 1]) n++;                         // sube
  while (n > 0 && mqValue < umbral[n] - GAS_HISTERESIS) n--;            // baja
  if (n != nivelGas) {
    nivelGas = n;
    Serial.print(F("# GAS ")); Serial.print((int)nivelGas);
    Serial.print(F(",")); Serial.println(mqValue);
    if (nivelGas < 3) digitalWrite(pinBuzzer, buzzerState ? HIGH : LOW);  // devuelve el buzzer a como estaba
  }
}

// Sirena del buzzer en nivel extremo (se revisa en cada vuelta del loop)
void sirenaGas() {
  if (nivelGas == 3) {                                                   // pitidos rápidos
    unsigned long now = millis();
    if (now - tSirena >= (sirenaOn ? 180UL : 120UL)) {
      tSirena = now; sirenaOn = !sirenaOn;
      digitalWrite(pinBuzzer, sirenaOn ? HIGH : LOW);
    }
  }
}

void enviarSensores() {
  Serial.print(F("S,"));
  Serial.print(mqValue);       Serial.print(F(","));
  Serial.print(dhtTemp, 1);    Serial.print(F(","));
  Serial.print(dhtHum, 1);     Serial.print(F(","));
  Serial.print(pirState ? 1 : 0);   Serial.print(F(","));
  Serial.print((rgbColor & 1) ? 1 : 0); Serial.print(F(","));
  Serial.print((rgbColor & 2) ? 1 : 0); Serial.print(F(","));
  Serial.print((rgbColor & 4) ? 1 : 0); Serial.print(F(","));
  Serial.print(buzzerState ? 1 : 0);  Serial.print(F(","));
  Serial.println((int)nivelGas);
}

// ---------------- SERIAL ----------------
void procesarSerial() {
  while (Serial.available()) {
    char c = Serial.read();
    tUltimoRx = millis();

    if (leyendoLinea) {
      if (c == '\n' || c == '\r') { leyendoLinea = false; parsearLinea(); }
      else if (lineaLen < sizeof(linea) - 1) linea[lineaLen++] = c;
      continue;
    }
    if (c == 'P') { leyendoLinea = true; lineaLen = 0; continue; }
    if (c == '\n' || c == '\r' || c == ' ') continue;

    if (c == 'Q') { calibrarEscala(); continue; }
    if (calibrandoEscala) continue;

    // LED y buzzer no interrumpen lo que esté haciendo el robot
    if (c == 'L') { cycleRGB(); continue; }
    if (c == 'Z') { toggleBuzzer(); continue; }

    if (modoAuto) terminarRepeticion(false);
    if (estado == 'U' && c != 'U') { frenar(); estado = 'M'; }

    if (c == 'W') comando(VEL_RECTO, VEL_RECTO);
    else if (c == 'S') comando(-VEL_RECTO, -VEL_RECTO);
    else if (c == 'A') comando(-VEL_GIRO, VEL_GIRO);
    else if (c == 'D') comando(VEL_GIRO, -VEL_GIRO);
    else if (c == 'X') comando(0, 0);
    else if (c == 'G') iniciarGrabacion();
    else if (c == 'H') pararGrabacion();
    else if (c == 'C') { nSeg = 0; guardarNSeg(); Serial.println(F("# PROGRAMA BORRADO")); }
    else if (c == 'I') iniciarRepeticion();
    else if (c == 'U') {
      if (estado == 'U') { frenar(); estado = 'M'; }
      else iniciarPatrulla();
    }
    else if (c == 'K') {
      if (radarActivo) apagarRadar();
      else encenderRadar();
    }
  }
}

void setup() {
  Serial.begin(9600);
  Wire.begin(); Wire.setClock(400000);

  pinMode(pinPWM_Izq, OUTPUT); pinMode(pinPWM_Der, OUTPUT);
  pinMode(pinDir_Izq, OUTPUT); pinMode(pinDir_Der, OUTPUT);
  pinMode(pinTrigger, OUTPUT); pinMode(pinEcho, INPUT);

  pinMode(pinPIR, INPUT);
  pinMode(pinBuzzer, OUTPUT);
  pinMode(pinLedR, OUTPUT);
  pinMode(pinLedG, OUTPUT);
  pinMode(pinLedB, OUTPUT);
  digitalWrite(pinBuzzer, LOW);
  dht.begin();
  updateRGBColor();

  encenderRadar();
  frenar();
  reiniciarSectores();

  // Datos guardados en EEPROM
  uint16_t m;
  if (EEPROM.get(EE_MAGIC_ESC, m) == MAGIC) {
    float e; EEPROM.get(EE_ESCALA, e);
    if (e > 0.9f && e < 1.1f) { escalaGiro = e; escalaCalibrada = true; }
    float c; EEPROM.get(EE_COAST, c);
    if (c > 0.02f && c < 0.30f) coastK = c;
  }
  if (EEPROM.get(EE_MAGIC_PROG, m) == MAGIC) {
    EEPROM.get(EE_NSEG, nSeg);
    if (nSeg > MAX_SEG) nSeg = 0;
  }

  wReg(MPU_ADDR, 0x6B, 0x00); delay(100); wReg(MPU_ADDR, 0x6B, 0x01); delay(50);
  wReg(MPU_ADDR, 0x1A, 0x04); wReg(MPU_ADDR, 0x1D, 0x04);

  Serial.println(F("# QUIETO 3s PARA CALIBRAR GIROSCOPIO..."));
  long sx=0, sy=0, sz=0; uint8_t b[14]; int n=0;
  for (int i=0; i<600; i++) {
    if (rBytes(MPU_ADDR, 0x3B, 14, b)) {
      sx += (int16_t)((b[8]<<8)|b[9]); sy += (int16_t)((b[10]<<8)|b[11]); sz += (int16_t)((b[12]<<8)|b[13]); n++;
    } delay(5);
  }
  if (n == 0) n = 1;
  gbx = sx/(float)n/131.0; gby = sy/(float)n/131.0; gbz = sz/(float)n/131.0;
  Serial.print(F("# ESCALA ")); Serial.print(escalaGiro, 4);
  Serial.println(escalaCalibrada ? F(" CAL") : F(" SIN CAL (usa la tecla Q)"));
  Serial.print(F("# PROGRAMA EN MEMORIA: ")); Serial.print((int)nSeg); Serial.println(F(" tramos"));
  Serial.println(F("# MPU LISTO. Conecta el Bluetooth a la PC."));
  tSensores = millis();
}

void loop() {
  static unsigned long lastTx = 0;

  actualizarIMU();
  if (!girandoAhora()) actualizarRadar();    // no barre mientras gira
  actualizarSensores();
  procesarSerial();

  if (modoAuto) ejecutarRepeticion();
  else if (estado == 'U') ejecutarPatrulla();
  else actualizarManual();

  if (millis() - lastTx >= 200) {
    lastTx = millis();
    Serial.print(F("T,"));
    Serial.print(P, 1); Serial.print(F(","));
    Serial.print(R, 1); Serial.print(F(","));
    Serial.print(Y, 1); Serial.print(F(","));
    Serial.print(vi); Serial.print(F(","));
    Serial.print(vd); Serial.print(F(","));
    Serial.println(estado);
  }

  if (millis() - tSensores >= 2000) {
    tSensores = millis();
    enviarSensores();
  }
}
