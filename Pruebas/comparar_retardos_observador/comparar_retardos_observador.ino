/* Comparacion de retardos de entrada de 1 y 2 muestras.
 * Dos observadores angulares reciben las mismas mediciones. La excitacion
 * es independiente de las estimaciones. Ver canales de Simulink en README.
 */
#include <Wire.h>
#include <Servo.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>
#include <math.h>
#include <string.h>
#include "coeficientes_observador_tustin.h"

const uint8_t PIN_SERVO = 9;
const int PULSO_CENTRO_US = 1544;
const uint32_t TS_US = 20000UL;
// Mismo filtro complementario Tustin de Practica7, Ts=20 ms.
const uint8_t RETARDOS[] = {1, 2};
const uint8_t N_OBSERVADORES = sizeof(RETARDOS) / sizeof(RETARDOS[0]);
const uint8_t HISTORIAL_U = 4;
const uint8_t N_CANALES = 8;
const uint8_t BYTES_TRAMA = 4 + N_CANALES * sizeof(float);
float historialU[HISTORIAL_U] = {};
float xhat[N_OBSERVADORES][2] = {};
float thetaAnterior = 0;
float accAnterior = 0, gyroAnterior = 0, omegaGyro = 0;
bool filtroInicializado = false, observadorInicializado = false;
uint8_t fallo = 0; // bits: 1 IMU, 2 plazo, 4 TX, 8 no finito
// Limites operativos de TP2/Informe/main.tex; sin saturacion angular adicional.
const int PULSO_MIN_US = 1100, PULSO_MAX_US = 2000;
// Misma excitacion que validar_observador_tustin de Practica7.
const uint32_t INTERVALO_EXCITACION_US = 2000000UL;
static_assert(INTERVALO_EXCITACION_US % TS_US == 0, "Escalon de muestras enteras");
const uint16_t MUESTRAS_POR_ESCALON = INTERVALO_EXCITACION_US / TS_US;
const uint16_t SECUENCIA_SERVO_US[] = {PULSO_CENTRO_US, 1800, PULSO_CENTRO_US, 1300};
const uint8_t N_ESCALONES = sizeof(SECUENCIA_SERVO_US) / sizeof(SECUENCIA_SERVO_US[0]);
static_assert(sizeof(float) == 4, "La trama requiere float32");

Servo miServo;
Adafruit_MPU6050 mpu;
float biasGyro = 0, anguloFiltrado = 0, offsetAngulo = 0;
int pulsoUs = PULSO_CENTRO_US;
uint32_t siguienteUs = 0;
uint8_t escalon = 0;
uint16_t cuentaEscalon = 0;
bool detenido = false;

bool vencido(uint32_t ahora, uint32_t plazo) {
  return (int32_t)(ahora - plazo) >= 0;
}

void detener() {
  detenido = true;
  pulsoUs = PULSO_CENTRO_US;
  miServo.writeMicroseconds(pulsoUs);
  digitalWrite(LED_BUILTIN, HIGH);
}

float anguloAcc(const sensors_event_t &a) {
  return atan2(a.acceleration.y,
               sqrt(sq(a.acceleration.x) + sq(a.acceleration.z))) * 180.0f / PI;
}

void actualizarAngulo() {
  sensors_event_t a, g, t;
  mpu.getEvent(&a, &g, &t);
  const float acc = anguloAcc(a);
  omegaGyro = g.gyro.x - biasGyro;
  const float gyroDps = omegaGyro * 180.0f / PI;
  if (!filtroInicializado) {
    anguloFiltrado = acc;
    accAnterior = acc;
    gyroAnterior = gyroDps;
    filtroInicializado = true;
    return;
  }
  anguloFiltrado = FILTRO_A*anguloFiltrado +
      FILTRO_ACC*(acc + accAnterior) + FILTRO_GYRO*(gyroDps + gyroAnterior);
  accAnterior = acc;
  gyroAnterior = gyroDps;
}

void actualizarObservador(float theta, bool valida) {
  if (!valida) {
    observadorInicializado = false;
    return;
  }
  if (!observadorInicializado) {
    for (uint8_t obs = 0; obs < N_OBSERVADORES; ++obs) {
      xhat[obs][0] = theta;
      xhat[obs][1] = 0;
    }
    thetaAnterior = theta;
    observadorInicializado = true;
    return;
  }

  const float sumaTheta = theta + thetaAnterior;
  for (uint8_t obs = 0; obs < N_OBSERVADORES; ++obs) {
    const uint8_t d = RETARDOS[obs];
    const float sumaU = historialU[d] + historialU[d + 1];
    const float thetaEst = xhat[obs][0];
    const float omegaEst = xhat[obs][1];
    const float thetaNueva = OBS_A11*thetaEst + OBS_A12*omegaEst +
        OBS_BU1*sumaU + OBS_BY1*sumaTheta;
    const float omegaNueva = OBS_A21*thetaEst + OBS_A22*omegaEst +
        OBS_BU2*sumaU + OBS_BY2*sumaTheta;
    if (!isfinite(thetaNueva) || !isfinite(omegaNueva)) {
      fallo |= 8;
      detener();
      observadorInicializado = false;
      return;
    }
    xhat[obs][0] = thetaNueva;
    xhat[obs][1] = omegaNueva;
  }
  thetaAnterior = theta;
}

void enviarTrama(float theta) {
  if (Serial.availableForWrite() < BYTES_TRAMA ||
      (int32_t)(siguienteUs - micros()) < 4000) {
    fallo |= 4;
    detener();
    return;
  }
  uint8_t trama[BYTES_TRAMA] = {'a', 'b', 'c', 'd'};
  const float noValido = NAN;
  const float valores[N_CANALES] = {
    isfinite(theta) ? theta : noValido,
    isfinite(omegaGyro) ? omegaGyro : noValido,
    observadorInicializado ? xhat[0][0] : noValido,
    observadorInicializado ? xhat[0][1] : noValido,
    observadorInicializado ? xhat[1][0] : noValido,
    observadorInicializado ? xhat[1][1] : noValido,
    historialU[0],
    (float)fallo
  };
  for (uint8_t i = 0; i < N_CANALES; ++i) {
    uint32_t bits;
    memcpy(&bits, &valores[i], 4);
    for (uint8_t j = 0; j < 4; ++j)
      trama[4 + 4*i + j] = (uint8_t)(bits >> (8*j));
  }
  Serial.write(trama, sizeof(trama));
}

void aplicarExcitacion() {
  pulsoUs = constrain((int)SECUENCIA_SERVO_US[escalon],
                      PULSO_MIN_US, PULSO_MAX_US);
  miServo.writeMicroseconds(pulsoUs);
}
void setup() {
  pinMode(LED_BUILTIN, OUTPUT);
  digitalWrite(LED_BUILTIN, LOW);
  Serial.begin(115200);
  miServo.writeMicroseconds(PULSO_CENTRO_US);
  miServo.attach(PIN_SERVO);
  Wire.begin();
  Wire.setClock(400000);
#if defined(WIRE_HAS_TIMEOUT)
  Wire.setWireTimeout(3000, true);
#endif
  if (!mpu.begin(0x68)) {
    detener();
    while (true) {}
  }
  mpu.setAccelerometerRange(MPU6050_RANGE_2_G);
  mpu.setGyroRange(MPU6050_RANGE_2000_DEG);
  mpu.setFilterBandwidth(MPU6050_BAND_44_HZ);

  // 100 muestras a 20 ms: ~2 s en centro, sin transmision ni excitacion.
  // Primer segundo: bias gyro. Segundo: filtro y promedio del cero.
  siguienteUs = micros() + TS_US;
  float sumaGyro = 0, sumaAngulo = 0;
  for (uint8_t i = 0; i < 100; ++i) {
    while (!vencido(micros(), siguienteUs)) {}
    siguienteUs += TS_US;
    if (i < 50) {
      sensors_event_t a, g, t;
      mpu.getEvent(&a, &g, &t);
      sumaGyro += g.gyro.x;
      anguloFiltrado = anguloAcc(a);
      if (i == 49) biasGyro = sumaGyro / 50.0f;
    } else {
      actualizarAngulo();
      if (i >= 75) sumaAngulo += anguloFiltrado;
    }
    if (vencido(micros(), siguienteUs)) {
      detener();
      while (true) {}
    }
  }
  offsetAngulo = sumaAngulo / 25.0f;
}

void loop() {
  const uint32_t ahora = micros();
  if (!vencido(ahora, siguienteUs)) return;
  siguienteUs += TS_US; // Grilla absoluta, sin acumular tiempo de ejecucion.
  if (vencido(ahora, siguienteUs)) {
    fallo |= 2; detener();
    while (true) {} // No fabricar muestras consecutivas para recuperar tiempo.
  }
  actualizarAngulo();
  const float theta = (anguloFiltrado - offsetAngulo)*PI/180.0f;
  const bool valida = isfinite(theta) && isfinite(omegaGyro);
  if (!valida) {
    fallo |= 1; detener();
  }

  if (!detenido) {
    aplicarExcitacion();
    if (++cuentaEscalon >= MUESTRAS_POR_ESCALON) {
      cuentaEscalon = 0;
      escalon = (escalon + 1) % N_ESCALONES;
    }
  }
  // Tras desplazar: historialU[j] = u[k-j].
  for (int i = HISTORIAL_U - 1; i > 0; --i)
    historialU[i] = historialU[i-1];
  historialU[0] = pulsoUs - PULSO_CENTRO_US;
  actualizarObservador(theta, valida);
  enviarTrama(theta);
  if (vencido(micros(), siguienteUs)) {
    fallo |= 2; detener();
    while (true) {} // Ensayo invalido por plazo perdido.
  }
}

