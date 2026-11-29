/* TP3: seguimiento de posicion, u = -K*xhat + Fr*p_ref, a 50 Hz.
 * Ejecutar los dos scripts MATLAB antes de compilar.
 * Mantener barra horizontal y equipo quieto durante calibracion.
 * Retardo de planta: 40 ms en el observador; no se demora la orden al servo.
 * Trama abcd + 10 float32 LE. Ver README.md.
 */
#include <Wire.h>
#include <Servo.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>
#include <math.h>
#include <string.h>
#include "coeficientes_observador_completo.h"
#include "coeficientes_controlador.h"

const uint8_t PIN_SERVO = 9, PIN_TRIG = 6, PIN_ECHO = 7;
const int PULSO_CENTRO_US = 1544;
const uint32_t TS_US = 20000UL;
const uint32_t TIMEOUT_ECO_US = 4000UL;
// Mismo filtro complementario Tustin de Practica7, Ts=20 ms.
const float FILTRO_A = 0.9399814328194f;
const float FILTRO_ACC = 0.03000928359032f;
const float FILTRO_GYRO = 0.009699907164097f;
// Retardo externo heredado de P7
const uint8_t RETARDO_MUESTRAS = 2;
float historialU[RETARDO_MUESTRAS + 1] = {};
float xhat[4] = {}, yAnterior[2] = {};
float accAnterior = 0, gyroAnterior = 0, omegaGyro = 0;
bool observadorInicializado = false;
const float VEL_SONIDO_CM_US = 0.01707242f;  // velocidad del sonido en el aire / 2 en cm por us
const float MAX_DISTANCIA_CM = 40.0f;
// Limites operativos de TP2/Informe/main.tex; sin saturacion angular adicional.
const int PULSO_MIN_US = 1100, PULSO_MAX_US = 2000;
// Distancia del sonar que define p=0; no es la consigna.
const float CERO_POSICION_CM = 15.612f;
// Escalones relativos a p=0. El primero empieza al activar el control.
// Cada escalon dura 8 s; al finalizar se mantiene el ultimo, sin repetir.
const float REFERENCIAS_CM[] = {-7.0f, 3.0f, 8.0f, -3.0f};
const uint8_t CANTIDAD_REFERENCIAS = sizeof(REFERENCIAS_CM) / sizeof(REFERENCIAS_CM[0]);
const uint32_t DURACION_ESCALON_US = 8000000UL;
const uint32_t MUESTRAS_POR_ESCALON = DURACION_ESCALON_US / TS_US;
static_assert(DURACION_ESCALON_US % TS_US == 0, "Duracion multiplo del muestreo");
uint8_t indiceReferencia = 0;
uint32_t muestrasEscalon = 0;

const uint8_t VENTANA_VELOCIDAD = 5; // Intervalos de 20 ms.
float historialPosicion[VENTANA_VELOCIDAD] = {};
uint8_t indicePosicion = 0, muestrasPosicion = 0;
float velocidadVentana = NAN;
const float POSICION_MIN_CM = -15.0f, POSICION_MAX_CM = 21.0f;

static_assert(sizeof(float) == 4, "La trama requiere float32");
static_assert(TIMEOUT_ECO_US + 3000UL < TS_US, "Reservar tiempo para IMU/TX");

Servo miServo;
Adafruit_MPU6050 mpu;
float biasGyro = 0, anguloFiltrado = 0, offsetAngulo = 0;
int pulsoUs = PULSO_CENTRO_US;
uint32_t siguienteUs = 0;
float uPedido = 0;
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

// medición del ángulo del acelerómetro, en grados
float anguloAcc(const sensors_event_t &a) {
  return atan2(a.acceleration.y, sqrt(sq(a.acceleration.x) + sq(a.acceleration.z))) * 180.0f / PI;
}

// medición del ángulo del filtro complementario
void actualizarAngulo() {
  sensors_event_t a, g, t;
  mpu.getEvent(&a, &g, &t);
  const float acc = anguloAcc(a);
  omegaGyro = g.gyro.x - biasGyro;
  const float gyroDps = omegaGyro * 180.0f / PI;

  // ecuación del ángulo del filtro complementario, discretizada por tustin
  anguloFiltrado = FILTRO_A*anguloFiltrado + FILTRO_ACC*(acc + accAnterior) + FILTRO_GYRO*(gyroDps + gyroAnterior);

  accAnterior = acc;
  gyroAnterior = gyroDps;
}

float medirDistancia() {
  // Captura acotada por micros(): no usar pulseIn() con timeout por defecto.
  // Durante este bloque no se accede a I2C ni a Serial para no perder el eco.
  if (digitalRead(PIN_ECHO) == HIGH) return -1.0f;
  
  // se emite un pulso de 10 us por el pin de TRIGGER
  digitalWrite(PIN_TRIG, HIGH);
  uint32_t inicio = micros();
  while (micros() - inicio < 10UL) {}
  digitalWrite(PIN_TRIG, LOW);
  
  // si no se recibe ninguna señal por el pin de ECHO en un lapso de TIMEOUT_ECO_US, se considera la medición como inválida
  inicio = micros();
  while (digitalRead(PIN_ECHO) == LOW) {
    if (micros() - inicio >= TIMEOUT_ECO_US) return -1.0f;
  }
  
  const uint32_t subida = micros();
  while (digitalRead(PIN_ECHO) == HIGH) {
    if (micros() - inicio >= TIMEOUT_ECO_US) return -1.0f;  // si hay timeout, se descarta la medición
  }
  
  // teniendo el tiempo que estuvo el pin ECHO en alto en us, se calcula la distancia del carrito en cm multiplicando por VEL_SONIDO_CM_US
  // devuelve -1 si la medición está fuera del rango 2-40 cm
  const float cm = (micros() - subida) * VEL_SONIDO_CM_US;
  return (cm >= 2.0f && cm <= MAX_DISTANCIA_CM) ? cm : -1.0f;
}

// Inicializar observador con las salidas actuales, sin derivar el sonar.
void actualizarObservador(float theta, float posicion, bool valida) {
  if (!valida) {
    observadorInicializado = false;
    return; // Nunca introducir el sentinel -1 del sonar como posicion.
  }
  // se inicializan los valores del observador
  if (!observadorInicializado) {
    xhat[0] = theta; xhat[1] = 0;
    xhat[2] = posicion; xhat[3] = 0;
    yAnterior[0] = theta; yAnterior[1] = posicion;
    observadorInicializado = true;
    return;
  }
  
  // se actualiza la estimación del observador, considerando un retardo de 2 muestras en la acción de control
  // la actualización se hace como: x_hat_k = OBS_AD * x_hat_k-1 + BU * (u[k-2] + u[k-3]) + BY * (y[k] + y[k-1])
  const float sumaU = historialU[RETARDO_MUESTRAS - 1] + historialU[RETARDO_MUESTRAS];
  const float sumaY[2] = {theta + yAnterior[0], posicion + yAnterior[1]};
  float nuevo[4];
  for (uint8_t i = 0; i < 4; ++i) {
    nuevo[i] = OBS_BU[i]*sumaU;
    for (uint8_t j = 0; j < 4; ++j) nuevo[i] += OBS_AD[i][j]*xhat[j];
    for (uint8_t j = 0; j < 2; ++j) nuevo[i] += OBS_BY[i][j]*sumaY[j];
  }
  // se actualizan los x_hat y se guardan las salidas
  memcpy(xhat, nuevo, sizeof(xhat));
  yAnterior[0] = theta; yAnterior[1] = posicion;
}

// Diferencia entre extremos de una ventana móvil con las últimas 5 posiciones; no deriva muestra a muestra.
void actualizarVelocidad(float posicion, bool valida) {
  velocidadVentana = NAN;
  // se evita derivar si la medición no es válida
  if (!valida) {
    indicePosicion = 0;
    muestrasPosicion = 0;
    return;
  }

  // se calcula la derivada como la diferencia entre la posición más reciente y la más vieja cuando el buffer tiene al menos 5 posiciones guardadas
  if (muestrasPosicion == VENTANA_VELOCIDAD) {
    velocidadVentana = (posicion - historialPosicion[indicePosicion]) / (VENTANA_VELOCIDAD * TS_US * 1.0e-6f);
  } else {
    ++muestrasPosicion;
  }
  // se actualiza el buffer y el índice
  historialPosicion[indicePosicion] = posicion;
  indicePosicion = (indicePosicion + 1) % VENTANA_VELOCIDAD;
}

// función para enviar datos a matlab a través del puerto serie
void enviarTrama(float theta, float posicion, bool valida) {
  const uint8_t cantidadCanales = 10;
  const uint8_t bytesTrama = 4 + cantidadCanales * sizeof(float);
  if (Serial.availableForWrite() < bytesTrama ||
      (int32_t)(siguienteUs - micros()) < 4000) {
    detener();
    return;
  }
  uint8_t trama[bytesTrama] = {'a', 'b', 'c', 'd'};
  const float noValido = NAN;

  // se inicializan los valores de la trama. d1..d8: estados medidos/estimados; d9: u aplicado; d10: u pedido.
  const float valores[cantidadCanales] = {
    theta,
    observadorInicializado ? xhat[0] : noValido,
    omegaGyro,
    observadorInicializado ? xhat[1] : noValido,
    valida ? posicion : noValido,
    observadorInicializado ? xhat[2] : noValido,
    velocidadVentana,
    observadorInicializado ? xhat[3] : noValido,
    (float)(pulsoUs - PULSO_CENTRO_US),
    uPedido
  };
  
  // se arma la trama completa con su header y valores y se envía a través del puerto serie
  for (uint8_t i = 0; i < cantidadCanales; ++i) {
    uint32_t bits;
    memcpy(&bits, &valores[i], 4);
    for (uint8_t j = 0; j < 4; ++j)
      trama[4 + 4*i + j] = (uint8_t)(bits >> (8*j));
  }
  Serial.write(trama, sizeof(trama));
}

// función que calcula la acción de control requerida
void aplicarControl() {
  uPedido = 0;
  if (!observadorInicializado) {
    return;
  }
  if (detenido) {
    pulsoUs = PULSO_CENTRO_US;
  } else {
    uPedido = CONTROL_FR * REFERENCIAS_CM[indiceReferencia];
    for (uint8_t i = 0; i < 4; ++i) uPedido -= CONTROL_K[i]*xhat[i];    // se calcula la acción de control como u = -K*x_hat + Fr*r
    if (!isfinite(uPedido)) {
      detener();    // se detiene la ejecución en caso de que el uPedido sea NaN o infinito
      return;
    }
    const float u = constrain(uPedido, (float)(PULSO_MIN_US - PULSO_CENTRO_US), (float)(PULSO_MAX_US - PULSO_CENTRO_US));
    pulsoUs = (int)lroundf(PULSO_CENTRO_US + u);
  }
  miServo.writeMicroseconds(pulsoUs);
}

void setup() {
  pinMode(LED_BUILTIN, OUTPUT);
  digitalWrite(LED_BUILTIN, LOW);
  pinMode(PIN_TRIG, OUTPUT);
  digitalWrite(PIN_TRIG, LOW);
  pinMode(PIN_ECHO, INPUT);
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
  sensors_event_t a, g, t;
  
  // estimación sesgo giróscopo
  for (uint8_t i = 0; i < 50; ++i) {
    while (!vencido(micros(), siguienteUs)) {}
    siguienteUs += TS_US;
    mpu.getEvent(&a, &g, &t);
    sumaGyro += g.gyro.x;  
    
    if (vencido(micros(), siguienteUs)) {
      detener();
      while (true) {}
    }
  }
  biasGyro = sumaGyro / 50.0f;

  // estimación offset del ángulo filtrado
  mpu.getEvent(&a, &g, &t);
  anguloFiltrado = anguloAcc(a);
  accAnterior = anguloAcc(a);
  gyroAnterior = (g.gyro.x - biasGyro) * 180.0f/PI;
  for (uint8_t i = 0; i < 50; ++i) {
    while (!vencido(micros(), siguienteUs)) {}
    siguienteUs += TS_US;

    // se dejan pasar 25 iteraciones antes de promediar para reducir el efecto del transitorio del filtro en el cálculo del offset del ángulo
    actualizarAngulo();
    if (i >= 25) sumaAngulo += anguloFiltrado;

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

  actualizarAngulo();
  const float distancia = medirDistancia();
  const float posicion = distancia - CERO_POSICION_CM;
  const float theta = (anguloFiltrado - offsetAngulo)*PI/180.0f;
  const bool valida = distancia >= 0 && isfinite(theta);
  if (!valida || posicion > POSICION_MAX_CM) {
    detener();
  }

  // Al entrar: historialU[j] = u[k-1-j].
  // Con d=2, el observador toma u[k-2]+u[k-3] de indices 1 y 2.
  actualizarObservador(theta, posicion, valida);
  actualizarVelocidad(posicion, valida);
  aplicarControl();
  enviarTrama(theta, posicion, valida);

  // Contar solo ciclos de control activos. La calibracion no consume escalones.
  // Se aplican 3 referencias de 8s de duración y luego el sistema permanece en r = -3 cm
  if (observadorInicializado && indiceReferencia < CANTIDAD_REFERENCIAS - 1) {
    if (++muestrasEscalon == MUESTRAS_POR_ESCALON) {
      muestrasEscalon = 0;
      ++indiceReferencia;
    } 
  }

  // Preparar historial para el siguiente ciclo, incluso tras una parada.
  for (int i = RETARDO_MUESTRAS; i > 0; --i)
    historialU[i] = historialU[i-1];
  historialU[0] = pulsoUs - PULSO_CENTRO_US;
  if (vencido(micros(), siguienteUs)) {
    detener();
    while (true) {} // Ensayo invalido por plazo perdido.
  }
}
