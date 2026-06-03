#include <Servo.h>
#include <math.h>

Servo servoMotor;

// ==================== PINES ====================
const int pinServo  = 9;
const int pinSensor = A0;

// ==================== SERVO VIRTUAL ====================
float servoCentro = 25.0;
float servoMin    = 0.0;
float servoMax    = 50.0;

float servoNear   = 0.0;
float servoFar    = 50.0;

// Pulsos reales medidos
const int pulsoMinSensor    = 222;
const int pulsoCentroViga   = 802;
const int pulsoMaxContrario = 1700;

// ==================== SUAVIZADO SERVO ====================
float servoActualSuave = 25.0;
const float maxStepServo = 6.0;

// Tu PID físico ya estaba bien con este signo
const float CONTROL_SIGN = 1.0;

// ==================== FILTRO SENSOR ====================
float distSensorFiltrada = 0.0;
const float alpha = 0.45;

// ==================== CALIBRACIÓN REAL ====================
// CAMBIA ESTOS 3 VALORES POR TU CALIBRACIÓN REAL
const float sharp0  = 10.42;
const float sharp20 = 29.56;
const float sharp40 = 40.52;

// ==================== CONTROL ====================
float setpoint_cm = 20.0;
float hysteresis_cm = 2.0;

// Datos MATLAB
float Kp = 0.553532;
float Ki = 1.235294;
float Kd = 0.0;

String controlFamily = "PID";
String mode = "PID";

bool running = false;
float openLoopAngle = 25.0;

// ==================== PID ====================
float error = 0.0;
float integral = 0.0;
float derivada = 0.0;
float medicionAnterior = 20.0;
unsigned long tiempoAnterior = 0;

const float integralLimit = 18.0;
const float outputLimit = 24.0;
const float errorDeadband = 0.18;

// ==================== SERIAL INPUT ====================
String input = "";

// ==================== PERTURBACIÓN MANUAL ====================
float manualPerturbDeg = 8.0;
bool manualPerturbActive = false;
unsigned long manualPerturbStartTime = 0;
const unsigned long manualPerturbDurationMs = 350;

// ==================== ENVÍO DE DATOS CADA 0.1 s ====================
unsigned long ultimoEnvioSerial = 0;
const unsigned long intervaloSerial = 100;

// ==================== FUNCIONES ====================
float mapFloat(float x, float in_min, float in_max, float out_min, float out_max) {
  return (x - in_min) * (out_max - out_min) / (in_max - in_min) + out_min;
}

int servoVirtualToPulse(float anguloVirtual) {
  anguloVirtual = constrain(anguloVirtual, servoMin, servoMax);

  float pulso;

  if (anguloVirtual <= servoCentro) {
    pulso = mapFloat(
      anguloVirtual,
      servoMin,
      servoCentro,
      pulsoMinSensor,
      pulsoCentroViga
    );
  } else {
    pulso = mapFloat(
      anguloVirtual,
      servoCentro,
      servoMax,
      pulsoCentroViga,
      pulsoMaxContrario
    );
  }

  return constrain((int)(pulso + 0.5), pulsoMinSensor, pulsoMaxContrario);
}

void enviarServoVirtual(float anguloVirtual) {
  anguloVirtual = constrain(anguloVirtual, servoMin, servoMax);

  float diferencia = anguloVirtual - servoActualSuave;

  if (diferencia > maxStepServo) {
    servoActualSuave += maxStepServo;
  } 
  else if (diferencia < -maxStepServo) {
    servoActualSuave -= maxStepServo;
  } 
  else {
    servoActualSuave = anguloVirtual;
  }

  int pulsoServo = servoVirtualToPulse(servoActualSuave);
  servoMotor.writeMicroseconds(pulsoServo);
}

float leerSharp_cm() {
  const int N = 7;
  int muestras[N];

  for (int i = 0; i < N; i++) {
    muestras[i] = analogRead(pinSensor);
    delayMicroseconds(160);
  }

  // Filtro mediana
  for (int i = 0; i < N - 1; i++) {
    for (int j = i + 1; j < N; j++) {
      if (muestras[j] < muestras[i]) {
        int temp = muestras[i];
        muestras[i] = muestras[j];
        muestras[j] = temp;
      }
    }
  }

  float adc = muestras[N / 2];
  float voltaje = adc * (5.0 / 1023.0);

  if (voltaje < 0.35) {
    voltaje = 0.35;
  }

  float distancia = 27.728 * pow(voltaje, -1.2045);

  return distancia;
}

float sensorToBeam_cm(float dSensor) {
  float x = 20.0;

  if (fabs(sharp20 - sharp0) < 0.001 || fabs(sharp40 - sharp20) < 0.001) {
    return 20.0;
  }

  if (dSensor <= sharp20) {
    x = (20.0 / (sharp20 - sharp0)) * (dSensor - sharp0);
  } else {
    x = 20.0 + (20.0 / (sharp40 - sharp20)) * (dSensor - sharp20);
  }

  return constrain(x, 0.0, 40.0);
}

void readSerialCommands() {
  while (Serial.available()) {
    char c = Serial.read();

    if (c == '\n') {
      input.trim();

      if (input.startsWith("SP:")) {
        setpoint_cm = constrain(input.substring(3).toFloat(), 0.0, 40.0);
      }
      else if (input.startsWith("KP:")) {
        Kp = input.substring(3).toFloat();
      }
      else if (input.startsWith("KI:")) {
        Ki = input.substring(3).toFloat();
      }
      else if (input.startsWith("KD:")) {
        Kd = input.substring(3).toFloat();
      }
      else if (input.startsWith("MODE:")) {
        mode = input.substring(5);
        mode.trim();
      }
      else if (input.startsWith("CTRL:")) {
        controlFamily = input.substring(5);
        controlFamily.trim();
      }
      else if (input.startsWith("HYS:")) {
        hysteresis_cm = input.substring(4).toFloat();
      }
      else if (input.startsWith("ANGLE:")) {
        openLoopAngle = constrain(input.substring(6).toFloat(), servoMin, servoMax);
      }
      else if (input.startsWith("SERVO_NEAR:")) {
        servoNear = constrain(input.substring(11).toFloat(), servoMin, servoMax);
      }
      else if (input.startsWith("SERVO_CENTER:")) {
        servoCentro = constrain(input.substring(13).toFloat(), servoMin, servoMax);
      }
      else if (input.startsWith("SERVO_FAR:")) {
        servoFar = constrain(input.substring(10).toFloat(), servoMin, servoMax);
      }
      else if (input.startsWith("PERT:")) {
        manualPerturbDeg = constrain(input.substring(5).toFloat(), 0.0, 20.0);
      }
      else if (input == "TRIGGER_PERT") {
        manualPerturbActive = true;
        manualPerturbStartTime = millis();
      }
      else if (input == "START") {
        running = true;
        integral = 0.0;
        derivada = 0.0;
        manualPerturbActive = false;
        Serial.println("RUN:1");
      }
      else if (input == "STOP") {
        running = false;
        integral = 0.0;
        derivada = 0.0;
        manualPerturbActive = false;
        enviarServoVirtual(servoCentro);
        Serial.println("RUN:0");
      }

      input = "";
    } 
    else {
      input += c;
    }
  }
}

void setup() {
  Serial.begin(115200);

  servoMotor.attach(pinServo, 200, 1900);

  servoActualSuave = servoCentro;
  enviarServoVirtual(servoCentro);
  delay(800);

  float lecturaInicial = leerSharp_cm();
  distSensorFiltrada = lecturaInicial;

  float pos0 = sensorToBeam_cm(distSensorFiltrada);
  medicionAnterior = pos0;

  tiempoAnterior = millis();
  ultimoEnvioSerial = millis();

  // IMPORTANTE:
  // No imprimir texto aquí.
  // El dashboard espera datos numéricos CSV.
}

void loop() {
  readSerialCommands();

  unsigned long tiempoActual = millis();
  float dt = (tiempoActual - tiempoAnterior) / 1000.0;

  // Control interno cada 0.01 s
  if (dt < 0.010) {
    return;
  }

  tiempoAnterior = tiempoActual;

  float dSensorRaw = leerSharp_cm();
  distSensorFiltrada = alpha * dSensorRaw + (1.0 - alpha) * distSensorFiltrada;

  float posViga = sensorToBeam_cm(distSensorFiltrada);

  error = setpoint_cm - posViga;

  if (fabs(error) < errorDeadband) {
    error = 0.0;
  }

  float salidaControl = 0.0;
  float comandoBase = servoCentro;
  float comandoServo = servoCentro;

  if (running) {
    if (controlFamily == "OPEN") {
      comandoBase = openLoopAngle;
      salidaControl = comandoBase - servoCentro;
    }

    else if (controlFamily == "SECOND") {
      // =====================================================
      // CONTROL POR HISTÉRESIS
      // =====================================================
      // error = setpoint - posicion
      //
      // Si error > 0: bola a la izquierda del setpoint.
      // Si error < 0: bola a la derecha del setpoint.
      //
      // Si tu sistema se queda pegado en 40 cm, cambia:
      // servoDerecha = 0.0;
      // servoIzquierda = 50.0;

      float servoDerecha = 50.0;
      float servoIzquierda = 0.0;

      if (error > hysteresis_cm) {
        comandoBase = servoDerecha;
      }
      else if (error < -hysteresis_cm) {
        comandoBase = servoIzquierda;
      }
      else {
        comandoBase = servoCentro;
      }

      comandoBase = constrain(comandoBase, servoMin, servoMax);
      salidaControl = comandoBase - servoCentro;
    }

    else {
      integral += error * dt;
      integral = constrain(integral, -integralLimit, integralLimit);

      derivada = -(posViga - medicionAnterior) / dt;

      if (mode == "P") {
        salidaControl = Kp * error;
      }
      else if (mode == "PI") {
        salidaControl = Kp * error + Ki * integral;
      }
      else if (mode == "PD") {
        salidaControl = Kp * error + Kd * derivada;
      }
      else {
        salidaControl = Kp * error + Ki * integral + Kd * derivada;
      }

      salidaControl = constrain(salidaControl, -outputLimit, outputLimit);

      comandoBase = servoCentro + CONTROL_SIGN * salidaControl;
      comandoBase = constrain(comandoBase, servoMin, servoMax);
    }

    comandoServo = comandoBase;

    if (manualPerturbActive) {
      if (tiempoActual - manualPerturbStartTime <= manualPerturbDurationMs) {
        if (comandoBase >= servoCentro) {
          comandoServo += manualPerturbDeg;
        } else {
          comandoServo -= manualPerturbDeg;
        }
      } else {
        manualPerturbActive = false;
      }
    }

    comandoServo = constrain(comandoServo, servoMin, servoMax);
  }
  else {
    comandoServo = servoCentro;
  }

  medicionAnterior = posViga;

  enviarServoVirtual(comandoServo);

  // Enviar datos al dashboard cada 0.1 s
  if (tiempoActual - ultimoEnvioSerial >= intervaloSerial) {
    ultimoEnvioSerial = tiempoActual;

    // Formato obligatorio para React:
    // sensor,posicion,error,salida,servo
    Serial.print(distSensorFiltrada, 2);
    Serial.print(",");
    Serial.print(posViga, 2);
    Serial.print(",");
    Serial.print(error, 2);
    Serial.print(",");
    Serial.print(salidaControl, 2);
    Serial.print(",");
    Serial.println(comandoServo, 2);
  }
}