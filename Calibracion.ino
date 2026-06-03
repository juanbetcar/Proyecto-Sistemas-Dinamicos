#include <Servo.h>
#include <math.h>

Servo servoMotor;

// ==================== PINES ====================
const int pinServo  = 9;
const int pinSensor = A0;

// ==================== SERVO ====================
const int pulsoCentroViga = 802; // tu barra plana real

// ==================== CONFIGURACIÓN ====================
const int muestrasCalibracion = 150;
const int muestrasLectura = 7;

float sharp0 = 0.0;
float sharp20 = 0.0;
float sharp40 = 0.0;

String input = "";

// ======================================================
// LEER SENSOR CON MEDIANA
// ======================================================
float leerSharp_cm() {
  int muestras[muestrasLectura];

  for (int i = 0; i < muestrasLectura; i++) {
    muestras[i] = analogRead(pinSensor);
    delayMicroseconds(300);
  }

  // Ordenar muestras
  for (int i = 0; i < muestrasLectura - 1; i++) {
    for (int j = i + 1; j < muestrasLectura; j++) {
      if (muestras[j] < muestras[i]) {
        int temp = muestras[i];
        muestras[i] = muestras[j];
        muestras[j] = temp;
      }
    }
  }

  int adc = muestras[muestrasLectura / 2];
  float voltaje = adc * (5.0 / 1023.0);

  if (voltaje < 0.35) voltaje = 0.35;

  // Ecuación típica del Sharp GP2Y0A21
  float distancia = 27.728 * pow(voltaje, -1.2045);

  return distancia;
}

// ======================================================
// LEER ADC PROMEDIO
// ======================================================
float leerADCpromedio() {
  long suma = 0;

  for (int i = 0; i < muestrasCalibracion; i++) {
    suma += analogRead(pinSensor);
    delay(5);
  }

  return suma / (float)muestrasCalibracion;
}

// ======================================================
// LEER DISTANCIA PROMEDIO
// ======================================================
float leerDistanciaPromedio() {
  float suma = 0.0;

  for (int i = 0; i < muestrasCalibracion; i++) {
    suma += leerSharp_cm();
    delay(5);
  }

  return suma / muestrasCalibracion;
}

// ======================================================
// CALIBRAR PUNTO
// ======================================================
void calibrarPunto(int posicion) {
  Serial.println();
  Serial.print("Calibrando punto de ");
  Serial.print(posicion);
  Serial.println(" cm...");
  Serial.println("No muevas la bola.");

  delay(1000);

  float adcProm = leerADCpromedio();
  float voltajeProm = adcProm * (5.0 / 1023.0);
  float distanciaProm = leerDistanciaPromedio();

  if (posicion == 0) {
    sharp0 = distanciaProm;
  } 
  else if (posicion == 20) {
    sharp20 = distanciaProm;
  } 
  else if (posicion == 40) {
    sharp40 = distanciaProm;
  }

  Serial.println("----- RESULTADO -----");
  Serial.print("Posicion real: ");
  Serial.print(posicion);
  Serial.println(" cm");

  Serial.print("ADC promedio: ");
  Serial.println(adcProm, 2);

  Serial.print("Voltaje promedio: ");
  Serial.print(voltajeProm, 3);
  Serial.println(" V");

  Serial.print("Distancia Sharp promedio: ");
  Serial.print(distanciaProm, 2);
  Serial.println(" cm");
  Serial.println("---------------------");
}

// ======================================================
// MOSTRAR CONSTANTES PARA COPIAR
// ======================================================
void mostrarConstantes() {
  Serial.println();
  Serial.println("======================================");
  Serial.println(" CONSTANTES PARA TU CODIGO PRINCIPAL ");
  Serial.println("======================================");

  Serial.print("const float sharp0  = ");
  Serial.print(sharp0, 2);
  Serial.println(";");

  Serial.print("const float sharp20 = ");
  Serial.print(sharp20, 2);
  Serial.println(";");

  Serial.print("const float sharp40 = ");
  Serial.print(sharp40, 2);
  Serial.println(";");

  Serial.println("======================================");

  if (sharp0 > 0 && sharp20 > 0 && sharp40 > 0) {
    if (sharp0 < sharp20 && sharp20 < sharp40) {
      Serial.println("Calibracion coherente: sharp0 < sharp20 < sharp40");
    } else {
      Serial.println("ADVERTENCIA:");
      Serial.println("Los valores no quedaron en orden creciente.");
      Serial.println("Revisa si pusiste la bola en 0, 20 y 40 correctamente.");
    }
  }
}

// ======================================================
// LECTURA EN VIVO
// ======================================================
void lecturaEnVivo() {
  float adc = leerADCpromedio();
  float voltaje = adc * (5.0 / 1023.0);
  float distancia = leerSharp_cm();

  Serial.print("ADC: ");
  Serial.print(adc, 2);
  Serial.print(" | Voltaje: ");
  Serial.print(voltaje, 3);
  Serial.print(" V | Distancia Sharp: ");
  Serial.print(distancia, 2);
  Serial.println(" cm");
}

// ======================================================
// LEER COMANDOS
// ======================================================
void leerComandos() {
  while (Serial.available()) {
    char c = Serial.read();

    if (c == '\n') {
      input.trim();

      if (input == "CAL0") {
        calibrarPunto(0);
      }

      else if (input == "CAL20") {
        calibrarPunto(20);
      }

      else if (input == "CAL40") {
        calibrarPunto(40);
      }

      else if (input == "SHOW") {
        mostrarConstantes();
      }

      else if (input == "READ") {
        lecturaEnVivo();
      }

      else if (input == "CENTER") {
        servoMotor.writeMicroseconds(pulsoCentroViga);
        Serial.println("Barra enviada a posicion plana.");
      }

      input = "";
    } 
    else {
      input += c;
    }
  }
}

// ======================================================
// SETUP
// ======================================================
void setup() {
  Serial.begin(115200);

  servoMotor.attach(pinServo, 200, 1900);
  servoMotor.writeMicroseconds(pulsoCentroViga);

  delay(1000);

  Serial.println("======================================");
  Serial.println(" CALIBRACION SENSOR BALL AND BEAM ");
  Serial.println("======================================");
  Serial.println("La barra esta en posicion plana.");
  Serial.println();
  Serial.println("Comandos:");
  Serial.println("CENTER  -> poner barra plana");
  Serial.println("READ    -> lectura actual del sensor");
  Serial.println("CAL0    -> calibrar bola en 0 cm");
  Serial.println("CAL20   -> calibrar bola en 20 cm");
  Serial.println("CAL40   -> calibrar bola en 40 cm");
  Serial.println("SHOW    -> mostrar constantes finales");
  Serial.println("======================================");
}

// ======================================================
// LOOP
// ======================================================
void loop() {
  leerComandos();
}