#include "BluetoothSerial.h"

// Verificar que el Bluetooth esté habilitado en el ESP32
#if !defined(CONFIG_BT_ENABLED) || !defined(CONFIG_BLUEDROID_ENABLED)
#error Bluetooth no esta habilitado en esta placa
#endif

BluetoothSerial SerialBT;

// ==========================================
// 1. DEFINICIÓN DE PINES (Ajustables al armar)
// ==========================================
// Encoders
#define ENC_IZQ_A 18
#define ENC_IZQ_B 19
#define ENC_DER_A 32
#define ENC_DER_B 33

// Driver de Motores (Puente H)
#define MOTOR_IZQ_PWM 25
#define MOTOR_IZQ_IN1 26
#define MOTOR_IZQ_IN2 27

#define MOTOR_DER_PWM 14
#define MOTOR_DER_IN1 13
#define MOTOR_DER_IN2 4

// ==========================================
// 2. VARIABLES DE ESTADO Y CONTROL
// ==========================================
bool emergenciaActiva = false;
bool modoAutonomo = false; // false = MANUAL, true = AUTONOMO

// Órdenes de movimiento en Modo Manual (desde la cruceta de tu App)
float velManual = 0.0;
float giroManual = 0.0;

// Variables de sensores (se llenarán con la IMU, Encoders y Línea)
float anguloActual = 0.0;     // Viene de la IMU (MPU6050)
float velActual = 0.0;        // Viene de los Encoders
float errorLinea = 0.0;       // Viene de los sensores infrarrojos
float offsetAngulo = 0.0;     // Ángulo de equilibrio real del chasis

// ==========================================
// 3. GANANCIAS Y MEMORIA DE LOS 3 PID
// ==========================================
// P1: PID de Equilibrio (IMU -> PWM base)
float kp_eq = 25.0, ki_eq = 0.5, kd_eq = 1.2;
float int_eq = 0.0, errAnt_eq = 0.0;

// P2: PID de Velocidad (Encoders -> Ángulo deseado)
float kp_vel = 1.5, ki_vel = 0.1, kd_vel = 0.0;
float int_vel = 0.0, errAnt_vel = 0.0;

// P3: PID de Línea (Sensores IR -> Giro diferencial)
float kp_lin = 2.0, ki_lin = 0.0, kd_lin = 0.5;
float int_lin = 0.0, errAnt_lin = 0.0;

// ==========================================
// 4. VARIABLES DE TIEMPO Y ENCODERS
// ==========================================
volatile long pulsosIzq = 0;
volatile long pulsosDer = 0;
long pulsosIzqAnt = 0;
long pulsosDerAnt = 0;

unsigned long tiempoAnteriorControl = 0;
unsigned long tiempoAnteriorTelemetria = 0;
const int INTERVALO_CONTROL_MS = 10;     // Lazo PID cada 10 ms (100 Hz)
const int INTERVALO_TELEMETRIA_MS = 100; // Envío a la App cada 100 ms (10 Hz)

// Interrupciones de Encoders
void IRAM_ATTR leerEncoderIzq() {
  if (digitalRead(ENC_IZQ_B) == HIGH) pulsosIzq++;
  else pulsosIzq--;
}

void IRAM_ATTR leerEncoderDer() {
  if (digitalRead(ENC_DER_B) == HIGH) pulsosDer++;
  else pulsosDer--;
}

// ==========================================
// 5. FUNCIÓN GENÉRICA DE CÁLCULO PID
// ==========================================
float calcularPID(float setpoint, float medicion, float kp, float ki, float kd,
                  float &integral, float &errorAnterior, float dt, float limiteIntegral) {
  float error = setpoint - medicion;

  // Acumulación integral con límite (anti-windup)
  integral += error * dt;
  integral = constrain(integral, -limiteIntegral, limiteIntegral);

  // Tasa de cambio (derivada)
  float derivada = (error - errorAnterior) / dt;
  errorAnterior = error;

  return (kp * error) + (ki * integral) + (kd * derivada);
}

// Reinicia las memorias de los PID (útil en Emergencia o caída)
void resetearPIDs() {
  int_eq = 0.0;  errAnt_eq = 0.0;
  int_vel = 0.0; errAnt_vel = 0.0;
  int_lin = 0.0; errAnt_lin = 0.0;
}

// ==========================================
// 6. LECTURA DE COMANDOS DESDE TU APP ANDROID
// ==========================================
void leerBluetooth() {
  while (SerialBT.available()) {
    String mensaje = SerialBT.readStringUntil('\n');
    mensaje.trim(); // Elimina espacios o saltos de línea sobrantes

    if (mensaje.length() == 0) continue;

    // 1. Parada de Emergencia y Reanudar
    if (mensaje == "E:1") {
      emergenciaActiva = true;
      velManual = 0;
      giroManual = 0;
      resetearPIDs();
      Serial.println(">> PARADA DE EMERGENCIA ACTIVADA");
    } 
    else if (mensaje == "E:0") {
      emergenciaActiva = false;
      resetearPIDs();
      Serial.println(">> SISTEMA REANUDADO");
    }
    // 2. Cambio de Modo (Manual / Autónomo)
    else if (mensaje == "M:0") {
      modoAutonomo = false;
      velManual = 0;
      giroManual = 0;
      resetearPIDs();
      Serial.println(">> MODO: MANUAL");
    } 
    else if (mensaje == "M:1") {
      modoAutonomo = true;
      velManual = 0;
      giroManual = 0;
      resetearPIDs();
      Serial.println(">> MODO: AUTONOMO");
    }
    // 3. Cruceta Direccional (Solo aplica en Modo Manual)
    else if (mensaje == "F") { 
      velManual = 30.0; giroManual = 0.0; 
      Serial.println(">> FLECHA: ADELANTE (F)");
    }
    else if (mensaje == "B") { 
      velManual = -30.0; giroManual = 0.0; 
      Serial.println(">> FLECHA: ATRAS (B)");
    }
    else if (mensaje == "I") { 
      velManual = 0.0; giroManual = -45.0; 
      Serial.println(">> FLECHA: IZQUIERDA (L)");
    }
    else if (mensaje == "D") { 
      velManual = 0.0; giroManual = 45.0; 
      Serial.println(">> FLECHA: DERECHA (D)");
    }
    else if (mensaje == "Q") { 
      velManual = 0.0; giroManual = 0.0; 
      Serial.println(">> FLECHA: SOLTADO / QUIETO (C)");
    }
    // 4. Sintonización en vivo de los 3 PID (Ej: P1:25.0,0.5,1.2)
    else if (mensaje.startsWith("P1:") || mensaje.startsWith("P2:") || mensaje.startsWith("P3:")) {
      int coma1 = mensaje.indexOf(',');
      int coma2 = mensaje.indexOf(',', coma1 + 1);

      if (coma1 > 0 && coma2 > coma1) {
        float nuevoKp = mensaje.substring(3, coma1).toFloat();
        float nuevoKi = mensaje.substring(coma1 + 1, coma2).toFloat();
        float nuevoKd = mensaje.substring(coma2 + 1).toFloat();

        if (mensaje.startsWith("P1:")) {
          kp_eq = nuevoKp; ki_eq = nuevoKi; kd_eq = nuevoKd;
          Serial.printf("PID Equilibrio -> Kp:%.2f Ki:%.2f Kd:%.2f\n", kp_eq, ki_eq, kd_eq);
        } 
        else if (mensaje.startsWith("P2:")) {
          kp_vel = nuevoKp; ki_vel = nuevoKi; kd_vel = nuevoKd;
          Serial.printf("PID Velocidad -> Kp:%.2f Ki:%.2f Kd:%.2f\n", kp_vel, ki_vel, kd_vel);
        } 
        else if (mensaje.startsWith("P3:")) {
          kp_lin = nuevoKp; ki_lin = nuevoKi; kd_lin = nuevoKd;
          Serial.printf("PID Linea -> Kp:%.2f Ki:%.2f Kd:%.2f\n", kp_lin, ki_lin, kd_lin);
        }
      }
    }
  }
}

// ==========================================
// 7. CONTROL DE MOTORES (Puente H)
// ==========================================
void moverMotores(int pwmIzq, int pwmDer) {
  // Motor Izquierdo
  if (pwmIzq > 0) {
    digitalWrite(MOTOR_IZQ_IN1, HIGH);
    digitalWrite(MOTOR_IZQ_IN2, LOW);
  } else if (pwmIzq < 0) {
    digitalWrite(MOTOR_IZQ_IN1, LOW);
    digitalWrite(MOTOR_IZQ_IN2, HIGH);
  } else {
    digitalWrite(MOTOR_IZQ_IN1, LOW);
    digitalWrite(MOTOR_IZQ_IN2, LOW);
  }
  analogWrite(MOTOR_IZQ_PWM, abs(pwmIzq));

  // Motor Derecho
  if (pwmDer > 0) {
    digitalWrite(MOTOR_DER_IN1, HIGH);
    digitalWrite(MOTOR_DER_IN2, LOW);
  } else if (pwmDer < 0) {
    digitalWrite(MOTOR_DER_IN1, LOW);
    digitalWrite(MOTOR_DER_IN2, HIGH);
  } else {
    digitalWrite(MOTOR_DER_IN1, LOW);
    digitalWrite(MOTOR_DER_IN2, LOW);
  }
  analogWrite(MOTOR_DER_PWM, abs(pwmDer));
}

// ==========================================
// 8. SETUP Y LOOP PRINCIPAL
// ==========================================
void setup() {
  Serial.begin(115200);
  
  // Nombre con el que aparecerá en el Bluetooth de tu celular
  SerialBT.begin("Robot_Balancin_Grupo2"); 
  Serial.println("Bluetooth iniciado. Listo para emparejar.");

  // Configurar pines de encoders
  pinMode(ENC_IZQ_A, INPUT_PULLUP);
  pinMode(ENC_IZQ_B, INPUT_PULLUP);
  pinMode(ENC_DER_A, INPUT_PULLUP);
  pinMode(ENC_DER_B, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(ENC_IZQ_A), leerEncoderIzq, RISING);
  attachInterrupt(digitalPinToInterrupt(ENC_DER_A), leerEncoderDer, RISING);

  // Configurar pines de motores
  pinMode(MOTOR_IZQ_PWM, OUTPUT);
  pinMode(MOTOR_IZQ_IN1, OUTPUT);
  pinMode(MOTOR_IZQ_IN2, OUTPUT);
  pinMode(MOTOR_DER_PWM, OUTPUT);
  pinMode(MOTOR_DER_IN1, OUTPUT);
  pinMode(MOTOR_DER_IN2, OUTPUT);

  moverMotores(0, 0);
}

void loop() {
  // 1. Revisar constantemente si llegaron órdenes desde tu App
  leerBluetooth();

  unsigned long tiempoActual = millis();

  // 2. Lazo de Control PID (cada 10 ms)
  if (tiempoActual - tiempoAnteriorControl >= INTERVALO_CONTROL_MS) {
    float dt = (tiempoActual - tiempoAnteriorControl) / 1000.0;
    tiempoAnteriorControl = tiempoActual;

    // Calcular velocidad actual en pulsos/segundo
    long deltaIzq = pulsosIzq - pulsosIzqAnt;
    long deltaDer = pulsosDer - pulsosDerAnt;
    pulsosIzqAnt = pulsosIzq;
    pulsosDerAnt = pulsosDer;
    velActual = ((deltaIzq + deltaDer) / 2.0) / dt;

    // AQUÍ SE INSERTARÁN LAS LECTURAS REALES DE LA IMU Y SENSORES DE LÍNEA:
    // anguloActual = leerIMU() - offsetAngulo;
    // errorLinea = leerSensoresLinea();

    // Protección: Si hay emergencia o el robot se cayó (> 35 grados), apagar motores
    if (emergenciaActiva || abs(anguloActual) > 35.0) {
      moverMotores(0, 0);
      resetearPIDs();
    } 
    else {
      // Determinar velocidad deseada y giro según el modo
      float velDeseada = modoAutonomo ? 40.0 : velManual;
      
      // Paso A: PID de Velocidad calcula el ángulo objetivo
      float anguloObjetivo = calcularPID(velDeseada, velActual, kp_vel, ki_vel, kd_vel, int_vel, errAnt_vel, dt, 8.0);
      anguloObjetivo = constrain(anguloObjetivo, -8.0, 8.0); // Limitar inclinación máxima

      // Paso B: PID de Equilibrio calcula la fuerza base para mantener el ángulo
      float pwmBase = calcularPID(anguloObjetivo, anguloActual, kp_eq, ki_eq, kd_eq, int_eq, errAnt_eq, dt, 120.0);

      // Paso C: PID de Línea (en Autónomo) o giro directo (en Manual)
      float pwmGiro = 0.0;
      if (modoAutonomo) {
        pwmGiro = calcularPID(0.0, errorLinea, kp_lin, ki_lin, kd_lin, int_lin, errAnt_lin, dt, 60.0);
      } else {
        pwmGiro = giroManual;
      }

      // Mezclar salidas y enviar a los motores
      int pwmIzq = constrain((int)(pwmBase + pwmGiro), -255, 255);
      int pwmDer = constrain((int)(pwmBase - pwmGiro), -255, 255);
      moverMotores(pwmIzq, pwmDer);
    }
  }

  // 3. Envío de Telemetría hacia tu App Android (cada 100 ms)
  if (tiempoActual - tiempoAnteriorTelemetria >= INTERVALO_TELEMETRIA_MS) {
    tiempoAnteriorTelemetria = tiempoActual;

    if (SerialBT.hasClient()) {
      String textoModo = emergenciaActiva ? "EMERGENCIA" : (modoAutonomo ? "AUTONOMO" : "MANUAL");
      
      // Formato exacto que espera tu App: MODO,ANGULO,ERROR\n
      SerialBT.print(textoModo);
      SerialBT.print(",");
      SerialBT.print(anguloActual, 1);
      SerialBT.print(",");
      SerialBT.println((int)errorLinea);
    }
  }
}