### PRUEBA DEL SENSOR INFRARROJO TCRT5000 ### 
### ### ### ### ### ### ### ### ### ### ### ###

// Definición de los pines: {Pin para D0 (Digital), Pin para A0 (Analógico)}
int pinesSensorIzquierdo[2] = {18, 19}; // Pin 18 -> D0, Pin 19 -> A0
int pinesSensorDerecho[2] = {21, 22};   // Pin 21 -> D0, Pin 22 -> A0

void setup() {
  // Iniciar comunicación serial (115200 es el estándar en ESP32, pero 9600 también funciona)
  Serial.begin(9600);
  
  // Configurar cada pin individualmente usando su índice [0] y [1]
  pinMode(pinesSensorIzquierdo[0], INPUT); // Pin 25 como entrada digital
  pinMode(pinesSensorIzquierdo[1], INPUT); // Pin 26 como entrada analógica
  
  pinMode(pinesSensorDerecho[0], INPUT);   // Pin 21 como entrada digital
  pinMode(pinesSensorDerecho[1], INPUT);   // Pin 22 como entrada analógica
  
  Serial.println("Iniciando lectura dual de sensores infrarrojos...");
  delay(1000);
}

void loop() {
  // 1. Leer el estado DIGITAL (D0) usando el índice [0]
  int digitalIzq = digitalRead(pinesSensorIzquierdo[0]);
  int digitalDer = digitalRead(pinesSensorDerecho[0]);

  // 2. Leer el valor ANALÓGICO (A0) usando el índice [1]
  int analogicoIzq = analogRead(pinesSensorIzquierdo[1]);
  int analogicoDer = analogRead(pinesSensorDerecho[1]);

  // --- RESULTADO DEL SENSOR 1 (IZQUIERDO) ---
  Serial.print("Izq -> ");
  if (digitalIzq == LOW) {
    Serial.print("BLANCO (0)");
  } else {
    Serial.print("NEGRO (1)");
  }
  Serial.print(" [Analog: ");
  Serial.print(analogicoIzq);
  Serial.print("]");

  Serial.print("   |   "); // Separador visual

  // --- RESULTADO DEL SENSOR 2 (DERECHO) ---
  Serial.print("Der -> ");
  if (digitalDer == LOW) {
    Serial.print("BLANCO (0)");
  } else {
    Serial.print("NEGRO (1)");
  }
  Serial.print(" [Analog: ");
  Serial.print(analogicoDer);
  Serial.println("]");

  delay(500);
}
