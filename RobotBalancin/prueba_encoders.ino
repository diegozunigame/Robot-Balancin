
#define ENC_A 18
#define ENC_B 19

volatile long pulsos = 0;

void IRAM_ATTR leerEncoder() {
  if (digitalRead(ENC_B) == HIGH) {
    pulsos++;
  } else {
    pulsos--;
  }
}

void setup() {
  Serial.begin(115200);
  pinMode(ENC_A, INPUT_PULLUP);
  pinMode(ENC_B, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(ENC_A), leerEncoder, RISING);
}

void loop() {
  Serial.print("Pulsos: ");
  Serial.println(pulsos);
  delay(100);
}