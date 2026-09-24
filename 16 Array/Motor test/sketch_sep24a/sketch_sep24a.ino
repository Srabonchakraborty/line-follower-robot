#define AIN1 12  // Left Motor Direction 1
#define AIN2 11  // Left Motor Direction 2
#define PWMA 10  // Left Motor Speed

#define BIN1 7   // Right Motor Direction 1
#define BIN2 8   // Right Motor Direction 2
#define PWMB 9   // Right Motor Speed

void setup() {
  pinMode(PWMA, OUTPUT); pinMode(AIN1, OUTPUT); pinMode(AIN2, OUTPUT);
  pinMode(PWMB, OUTPUT); pinMode(BIN1, OUTPUT); pinMode(BIN2, OUTPUT);
}

void loop() {
  // --- FORWARD MOTION (Speed: 160) ---
  digitalWrite(AIN1, HIGH);
  digitalWrite(AIN2, LOW);
  analogWrite(PWMA, 160);

  digitalWrite(BIN1, HIGH);
  digitalWrite(BIN2, LOW);
  analogWrite(PWMB, 160);

  delay(2000); // 2 Second Samne Agabe

  // --- STOP ---
  analogWrite(PWMA, 0);
  analogWrite(PWMB, 0);
  digitalWrite(AIN1, LOW);
  digitalWrite(AIN2, LOW);
  digitalWrite(BIN1, LOW);
  digitalWrite(BIN2, LOW);

  delay(1000); // 1 Second Thambe
}