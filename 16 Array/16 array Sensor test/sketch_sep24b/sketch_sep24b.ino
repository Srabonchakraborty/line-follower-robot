// 16 sensor test: prints every sensor reading to the Serial Monitor (115200 baud).
// Move the robot over the black line. The sensor above the line should change clearly.

#define S0 3        // Multiplexer select pins
#define S1 4
#define S2 5
#define S3 6
#define MUX_SIG A0  // Multiplexer signal

void setup() {
  Serial.begin(115200);
  pinMode(S0, OUTPUT);
  pinMode(S1, OUTPUT);
  pinMode(S2, OUTPUT);
  pinMode(S3, OUTPUT);
}

void loop() {
  for (int i = 0; i < 16; i++) {
    digitalWrite(S0, i & 1);
    digitalWrite(S1, (i >> 1) & 1);
    digitalWrite(S2, (i >> 2) & 1);
    digitalWrite(S3, (i >> 3) & 1);
    delayMicroseconds(30);           // let the signal settle
    analogRead(MUX_SIG);             // skip the first reading after switching
    Serial.print(analogRead(MUX_SIG));
    Serial.print('\t');
  }
  Serial.println();
  delay(200);
}
