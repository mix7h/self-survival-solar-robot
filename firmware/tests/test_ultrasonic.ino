/*
  SSSR Open Build Guide - Test 3: HC-SR04 ultrasonic sensor
  Board: Arduino UNO
  Wiring: TRIG -> D7, ECHO -> D6, VCC -> 5 V, GND -> GND
  Expected: the serial monitor (9600 baud) prints the distance in cm.
  Put a flat object at 10, 20, 30, 50 and 100 cm from a ruler and compare.
  The final firmware uses distance_cm = echo_time_us / 58.
*/
const int TRIG_PIN = 7;
const int ECHO_PIN = 6;

void setup() {
  Serial.begin(9600);
  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);
  digitalWrite(TRIG_PIN, LOW);
}

void loop() {
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(4);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);

  unsigned long us = pulseIn(ECHO_PIN, HIGH, 26000UL);  // 26 ms time-out
  if (us == 0) {
    Serial.println("no echo");
  } else {
    Serial.print(us / 58.0, 1);
    Serial.println(" cm");
  }
  delay(100);
}
