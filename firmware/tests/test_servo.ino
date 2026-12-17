/*
  SSSR Open Build Guide - Test 1: micro servo (SG90 type)
  Board: Arduino UNO
  Wiring: servo signal -> D9, servo + -> 5 V, servo - -> GND
  Expected: the servo sweeps slowly from 20 to 160 degrees and back, and the
  serial monitor (9600 baud) prints the angle. If it jitters or resets the UNO,
  the 5 V supply is weak (see Troubleshooting in the guide).
  License: MIT (code).
*/
#include <Servo.h>

Servo s;
const int SERVO_PIN = 9;

void setup() {
  Serial.begin(9600);
  // 600-2400 us is the pulse range used by the final firmware
  s.attach(SERVO_PIN, 600, 2400);
  Serial.println("Servo test: sweeping 20 to 160 degrees");
}

void loop() {
  for (int a = 20; a <= 160; a += 2) {
    s.write(a);
    Serial.println(a);
    delay(30);
  }
  for (int a = 160; a >= 20; a -= 2) {
    s.write(a);
    Serial.println(a);
    delay(30);
  }
}
