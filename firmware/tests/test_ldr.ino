/*
  SSSR Open Build Guide - Test 2: two LDR modules (and how to match them)
  Board: Arduino UNO
  Wiring (each module has 3 pins: DO, GND, VCC):
    left  module: DO -> A0, GND -> GND, VCC -> 5 V
    right module: DO -> A1, GND -> GND, VCC -> 5 V
  Procedure:
    1) Put BOTH modules side by side where the light is equal (same lamp or sunlight).
    2) Open the serial monitor (9600 baud) and read left, right and the difference.
    3) Turn the blue trimmer screw of one module with a small screwdriver until
       the difference stays under 5. Then do not touch the screws again.
  Expected: values change gradually with the light (more light = a higher number).
*/
const int LEFT_PIN  = A0;
const int RIGHT_PIN = A1;

int readAvg(int pin) {
  long sum = 0;
  for (int i = 0; i < 16; i++) sum += analogRead(pin);
  return (int)(sum / 16);
}

void setup() {
  Serial.begin(9600);
  Serial.println("left\tright\tdiff (left - right)");
}

void loop() {
  int l = readAvg(LEFT_PIN);
  int r = readAvg(RIGHT_PIN);
  Serial.print(l);
  Serial.print('\t');
  Serial.print(r);
  Serial.print('\t');
  Serial.println(l - r);
  delay(300);
}
