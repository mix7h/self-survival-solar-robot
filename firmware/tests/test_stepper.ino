/*
  SSSR Open Build Guide - Test 5: 28BYJ-48 stepper through the ULN2003 board
  Board: Arduino UNO
  Wiring: ULN2003 IN1 -> D8, IN2 -> D9, IN3 -> D10, IN4 -> D11,
          ULN2003 + -> 5 V, - -> GND (common ground).
  Expected: the shaft turns about 45 degrees one way, then 90 degrees back,
  then 45 degrees to the centre, pausing in between (half-step mode,
  4096 half-steps = one full turn, so 45 degrees = 512 half-steps).
  If you need the opposite direction in the robot, the final firmware has the
  constant PANEL_TRACK_SIGN for that.
*/
const int PINS[4] = {8, 9, 10, 11};
const byte SEQ[8][4] = {
  {1,0,0,0}, {1,1,0,0}, {0,1,0,0}, {0,1,1,0},
  {0,0,1,0}, {0,0,1,1}, {0,0,0,1}, {1,0,0,1}
};
int phase = 0;

void stepOnce(int dir) {                 // dir: +1 or -1
  phase = (phase + dir + 8) % 8;
  for (int i = 0; i < 4; i++) digitalWrite(PINS[i], SEQ[phase][i]);
  delay(6);                              // 6 ms per half-step, as in the final firmware
}

void move(int steps) {
  int dir = steps >= 0 ? 1 : -1;
  for (int n = 0; n < abs(steps); n++) stepOnce(dir);
  for (int i = 0; i < 4; i++) digitalWrite(PINS[i], LOW);   // release the coils
  delay(800);
}

void setup() {
  Serial.begin(9600);
  for (int i = 0; i < 4; i++) pinMode(PINS[i], OUTPUT);
  Serial.println("Stepper test");
}

void loop() {
  Serial.println("+45 degrees");  move(512);
  Serial.println("-90 degrees");  move(-1024);
  Serial.println("+45 degrees");  move(512);
  delay(3000);
}
