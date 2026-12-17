/*
  SSSR Open Build Guide - Test 4: four DC motors through the L298N
  Board: Arduino UNO
  Wiring: L298N IN1 -> D2, IN2 -> D3, IN3 -> D4, IN4 -> D5, GND -> GND (common ground).
          ENA and ENB jumpers stay in place. Power the L298N from the battery.
  SAFETY: lift the robot so the wheels turn in the air.
  Expected, each step lasts 2 seconds with a 1 second stop in between:
    1) RIGHT side forward   2) RIGHT side backward
    3) LEFT side forward    4) LEFT side backward
    5) both sides forward
  If a side turns the wrong way, swap its two motor wires on the L298N output.
*/
const int IN1 = 2, IN2 = 3, IN3 = 4, IN4 = 5;

void setSide(int a, int b, int dir) {   // dir: 1 forward, -1 backward, 0 stop
  digitalWrite(a, dir > 0 ? HIGH : LOW);
  digitalWrite(b, dir < 0 ? HIGH : LOW);
}

void run(int rightDir, int leftDir, const char *name) {
  Serial.println(name);
  setSide(IN1, IN2, rightDir);
  setSide(IN3, IN4, leftDir);
  delay(2000);
  setSide(IN1, IN2, 0);
  setSide(IN3, IN4, 0);
  delay(1000);
}

void setup() {
  Serial.begin(9600);
  pinMode(IN1, OUTPUT); pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT); pinMode(IN4, OUTPUT);
  delay(2000);
}

void loop() {
  run( 1,  0, "right side forward");
  run(-1,  0, "right side backward");
  run( 0,  1, "left side forward");
  run( 0, -1, "left side backward");
  run( 1,  1, "both sides forward");
  delay(3000);
}
