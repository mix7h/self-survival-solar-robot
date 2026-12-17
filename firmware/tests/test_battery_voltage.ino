/*
  SSSR Open Build Guide - Test 6: battery voltage through the voltage divider
  Board: Arduino UNO
  Divider: battery + -> 10 kOhm -> A3 -> 4.7 kOhm -> GND (battery - to GND too).
  The pin must never see more than 5 V: 8.4 V / 3.127 = 2.69 V is safe.
  How to calibrate your own constant (do this once):
    1) Measure the battery voltage with a multimeter  -> V_battery
    2) Measure the voltage at pin A3 with the multimeter -> V_pin
    3) K = V_battery / V_pin   (about 3.13 with 1 % resistors)
    4) Put K in the line below and compare with the multimeter again.
  The same constant appears in the final firmware (battery voltage function).
*/
const int   BATT_PIN = A3;
const float K = 3.127;          // replace with your own measured value

void setup() {
  Serial.begin(9600);
  Serial.println("adc\tpin_V\tbattery_V");
}

void loop() {
  long sum = 0;
  for (int i = 0; i < 16; i++) sum += analogRead(BATT_PIN);
  float adc = sum / 16.0;
  float pinV = adc * 5.0 / 1023.0;
  Serial.print(adc, 1);
  Serial.print('\t');
  Serial.print(pinV, 3);
  Serial.print('\t');
  Serial.println(pinV * K, 2);
  delay(500);
}
