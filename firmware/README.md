# Firmware

- `SSSR_Final_code.c` - the final firmware (version 7) for the ATmega16A at 8 MHz (internal oscillator).
  Built in Microchip Studio (GCC C project) and loaded with an Arduino UNO used as an ISP programmer.
  Fuses: low `0xE4`, high `0xD9`.
- `tests/` - six Arduino UNO sketches, one per part: servo, LDR modules, ultrasonic sensor,
  motors, stepper, battery voltage.

## Development note
The firmware was written with an AI assistant: we described the behaviour and the problems we saw,
generated many versions, flashed each one and tested it on the robot. The test sketches were written
for this guide to match the part-by-part checks we did on an Arduino UNO.

## Constants you may need to change
See chapter "Calibration" of the guide: `MOTOR_A_IS_RIGHT`, `LEFT_TRIM_PCT`, `RIGHT_TRIM_PCT`,
`SERVO_HIGH_IS_LEFT`, `LDR_CH0_IS_LEFT`, `LDR_R_GAIN_PCT`, `SUN_ON_TH`, `SUN_OFF_TH`, `PANEL_TRACK_SIGN`
and the battery divider constant `3.127f`.
