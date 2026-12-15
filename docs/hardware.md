# Hardware

LAFVIN ESP32 Camera 4WD Robot Car kit: an AI-Thinker ESP32-CAM, an L298N
motor driver, four TT gear motors and a holder for three 18650 cells in
series. The two motors of each side share one L298N channel, so the car steers
like a tank.

## Motor pins

| GPIO | L298N channel | Effect when high |
|---|---|---|
| 12 | left | forward |
| 13 | left | backward |
| 15 | right | forward |
| 14 | right | backward |

Sources: three Arduino ports of the vendor firmware
([1](https://github.com/haoz20/esp32-robot-software),
[2](https://github.com/MagicInUse/esp32-robot-car),
[3](https://github.com/rishimukherjee31/vizcar)) and a
[MicroPython one](https://github.com/juanmitaboada/ESP32-Camera-4WD-Robot-Car-Kit-MicroPython)
use the same four pins at 2 kHz. Not yet confirmed on our car with the wheel
test.

The speed is PWM on these inputs. No GPIO goes to ENA or ENB, so their jumpers
must stay on the L298N.

## Constraints

- All four pins are also the microSD slot's, so the car cannot use an SD card.
- GPIO12 is a strapping pin that selects the flash voltage: if it is high at
  reset the board does not boot.
- The camera takes LEDC (sensor clock), I2S0 and I2C0. The motors use MCPWM0.
- GPIO4 is the white flash LED, GPIO33 the red LED (low is on).
