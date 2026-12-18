/*
  Stepper test with UART: two TMC2209 V1.3 drivers on an ESP32-S3.
  STEP/DIR makes the motors move. UART only configures the drivers.

  Libraries (install from the Library Manager):
    - FastAccelStepper (by gin66), a recent version
    - TMCStepper (by teemuatlut)
    - U8g2 (by olikraus)

  Wiring for UART mode:
    - GPIO17 (TX) -> 1 kOhm resistor -> RX pin of BOTH driver boards
    - GPIO18 (RX) -> RX pin of BOTH driver boards (direct)
    - Driver TX pins unconnected
    - Left driver:  MS1 = GND, MS2 = GND   (UART address 0)
    - Right driver: MS1 = 3V3, MS2 = GND   (UART address 1)
    - The motor battery must be ON, otherwise the drivers will not answer
    - EN of both drivers on one GPIO (low = enabled)

  Knob controls:
    - Turn:  change the selected item (marked with >)
    - Click: start / stop (stop uses the acceleration ramp)
    - Hold (0.6 s): select the next item

  Items: Mode, Speed, Accel, Current, Chop, uStep
    Mode:    FWD, REV, SPIN (wheels opposite), LEFT, RIGHT, 1 REV
             (1 REV turns each wheel exactly once, a check of the uStep math)
    Current: motor RMS current set over UART (the Vref pot is ignored)
    Chop:    StealthChop (quiet) or SpreadCycle (more torque at speed)
    uStep:   microsteps per full step (the driver interpolates to 256)
    Chop and uStep can only be changed while the motors are stopped.
*/

#include <Arduino.h>
#include <Wire.h>
#include <math.h>
#include "driver/gpio.h"
#include <U8g2lib.h>
#include <TMCStepper.h>
#include "FastAccelStepper.h"

// Display controller. Most 0.96" modules are SSD1306, many 1.3" modules are SH1106.
// If the picture looks shifted or garbled at the edges, set this to 1.
#define OLED_IS_SH1106 0

// 1 = print each driver's real settings to the Serial Monitor once a second.
#define DEBUG_TMC 1

// ---------------- Pins ----------------
const int PIN_EN      = 4;
const int PIN_STEP_L  = 5;
const int PIN_DIR_L   = 6;
const int PIN_STEP_R  = 7;
const int PIN_DIR_R   = 21;
const int PIN_TMC_TX  = 17;   // ESP32 TX, goes through the 1 kOhm resistor
const int PIN_TMC_RX  = 18;   // ESP32 RX, direct
const int PIN_SDA     = 8;
const int PIN_SCL     = 9;
const int PIN_KNOB_A  = 1;
const int PIN_KNOB_B  = 2;
const int PIN_KNOB_SW = 14;

// ---------------- Mechanics ----------------
const float WHEEL_DIAM_MM      = 73.025f;  // 2.875 in
#endif

  static unsigned long lastDraw = 0;
  if (millis() - lastDraw >= 100) {
    lastDraw = millis();
    drawUi();
  }
}
