/*
  Manual powered dead-reckoning test:
  Drive the EV forward/backward with the rotary knob using TMC2209 + FastAccelStepper
  (open-loop, no steering correction) while reading X, Y, H from the wheel encoders.

  Libraries: FastAccelStepper, TMCStepper, U8g2

  Pose frame: the start position is (0, 0) and the start heading is 0.
    X = forward from the start heading (mm), Y = to the left (mm), H = heading (deg),
    positive = counter-clockwise (turning left). The pose is that of the drive axle midpoint.

  Encoders (35 mm omni pods):
    FORWARD pod (GPIO12/13): measures distance along the heading. Offset from centerline
                             is fwdOffsetMm (+ = left of center, - = right of center).
    LATERAL pod (GPIO10/11): at the front, podArmMm ahead of the drive axle.
                             Its sideways reading is an arc length, so
                             heading change = (reading - fwd * sin(latSkewRad)) / podArmMm.

  Knob (GPIO1/2, button GPIO14):
    Drive screen:    turn = speed (-0.80 to +0.80 m/s), click = STOP (or zero if stopped), hold = Settings
    Settings screen: turn = change value, hold (0.6 s) = next item, click = back / toggle units
  Serial Plotter (115200): "x:<mm>,y:<mm>,h:<deg>" every 100 ms.
*/

#include <Arduino.h>
#include <Wire.h>
#include <math.h>
#include "driver/gpio.h"
#include <U8g2lib.h>
#include <TMCStepper.h>
#include "FastAccelStepper.h"

#define OLED_IS_SH1106 0   // set to 1 for SH1106 (many 1.3 inch) displays

// ---------------- Pins ----------------
const int PIN_EN = 4;
const int PIN_STEP_L = 5, PIN_DIR_L = 6, PIN_STEP_R = 7, PIN_DIR_R = 21;
const int PIN_TMC_TX = 17, PIN_TMC_RX = 18;
const int PIN_LAT_A = 10, PIN_LAT_B = 11;   // left encoder, lateral pod
const int PIN_FWD_A = 12, PIN_FWD_B = 13;   // right encoder, forward pod
const int PIN_SDA = 8, PIN_SCL = 9;
const int PIN_KNOB_A = 1, PIN_KNOB_B = 2, PIN_KNOB_SW = 14;

// ---------------- Drive wheels and drivers ----------------
const float WHEEL_DIAM_MM = 73.025f;        // drive wheels, 2.875 in
const int   FULL_STEPS_PER_REV = 200;
const int   MICROSTEPS = 16;
const float R_SENSE = 0.11f;
const bool  SPREAD_CYCLE = true;
const bool  DIR_HIGH_COUNTS_UP_L = false;   // flip if a wheel turns backwards
const bool  DIR_HIGH_COUNTS_UP_R = true;
const float MANUAL_ACCEL_MPS2 = 0.8f;       // acceleration when changing speed

// ---------------- Geometry and encoders (tweakable with knob) ----------------
float podArmMm    = 273.5f;   // lateral pod to the drive axle line
float diamFwdMm   = 35.3f;    // forward pod wheel diameter (calibrate)
float diamLatMm   = 35.3f;    // lateral pod wheel diameter (calibrate)
float fwdOffsetMm = 0.0f;     // forward pod offset from centerline (+ = left, - = right)
float latSkewRad  = 0.0f;     // lateral pod skew angle (rad); removes forward bleed into H
int   currentMa   = 800;      // motor RMS current (mA)

const int   ENC_CPR = 100;          // E4T cycles per revolution
const float GEAR_RATIO = 1.0f;      // encoder turns per wheel turn
const bool  INVERT_FWD = true;      // pushing the EV forward must make X increase
const bool  INVERT_LAT = false;     // turning the EV left must make H increase

const float COUNTS_PER_WHEEL_REV = ENC_CPR * 4.0f * GEAR_RATIO;
float mmPerCount(float diam) { return PI * diam / COUNTS_PER_WHEEL_REV; }
float stepsPerMm() { return (float)FULL_STEPS_PER_REV * MICROSTEPS / (PI * WHEEL_DIAM_MM); }

const int   COUNTS_PER_DETENT = 4;
const int   KNOB_SIGN = 1;
const unsigned long LONG_PRESS_MS = 600;
const int   MARGIN_X = 2, ROW_PITCH = 9;

#if OLED_IS_SH1106
U8G2_SH1106_128X64_NONAME_F_HW_I2C u8g2(U8G2_R0, U8X8_PIN_NONE);
#else
U8G2_SSD1306_128X64_NONAME_F_HW_I2C u8g2(U8G2_R0, U8X8_PIN_NONE);
#endif

// ---------------- Quadrature decoding (interrupts) ----------------
struct Quad {
  int pinA, pinB;
  volatile int32_t count;
  volatile uint32_t errors;
  volatile uint8_t state;
};
Quad encLat = {PIN_LAT_A, PIN_LAT_B, 0, 0, 0};
Quad encFwd = {PIN_FWD_A, PIN_FWD_B, 0, 0, 0};

// Index = (previous state << 2) | new state. +1 or -1 = one count, 2 = impossible jump.
static DRAM_ATTR const int8_t QUAD_TABLE[16] = {0, 1, -1, 2, -1, 0, 2, 1, 1, 2, 0, -1, 2, -1, 1, 0};

void IRAM_ATTR quadISR(void *arg) {
  Quad *q = (Quad *)arg;
  uint8_t cur = (gpio_get_level((gpio_num_t)q->pinA) << 1) | gpio_get_level((gpio_num_t)q->pinB);
  int8_t d = QUAD_TABLE[(q->state << 2) | cur];
  q->state = cur;
  if (d == 2) q->errors++;
  else q->count += d;
}

volatile int32_t knobCount = 0;
volatile uint8_t knobState = 0;
static DRAM_ATTR const int8_t KNOB_TABLE[16] = {0, -1, 1, 0, 1, 0, 0, -1, -1, 0, 0, 1, 0, 1, -1, 0};

void IRAM_ATTR knobISR() {
  int a = gpio_get_level((gpio_num_t)PIN_KNOB_A);
  int b = gpio_get_level((gpio_num_t)PIN_KNOB_B);
  knobState = ((knobState << 2) | (a << 1) | b) & 0x0F;
  knobCount += KNOB_TABLE[knobState];
}

// ---------------- UI state ----------------
enum UiMode { MODE_POSE, MODE_SETTINGS };
enum Item { IT_POD_ARM, IT_DIAM_FWD, IT_DIAM_LAT, IT_FWD_OFF, IT_LAT_SKEW, IT_CURRENT, IT_UNITS, IT_COUNT };

UiMode uiMode = MODE_POSE;
int selected = IT_POD_ARM;

// ---------------- Pose & drive state ----------------
volatile float targetSpeedMps = 0.0f;   // commanded manual speed (-0.80 to +0.80 m/s)
volatile bool cmdZero = false;

double px = 0, py = 0, theta = 0;   // mm, mm, radians
int32_t lastFraw = 0, lastLraw = 0;
bool useCm = false;

// ---------------- TMC2209 UART & Steppers ----------------
FastAccelStepperEngine engine;
FastAccelStepper *stepL = nullptr;
FastAccelStepper *stepR = nullptr;

TMC2209Stepper tmc0(&Serial1, R_SENSE, 0), tmc1(&Serial1, R_SENSE, 1);
TMC2209Stepper tmc2(&Serial1, R_SENSE, 2), tmc3(&Serial1, R_SENSE, 3);
TMC2209Stepper *tmcByAddr[4] = {&tmc0, &tmc1, &tmc2, &tmc3};
TMC2209Stepper *tmcL = nullptr;
TMC2209Stepper *tmcR = nullptr;
int rightAddr = -1;

void probeDrivers() {
  Serial1.begin(115200, SERIAL_8N1, PIN_TMC_RX, PIN_TMC_TX);
  delay(50);
  for (int a = 0; a < 4; a++) {
    uint8_t r = tmcByAddr[a]->test_connection();
    Serial.printf("TMC address %d: %s\n", a, r == 0 ? "answers" : "no reply");
    if (r != 0) continue;
    if (a == 0) tmcL = tmcByAddr[a];
    else if (!tmcR) { tmcR = tmcByAddr[a]; rightAddr = a; }
  }
}

void applyAllSettings(TMC2209Stepper *d) {
  if (!d) return;
  d->pdn_disable(true);
  d->I_scale_analog(false);
  d->mstep_reg_select(true);
  d->toff(5);
  d->pwm_autoscale(true);
  d->intpol(true);
  d->rms_current(currentMa);
  d->microsteps(MICROSTEPS);
  d->en_spreadCycle(SPREAD_CYCLE);
}

void configTmc(TMC2209Stepper *d) {
  if (!d) return;
  d->begin();
  Serial1.begin(115200, SERIAL_8N1, PIN_TMC_RX, PIN_TMC_TX);
  applyAllSettings(d);
}

// ---------------- Pose & Control Task ----------------
void zeroPose() {
  px = py = theta = 0;
  lastFraw = encFwd.count;
  lastLraw = encLat.count;
  encFwd.errors = 0;
  encLat.errors = 0;
}

// Each step is treated as a circular arc: arc length ds, heading change dth.
void updatePose() {
  int32_t f = encFwd.count, l = encLat.count;
  int32_t dF = (INVERT_FWD ? -1 : 1) * (f - lastFraw);
  int32_t dL = (INVERT_LAT ? -1 : 1) * (l - lastLraw);
  lastFraw = f;
  lastLraw = l;
  if (dF == 0 && dL == 0) return;

  double dsFwd    = dF * (double)mmPerCount(diamFwdMm);
  double dsLatRaw = dL * (double)mmPerCount(diamLatMm);
  double dsLat    = dsLatRaw - dsFwd * sin((double)latSkewRad);

  double dth = dsLat / podArmMm;
  double ds  = dsFwd + fwdOffsetMm * dth;
  double k = fabs(dth) < 1e-6 ? 1.0 : sin(dth / 2.0) / (dth / 2.0);   // arc length to chord
  double mid = theta + dth / 2.0;
  px += ds * k * cos(mid);
  py += ds * k * sin(mid);
  theta += dth;
}

uint32_t hzFor(float mmps) {
  float h = fabsf(mmps) * stepsPerMm();
  return h < 1.0f ? 1 : (uint32_t)(h + 0.5f);
}

void controlTask(void *) {
  TickType_t last = xTaskGetTickCount();
  float lastAppliedSpeed = 0.0f;

  for (;;) {
    vTaskDelayUntil(&last, pdMS_TO_TICKS(10));

    if (cmdZero) {
      zeroPose();
      cmdZero = false;
    }
    updatePose();

    float spd = targetSpeedMps;
    if (fabsf(spd) < 0.01f) {
      if (stepL->isRunning() || stepR->isRunning()) {
        stepL->stopMove();
        stepR->stopMove();
      } else {
        digitalWrite(PIN_EN, HIGH); // release motors when stopped
      }
      lastAppliedSpeed = 0.0f;
    } else if (fabsf(spd - lastAppliedSpeed) > 0.005f) {
      digitalWrite(PIN_EN, LOW);
      int32_t acc = (int32_t)(MANUAL_ACCEL_MPS2 * 1000.0f * stepsPerMm());
      if (acc < 1) acc = 1;
      uint32_t hz = hzFor(spd * 1000.0f);

      stepL->setSpeedInHz(hz);
      stepR->setSpeedInHz(hz);
      stepL->setAcceleration(acc);
      stepR->setAcceleration(acc);

      if (spd > 0) {
        stepL->runForward();
        stepR->runForward();
      } else {
        stepL->runBackward();
        stepR->runBackward();
      }
      lastAppliedSpeed = spd;
    }
  }
}

// ---------------- Knob and button ----------------
void handleKnob(int d) {
  if (uiMode == MODE_POSE) {
    float spd = targetSpeedMps + d * 0.05f;
    spd = constrain(spd, -0.80f, 0.80f);
    targetSpeedMps = roundf(spd * 100.0f) / 100.0f;
    return;
  }

  switch (selected) {
    case IT_POD_ARM:
      podArmMm = constrain(podArmMm + d * 0.5f, 10.0f, 1000.0f);
      podArmMm = roundf(podArmMm * 10.0f) / 10.0f;
      break;
    case IT_DIAM_FWD:
      diamFwdMm = constrain(diamFwdMm + d * 0.1f, 5.0f, 200.0f);
      diamFwdMm = roundf(diamFwdMm * 10.0f) / 10.0f;
      break;
    case IT_DIAM_LAT:
      diamLatMm = constrain(diamLatMm + d * 0.1f, 5.0f, 200.0f);
      diamLatMm = roundf(diamLatMm * 10.0f) / 10.0f;
      break;
    case IT_FWD_OFF:
      fwdOffsetMm = constrain(fwdOffsetMm + d * 0.5f, -300.0f, 300.0f);
      fwdOffsetMm = roundf(fwdOffsetMm * 10.0f) / 10.0f;
      break;
    case IT_LAT_SKEW:
      latSkewRad = constrain(latSkewRad + d * 0.0005f, -0.1f, 0.1f);
      latSkewRad = roundf(latSkewRad * 10000.0f) / 10000.0f;
      break;
    case IT_CURRENT:
      currentMa = constrain(currentMa + d * 50, 200, 1200);
      if (tmcL) tmcL->rms_current(currentMa);
      if (tmcR) tmcR->rms_current(currentMa);
      break;
    case IT_UNITS:
      useCm = !useCm;
      break;
  }
}

void pollKnob() {
  static int32_t lastCount = 0;
  int32_t detents = (knobCount - lastCount) / COUNTS_PER_DETENT;
  if (detents != 0) {
    lastCount += detents * COUNTS_PER_DETENT;
    handleKnob((int)detents * KNOB_SIGN);
  }
}

void onShortPress() {
  if (uiMode == MODE_POSE) {
    if (fabsf(targetSpeedMps) > 0.01f) {
      targetSpeedMps = 0.0f;   // stop immediately if moving
    } else {
      cmdZero = true;          // zero pose if already stopped
    }
  } else {
    if (selected == IT_UNITS) useCm = !useCm;
    else uiMode = MODE_POSE;
  }
}

void onLongPress() {
  if (uiMode == MODE_POSE) {
    targetSpeedMps = 0.0f;     // stop motors when entering settings
    uiMode = MODE_SETTINGS;
  } else {
    selected = (selected + 1) % IT_COUNT;
  }
}

void pollButton() {
  static bool stable = false, lastRaw = false, longFired = false;
  static unsigned long rawChangedAt = 0, pressedAt = 0;
  bool raw = (digitalRead(PIN_KNOB_SW) == LOW);
  unsigned long now = millis();
  if (raw != lastRaw) { lastRaw = raw; rawChangedAt = now; }
  if ((now - rawChangedAt) > 30 && raw != stable) {
    stable = raw;
    if (stable) { pressedAt = now; longFired = false; }
    else if (!longFired) onShortPress();
  }
  if (stable && !longFired && (now - pressedAt) > LONG_PRESS_MS) {
    longFired = true;
    onLongPress();
  }
}

// ---------------- Display ----------------
int rowY(int row) { return row * ROW_PITCH; }
char mark(int item) { return selected == item ? '>' : ' '; }

double wrappedHeadingDeg() {
  double h = fmod(theta * 57.29577951308232 + 180.0, 360.0);
  if (h < 0) h += 360.0;
  return h - 180.0;
}

void drawPoseUi() {
  char buf[32];
  double scale = useCm ? 0.1 : 1.0;
  const char *unit = useCm ? "cm" : "mm";

  u8g2.clearBuffer();
  u8g2.setFont(u8g2_font_5x8_tf);
  u8g2.setFontPosTop();

  snprintf(buf, sizeof(buf), "SPD %+.2f m/s %s", targetSpeedMps, (tmcL && tmcR) ? "OK" : "ERR");
  u8g2.drawStr(MARGIN_X, rowY(0), buf);
  snprintf(buf, sizeof(buf), "X %+9.1f %s", px * scale, unit);
  u8g2.drawStr(MARGIN_X, rowY(1), buf);
  snprintf(buf, sizeof(buf), "Y %+9.1f %s", py * scale, unit);
  u8g2.drawStr(MARGIN_X, rowY(2), buf);
  snprintf(buf, sizeof(buf), "H %+9.2f deg", wrappedHeadingDeg());
  u8g2.drawStr(MARGIN_X, rowY(3), buf);
  snprintf(buf, sizeof(buf), "D %9.1f %s", sqrt(px * px + py * py) * scale, unit);
  u8g2.drawStr(MARGIN_X, rowY(4), buf);
  snprintf(buf, sizeof(buf), "err F%lu L%lu", (unsigned long)encFwd.errors, (unsigned long)encLat.errors);
  u8g2.drawStr(MARGIN_X, rowY(5), buf);
  u8g2.drawStr(MARGIN_X, rowY(6), fabsf(targetSpeedMps) > 0.01f ? "clk=STOP hold=cfg" : "clk=ZERO hold=cfg");

  u8g2.sendBuffer();
}

void drawSettingsUi() {
  char buf[32];
  u8g2.clearBuffer();
  u8g2.setFont(u8g2_font_5x8_tf);
  u8g2.setFontPosTop();

  int startIdx = (selected >= 6) ? (selected - 5) : 0;
  for (int row = 0; row < 6 && (startIdx + row) < IT_COUNT; row++) {
    int idx = startIdx + row;
    switch (idx) {
      case IT_POD_ARM:  snprintf(buf, sizeof(buf), "%cPodArm  %6.1f mm", mark(idx), podArmMm); break;
      case IT_DIAM_FWD: snprintf(buf, sizeof(buf), "%cDiamFwd %6.1f mm", mark(idx), diamFwdMm); break;
      case IT_DIAM_LAT: snprintf(buf, sizeof(buf), "%cDiamLat %6.1f mm", mark(idx), diamLatMm); break;
      case IT_FWD_OFF:  snprintf(buf, sizeof(buf), "%cFwdOff %+6.1f mm", mark(idx), fwdOffsetMm); break;
      case IT_LAT_SKEW: snprintf(buf, sizeof(buf), "%cLatSkew %+7.4f rad", mark(idx), latSkewRad); break;
      case IT_CURRENT:  snprintf(buf, sizeof(buf), "%cCurr    %4d mA", mark(idx), currentMa); break;
      case IT_UNITS:    snprintf(buf, sizeof(buf), "%cUnits   %s", mark(idx), useCm ? "cm" : "mm"); break;
    }
    u8g2.drawStr(MARGIN_X, rowY(row), buf);
  }
  u8g2.drawStr(MARGIN_X, rowY(6), "hold=nxt clk=bk");

  u8g2.sendBuffer();
}

// ---------------- Setup / loop ----------------
void setup() {
  pinMode(PIN_EN, OUTPUT);
  digitalWrite(PIN_EN, HIGH);   // drivers off
  Serial.begin(115200);

  Wire.begin(PIN_SDA, PIN_SCL);
  Wire.setClock(400000);
  u8g2.begin();

  // The level shifter drives these pins, so no internal pull resistors.
  pinMode(PIN_LAT_A, INPUT); pinMode(PIN_LAT_B, INPUT);
  pinMode(PIN_FWD_A, INPUT); pinMode(PIN_FWD_B, INPUT);
  encLat.state = (digitalRead(PIN_LAT_A) << 1) | digitalRead(PIN_LAT_B);
  encFwd.state = (digitalRead(PIN_FWD_A) << 1) | digitalRead(PIN_FWD_B);
  attachInterruptArg(PIN_LAT_A, quadISR, &encLat, CHANGE);
  attachInterruptArg(PIN_LAT_B, quadISR, &encLat, CHANGE);
  attachInterruptArg(PIN_FWD_A, quadISR, &encFwd, CHANGE);
  attachInterruptArg(PIN_FWD_B, quadISR, &encFwd, CHANGE);

  pinMode(PIN_KNOB_A, INPUT_PULLUP);
  pinMode(PIN_KNOB_B, INPUT_PULLUP);
  pinMode(PIN_KNOB_SW, INPUT_PULLUP);
  knobState = ((digitalRead(PIN_KNOB_A) << 1) | digitalRead(PIN_KNOB_B)) & 0x0F;
  attachInterrupt(digitalPinToInterrupt(PIN_KNOB_A), knobISR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(PIN_KNOB_B), knobISR, CHANGE);

  engine.init();
  stepL = engine.stepperConnectToPin(PIN_STEP_L);
  stepR = engine.stepperConnectToPin(PIN_STEP_R);
  if (!stepL || !stepR) {
    Serial.println("Stepper init failed");
    while (true) delay(1000);
  }
  stepL->setDirectionPin(PIN_DIR_L, DIR_HIGH_COUNTS_UP_L);
  stepR->setDirectionPin(PIN_DIR_R, DIR_HIGH_COUNTS_UP_R);

  probeDrivers();
  configTmc(tmcL);
  configTmc(tmcR);
  zeroPose();

  Serial.printf("mm per count: forward %.4f, lateral %.4f. Heading step: %.3f deg per count\n",
                mmPerCount(diamFwdMm), mmPerCount(diamLatMm),
                mmPerCount(diamLatMm) / podArmMm * 57.29578f);

  xTaskCreatePinnedToCore(controlTask, "control", 6144, nullptr, 2, nullptr, 0);
}

void loop() {
  pollKnob();
  pollButton();

  static unsigned long lastDraw = 0;
  if (millis() - lastDraw >= 100) {
    lastDraw = millis();
    if (uiMode == MODE_POSE) {
      drawPoseUi();
      Serial.printf("x:%.1f,y:%.1f,h:%.2f\n", px, py, wrappedHeadingDeg());
    } else {
      drawSettingsUi();
    }
  }
}
