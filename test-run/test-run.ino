/*
  Drive-straight test: set a distance, the EV drives it and steers to stay straight.
  ESP32-S3, two TMC2209 drivers (STEP/DIR motion, UART setup), two E4T wheel encoders,
  OLED and rotary knob.

  Libraries: FastAccelStepper, TMCStepper, U8g2

  Encoders (35 mm omni pods):
    LEFT encoder  (GPIO10/11) = FRONT lateral pod, POD_ARM_MM ahead of the drive axle.
                  Its sideways reading is an arc length, so heading = reading / POD_ARM_MM.
    RIGHT encoder (GPIO12/13) = FORWARD pod, measures distance travelled

  How it works (control runs in its own 100 Hz task, so the OLED never delays it):
    - Distance: both motors run forward. Speed is limited to sqrt(2*a*remaining), so the
      EV slows down smoothly and stops at the target using the forward pod.
    - Straight: heading = pod reading / POD_ARM_MM. A P controller turns the heading error
      into a wheel speed difference (vRight - vLeft = turn rate * TRACK_MM) and holds the
      starting heading. The sideways offset from the start line is dead reckoned
      (forward distance * sin(heading)) and can nudge the heading back toward the line.
    - Check: turn the EV LEFT by hand. H on the screen must go positive, otherwise set
      INVERT_LAT to true.
    - Safety: aborts if the forward pod does not move, or if the wheels have turned much
      farther than the target.

  Knob: turn = change selected item, click = start / abort, hold = next item.
    Items: Dist, Speed, Accel, Gain, Curr, Zero (turn the knob to zero both pods)

  UART wiring: GPIO17 -> 1k -> driver RX pins, GPIO18 -> driver RX pins.
  Left driver MS1=MS2=GND (address 0), right driver MS1=3V3, MS2=GND (address 1).
  The motor battery must be on for the drivers to answer.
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
const int PIN_SDA = 8, PIN_SCL = 9;
const int PIN_LAT_A = 10, PIN_LAT_B = 11;   // left encoder, lateral pod
const int PIN_FWD_A = 12, PIN_FWD_B = 13;   // right encoder, forward pod
const int PIN_KNOB_A = 1, PIN_KNOB_B = 2, PIN_KNOB_SW = 14;

// ---------------- Drive wheels and drivers ----------------
const float WHEEL_DIAM_MM = 73.025f;        // drive wheels, 2.875 in
const int   FULL_STEPS_PER_REV = 200;
const int   MICROSTEPS = 16;
const float R_SENSE = 0.11f;
const bool  SPREAD_CYCLE = true;
const bool  DIR_HIGH_COUNTS_UP_L = false;    // flip if a wheel turns backwards
const bool  DIR_HIGH_COUNTS_UP_R = true;

// ---------------- Encoder pods ----------------
const float DIAM_FWD_MM = 35.0f;            // replace with calibrated diameters
const float DIAM_LAT_MM = 35.0f;
const int   ENC_CPR = 100;
const float GEAR_RATIO = 1.0f;
const bool  INVERT_FWD = true;             // forward travel must count up
const bool  INVERT_LAT = false;             // turning the EV left must make H positive
const float COUNTS_PER_WHEEL_REV = ENC_CPR * 4.0f * GEAR_RATIO;

// ---------------- Geometry and control ----------------
const float POD_ARM_MM = 275.0f;   // front lateral pod to the drive axle line. TWEAK THIS.
const float TRACK_MM = 290.0f;     // drive wheel spacing, center to center. PLACEHOLDER, MEASURE IT.
float lineGain = 0.0002f;   // rad of heading correction per mm of sideways offset (0 = off)
const float MAX_REF_RAD = 0.05f;   // limit on that correction (about 3 degrees)
const float V_CREEP = 40.0f;       // mm/s, final approach speed
const float MAX_STEER_FRAC = 0.3f; // max speed difference as a fraction of speed

// ---------------- Ranges and knob ----------------
const int   COUNTS_PER_DETENT = 4;
const int   KNOB_SIGN = 1;
const unsigned long LONG_PRESS_MS = 600;
const int   MARGIN_X = 2, ROW_PITCH = 9;

#if OLED_IS_SH1106
U8G2_SH1106_128X64_NONAME_F_HW_I2C u8g2(U8G2_R0, U8X8_PIN_NONE);
#else
U8G2_SSD1306_128X64_NONAME_F_HW_I2C u8g2(U8G2_R0, U8X8_PIN_NONE);
#endif

// ---------------- Settings (changed with the knob) ----------------
enum Item {
  IT_DIST,
  IT_SPEED,
  IT_ACCEL,
  IT_GAIN,
  IT_LINE_GAIN,
  IT_CURRENT,
  IT_ZERO,
  IT_COUNT
};
int   distMm    = 1000;
float speedMps  = 0.50f;
float accelMps2 = 1.0f;
float gainKp    = 3.0f;     // heading gain: turn rate (rad/s) per rad of heading error
int   currentMa = 800;
int   selected  = IT_DIST;

// ---------------- Run state (written by the control task) ----------------
enum State { ST_IDLE, ST_RUN, ST_STOPPING, ST_DONE, ST_ABORT, ST_FAULT };
const char *STATE_TEXT[] = {"READY", "RUN", "STOP", "DONE", "ABORT", "FAULT"};
volatile State state = ST_IDLE;
State endState = ST_DONE;
volatile bool cmdStart = false, cmdAbort = false, cmdZero = false;
volatile float fwdMm = 0, latMm = 0, steerNow = 0, maxAbsOff = 0, targetMm = 0;
volatile float headRad = 0, yWorld = 0;   // heading and sideways offset, left = positive
float lastFwdOff = 0;
unsigned long chkMs = 0;
float chkFwd = 0;

const unsigned long START_DELAY_MS = 3000;  // 3 seconds

bool startPending = false;
unsigned long startRequestedAt = 0;

FastAccelStepperEngine engine;
FastAccelStepper *stepL = nullptr;
FastAccelStepper *stepR = nullptr;

// ---------------- Quadrature decoding (interrupts) ----------------
struct Quad {
  int pinA, pinB;
  volatile int32_t count;
  volatile uint32_t errors;
  volatile uint8_t state;
};
Quad encLat = {PIN_LAT_A, PIN_LAT_B, 0, 0, 0};
Quad encFwd = {PIN_FWD_A, PIN_FWD_B, 0, 0, 0};
int32_t zeroFwd = 0, zeroLat = 0;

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

float mmPerCount(float diam) { return PI * diam / COUNTS_PER_WHEEL_REV; }
int32_t countFwd() { return (INVERT_FWD ? -1 : 1) * (int32_t)(encFwd.count - zeroFwd); }
int32_t countLat() { return (INVERT_LAT ? -1 : 1) * (int32_t)(encLat.count - zeroLat); }
float stepsPerMm() { return (float)FULL_STEPS_PER_REV * MICROSTEPS / (PI * WHEEL_DIAM_MM); }

// ---------------- TMC2209 UART ----------------
TMC2209Stepper tmc0(&Serial1, R_SENSE, 0), tmc1(&Serial1, R_SENSE, 1);
TMC2209Stepper tmc2(&Serial1, R_SENSE, 2), tmc3(&Serial1, R_SENSE, 3);
TMC2209Stepper *tmcByAddr[4] = {&tmc0, &tmc1, &tmc2, &tmc3};
TMC2209Stepper *tmcL = nullptr;
TMC2209Stepper *tmcR = nullptr;
int rightAddr = -1;
uint32_t faultBits = 0;

void probeDrivers() {
  Serial1.begin(115200, SERIAL_8N1, PIN_TMC_RX, PIN_TMC_TX);
  delay(50);
  for (int a = 0; a < 4; a++) {
    uint8_t r = tmcByAddr[a]->test_connection();   // 0 = ok
    Serial.printf("TMC address %d: %s\n", a, r == 0 ? "answers" : "no reply");
    if (r != 0) continue;
    if (a == 0) tmcL = tmcByAddr[a];
    else if (!tmcR) { tmcR = tmcByAddr[a]; rightAddr = a; }
  }
}

void applyAllSettings(TMC2209Stepper *d) {
  if (!d) return;
  d->pdn_disable(true);
  d->I_scale_analog(false);    // current from software, not the Vref pot
  d->mstep_reg_select(true);   // microsteps from software, not MS1/MS2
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
  Serial1.begin(115200, SERIAL_8N1, PIN_TMC_RX, PIN_TMC_TX);   // begin() may reopen Serial1
  applyAllSettings(d);
}

bool lostSettings(TMC2209Stepper *d) {
  return (d->GSTAT() & 0x01) || !d->mstep_reg_select();
}

// A driver that browns out forgets its settings. Detect that and send them again.
bool recoverIfReset(TMC2209Stepper *d, const char *name) {
  if (!d) return false;
  bool lost = lostSettings(d);
  if (lost) { delay(5); lost = lostSettings(d); }
  if (!lost) return false;
  Serial.printf("%s driver lost its settings. Reapplying.\n", name);
  d->GSTAT(0x07);
  applyAllSettings(d);
  return true;
}

uint32_t tmcFaultBits(TMC2209Stepper *d) {
  if (!d) return 0;
  uint32_t s = d->DRV_STATUS();
  return (s == 0xFFFFFFFF) ? 0 : (s & 0x3F);
}

// ---------------- Motion (only the control task touches the steppers) ----------------
uint32_t hzFor(float mmps) {
  float h = mmps * stepsPerMm();
  return h < 1.0f ? 1 : (uint32_t)(h + 0.5f);
}

void driveSpeeds(float vL, float vR) {
  int32_t acc = (int32_t)(accelMps2 * 1000.0f * stepsPerMm());
  if (acc < 1) acc = 1;
  stepL->setSpeedInHz(hzFor(vL));
  stepR->setSpeedInHz(hzFor(vR));
  stepL->setAcceleration(acc);
  stepR->setAcceleration(acc);
}

void startMove() {
  cmdStart = false;
  zeroFwd = encFwd.count;
  zeroLat = encLat.count;
  stepL->setCurrentPosition(0);
  stepR->setCurrentPosition(0);
  targetMm = (float)distMm;
  maxAbsOff = 0;
  yWorld = 0;
  lastFwdOff = 0;
  chkMs = 0;
  digitalWrite(PIN_EN, LOW);
  vTaskDelay(pdMS_TO_TICKS(5));
  driveSpeeds(speedMps * 1000.0f, speedMps * 1000.0f);
  stepL->runForward();
  stepR->runForward();
  state = ST_RUN;
}

void beginStop(State end) {
  stepL->stopMove();           // decelerates with the acceleration setting
  stepR->stopMove();
  endState = end;
  state = ST_STOPPING;
}

void runStep() {
  if (cmdAbort) { cmdAbort = false; beginStop(ST_ABORT); return; }

  float a = accelMps2 * 1000.0f;                       // mm/s^2
  float remaining = targetMm - fwdMm;

  // Safety 1: the wheels turned far more than the target (forward pod not counting up)
  float stepDist = 0.5f * (stepL->getCurrentPosition() + stepR->getCurrentPosition()) / stepsPerMm();
  if (stepDist > targetMm + 100.0f) { beginStop(ST_FAULT); return; }

  // Safety 2: forward pod barely moved in 500 ms while driving
  if (millis() - chkMs > 500) {
    if (chkMs != 0 && fabsf(fwdMm - chkFwd) < 2.0f) { beginStop(ST_FAULT); return; }
    chkMs = millis();
    chkFwd = fwdMm;
  }

  // Arrived: start the final deceleration from creep speed
  if (remaining <= V_CREEP * V_CREEP / (2.0f * a)) { beginStop(ST_DONE); return; }

  float vPlan = sqrtf(2.0f * 0.8f * a * remaining);   // plan with 80% of the accel
  float vBase = fminf(speedMps * 1000.0f, fmaxf(vPlan, V_CREEP));

  // Heading hold: turn rate command (rad/s), then wheel speed difference (mm/s)
  float ref = constrain(-lineGain * yWorld, -MAX_REF_RAD, MAX_REF_RAD);   // steer back toward the line
  float wCmd = -gainKp * (headRad - ref);
  float uMax = MAX_STEER_FRAC * vBase;
  float u = constrain(wCmd * TRACK_MM, -uMax, uMax);   // vRight - vLeft, positive turns left
  steerNow = u;

  driveSpeeds(vBase - 0.5f * u, vBase + 0.5f * u);
  if (stepL->isRunning()) stepL->applySpeedAcceleration();
  if (stepR->isRunning()) stepR->applySpeedAcceleration();
}

void controlTask(void *) {
  TickType_t last = xTaskGetTickCount();
  for (;;) {
    vTaskDelayUntil(&last, pdMS_TO_TICKS(10));

    if (cmdZero) { zeroFwd = encFwd.count; zeroLat = encLat.count; yWorld = 0; lastFwdOff = 0; cmdZero = false; }
    fwdMm = countFwd() * mmPerCount(DIAM_FWD_MM);
    latMm = countLat() * mmPerCount(DIAM_LAT_MM);          // arc length the front pod moved sideways
    headRad = latMm / POD_ARM_MM;                          // heading change since zero
    yWorld += (fwdMm - lastFwdOff) * sinf(headRad);        // dead reckoned sideways offset
    lastFwdOff = fwdMm;
    if (state == ST_RUN && fabsf(yWorld) > maxAbsOff) maxAbsOff = fabsf(yWorld);

    switch (state) {
      case ST_RUN:
        runStep();
        break;
      case ST_STOPPING:
        cmdStart = false;
        if (!stepL->isRunning() && !stepR->isRunning()) {
          digitalWrite(PIN_EN, HIGH);
          steerNow = 0;
          state = endState;
        }
        break;
      default:                       // idle, done, abort, fault
        cmdAbort = false;
        if (cmdStart) startMove();
        break;
    }
  }
}

// ---------------- UI ----------------
const char *noticeText = nullptr;
unsigned long noticeUntil = 0;
void setNotice(const char *t) { noticeText = t; noticeUntil = millis() + 1500; }

void handleKnob(int d) {
  switch (selected) {
    case IT_DIST: {
      int step = distMm < 1000 ? 10 : (distMm < 5000 ? 50 : 100);
      distMm = constrain(distMm + d * step, 100, 15000);
      break;
    }
    case IT_SPEED:
      speedMps = constrain(speedMps + d * 0.05f, 0.05f, 2.0f);
      speedMps = roundf(speedMps * 100.0f) / 100.0f;
      break;
    case IT_ACCEL:
      accelMps2 = constrain(accelMps2 + d * 0.1f, 0.1f, 5.0f);
      accelMps2 = roundf(accelMps2 * 10.0f) / 10.0f;
      break;
    case IT_GAIN:
      gainKp = constrain(gainKp + d * 0.5f, 0.0f, 10.0f);
      break;
    case IT_LINE_GAIN:
      lineGain = constrain(lineGain + d * 0.00005f, 0.0f, 0.005f);
      lineGain = roundf(lineGain * 100000.0f) / 100000.0f;
      break;
    case IT_CURRENT:
      currentMa = constrain(currentMa + d * 50, 200, 1200);
      if (tmcL) tmcL->rms_current(currentMa);
      if (tmcR) tmcR->rms_current(currentMa);
      break;
    case IT_ZERO:
      cmdZero = true;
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
  if (state == ST_RUN) {
    cmdAbort = true;
  }
  else if (state != ST_STOPPING && !startPending) {
    startPending = true;
    startRequestedAt = millis();
    setNotice("Starting in 3 sec...");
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
    selected = (selected + 1) % IT_COUNT;
  }
}

void serviceFaults() {
  static unsigned long lastCheck = 0;
  if (millis() - lastCheck < 500) return;
  lastCheck = millis();
  bool lostL = recoverIfReset(tmcL, "Left");
  bool lostR = recoverIfReset(tmcR, "Right");
  if (lostL || lostR) {
    if (state == ST_RUN) cmdAbort = true;   // microstepping changed under us
    setNotice("Driver reset!");
  }
  faultBits = tmcFaultBits(tmcL) | tmcFaultBits(tmcR);
}

char mark(int item) { return selected == item ? '>' : ' '; }
int rowY(int row) { return row * ROW_PITCH; }

void drawRight(int y, const char *s) {
  u8g2.drawStr(u8g2.getDisplayWidth() - MARGIN_X - u8g2.getStrWidth(s), y, s);
}

void drawUi() {
  char buf[32];
  u8g2.clearBuffer();
  u8g2.setFont(u8g2_font_5x8_tf);
  u8g2.setFontPosTop();

  snprintf(buf, sizeof(buf), "%cDist %d mm", mark(IT_DIST), distMm);
  u8g2.drawStr(MARGIN_X, rowY(0), buf);
  drawRight(rowY(0), faultBits ? "DRV!" : STATE_TEXT[(int)state]);

  snprintf(buf, sizeof(buf), "%cSpeed %.2f m/s", mark(IT_SPEED), speedMps);
  u8g2.drawStr(MARGIN_X, rowY(1), buf);

  snprintf(buf, sizeof(buf), "%cAccel %.1f m/s2", mark(IT_ACCEL), accelMps2);
  u8g2.drawStr(MARGIN_X, rowY(2), buf);

  snprintf(buf, sizeof(buf), "%cGain %.1f /s", mark(IT_GAIN), gainKp);
  u8g2.drawStr(MARGIN_X, rowY(3), buf);
  snprintf(buf, sizeof(buf), "u%+.0f", steerNow);
  drawRight(rowY(3), buf);

  snprintf(buf, sizeof(buf), "%cLine %.5f", mark(IT_LINE_GAIN), lineGain);
  u8g2.drawStr(MARGIN_X, rowY(4), buf);

  snprintf(buf, sizeof(buf), "%cCurr %d mA", mark(IT_CURRENT), currentMa);
  u8g2.drawStr(MARGIN_X, rowY(5), buf);
  drawRight(rowY(5), tmcL && tmcR ? "DRV OK" : "DRV ERR");

  snprintf(buf, sizeof(buf), "%cZero (turn)", mark(IT_ZERO));
  u8g2.drawStr(MARGIN_X, rowY(6), buf);

  if (noticeText && millis() < noticeUntil) {
    drawRight(rowY(6), noticeText);
  } else if (state == ST_DONE) {
    snprintf(buf, sizeof(buf), "E%+.1f", fwdMm - targetMm);
    drawRight(rowY(6), buf);
  }

  u8g2.sendBuffer();
}

void drawStartup() {
  char buf[32];
  u8g2.clearBuffer();
  u8g2.setFont(u8g2_font_5x8_tf);
  u8g2.setFontPosTop();
  u8g2.drawFrame(0, 0, u8g2.getDisplayWidth(), u8g2.getDisplayHeight());
  snprintf(buf, sizeof(buf), "Left  UART: %s", tmcL ? "ok" : "NO REPLY");
  u8g2.drawStr(5, 10, buf);
  if (tmcR) snprintf(buf, sizeof(buf), "Right UART: ok (a%d)", rightAddr);
  else      snprintf(buf, sizeof(buf), "Right UART: NO REPLY");
  u8g2.drawStr(5, 22, buf);
  u8g2.drawStr(5, 40, "Straight test ready");
  u8g2.sendBuffer();
}

// ---------------- Setup / loop ----------------
void setup() {
  pinMode(PIN_EN, OUTPUT);
  digitalWrite(PIN_EN, HIGH);          // drivers off
  Serial.begin(115200);

  Wire.begin(PIN_SDA, PIN_SCL);
  Wire.setClock(400000);
  u8g2.begin();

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
  drawStartup();
  delay(2000);

  xTaskCreatePinnedToCore(controlTask, "control", 6144, nullptr, 2, nullptr, 0);
}

void loop() {
  pollKnob();
  pollButton();
  
  if (startPending) {
    if (millis() - startRequestedAt >= START_DELAY_MS) {
      startPending = false;
      cmdStart = true;
    }
  }
  
  serviceFaults();

  static State prev = ST_IDLE;
  if (state != prev) {
    prev = state;
    if (state == ST_DONE || state == ST_ABORT || state == ST_FAULT) {
      Serial.printf("%s: forward %.1f mm (target %.0f, error %+.1f), heading %+.2f deg, offset %+.1f mm, max |offset| %.1f mm\n",
                    STATE_TEXT[(int)state], fwdMm, targetMm, fwdMm - targetMm, headRad * 57.2958f, yWorld, maxAbsOff);
    }
  }

  static unsigned long lastDraw = 0;
  if (millis() - lastDraw >= 100) {
    lastDraw = millis();
    drawUi();
  }
}
