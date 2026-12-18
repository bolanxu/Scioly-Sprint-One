/*
  Wheel encoder test: two US Digital E4T encoders on 35 mm omni wheels.
  ESP32-S3, OLED, and the rotary knob. No motors are used.

  Library (Library Manager): U8g2 (by olikraus)

  Wiring (signals AFTER the 5 V to 3.3 V level shifter):
    Left  encoder: A -> GPIO10, B -> GPIO11
    Right encoder: A -> GPIO12, B -> GPIO13
    Encoder +5V from the 5 V regulator, GND to the common ground.

  Decoding is done in interrupts with full quadrature (4 counts per cycle).
  Any impossible A/B jump (a missed edge, usually noise) is counted as an error.

  Knob:
    Click: zero both counters and error counts
    Hold (0.6 s): switch page (live <-> calibrate)
    Turn (calibrate page): set the true distance you pushed the wheels

  Pages:
    1/2 live:      counts, wheel revolutions, distance, speed, errors
    2/2 calibrate: push the wheels a known distance, set it with the knob, and read
                   the suggested effective wheel diameter for each wheel

  Serial Monitor / Serial Plotter (115200) prints "L:<count>,R:<count>" every 100 ms.
*/

#include <Arduino.h>
#include <Wire.h>
#include <math.h>
#include "driver/gpio.h"
#include <U8g2lib.h>

// Display controller. Most 0.96" modules are SSD1306, many 1.3" modules are SH1106.
#define OLED_IS_SH1106 0

// ---------------- Pins ----------------
const int PIN_L_A     = 10;
const int PIN_L_B     = 11;
const int PIN_R_A     = 12;
const int PIN_R_B     = 13;
const int PIN_SDA     = 8;
const int PIN_SCL     = 9;
const int PIN_KNOB_A  = 1;
const int PIN_KNOB_B  = 2;
const int PIN_KNOB_SW = 14;

// ---------------- Encoder and wheel ----------------
const float WHEEL_DIAM_L_MM = 35.0f;   // nominal. Replace with the calibrated value later.
const float WHEEL_DIAM_R_MM = 35.0f;
const int   ENC_CPR         = 100;     // E4T cycles per revolution (check your part number)
const float GEAR_RATIO      = 1.0f;    // encoder turns per wheel turn (1.0 = same shaft)
const bool  INVERT_L        = false;   // flip if rolling forward counts down
const bool  INVERT_R        = false;

// Quadrature gives 4 counts per cycle.
const float COUNTS_PER_WHEEL_REV = ENC_CPR * 4.0f * GEAR_RATIO;

float mmPerCount(float diamMm) { return PI * diamMm / COUNTS_PER_WHEEL_REV; }

// ---------------- Knob settings ----------------
const int COUNTS_PER_DETENT = 4;   // try 2 or 1 if one click needs several detents
const int KNOB_SIGN = 1;           // set to -1 if the knob feels backwards
const unsigned long LONG_PRESS_MS = 600;

// ---------------- Display layout ----------------
const int MARGIN_X = 2;
const int ROW_PITCH = 9;

#if OLED_IS_SH1106
U8G2_SH1106_128X64_NONAME_F_HW_I2C u8g2(U8G2_R0, U8X8_PIN_NONE);
#else
U8G2_SSD1306_128X64_NONAME_F_HW_I2C u8g2(U8G2_R0, U8X8_PIN_NONE);
#endif

// ---------------- Quadrature decoding (interrupt driven) ----------------
struct Quad {
  int pinA;
  int pinB;
  volatile int32_t count;
  volatile uint32_t errors;
  volatile uint8_t state;   // last A/B levels, A in bit 1 and B in bit 0
};

Quad encL = {PIN_L_A, PIN_L_B, 0, 0, 0};
Quad encR = {PIN_R_A, PIN_R_B, 0, 0, 0};

// Index = (previous state << 2) | new state. +1 or -1 = one count, 2 = impossible jump.
static DRAM_ATTR const int8_t QUAD_TABLE[16] = {
   0,  1, -1,  2,
  -1,  0,  2,  1,
   1,  2,  0, -1,
   2, -1,  1,  0
};

void IRAM_ATTR quadISR(void *arg) {
  Quad *q = (Quad *)arg;
  uint8_t a = gpio_get_level((gpio_num_t)q->pinA);
  uint8_t b = gpio_get_level((gpio_num_t)q->pinB);
  uint8_t cur = (a << 1) | b;
  int8_t d = QUAD_TABLE[(q->state << 2) | cur];
  q->state = cur;
  if (d == 2) q->errors++;
  else q->count += d;
}

// ---------------- Knob decoding (interrupt driven) ----------------
volatile int32_t knobCount = 0;
volatile uint8_t knobState = 0;
static DRAM_ATTR const int8_t KNOB_TABLE[16] = {0, -1, 1, 0, 1, 0, 0, -1, -1, 0, 0, 1, 0, 1, -1, 0};

void IRAM_ATTR knobISR() {
  int a = gpio_get_level((gpio_num_t)PIN_KNOB_A);
  int b = gpio_get_level((gpio_num_t)PIN_KNOB_B);
  knobState = ((knobState << 2) | (a << 1) | b) & 0x0F;
  knobCount += KNOB_TABLE[knobState];
}

// ---------------- State ----------------
int32_t zeroL = 0, zeroR = 0;
int page = 0;                 // 0 = live, 1 = calibrate
int trueDistMm = 1000;        // calibrate page: the distance you actually pushed

float speedL = 0, speedR = 0; // mm/s, smoothed
int32_t speedLastL = 0, speedLastR = 0;
unsigned long speedLastMs = 0;

int32_t countL() { return (INVERT_L ? -1 : 1) * (int32_t)(encL.count - zeroL); }
int32_t countR() { return (INVERT_R ? -1 : 1) * (int32_t)(encR.count - zeroR); }

void zeroAll() {
  zeroL = encL.count;
  zeroR = encR.count;
  encL.errors = 0;
  encR.errors = 0;
  speedLastL = 0;
  speedLastR = 0;
  speedL = 0;
  speedR = 0;
}

void updateSpeed() {
  unsigned long now = millis();
  if (now - speedLastMs < 100) return;
  float dt = (now - speedLastMs) / 1000.0f;
  speedLastMs = now;

  int32_t l = countL();
  int32_t r = countR();
  float vl = (l - speedLastL) * mmPerCount(WHEEL_DIAM_L_MM) / dt;
  float vr = (r - speedLastR) * mmPerCount(WHEEL_DIAM_R_MM) / dt;
  speedLastL = l;
  speedLastR = r;
  speedL += 0.4f * (vl - speedL);   // light smoothing, the counts are coarse
  speedR += 0.4f * (vr - speedR);
}

// ---------------- Input handling ----------------
void handleKnob(int d) {
  if (page == 1) {
    trueDistMm = constrain(trueDistMm + d * 10, 100, 5000);
  }
}

void pollKnob() {
  static int32_t lastCount = 0;
  int32_t c = knobCount;
  int32_t detents = (c - lastCount) / COUNTS_PER_DETENT;
  if (detents != 0) {
    lastCount += detents * COUNTS_PER_DETENT;
    handleKnob((int)detents * KNOB_SIGN);
  }
}

void pollButton() {
  static bool stable = false;      // true = pressed (debounced)
  static bool lastRaw = false;
  static bool longFired = false;
  static unsigned long rawChangedAt = 0, pressedAt = 0;

  bool raw = (digitalRead(PIN_KNOB_SW) == LOW);
  unsigned long now = millis();

  if (raw != lastRaw) {
    lastRaw = raw;
    rawChangedAt = now;
  }
  if ((now - rawChangedAt) > 30 && raw != stable) {
    stable = raw;
    if (stable) {
      pressedAt = now;
      longFired = false;
    } else if (!longFired) {
      zeroAll();                   // short click
    }
  }
  if (stable && !longFired && (now - pressedAt) > LONG_PRESS_MS) {
    longFired = true;
    page = (page + 1) % 2;         // long press
  }
}

// ---------------- Display ----------------
int rowY(int row) { return row * ROW_PITCH; }

void drawRight(int y, const char *s) {
  int w = u8g2.getStrWidth(s);
  u8g2.drawStr(u8g2.getDisplayWidth() - MARGIN_X - w, y, s);
}

void drawHeaderRow(int row) {
  char buf[32];
  snprintf(buf, sizeof(buf), "    %8s %8s", "Left", "Right");
  u8g2.drawStr(MARGIN_X, rowY(row), buf);
}

void drawUi() {
  char buf[32];
  int32_t l = countL();
  int32_t r = countR();
  float mmcL = mmPerCount(WHEEL_DIAM_L_MM);
  float mmcR = mmPerCount(WHEEL_DIAM_R_MM);

  u8g2.clearBuffer();
  u8g2.setFont(u8g2_font_5x8_tf);
  u8g2.setFontPosTop();

  if (page == 0) {
    u8g2.drawStr(MARGIN_X, rowY(0), "Encoders: live");
    drawRight(rowY(0), "1/2");
    drawHeaderRow(1);

    snprintf(buf, sizeof(buf), "cnt %8ld %8ld", (long)l, (long)r);
    u8g2.drawStr(MARGIN_X, rowY(2), buf);

    snprintf(buf, sizeof(buf), "rev %8.3f %8.3f", l / COUNTS_PER_WHEEL_REV, r / COUNTS_PER_WHEEL_REV);
    u8g2.drawStr(MARGIN_X, rowY(3), buf);

    snprintf(buf, sizeof(buf), " mm %8.1f %8.1f", l * mmcL, r * mmcR);
    u8g2.drawStr(MARGIN_X, rowY(4), buf);

    snprintf(buf, sizeof(buf), "mm/s%8.0f %8.0f", speedL, speedR);
    u8g2.drawStr(MARGIN_X, rowY(5), buf);

    snprintf(buf, sizeof(buf), "err %8lu %8lu", (unsigned long)encL.errors, (unsigned long)encR.errors);
    u8g2.drawStr(MARGIN_X, rowY(6), buf);
  } else {
    u8g2.drawStr(MARGIN_X, rowY(0), "Encoders: cal");
    drawRight(rowY(0), "2/2");

    snprintf(buf, sizeof(buf), ">True dist %d mm", trueDistMm);
    u8g2.drawStr(MARGIN_X, rowY(1), buf);

    drawHeaderRow(2);

    float measL = fabsf((float)l) * mmcL;
    float measR = fabsf((float)r) * mmcR;
    snprintf(buf, sizeof(buf), "meas%8.1f %8.1f", measL, measR);
    u8g2.drawStr(MARGIN_X, rowY(3), buf);

    // If the reading is too low, the real wheel is bigger than the number we used.
    char sL[16], sR[16];
    if (measL > 5.0f) snprintf(sL, sizeof(sL), "%.2f", WHEEL_DIAM_L_MM * trueDistMm / measL);
    else              snprintf(sL, sizeof(sL), "--");
    if (measR > 5.0f) snprintf(sR, sizeof(sR), "%.2f", WHEEL_DIAM_R_MM * trueDistMm / measR);
    else              snprintf(sR, sizeof(sR), "--");
    snprintf(buf, sizeof(buf), " dia%8s %8s", sL, sR);
    u8g2.drawStr(MARGIN_X, rowY(4), buf);

    snprintf(buf, sizeof(buf), "cnt %8ld %8ld", (long)l, (long)r);
    u8g2.drawStr(MARGIN_X, rowY(5), buf);

    u8g2.drawStr(MARGIN_X, rowY(6), "click=zero hold=page");
  }

  u8g2.sendBuffer();
}

// ---------------- Setup / loop ----------------
void setup() {
  Serial.begin(115200);

  Wire.begin(PIN_SDA, PIN_SCL);
  Wire.setClock(400000);
  u8g2.begin();

  // The level shifter drives these pins, so no internal pull resistors.
  pinMode(PIN_L_A, INPUT);
  pinMode(PIN_L_B, INPUT);
  pinMode(PIN_R_A, INPUT);
  pinMode(PIN_R_B, INPUT);
  encL.state = (digitalRead(PIN_L_A) << 1) | digitalRead(PIN_L_B);
  encR.state = (digitalRead(PIN_R_A) << 1) | digitalRead(PIN_R_B);
  attachInterruptArg(PIN_L_A, quadISR, &encL, CHANGE);
  attachInterruptArg(PIN_L_B, quadISR, &encL, CHANGE);
  attachInterruptArg(PIN_R_A, quadISR, &encR, CHANGE);
  attachInterruptArg(PIN_R_B, quadISR, &encR, CHANGE);

  pinMode(PIN_KNOB_A, INPUT_PULLUP);
  pinMode(PIN_KNOB_B, INPUT_PULLUP);
  pinMode(PIN_KNOB_SW, INPUT_PULLUP);
  knobState = ((digitalRead(PIN_KNOB_A) << 1) | digitalRead(PIN_KNOB_B)) & 0x0F;
  attachInterrupt(digitalPinToInterrupt(PIN_KNOB_A), knobISR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(PIN_KNOB_B), knobISR, CHANGE);

  speedLastMs = millis();

  Serial.printf("Counts per wheel rev: %.0f, mm per count: L %.4f R %.4f\n",
                COUNTS_PER_WHEEL_REV, mmPerCount(WHEEL_DIAM_L_MM), mmPerCount(WHEEL_DIAM_R_MM));
}

void loop() {
  pollKnob();
  pollButton();
  updateSpeed();

  static uint8_t lastPins = 0xFF;
  uint8_t p = digitalRead(PIN_L_A) | (digitalRead(PIN_L_B) << 1) |
            (digitalRead(PIN_R_A) << 2) | (digitalRead(PIN_R_B) << 3);
  if (p != lastPins) {
    lastPins = p;
    Serial.printf("LA=%d LB=%d RA=%d RB=%d\n", p & 1, (p >> 1) & 1, (p >> 2) & 1, (p >> 3) & 1);
  }

  static unsigned long lastDraw = 0;
  if (millis() - lastDraw >= 100) {
    lastDraw = millis();
    drawUi();
    //Serial.printf("L:%ld,R:%ld\n", (long)countL(), (long)countR());
  }
}
