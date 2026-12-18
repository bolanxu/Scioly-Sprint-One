#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>

// --- PIN DEFINITIONS ---
#define OLED_SDA      8
#define OLED_SCL      9
#define KNOB_A        1
#define KNOB_B        2
#define KNOB_BUTTON   14

// --- OLED CONFIGURATION ---
#define SCREEN_WIDTH  128
#define SCREEN_HEIGHT 64
#define OLED_RESET    -1  
#define SCREEN_ADDRESS 0x3C 

Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, OLED_RESET);

// --- STATE MACHINE ROTARY ENCODER VARIABLES ---
volatile int encoderCounter = 0;
volatile bool updateDisplay = true;

// Gray code state table lookup to filter invalid states/bounces
// A valid turn requires transitioning through proper quadrature phases.
// -1 = Backward, 1 = Forward, 0 = Invalid state transition (bouncing)
const int8_t KNOB_STATES[] = {0, -1, 1, 0, 1, 0, 0, -1, -1, 0, 0, 1, 0, 1, -1, 0};
volatile uint8_t old_AB = 0;

// This ISR handles BOTH pins changing. It reads the 2-bit state history to determine direction.
void IRAM_ATTR readEncoder() {
  old_AB <<= 2;  // Shift previous state left
  
  // Grab current state of both pins (Bit 1 = Knob A, Bit 0 = Knob B)
  old_AB |= ( (digitalRead(KNOB_A) << 1) | digitalRead(KNOB_B) );
  
  // Mask to look at only the last 4 bits (previous 2 bits + current 2 bits)
  int8_t movement = KNOB_STATES[(old_AB & 0x0F)];
  
  if (movement != 0) {
    // Standard encoders typically register 4 state changes per mechanical "click" (detent).
    // If your counter is moving 4 steps per click, you can change this to: encoderCounter += movement;
    // For many encoders, dividing or grouping ensures 1 step per physical click.
    static int8_t subStep = 0;
    subStep += movement;
    if (subStep >= 4) {
      encoderCounter++;
      subStep = 0;
      updateDisplay = true;
    } else if (subStep <= -4) {
      encoderCounter--;
      subStep = 0;
      updateDisplay = true;
    }
  }
}

// --- BUTTON DEBOUNCE VARIABLES ---
bool currentButtonState = HIGH;
bool lastSteadyButtonState = HIGH;
unsigned long lastDebounceTime = 0;
const unsigned long BUTTON_DEBOUNCE_MS = 50; 

void setup() {
  Serial.begin(115200);

  // Initialize custom I2C Pins for ESP32-S3
  Wire.begin(OLED_SDA, OLED_SCL);

  // Initialize OLED Screen
  if(!display.begin(SSD1306_SWITCHCAPVCC, SCREEN_ADDRESS)) {
    Serial.println(F("SSD1306 allocation failed"));
    for(;;); 
  }
  
  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);
  display.setTextSize(1);
  display.setCursor(0, 0);
  display.println("ESP32-S3 State Machine...");
  display.display();
  delay(1000);

  // Configure Encoder Pins with Internal Pull-Ups
  pinMode(KNOB_A, INPUT_PULLUP);
  pinMode(KNOB_B, INPUT_PULLUP);
  pinMode(KNOB_BUTTON, INPUT_PULLUP);

  // Read initial pin state before assigning interrupts
  old_AB = (digitalRead(KNOB_A) << 1) | digitalRead(KNOB_B);

  // CRITICAL: Attach interrupts to BOTH pins on any CHANGE
  attachInterrupt(digitalPinToInterrupt(KNOB_A), readEncoder, CHANGE);
  attachInterrupt(digitalPinToInterrupt(KNOB_B), readEncoder, CHANGE);
}

void loop() {
  // --- NON-BLOCKING BUTTON DEBOUNCE ---
  int rawButtonReading = digitalRead(KNOB_BUTTON);

  if (rawButtonReading != currentButtonState) {
    lastDebounceTime = millis();
    currentButtonState = rawButtonReading;
  }

  if ((millis() - lastDebounceTime) > BUTTON_DEBOUNCE_MS) {
    if (rawButtonReading != lastSteadyButtonState) {
      lastSteadyButtonState = rawButtonReading;
      updateDisplay = true; 
    }
  }

  // --- OLED REFRESH CYCLE ---
  if (updateDisplay) {
    updateDisplay = false; 

    display.clearDisplay();
    
    // Draw Header
    display.setTextSize(1);
    display.setCursor(0, 0);
    display.println("--- ESP32-S3 STATE ENG ---");
    
    // Display Encoder Count
    display.setCursor(0, 20);
    display.print("Knob Counter: ");
    display.setTextSize(2); 
    display.setCursor(20, 32);
    display.println(encoderCounter);
    
    // Display Button Status
    display.setTextSize(1);
    display.setCursor(0, 55);
    display.print("Button Status: ");
    if (lastSteadyButtonState == LOW) {
      display.println("PRESSED");
    } else {
      display.println("RELEASED");
    }
    
    display.display(); 
  }
}
