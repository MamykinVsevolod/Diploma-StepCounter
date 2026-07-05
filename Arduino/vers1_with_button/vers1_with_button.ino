#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <LSM6DS3.h>

// Display settings
#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 64
#define OLED_RESET -1
Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, OLED_RESET);

// Accelerometer
LSM6DS3 imu(I2C_MODE, 0x6A);

// Button pin
#define BUTTON_PIN 1  // D1

// Step counting variables
int stepCount = 0;
unsigned long lastStepTime = 0;
const unsigned long stepDelay = 300;

// For step detection
float lastAccelMagnitude = 0;
const float stepThreshold = 0.3;
bool stepDetected = false;

// Display control
bool displayOn = true;
unsigned long displayOffTime = 0;
const unsigned long displayTimeout = 5000; // 5 seconds

// Button control
unsigned long buttonPressStartTime = 0;
bool wasButtonPressed = false;
const unsigned long longPressDuration = 2000; // 2 seconds for long press
const unsigned long debounceDelay = 50;
unsigned long lastDebounceTime = 0;

// Device state
bool deviceOn = true;

// LED control (XIAO: LED is ACTIVE LOW)
void ledOn()  { digitalWrite(LED_BUILTIN, LOW); }
void ledOff() { digitalWrite(LED_BUILTIN, HIGH); }

void setup() {
  // Включаем встроенный DC/DC регулятор для экономии энергии
  NRF_POWER->DCDCEN = 1;
  
  pinMode(LED_BUILTIN, OUTPUT);
  ledOff();  // LED off normally
  
  pinMode(BUTTON_PIN, INPUT_PULLUP);
  
  Wire.begin();
  delay(100);
  
  // Initialize display
  if(!display.begin(SSD1306_SWITCHCAPVCC, 0x3C)) {
    display.begin(SSD1306_SWITCHCAPVCC, 0x3D);
  }
  
  display.clearDisplay();
  display.setTextSize(2);
  display.setTextColor(SSD1306_WHITE);
  display.setCursor(10, 10);
  display.println(F("Step"));
  display.setCursor(10, 35);
  display.println(F("Counter"));
  display.display();
  delay(2000);
  
  // Initialize IMU
  if (imu.begin() != 0) {
    display.clearDisplay();
    display.setTextSize(1);
    display.setCursor(0, 0);
    display.println(F("IMU Error!"));
    display.display();
    for(;;) {
      ledOn();
      delay(200);
      ledOff();
      delay(200);
    }
  }

  for (int i = 0; i < 20; i++) {
  float ax = imu.readFloatAccelX();
  float ay = imu.readFloatAccelY();
  float az = imu.readFloatAccelZ();
  lastAccelMagnitude = sqrt(ax*ax + ay*ay + az*az);
  delay(20);
}
  
  // Blink once on startup
  ledOn();
  delay(300);
  ledOff();

  displayOffTime = millis() + displayTimeout;
}

void loop() {
  // Handle button logic
  handleButton();
  
  // If device is off — stop everything
  if (!deviceOn) {
    if (displayOn) {
      turnOffDisplay();
      displayOn = false;
    }
    delay(100);
    return;
  }

  // Read accelerometer
  float ax = imu.readFloatAccelX();
  float ay = imu.readFloatAccelY();
  float az = imu.readFloatAccelZ();
  
  float mag = sqrt(ax*ax + ay*ay + az*az);
  
  unsigned long now = millis();
  
  // Step detection
  if (abs(mag - lastAccelMagnitude) > stepThreshold &&
      now - lastStepTime > stepDelay) {

    if (!stepDetected) {
      stepCount++;
      lastStepTime = now;
      stepDetected = true;
      
      // LED blink for step
      ledOn();
      delay(50);
      ledOff();
    }
  } else {
    stepDetected = false;
  }

  lastAccelMagnitude = mag;

  // Auto hide display
  if (displayOn && millis() >= displayOffTime) {
    displayOn = false;
    turnOffDisplay();
  }

  // Draw display
  if (displayOn) {
    updateDisplay();
  }
  
  delay(50);
}

void handleButton() {
  bool pressed = (digitalRead(BUTTON_PIN) == LOW); // pressed = LOW
  
  unsigned long now = millis();

  // Debounce
  if (now - lastDebounceTime < debounceDelay)
    return;

  // Press started
  if (pressed && !wasButtonPressed) {
    buttonPressStartTime = now;
    wasButtonPressed = true;
    lastDebounceTime = now;
  }

  // Released
  if (!pressed && wasButtonPressed) {
    unsigned long duration = now - buttonPressStartTime;
    wasButtonPressed = false;
    lastDebounceTime = now;

    // Long press
    if (duration >= longPressDuration) {
      handleLongPress();
    }
    else if (duration > debounceDelay) {
      handleShortPress();
    }
  }
}

void handleShortPress() {
  if (!deviceOn) return;

  displayOn = true;
  displayOffTime = millis() + displayTimeout;

  // Confirm blink
  ledOn();
  delay(100);
  ledOff();
}

void handleLongPress() {
  if (deviceOn) {
    // Turn off device
    deviceOn = false;
    displayOn = false;
    turnOffDisplay();

    // Triple blink
    for (int i = 0; i < 3; i++) {
      ledOn();
      delay(200);
      ledOff();
      delay(200);
    }

  } else {
    // Turn on device
    deviceOn = true;
    displayOn = true;
    displayOffTime = millis() + displayTimeout;

    // One blink
    ledOn();
    delay(300);
    ledOff();
  }
}

void updateDisplay() {
  display.clearDisplay();

  display.setTextSize(1);
  display.setCursor(20, 5);
  display.println(F("STEP COUNTER"));

  display.setTextSize(4);

  int xPos = 47;
  if (stepCount >= 10000) xPos = 1;
  else if (stepCount >= 1000) xPos = 8;
  else if (stepCount >= 100) xPos = 23;
  else if (stepCount >= 10) xPos = 38;

  display.setCursor(xPos, 20);
  display.println(stepCount);

  display.setTextSize(1);
  display.setCursor(40, 56);
  display.println(F("Active"));

  display.display();
}

void turnOffDisplay() {
  display.clearDisplay();
  display.display();
}