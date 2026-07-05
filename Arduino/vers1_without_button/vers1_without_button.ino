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

// Step counting variables
int stepCount = 0;
unsigned long lastStepTime = 0;
const unsigned long stepDelay = 300; // minimum time between steps (ms)

// For step detection
float lastAccelMagnitude = 0;
const float stepThreshold = 0.3; // threshold for step detection
bool stepDetected = false;

void setup() {
  pinMode(LED_BUILTIN, OUTPUT);
  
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
  
  // Initialize accelerometer
  if (imu.begin() != 0) {
    display.clearDisplay();
    display.setTextSize(1);
    display.setCursor(0, 0);
    display.println(F("IMU Error!"));
    display.display();
    // Blink fast forever
    for(;;) {
      digitalWrite(LED_BUILTIN, HIGH);
      delay(200);
      digitalWrite(LED_BUILTIN, LOW);
      delay(200);
    }
  }
  
  digitalWrite(LED_BUILTIN, HIGH);
  delay(500);
  digitalWrite(LED_BUILTIN, LOW);
}

void loop() {
  // Read accelerometer data
  float accelX = imu.readFloatAccelX();
  float accelY = imu.readFloatAccelY();
  float accelZ = imu.readFloatAccelZ();
  
  // Calculate total acceleration magnitude
  float accelMagnitude = sqrt(accelX * accelX + accelY * accelY + accelZ * accelZ);
  
  // Step detection
  unsigned long currentTime = millis();
  
  if (abs(accelMagnitude - lastAccelMagnitude) > stepThreshold && 
      currentTime - lastStepTime > stepDelay) {
    
    if (!stepDetected) {
      stepCount++;
      lastStepTime = currentTime;
      stepDetected = true;
      
      // Blink LED on step
      digitalWrite(LED_BUILTIN, HIGH);
      delay(50);
      digitalWrite(LED_BUILTIN, LOW);
    }
  } else {
    stepDetected = false;
  }
  
  lastAccelMagnitude = accelMagnitude;
  
  // Update display
  updateDisplay();
  
  delay(50);
}

void updateDisplay() {
  display.clearDisplay();
  
  // Header
  display.setTextSize(1);
  display.setCursor(20, 5);
  display.println(F("STEP COUNTER"));
  
  // Step count (big number)
  display.setTextSize(4);
  display.setCursor(47, 20);
  display.println(stepCount);
  
  // Status line
  display.setTextSize(1);
  display.setCursor(40, 56);
  display.println(F("Active"));
  
  display.display();
}