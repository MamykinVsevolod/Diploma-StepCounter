#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <LSM6DS3.h>

#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 64
#define OLED_RESET -1
Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, OLED_RESET);

LSM6DS3 imu(I2C_MODE, 0x6A);

// ===== ORIENTATION-INDEPENDENT STEP DETECTION =====

int stepCount = 0;
unsigned long lastStepTime = 0;

const unsigned long MIN_STEP_INTERVAL = 350;
const unsigned long MAX_STEP_INTERVAL = 1400;

#define BUFFER_SIZE 25
float magnitudeBuffer[BUFFER_SIZE];
int bufferIndex = 0;

enum DetectionState {
  STATE_IDLE,
  STATE_RISING,
  STATE_FALLING
};
DetectionState state = STATE_IDLE;

float lastMagnitude = 1.0;
float currentPeak = 0;
float currentValley = 10.0;

const float MIN_PEAK_TO_VALLEY = 0.15;
const float MAX_PEAK_TO_VALLEY = 2.0;

unsigned long stepIntervals[4] = {0, 0, 0, 0};
int intervalIndex = 0;

void ledOn()  { digitalWrite(LED_BUILTIN, LOW); }
void ledOff() { digitalWrite(LED_BUILTIN, HIGH); }

void setup() {
  // Включаем встроенный DC/DC регулятор для экономии энергии
  NRF_POWER->DCDCEN = 1;
  
  pinMode(LED_BUILTIN, OUTPUT);
  ledOff();

  Wire.begin();
  delay(100);
  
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

  for (int i = 0; i < BUFFER_SIZE; i++) {
    float ax = imu.readFloatAccelX();
    float ay = imu.readFloatAccelY();
    float az = imu.readFloatAccelZ();
    magnitudeBuffer[i] = sqrt(ax*ax + ay*ay + az*az);
    delay(40);
  }

  ledOn();
  delay(300);
  ledOff();
}

void loop() {
  float ax = imu.readFloatAccelX();
  float ay = imu.readFloatAccelY();
  float az = imu.readFloatAccelZ();
  
  float magnitude = sqrt(ax*ax + ay*ay + az*az);
  
  magnitudeBuffer[bufferIndex] = magnitude;
  bufferIndex = (bufferIndex + 1) % BUFFER_SIZE;
  
  float smoothedMag = 0;
  for(int i = 0; i < BUFFER_SIZE; i++) {
    smoothedMag += magnitudeBuffer[i];
  }
  smoothedMag /= BUFFER_SIZE;
  
  float variance = 0;
  for(int i = 0; i < BUFFER_SIZE; i++) {
    float diff = magnitudeBuffer[i] - smoothedMag;
    variance += diff * diff;
  }
  variance /= BUFFER_SIZE;
  float stdDev = sqrt(variance);
  
  unsigned long now = millis();
  
  switch(state) {
    case STATE_IDLE:
      if (magnitude > smoothedMag + 0.05) {
        state = STATE_RISING;
        currentPeak = magnitude;
        currentValley = smoothedMag;
      }
      break;
      
    case STATE_RISING:
      if (magnitude > currentPeak) {
        currentPeak = magnitude;
      }
      else if (magnitude < currentPeak - 0.03) {
        state = STATE_FALLING;
      }
      else if (magnitude < smoothedMag) {
        state = STATE_IDLE;
      }
      break;
      
    case STATE_FALLING:
      if (magnitude < currentValley) {
        currentValley = magnitude;
      }
      
      if (magnitude > currentValley + 0.02 || magnitude < smoothedMag - 0.1) {
        float amplitude = currentPeak - currentValley;
        
        bool validAmplitude = (amplitude >= MIN_PEAK_TO_VALLEY && amplitude <= MAX_PEAK_TO_VALLEY);
        bool validVariance = (stdDev > 0.05 && stdDev < 0.3);
        
        unsigned long timeSinceLastStep = now - lastStepTime;
        bool validTiming = (timeSinceLastStep >= MIN_STEP_INTERVAL && 
                           timeSinceLastStep <= MAX_STEP_INTERVAL);
        
        bool validRhythm = true;
        if (stepIntervals[0] > 0 && stepIntervals[1] > 0 && stepIntervals[2] > 0) {
          float avgInterval = (stepIntervals[0] + stepIntervals[1] + stepIntervals[2]) / 3.0;
          float deviation = abs(timeSinceLastStep - avgInterval) / avgInterval;
          validRhythm = (deviation < 0.7);
        }
        
        if (validAmplitude && validVariance && validTiming && validRhythm) {
          stepCount++;
          
          stepIntervals[intervalIndex] = timeSinceLastStep;
          intervalIndex = (intervalIndex + 1) % 4;
          
          lastStepTime = now;
          
          ledOn();
          delay(50);
          ledOff();
        }
        
        state = STATE_IDLE;
        currentPeak = 0;
        currentValley = 10.0;
      }
      break;
  }
  
  lastMagnitude = magnitude;

  updateDisplay();

  delay(40);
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

  display.display();
}
