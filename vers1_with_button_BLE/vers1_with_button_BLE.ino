#include <Adafruit_TinyUSB.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <LSM6DS3.h>
#include <bluefruit.h>

// ============================================================================
// ВЕРСИЯ С BLUETOOTH LE
// Описание: Акселерометр + гироскоп + индикатор батареи + Bluetooth LE
// Параметры: stepThreshold=0.20, stepDelay=320мс, gyroThreshold=0.5 рад/с
// BLE: передача данных о шагах, батарее, команда сброса
// ============================================================================

// Настройки дисплея
#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 64
#define OLED_RESET -1
Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, OLED_RESET);

// Акселерометр и гироскоп
LSM6DS3 imu(I2C_MODE, 0x6A);

// Пин кнопки
#define BUTTON_PIN 1  // D1

// BLE Service и Characteristics
BLEService stepService = BLEService("12345678-1234-1234-1234-123456789abc");
BLECharacteristic stepCountChar = BLECharacteristic("12345678-1234-1234-1234-123456789abd");
BLECharacteristic batteryChar = BLECharacteristic("12345678-1234-1234-1234-123456789abe");
BLECharacteristic resetChar = BLECharacteristic("12345678-1234-1234-1234-123456789abf");

// Переменные для подсчета шагов
int stepCount = 0;
unsigned long lastStepTime = 0;
const unsigned long stepDelay = 320;

// Для детекции шагов
float lastAccelMagnitude = 0;
const float stepThreshold = 0.20;
bool stepDetected = false;

// Гироскоп
const float gyroThreshold = 0.5;      // Минимальная активность для шага
const float gyroMaxThreshold = 70.0;  // Максимальная активность (фильтр тряски) - ПОСЛЕДНЕЕ ИЗМЕНЕНИЕ 2025-12-03
float gyroActivity = 0;

// Управление дисплеем
bool displayOn = true;
unsigned long displayOffTime = 0;
const unsigned long displayTimeout = 5000;

// Управление кнопкой
unsigned long buttonPressStartTime = 0;
bool wasButtonPressed = false;
const unsigned long longPressDuration = 2000;
const unsigned long debounceDelay = 50;
unsigned long lastDebounceTime = 0;

// Состояние устройства
bool deviceOn = true;

// BLE подключение
bool bleConnected = false;

// Управление светодиодом
void ledOn()  { digitalWrite(LED_BUILTIN, LOW); }
void ledOff() { digitalWrite(LED_BUILTIN, HIGH); }

void setup() {
  // Включаем встроенный DC/DC регулятор для экономии энергии
  NRF_POWER->DCDCEN = 1;
  
  Serial.begin(115200);
  delay(1000);
  Serial.println("=== Step Counter with BLE ===");
  
  pinMode(LED_BUILTIN, OUTPUT);
  ledOff();
  
  pinMode(BUTTON_PIN, INPUT_PULLUP);
  
  // Настройка измерения батареи
  pinMode(VBAT_ENABLE, OUTPUT);
  digitalWrite(VBAT_ENABLE, LOW);
  pinMode(PIN_VBAT, INPUT);
  
  Wire.begin();
  delay(100);
  
  // Инициализация дисплея
  if(!display.begin(SSD1306_SWITCHCAPVCC, 0x3C)) {
    display.begin(SSD1306_SWITCHCAPVCC, 0x3D);
  }
  
  display.clearDisplay();
  display.setTextSize(2);
  display.setTextColor(SSD1306_WHITE);
  display.setCursor(5, 15);
  display.println(F("Step"));
  display.setCursor(5, 35);
  display.println(F("Counter"));
  display.display();
  delay(2000);
  
  // Инициализация IMU
  Serial.println("Inicializaciya IMU...");
  if (imu.begin() != 0) {
    Serial.println("OSHIBKA: IMU ne inicializirovan!");
    display.clearDisplay();
    display.setTextSize(1);
    display.setCursor(0, 0);
    display.println(F("Oshibka IMU!"));
    display.display();
    for(;;) {
      ledOn();
      delay(200);
      ledOff();
      delay(200);
    }
  }
  Serial.println("IMU inicializirovan uspeshno");

  // Калибровка
  Serial.println("Kalibrovka...");
  for (int i = 0; i < 20; i++) {
    float ax = imu.readFloatAccelX();
    float ay = imu.readFloatAccelY();
    float az = imu.readFloatAccelZ();
    lastAccelMagnitude = sqrt(ax*ax + ay*ay + az*az);
    delay(20);
  }
  Serial.print("Bazovaya magnituda: ");
  Serial.println(lastAccelMagnitude);
  
  // Инициализация BLE
  setupBLE();
  
  Serial.println("Gotov k rabote!");
  
  ledOn();
  delay(300);
  ledOff();

  displayOffTime = millis() + displayTimeout;
}

void setupBLE() {
  Serial.println("Inicializaciya BLE...");
  
  // Инициализация Bluefruit
  Bluefruit.begin();
  Bluefruit.setTxPower(4);  // Мощность передачи
  Bluefruit.setName("StepCounter");
  
  // Настройка callbacks для подключения
  Bluefruit.Periph.setConnectCallback(connect_callback);
  Bluefruit.Periph.setDisconnectCallback(disconnect_callback);
  
  // Настройка сервиса
  stepService.begin();
  
  // Характеристика счетчика шагов (Read + Notify)
  stepCountChar.setProperties(CHR_PROPS_READ | CHR_PROPS_NOTIFY);
  stepCountChar.setPermission(SECMODE_OPEN, SECMODE_NO_ACCESS);
  stepCountChar.setFixedLen(4);  // 4 байта для uint32
  stepCountChar.begin();
  uint32_t initialSteps = 0;
  stepCountChar.write32(initialSteps);
  
  // Характеристика батареи (Read)
  batteryChar.setProperties(CHR_PROPS_READ);
  batteryChar.setPermission(SECMODE_OPEN, SECMODE_NO_ACCESS);
  batteryChar.setFixedLen(2);  // 2 байта: уровень + флаг USB
  batteryChar.begin();
  uint8_t initialBattery[2] = {0, 0};
  batteryChar.write(initialBattery, 2);
  
  // Характеристика сброса (Write)
  resetChar.setProperties(CHR_PROPS_WRITE);
  resetChar.setPermission(SECMODE_OPEN, SECMODE_OPEN);
  resetChar.setFixedLen(1);
  resetChar.setWriteCallback(reset_callback);
  resetChar.begin();
  
  // Запуск рекламы
  startAdvertising();
  
  Serial.println("BLE inicializirovan");
}

void startAdvertising() {
  Bluefruit.Advertising.addFlags(BLE_GAP_ADV_FLAGS_LE_ONLY_GENERAL_DISC_MODE);
  Bluefruit.Advertising.addTxPower();
  Bluefruit.Advertising.addService(stepService);
  Bluefruit.Advertising.addName();
  
  Bluefruit.Advertising.restartOnDisconnect(true);
  Bluefruit.Advertising.setInterval(32, 244);  // в единицах 0.625 мс
  Bluefruit.Advertising.setFastTimeout(30);
  Bluefruit.Advertising.start(0);  // 0 = не останавливать рекламу
  
  Serial.println("BLE reklama zapushchena");
}

void connect_callback(uint16_t conn_handle) {
  bleConnected = true;
  Serial.println("BLE podklyucheno");
  
  // Мигание при подключении
  for (int i = 0; i < 2; i++) {
    ledOn();
    delay(100);
    ledOff();
    delay(100);
  }
}

void disconnect_callback(uint16_t conn_handle, uint8_t reason) {
  bleConnected = false;
  Serial.println("BLE otklyucheno");
}

void reset_callback(uint16_t conn_hdl, BLECharacteristic* chr, uint8_t* data, uint16_t len) {
  if (len > 0 && data[0] == 0x01) {
    Serial.println("Poluchena komanda sbrosa shagov");
    stepCount = 0;
    
    // Обновляем характеристику
    stepCountChar.write32(stepCount);
    
    // Мигание подтверждения
    for (int i = 0; i < 3; i++) {
      ledOn();
      delay(150);
      ledOff();
      delay(150);
    }
  }
}

void loop() {
  handleButton();
  
  if (!deviceOn) {
    if (displayOn) {
      turnOffDisplay();
      displayOn = false;
    }
    delay(100);
    return;
  }

  // Чтение датчиков
  float ax = imu.readFloatAccelX();
  float ay = imu.readFloatAccelY();
  float az = imu.readFloatAccelZ();
  
  float gx = imu.readFloatGyroX();
  float gy = imu.readFloatGyroY();
  float gz = imu.readFloatGyroZ();
  
  float mag = sqrt(ax*ax + ay*ay + az*az);
  gyroActivity = sqrt(gx*gx + gy*gy + gz*gz);
  
  unsigned long now = millis();
  float diff = abs(mag - lastAccelMagnitude);
  
  // Отладочный вывод
  static unsigned long lastDebugTime = 0;
  if (now - lastDebugTime > 500) {
    Serial.print("Mag: ");
    Serial.print(mag, 3);
    Serial.print(" | Diff: ");
    Serial.print(diff, 3);
    Serial.print(" | Gyro: ");
    Serial.print(gyroActivity, 3);
    Serial.print(" | Steps: ");
    Serial.print(stepCount);
    Serial.print(" | BLE: ");
    Serial.println(bleConnected ? "Connected" : "Disconnected");
    lastDebugTime = now;
  }
  
  // Детекция шага
  if (diff > stepThreshold && now - lastStepTime > stepDelay) {
    if (!stepDetected) {
      // ПОСЛЕДНЕЕ ИЗМЕНЕНИЕ 2025-12-03: Добавлена верхняя граница гироскопа для фильтрации тряски
      if (gyroActivity > gyroThreshold && gyroActivity < gyroMaxThreshold) {
        stepCount++;
        Serial.print(">>> SHAG! Total: ");
        Serial.println(stepCount);
        
        lastStepTime = now;
        stepDetected = true;
        
        // Обновляем BLE характеристику
        if (bleConnected) {
          stepCountChar.write32(stepCount);
          stepCountChar.notify32(stepCount);
        }
        
        ledOn();
        delay(50);
        ledOff();
      }
    }
  } else {
    stepDetected = false;
  }

  lastAccelMagnitude = mag;

  // Автоматическое скрытие дисплея
  if (displayOn && millis() >= displayOffTime) {
    displayOn = false;
    turnOffDisplay();
  }

  if (displayOn) {
    updateDisplay();
  }
  
  delay(50);
}

void handleButton() {
  bool pressed = (digitalRead(BUTTON_PIN) == LOW);
  unsigned long now = millis();

  if (now - lastDebounceTime < debounceDelay)
    return;

  if (pressed && !wasButtonPressed) {
    buttonPressStartTime = now;
    wasButtonPressed = true;
    lastDebounceTime = now;
  }

  if (!pressed && wasButtonPressed) {
    unsigned long duration = now - buttonPressStartTime;
    wasButtonPressed = false;
    lastDebounceTime = now;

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

  ledOn();
  delay(100);
  ledOff();
}

void handleLongPress() {
  if (deviceOn) {
    deviceOn = false;
    displayOn = false;
    turnOffDisplay();

    for (int i = 0; i < 3; i++) {
      ledOn();
      delay(200);
      ledOff();
      delay(200);
    }
  } else {
    deviceOn = true;
    displayOn = true;
    displayOffTime = millis() + displayTimeout;

    ledOn();
    delay(300);
    ledOff();
  }
}

void updateDisplay() {
  display.clearDisplay();

  // Заголовок
  display.setTextSize(1);
  display.setCursor(0, 0);
  display.print(F("STEP COUNTER"));
  
  // Индикатор BLE (всегда показываем если подключен)
  if (bleConnected) {
    display.setCursor(95, 0);
    display.print(F("BT"));
  }
  
  drawBatteryIndicator();

  display.setTextSize(4);

  // Центрирование числа
  int xPos = 32;
  if (stepCount >= 10000) xPos = 8;
  else if (stepCount >= 1000) xPos = 18;
  else if (stepCount >= 100) xPos = 30;
  else if (stepCount >= 10) xPos = 42;
  else xPos = 54;

  display.setCursor(xPos, 28);
  display.println(stepCount);

  display.display();
}

void drawBatteryIndicator() {
  int rawValue = analogRead(PIN_VBAT);
  float voltage = (rawValue * 3.6) / 1024.0 * 2.0;
  
  int batteryLevel = 0;
  bool isUSB = false;
  
  if (voltage > 4.1) {
    batteryLevel = 3;
  } else if (voltage > 3.8) {
    batteryLevel = 2;
  } else if (voltage > 3.5) {
    batteryLevel = 1;
  } else if (voltage > 3.0) {
    batteryLevel = 0;
  } else {
    isUSB = true;
    
    // Очищаем только область иконки батареи (BT уже выведен левее)
    display.fillRect(110, 0, 18, 10, SSD1306_BLACK);
    
    display.setTextSize(1);
    display.setCursor(110, 0);
    display.println(F("USB"));
    
    // Обновляем BLE характеристику батареи
    if (bleConnected) {
      uint8_t batteryData[2] = {100, 1};  // 100%, USB
      batteryChar.write(batteryData, 2);
    }
    return;
  }
  
  // Обновляем BLE характеристику батареи
  if (bleConnected) {
    uint8_t percentage = (batteryLevel * 33);  // 0, 33, 66, 99
    uint8_t batteryData[2] = {percentage, 0};  // процент, не USB
    batteryChar.write(batteryData, 2);
  }
  
  // Рисуем иконку батареи
  int x = 104;
  int y = 1;
  
  display.drawRect(x, y, 20, 9, SSD1306_WHITE);
  display.fillRect(x + 20, y + 3, 2, 3, SSD1306_WHITE);
  
  if (batteryLevel >= 1) {
    display.fillRect(x + 2, y + 2, 5, 5, SSD1306_WHITE);
  }
  if (batteryLevel >= 2) {
    display.fillRect(x + 8, y + 2, 5, 5, SSD1306_WHITE);
  }
  if (batteryLevel >= 3) {
    display.fillRect(x + 14, y + 2, 4, 5, SSD1306_WHITE);
  }
}

void turnOffDisplay() {
  display.clearDisplay();
  display.display();
}