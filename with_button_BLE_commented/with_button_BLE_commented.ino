
// ============================================================================
// ШАГОМЕР С BLUETOOTH (шпаргалка для себя)
// Настройки: порог=0.20, задержка=320мс, гироскоп=0.5-70 рад/с
// ============================================================================

// main() находится в системных файлах: ~/.arduino15/packages/Seeeduino/hardware/nrf52/1.x.x/cores/nRF5/main.cpp
/* 
int main(void) {
    init();        // Инициализация микроконтроллера (таймеры, прерывания и т.д.)
    setup();       // мой код: выполняется один раз при включении
    
    for (;;) {     // Бесконечный цикл (while(true))
        loop();    // мой код: повторяется постоянно
    }
    
    return 0;      
}
*/

#include <Adafruit_TinyUSB.h>  // USB для nRF52 - работает с регистрами USBD в nRF52840
#include <Wire.h>               // I2C шина - использует регистры TWI (Two Wire Interface)
#include <Adafruit_GFX.h>       // Графическая библиотека - рисование примитивов
#include <Adafruit_SSD1306.h>   // Драйвер OLED - общается по I2C с контроллером SSD1306
#include <LSM6DS3.h>            // Акселерометр + гироскоп - 6-осевой IMU датчик
#include <bluefruit.h>          // Bluetooth LE - работает с SoftDevice (BLE стек Nordic)

// --- ДИСПЛЕЙ ---
// SSD1306 - это контроллер OLED дисплея с разрешением 128x64
// Общается по I2C на скорости до 400 кГц
#define SCREEN_WIDTH 128   // ширина в пикселях (128 столбцов)
#define SCREEN_HEIGHT 64   // высота в пикселях (8 страниц по 8 пикселей)
#define OLED_RESET -1      // нет отдельного пина сброса, используем программный reset через I2C
Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, OLED_RESET);

// --- ДАТЧИК ДВИЖЕНИЯ ---
// LSM6DS3 - это 6-осевой IMU (Inertial Measurement Unit):
// - 3-осевой акселерометр (измеряет линейное ускорение в g)
// - 3-осевой гироскоп (измеряет угловую скорость в рад/с или град/с)
// Общается по I2C на адресе 0x6A (или 0x6B если SDO подтянут к VCC)
// Внутри есть FIFO буфер на 4 КБ для хранения данных
LSM6DS3 imu(I2C_MODE, 0x6A);  // I2C_MODE - режим шины, 0x6A - адрес датчика на шине

// --- КНОПКА ---
// Используем встроенную подтяжку к питанию (INPUT_PULLUP)
// Когда кнопка не нажата - на пине HIGH (3.3V через резистор ~13кОм)
// Когда нажата - на пине LOW (замыкание на GND)
#define BUTTON_PIN 1  // пин D1 на плате XIAO nRF52840

// --- BLUETOOTH LE ---
// UUID (Universally Unique Identifier) - 128-битные идентификаторы для BLE
// Формат: 8-4-4-4-12 шестнадцатеричных цифр
// Каждый сервис и характеристика должны иметь уникальный UUID
BLEService stepService = BLEService("12345678-1234-1234-1234-123456789abc");
// Характеристики - это "переменные" внутри сервиса, к которым можно обращаться по BLE
BLECharacteristic stepCountChar = BLECharacteristic("12345678-1234-1234-1234-123456789abd");  // счётчик шагов (uint32)
BLECharacteristic batteryChar = BLECharacteristic("12345678-1234-1234-1234-123456789abe");    // батарея (2 байта: процент + флаг USB)
BLECharacteristic resetChar = BLECharacteristic("12345678-1234-1234-1234-123456789abf");      // команда сброса (1 байт)

// --- ПОДСЧЁТ ШАГОВ ---
// Алгоритм работает на основе изменения общей величины ускорения
// При шаге происходит характерный "толчок" - резкое изменение вектора ускорения
int stepCount = 0;                      // текущее количество шагов (сбрасывается только командой по BLE)
unsigned long lastStepTime = 0;         // время последнего шага в миллисекундах (для защиты от дребезга)
const unsigned long stepDelay = 320;    // минимальная задержка между шагами (мс) - человек не может шагать быстрее ~3 шагов/сек

// --- ДЕТЕКЦИЯ ШАГОВ ---
// Используем метод "peak detection" - ищем пики изменения ускорения
float lastAccelMagnitude = 0;           // предыдущая величина ускорения (для вычисления разницы)
const float stepThreshold = 0.20;       // порог изменения для шага (g) - подобран экспериментально
bool stepDetected = false;              // флаг обнаружения шага (защита от множественного срабатывания на одном пике)

// --- ГИРОСКОП (фильтр движения) ---
// Гироскоп помогает отфильтровать ложные срабатывания:
// - Слишком малая активность = устройство лежит неподвижно
// - Слишком большая активность = тряска, падение, резкие движения рукой
const float gyroThreshold = 0.5;        // минимальная активность (рад/с) - ниже этого считаем что нет движения
const float gyroMaxThreshold = 70.0;    // максимум (рад/с) - выше этого считаем что это не шаг, а тряска
float gyroActivity = 0;                 // текущая активность гироскопа (общая величина вектора угловой скорости)

// --- УПРАВЛЕНИЕ ДИСПЛЕЕМ ---
// Дисплей потребляет ~10-15 мА, поэтому выключаем его для экономии батареи
bool displayOn = true;                  // включен ли дисплей сейчас
unsigned long displayOffTime = 0;       // время когда нужно выключить дисплей (мс)
const unsigned long displayTimeout = 5000;  // таймаут автовыключения 5 секунд

// --- КНОПКА (антидребезг) ---
// Механические кнопки "дребезжат" - при нажатии контакт замыкается/размыкается несколько раз за ~10-50мс
// Антидребезг игнорирует эти быстрые изменения
unsigned long buttonPressStartTime = 0;     // время начала нажатия (для определения длительности)
bool wasButtonPressed = false;              // была ли кнопка нажата в предыдущей итерации
const unsigned long longPressDuration = 2000;  // долгое нажатие 2 секунды (для вкл/выкл устройства)
const unsigned long debounceDelay = 50;     // задержка антидребезга (мс) - игнорируем изменения быстрее этого
unsigned long lastDebounceTime = 0;         // последнее время проверки кнопки

// --- СОСТОЯНИЕ ---
bool deviceOn = true;      // включено ли устройство (при выключении не считаем шаги, но BLE работает)
bool bleConnected = false; // подключен ли телефон по Bluetooth

// --- СВЕТОДИОД (встроенный) ---
// На nRF52 встроенный светодиод подключен "наоборот":
// LOW (0V) = светодиод включен (ток течёт от VCC через светодиод к пину)
// HIGH (3.3V) = светодиод выключен (нет разности потенциалов)
void ledOn()  { digitalWrite(LED_BUILTIN, LOW); }
void ledOff() { digitalWrite(LED_BUILTIN, HIGH); }

// ============================================================================
// НАЧАЛЬНАЯ НАСТРОЙКА (выполняется один раз при включении)
// ============================================================================
void setup() {
  // Включаем DC/DC преобразователь для экономии энергии
  // nRF52840 имеет встроенный DC/DC конвертер, который эффективнее LDO регулятора
  // NRF_POWER - это структура с регистрами управления питанием (адрес 0x40000000)
  // DCDCEN - регистр включения DC/DC (бит 0: 0=выкл, 1=вкл)
  // При включении DC/DC потребление снижается примерно на 30-40%
  NRF_POWER->DCDCEN = 1;
  
  // Инициализация UART для отладки
  // Serial использует регистры UARTE (UART with EasyDMA) на nRF52
  // 115200 бод = 115200 бит/сек (примерно 11.5 КБ/сек)
  Serial.begin(115200);
  delay(1000);  // даём время USB-UART мосту инициализироваться
  Serial.println("=== Step Counter with BLE ===");
  
  // Настройка встроенного светодиода
  // pinMode настраивает регистр GPIO PIN_CNF[n]:
  // - DIR = 1 (output)
  // - INPUT = 0 (disconnect input buffer для экономии)
  // - PULL = 0 (no pull)
  // - DRIVE = S0S1 (standard drive)
  pinMode(LED_BUILTIN, OUTPUT);
  ledOff();  // выключаем светодиод
  
  // Настройка кнопки с внутренней подтяжкой
  // INPUT_PULLUP настраивает PIN_CNF[1]:
  // - DIR = 0 (input)
  // - INPUT = 1 (connect input buffer)
  // - PULL = 3 (pullup ~13кОм к VCC)
  pinMode(BUTTON_PIN, INPUT_PULLUP);
  
  // Настройка измерения напряжения батареи
  // На плате есть делитель напряжения 1:1 (два резистора по 1МОм)
  // VBAT_ENABLE - управляет транзистором, который включает делитель
  // Делитель выключен по умолчанию для экономии энергии (~3мкА утечки)
  pinMode(VBAT_ENABLE, OUTPUT);      // VBAT_ENABLE - пин включения делителя
  digitalWrite(VBAT_ENABLE, LOW);    // LOW = включен делитель (транзистор открыт)
  pinMode(PIN_VBAT, INPUT);          // PIN_VBAT - аналоговый вход (подключен к АЦП)
  
  // Запуск I2C шины
  // Wire.begin() инициализирует TWI (Two Wire Interface):
  // - Настраивает пины SDA и SCL (регистры PSEL.SDA и PSEL.SCL)
  // - Устанавливает скорость 100 кГц (регистр FREQUENCY = 0x01980000)
  // - Включает TWI (регистр ENABLE = 6)
  Wire.begin();
  delay(100);  // даём время шине стабилизироваться
  
  // --- ИНИЦИАЛИЗАЦИЯ ДИСПЛЕЯ ---
  // SSD1306 может иметь адрес 0x3C или 0x3D (зависит от пайки резистора на плате)
  // begin() отправляет последовательность команд инициализации:
  // - 0xAE: Display OFF
  // - 0xD5 0x80: Set display clock divide ratio
  // - 0xA8 0x3F: Set multiplex ratio (1 to 64)
  // - 0xD3 0x00: Set display offset
  // - 0x40: Set start line address
  // - 0x8D 0x14: Enable charge pump (для SWITCHCAPVCC)
  // - 0x20 0x00: Set memory addressing mode (horizontal)
  // - 0xA1: Set segment re-map (flip horizontally)
  // - 0xC8: Set COM output scan direction (flip vertically)
  // - и т.д.
  if(!display.begin(SSD1306_SWITCHCAPVCC, 0x3C)) {
    display.begin(SSD1306_SWITCHCAPVCC, 0x3D);
  }
  // SSD1306_SWITCHCAPVCC - использовать внутренний charge pump для генерации высокого напряжения для OLED
  
  // Показываем заставку при включении
  display.clearDisplay();  // очищаем буфер (заполняем нулями)
  display.setTextSize(2);  // размер шрифта 2 (каждый символ 12x16 пикселей)
  display.setTextColor(SSD1306_WHITE);  // белый цвет (пиксели включены)
  display.setCursor(5, 15);  // позиция курсора (x, y)
  display.println(F("Step"));  // F() - макрос для хранения строки во flash памяти (экономим RAM)
  display.setCursor(5, 35);
  display.println(F("Counter"));
  display.display();  // отправляем буфер на дисплей по I2C
  delay(2000);
  
  // --- ИНИЦИАЛИЗАЦИЯ ДАТЧИКА ---
  Serial.println("Inicializaciya IMU...");
  // imu.begin() проверяет WHO_AM_I регистр (должен быть 0x69 для LSM6DS3)
  // и настраивает датчик:
  // - CTRL1_XL (0x10): акселерометр 416 Hz, ±2g, фильтр 400 Hz
  // - CTRL2_G (0x11): гироскоп 416 Hz, ±2000 dps
  // - CTRL3_C (0x12): включает автоинкремент адреса при чтении
  if (imu.begin() != 0) {
    Serial.println("OSHIBKA: IMU ne inicializirovan!");
    display.clearDisplay();
    display.setTextSize(1);
    display.setCursor(0, 0);
    display.println(F("Oshibka IMU!"));
    display.display();
    // Бесконечное мигание при ошибке (устройство не может работать без датчика)
    for(;;) {
      ledOn();
      delay(200);
      ledOff();
      delay(200);
    }
  }
  Serial.println("IMU inicializirovan uspeshno");

  // --- КАЛИБРОВКА (определяем базовое ускорение) ---
  // При неподвижном положении акселерометр показывает ~1g (ускорение свободного падения)
  // Берём среднее из 20 измерений для более точного базового значения
  Serial.println("Kalibrovka...");
  float sum = 0;  // накопитель для вычисления среднего
  for (int i = 0; i < 20; i++) {
    // readFloatAccelX/Y/Z читают регистры OUTX_L_XL, OUTX_H_XL и т.д.
    // Данные приходят в формате 16-бит signed integer (-32768 до 32767)
    // Библиотека конвертирует их в g (1g = 9.81 м/с²) с учётом выбранного диапазона (±2g)
    float ax = imu.readFloatAccelX();  // ускорение по X (g)
    float ay = imu.readFloatAccelY();  // ускорение по Y (g)
    float az = imu.readFloatAccelZ();  // ускорение по Z (g)
    // Вычисляем общую величину ускорения (длину вектора)
    // sqrt(ax² + ay² + az²) - это евклидова норма вектора
    // При неподвижном положении должно быть ~1.0g
    float mag = sqrt(ax*ax + ay*ay + az*az);
    sum += mag;  // накапливаем сумму всех измерений
    delay(20);  // небольшая задержка между измерениями
  }
  // Вычисляем среднее арифметическое из 20 измерений
  lastAccelMagnitude = sum / 20.0;
  Serial.print("Bazovaya magnituda (srednee): ");
  Serial.println(lastAccelMagnitude);
  
  // --- ЗАПУСК BLUETOOTH ---
  setupBLE();
  
  Serial.println("Gotov k rabote!");
  
  // Короткая вспышка светодиода = устройство готово к работе
  ledOn();
  delay(300);
  ledOff();

  // Устанавливаем время автовыключения дисплея
  displayOffTime = millis() + displayTimeout;
}

// ============================================================================
// НАСТРОЙКА BLUETOOTH LE
// ============================================================================
void setupBLE() {
  Serial.println("Inicializaciya BLE...");
  
  // Инициализация Bluefruit (обёртка над SoftDevice - BLE стек от Nordic)
  // SoftDevice - это проприетарный BLE стек, который работает в фоне
  // Он использует прерывания и таймеры для обработки BLE протокола
  Bluefruit.begin();
  
  // Устанавливаем мощность передатчика
  // Диапазон: -40, -20, -16, -12, -8, -4, 0, +2, +3, +4, +5, +6, +7, +8 dBm
  // 4 dBm - хороший баланс между дальностью (~10-15м) и энергопотреблением
  // Мощность настраивается через регистр RADIO->TXPOWER
  Bluefruit.setTxPower(4);
  
  // Устанавливаем имя устройства (будет видно при сканировании)
  // Имя хранится в GAP (Generic Access Profile) и передаётся в advertising пакетах
  Bluefruit.setName("StepCounter");
  
  // Callback'и (функции обратного вызова) при подключении/отключении
  // Эти функции будут вызваны SoftDevice'ом при соответствующих событиях
  Bluefruit.Periph.setConnectCallback(connect_callback);
  Bluefruit.Periph.setDisconnectCallback(disconnect_callback);
  
  // Запуск сервиса
  // Сервис - это группа характеристик (как "папка" с переменными)
  stepService.begin();
  
  // --- ХАРАКТЕРИСТИКА: СЧЁТЧИК ШАГОВ ---
  // CHR_PROPS_READ - клиент может читать значение (GET запрос)
  // CHR_PROPS_NOTIFY - сервер может отправлять уведомления клиенту (PUSH)
  // Notify работает быстрее чем постоянное чтение (polling)
  stepCountChar.setProperties(CHR_PROPS_READ | CHR_PROPS_NOTIFY);
  
  // Права доступа:
  // SECMODE_OPEN - открытый доступ (без шифрования и аутентификации)
  // SECMODE_NO_ACCESS - нельзя писать (read-only характеристика)
  stepCountChar.setPermission(SECMODE_OPEN, SECMODE_NO_ACCESS);
  
  // Фиксированная длина 4 байта (uint32_t)
  // Это оптимизация - BLE знает размер заранее и не передаёт длину в каждом пакете
  stepCountChar.setFixedLen(4);
  stepCountChar.begin();
  
  // Записываем начальное значение 0
  uint32_t initialSteps = 0;
  stepCountChar.write32(initialSteps);
  
  // --- ХАРАКТЕРИСТИКА: БАТАРЕЯ ---
  // Только чтение (без notify - клиент сам запрашивает когда нужно)
  batteryChar.setProperties(CHR_PROPS_READ);
  batteryChar.setPermission(SECMODE_OPEN, SECMODE_NO_ACCESS);
  batteryChar.setFixedLen(2);  // 2 байта: [процент 0-100, флаг USB 0/1]
  batteryChar.begin();
  uint8_t initialBattery[2] = {0, 0};
  batteryChar.write(initialBattery, 2);
  
  // --- ХАРАКТЕРИСТИКА: СБРОС ---
  // CHR_PROPS_WRITE - клиент может писать значение (SET запрос)
  // Используется для отправки команд от телефона к устройству
  resetChar.setProperties(CHR_PROPS_WRITE);
  resetChar.setPermission(SECMODE_OPEN, SECMODE_OPEN);  // открыт на чтение и запись
  resetChar.setFixedLen(1);  // 1 байт команды
  
  // Callback вызывается когда клиент пишет в характеристику
  resetChar.setWriteCallback(reset_callback);
  resetChar.begin();
  
  // Запуск рекламы (advertising) - чтобы телефон мог найти устройство
  startAdvertising();
  
  Serial.println("BLE inicializirovan");
}

// ============================================================================
// ЗАПУСК РЕКЛАМЫ BLE
// ============================================================================
void startAdvertising() {
  // Advertising - это широковещательные пакеты, которые устройство отправляет
  // чтобы другие устройства могли его обнаружить
  
  // BLE_GAP_ADV_FLAGS_LE_ONLY_GENERAL_DISC_MODE - флаги рекламы:
  // - LE_ONLY: только Bluetooth Low Energy (не классический Bluetooth)
  // - GENERAL_DISC_MODE: устройство доступно для обнаружения всем
  Bluefruit.Advertising.addFlags(BLE_GAP_ADV_FLAGS_LE_ONLY_GENERAL_DISC_MODE);
  
  // Добавляем мощность передатчика в рекламный пакет
  // Это помогает клиенту оценить расстояние до устройства (RSSI + TX Power = примерное расстояние)
  Bluefruit.Advertising.addTxPower();
  
  // Добавляем UUID нашего сервиса
  // Клиент может фильтровать устройства по UUID сервиса
  Bluefruit.Advertising.addService(stepService);
  
  // Добавляем имя устройства
  Bluefruit.Advertising.addName();
  
  // Автоматически перезапускать рекламу после отключения
  Bluefruit.Advertising.restartOnDisconnect(true);
  
  // Интервал рекламы в единицах 0.625 мс:
  // - 32 * 0.625 = 20 мс (быстрая реклама для быстрого обнаружения)
  // - 244 * 0.625 = 152.5 мс (медленная реклама для экономии энергии)
  // Устройство начинает с быстрой рекламы, потом переключается на медленную
  Bluefruit.Advertising.setInterval(32, 244);
  
  // Быстрая реклама длится 30 секунд, потом переключается на медленную
  Bluefruit.Advertising.setFastTimeout(30);
  
  // Запускаем рекламу бесконечно (0 = без таймаута)
  // Можно указать время в секундах, после которого реклама остановится
  Bluefruit.Advertising.start(0);
  
  Serial.println("BLE reklama zapushchena");
}

// ============================================================================
// CALLBACK: ПОДКЛЮЧЕНИЕ BLE
// ============================================================================
// Вызывается SoftDevice'ом когда клиент подключается
// conn_handle - уникальный идентификатор соединения (можно иметь несколько одновременно)
void connect_callback(uint16_t conn_handle) {
  bleConnected = true;
  Serial.println("BLE podklyucheno");
  
  // Двойное мигание светодиода = подключение установлено
  for (int i = 0; i < 2; i++) {
    ledOn();
    delay(100);
    ledOff();
    delay(100);
  }
}

// ============================================================================
// CALLBACK: ОТКЛЮЧЕНИЕ BLE
// ============================================================================
// Вызывается когда клиент отключается
// reason - код причины отключения (например, 0x13 = remote user terminated connection)
void disconnect_callback(uint16_t conn_handle, uint8_t reason) {
  bleConnected = false;
  Serial.println("BLE otklyucheno");
  // Реклама автоматически перезапустится (restartOnDisconnect = true)
}

// ============================================================================
// CALLBACK: КОМАНДА СБРОСА ШАГОВ
// ============================================================================
// Вызывается когда клиент пишет в характеристику resetChar
// conn_hdl - идентификатор соединения
// chr - указатель на характеристику
// data - указатель на данные
// len - длина данных
void reset_callback(uint16_t conn_hdl, BLECharacteristic* chr, uint8_t* data, uint16_t len) {
  // Проверяем что пришёл хотя бы 1 байт и его значение = 0x01
  // Это простой протокол команд: 0x01 = сброс, можно добавить другие команды
  if (len > 0 && data[0] == 0x01) {
    Serial.println("Poluchena komanda sbrosa shagov");
    stepCount = 0;
    
    // Обновляем характеристику (чтобы клиент мог прочитать новое значение)
    stepCountChar.write32(stepCount);
    
    // Тройное мигание = сброс выполнен
    for (int i = 0; i < 3; i++) {
      ledOn();
      delay(150);
      ledOff();
      delay(150);
    }
  }
}

// ============================================================================
// ОСНОВНОЙ ЦИКЛ (выполняется постоянно)
// ============================================================================
void loop() {
  // Проверяем состояние кнопки (с антидребезгом)
  handleButton();
  
  // Если устройство выключено - только ждём кнопку включения
  // BLE продолжает работать в фоне (SoftDevice работает независимо)
  if (!deviceOn) {
    if (displayOn) {
      turnOffDisplay();
      displayOn = false;
    }
    delay(100);  // небольшая задержка для экономии энергии
    return;  // выходим из loop(), не считаем шаги
  }

  // --- ЧТЕНИЕ ДАТЧИКОВ ---
  // Читаем данные акселерометра (линейное ускорение)
  // Данные приходят из регистров OUTX_L_XL/OUTX_H_XL и т.д.
  // Формат: 16-бит signed integer, конвертируется в g (1g ≈ 9.81 м/с²)
  float ax = imu.readFloatAccelX();  // ускорение по оси X
  float ay = imu.readFloatAccelY();  // ускорение по оси Y
  float az = imu.readFloatAccelZ();  // ускорение по оси Z
  
  // Читаем данные гироскопа (угловая скорость)
  // Данные приходят из регистров OUTX_L_G/OUTX_H_G и т.д.
  // Формат: 16-бит signed integer, конвертируется в рад/с или град/с
  float gx = imu.readFloatGyroX();   // угловая скорость вокруг X
  float gy = imu.readFloatGyroY();   // угловая скорость вокруг Y
  float gz = imu.readFloatGyroZ();   // угловая скорость вокруг Z
  
  // Вычисляем общую величину ускорения (евклидова норма вектора)
  // mag = √(ax² + ay² + az²)
  // Это скалярная величина, не зависящая от ориентации датчика
  float mag = sqrt(ax*ax + ay*ay + az*az);
  
  // Вычисляем общую активность гироскопа
  // gyroActivity = √(gx² + gy² + gz²)
  // Показывает насколько быстро вращается устройство
  gyroActivity = sqrt(gx*gx + gy*gy + gz*gz);
  
  unsigned long now = millis();  // текущее время в миллисекундах с момента включения
  
  // Вычисляем изменение ускорения относительно предыдущего измерения
  // abs() - модуль разности (нам важна величина изменения, не направление)
  float diff = abs(mag - lastAccelMagnitude);
  
  // --- ОТЛАДОЧНЫЙ ВЫВОД (каждые 500 мс) ---
  // static переменная сохраняет значение между вызовами функции
  // Используем для ограничения частоты вывода в Serial (чтобы не засорять порт)
  static unsigned long lastDebugTime = 0;
  if (now - lastDebugTime > 500) {
    Serial.print("Mag: ");
    Serial.print(mag, 3);  // 3 знака после запятой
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
  
  // --- ДЕТЕКЦИЯ ШАГА ---
  // Алгоритм работает в три этапа:
  // 1. Проверяем что изменение ускорения превышает порог (diff > stepThreshold)
  // 2. Проверяем что прошло достаточно времени с последнего шага (защита от дребезга)
  // 3. Проверяем что это не повторное срабатывание на том же пике (!stepDetected)
  if (diff > stepThreshold && now - lastStepTime > stepDelay) {
    if (!stepDetected) {
      // Дополнительная проверка по гироскопу:
      // - gyroActivity > gyroThreshold: есть движение (не лежит неподвижно)
      // - gyroActivity < gyroMaxThreshold: не слишком резкое движение (не тряска/падение)
      // Это помогает отфильтровать ложные срабатывания
      if (gyroActivity > gyroThreshold && gyroActivity < gyroMaxThreshold) {
        stepCount++;  // увеличиваем счётчик
        Serial.print(">>> SHAG! Total: ");
        Serial.println(stepCount);
        
        lastStepTime = now;  // запоминаем время шага
        stepDetected = true;  // устанавливаем флаг (сбросится когда diff упадёт ниже порога)
        
        // Отправляем обновление по BLE (если подключен телефон)
        if (bleConnected) {
          stepCountChar.write32(stepCount);  // записываем новое значение
          stepCountChar.notify32(stepCount);  // отправляем уведомление (PUSH)
          // notify быстрее чем постоянное чтение - телефон получает данные сразу
        }
        
        // Короткая вспышка светодиода = шаг засчитан
        ledOn();
        delay(50);
        ledOff();
      }
    }
  } else {
    // Если изменение ускорения упало ниже порога - сбрасываем флаг
    // Это позволяет засчитать следующий шаг
    stepDetected = false;
  }

  // Сохраняем текущее значение для следующей итерации
  lastAccelMagnitude = mag;

  // --- АВТОВЫКЛЮЧЕНИЕ ДИСПЛЕЯ ---
  // Проверяем не пора ли выключить дисплей (для экономии батареи)
  if (displayOn && millis() >= displayOffTime) {
    displayOn = false;
    turnOffDisplay();
  }

  // Обновляем дисплей если он включен
  if (displayOn) {
    updateDisplay();
  }
  
  delay(50);  // задержка цикла 50мс = частота обновления ~20 Гц
}

// ============================================================================
// ОБРАБОТКА КНОПКИ (с антидребезгом)
// ============================================================================
void handleButton() {
  // digitalRead читает состояние пина через регистр GPIO IN
  // LOW = кнопка нажата (замыкание на GND)
  // HIGH = кнопка отпущена (подтяжка к VCC)
  bool pressed = (digitalRead(BUTTON_PIN) == LOW);
  unsigned long now = millis();

  // Антидребезг: игнорируем слишком частые проверки
  // Механические контакты "дребезжат" ~10-50мс при нажатии/отпускании
  // Мы игнорируем изменения быстрее 50мс
  if (now - lastDebounceTime < debounceDelay)
    return;

  // Начало нажатия (переход из отпущенного в нажатое состояние)
  if (pressed && !wasButtonPressed) {
    buttonPressStartTime = now;  // запоминаем время начала нажатия
    wasButtonPressed = true;
    lastDebounceTime = now;
  }

  // Отпускание кнопки (переход из нажатого в отпущенное состояние)
  if (!pressed && wasButtonPressed) {
    unsigned long duration = now - buttonPressStartTime;  // длительность нажатия
    wasButtonPressed = false;
    lastDebounceTime = now;

    // Определяем тип нажатия по длительности
    if (duration >= longPressDuration) {
      handleLongPress();  // долгое нажатие (≥2 сек) = вкл/выкл устройства
    }
    else if (duration > debounceDelay) {
      handleShortPress();  // короткое нажатие (>50мс) = включить дисплей
    }
    // Нажатия короче debounceDelay игнорируются (дребезг)
  }
}

// ============================================================================
// КОРОТКОЕ НАЖАТИЕ = ВКЛЮЧИТЬ ДИСПЛЕЙ
// ============================================================================
void handleShortPress() {
  if (!deviceOn) return;  // если устройство выключено - игнорируем

  displayOn = true;  // включаем дисплей
  displayOffTime = millis() + displayTimeout;  // перезапускаем таймер автовыключения

  // Короткая вспышка = дисплей включен
  ledOn();
  delay(100);
  ledOff();
}

// ============================================================================
// ДОЛГОЕ НАЖАТИЕ = ВКЛ/ВЫКЛ УСТРОЙСТВО
// ============================================================================
void handleLongPress() {
  if (deviceOn) {
    // Выключаем устройство
    deviceOn = false;
    displayOn = false;
    turnOffDisplay();

    // Тройное мигание = устройство выключено
    // BLE продолжает работать в фоне (SoftDevice независим)
    for (int i = 0; i < 3; i++) {
      ledOn();
      delay(200);
      ledOff();
      delay(200);
    }
  } else {
    // Включаем устройство
    deviceOn = true;
    displayOn = true;
    displayOffTime = millis() + displayTimeout;

    // Одна вспышка = устройство включено
    ledOn();
    delay(300);
    ledOff();
  }
}

// ============================================================================
// ОБНОВЛЕНИЕ ДИСПЛЕЯ
// ============================================================================
void updateDisplay() {
  // Очищаем буфер дисплея (заполняем нулями)
  // Буфер находится в RAM (1024 байта для 128x64 монохромного дисплея)
  display.clearDisplay();

  // --- ЗАГОЛОВОК ---
  display.setTextSize(1);  // размер 1 = 6x8 пикселей на символ
  display.setCursor(0, 0);  // верхний левый угол
  display.print(F("STEP COUNTER"));  // F() = строка во flash, экономим RAM
  
  // --- ИНДИКАТОР BLUETOOTH ---
  if (bleConnected) {
    display.setCursor(95, 0);  // правый верхний угол
    display.print(F("BT"));
  }
  
  // --- ИНДИКАТОР БАТАРЕИ ---
  drawBatteryIndicator();

  // --- СЧЁТЧИК ШАГОВ (большие цифры) ---
  display.setTextSize(4);  // размер 4 = 24x32 пикселя на символ

  // Центрируем число в зависимости от количества цифр
  // Каждая цифра занимает ~24 пикселя в ширину
  int xPos = 32;
  if (stepCount >= 10000) xPos = 8;       // 5 цифр
  else if (stepCount >= 1000) xPos = 18;  // 4 цифры
  else if (stepCount >= 100) xPos = 30;   // 3 цифры
  else if (stepCount >= 10) xPos = 42;    // 2 цифры
  else xPos = 54;                         // 1 цифра

  display.setCursor(xPos, 28);  // позиция по центру экрана
  display.println(stepCount);

  // Отправляем буфер на дисплей по I2C
  // display.display() передаёт все 1024 байта буфера в контроллер SSD1306
  // Контроллер обновляет OLED матрицу построчно
  display.display();
}

// ============================================================================
// ИНДИКАТОР БАТАРЕИ
// ============================================================================
void drawBatteryIndicator() {
  // Читаем напряжение батареи через 10-битный АЦП (Analog-to-Digital Converter)
  // АЦП использует регистры SAADC (Successive Approximation ADC) на nRF52
  // Разрешение: 10 бит = 1024 уровня (0-1023)
  // Опорное напряжение: 3.6V (внутренний источник)
  int rawValue = analogRead(PIN_VBAT);
  
  // Формула пересчёта в вольты:
  // voltage = (raw / 1024) * 3.6V * 2
  // *2 потому что на плате стоит делитель 1:1 (два резистора по 1МОм)
  // Делитель делит напряжение батареи пополам перед подачей на АЦП
  float voltage = (rawValue * 3.6) / 1024.0 * 2.0;
  
  int batteryLevel = 0;  // уровень заряда 0-3 (0=критический, 3=полный)
  bool isUSB = false;
  
  // Определяем уровень заряда по напряжению
  // Типичные напряжения Li-Po батареи:
  // 4.2V = полностью заряжена
  // 3.7V = номинальное напряжение (50-70%)
  // 3.5V = низкий заряд (20-30%)
  // 3.0V = критический уровень (нужно зарядить)
  // <3.0V = глубокий разряд (опасно для батареи)
  if (voltage > 4.1) {
    batteryLevel = 3;  // полная (>4.1V)
  } else if (voltage > 3.8) {
    batteryLevel = 2;  // средняя (3.8-4.1V)
  } else if (voltage > 3.5) {
    batteryLevel = 1;  // низкая (3.5-3.8V)
  } else if (voltage > 3.0) {
    batteryLevel = 0;  // критическая (3.0-3.5V)
  } else {
    // Напряжение <3.0V обычно означает что подключен USB
    // (батарея отключена или АЦП показывает неверные данные)
    isUSB = true;
    
    // Очищаем область иконки батареи
    display.fillRect(110, 0, 18, 10, SSD1306_BLACK);
    
    display.setTextSize(1);
    display.setCursor(110, 0);
    display.println(F("USB"));
    
    // Отправляем в BLE: 100% заряда, флаг USB=1
    if (bleConnected) {
      uint8_t batteryData[2] = {100, 1};  // [процент, флаг USB]
      batteryChar.write(batteryData, 2);
    }
    return;
  }
  
  // Отправляем уровень батареи в BLE
  if (bleConnected) {
    uint8_t percentage = (batteryLevel * 33);  // 0→0%, 1→33%, 2→66%, 3→99%
    uint8_t batteryData[2] = {percentage, 0};  // [процент, флаг USB=0]
    batteryChar.write(batteryData, 2);
  }
  
  // --- РИСУЕМ ИКОНКУ БАТАРЕИ ---
  int x = 104;  // позиция X (правый верхний угол)
  int y = 1;    // позиция Y
  
  // Корпус батареи (прямоугольник 20x9 пикселей)
  display.drawRect(x, y, 20, 9, SSD1306_WHITE);
  
  // Контакт батареи (маленький прямоугольник справа)
  display.fillRect(x + 20, y + 3, 2, 3, SSD1306_WHITE);
  
  // Заполняем сегменты в зависимости от уровня заряда
  // Каждый сегмент = 5 пикселей в ширину, 5 в высоту
  if (batteryLevel >= 1) {
    display.fillRect(x + 2, y + 2, 5, 5, SSD1306_WHITE);  // первый сегмент
  }
  if (batteryLevel >= 2) {
    display.fillRect(x + 8, y + 2, 5, 5, SSD1306_WHITE);  // второй сегмент
  }
  if (batteryLevel >= 3) {
    display.fillRect(x + 14, y + 2, 4, 5, SSD1306_WHITE);  // третий сегмент
  }
}

// ============================================================================
// ВЫКЛЮЧЕНИЕ ДИСПЛЕЯ
// ============================================================================
void turnOffDisplay() {
  // Очищаем буфер и отправляем на дисплей
  // Это выключает все пиксели (экран становится чёрным)
  // Контроллер SSD1306 продолжает работать, но не светится
  // Потребление снижается с ~15мА до ~1мА
  display.clearDisplay();
  display.display();
}
