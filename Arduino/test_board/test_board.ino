/*
 * Простой тест работоспособности платы Seeed XIAO nRF52840
 * 
 * Этот скетч проверяет:
 * - Работу встроенного светодиода (мигание)
 * - Работу Serial порта (вывод сообщений)
 * - Базовую функциональность микроконтроллера
 * 
 * Если плата работает, вы увидите:
 * 1. Мигающий красный светодиод на плате
 * 2. Сообщения в Serial Monitor (115200 baud)
 */

// Встроенный светодиод на XIAO nRF52840
#define LED_PIN LED_BUILTIN  // Обычно это красный светодиод

// Дополнительные светодиоды (если есть)
#define LED_RED    LED_RED     // Красный
#define LED_GREEN  LED_GREEN   // Зелёный  
#define LED_BLUE   LED_BLUE    // Синий

unsigned long previousMillis = 0;
const long interval = 500;  // Интервал мигания (мс)
bool ledState = false;
int counter = 0;

void setup() {
  // Инициализация Serial порта
  Serial.begin(115200);
  
  // Ждём подключения Serial Monitor (максимум 3 секунды)
  unsigned long startTime = millis();
  while (!Serial && (millis() - startTime < 3000)) {
    delay(10);
  }
  
  // Инициализация светодиодов
  pinMode(LED_PIN, OUTPUT);
  pinMode(LED_RED, OUTPUT);
  pinMode(LED_GREEN, OUTPUT);
  pinMode(LED_BLUE, OUTPUT);
  
  // Выключаем все светодиоды
  digitalWrite(LED_PIN, LOW);
  digitalWrite(LED_RED, HIGH);    // На nRF52840 HIGH = выключен
  digitalWrite(LED_GREEN, HIGH);
  digitalWrite(LED_BLUE, HIGH);
  
  // Приветственное сообщение
  Serial.println("\n\n=================================");
  Serial.println("  ТЕСТ ПЛАТЫ XIAO nRF52840");
  Serial.println("=================================");
  Serial.println("Плата запущена успешно!");
  Serial.println("Если вы видите это сообщение,");
  Serial.println("значит Serial порт работает.");
  Serial.println("=================================\n");
  
  // Тестовая последовательность всех светодиодов
  Serial.println("Тестирование светодиодов...");
  testAllLEDs();
  
  Serial.println("\nНачинаем основной цикл мигания...");
  Serial.println("(Светодиод должен мигать каждые 500 мс)\n");
}

void loop() {
  unsigned long currentMillis = millis();
  
  // Мигание светодиодом
  if (currentMillis - previousMillis >= interval) {
    previousMillis = currentMillis;
    
    // Переключаем состояние светодиода
    ledState = !ledState;
    digitalWrite(LED_PIN, ledState);
    
    // Выводим информацию в Serial
    counter++;
    Serial.print("Цикл #");
    Serial.print(counter);
    Serial.print(" | Время: ");
    Serial.print(currentMillis / 1000.0, 2);
    Serial.print(" сек | LED: ");
    Serial.println(ledState ? "ВКЛ" : "ВЫКЛ");
    
    // Каждые 10 циклов выводим статус
    if (counter % 10 == 0) {
      Serial.println("\n--- Плата работает нормально! ---\n");
    }
  }
}

// Функция тестирования всех светодиодов
void testAllLEDs() {
  Serial.println("  Красный светодиод...");
  digitalWrite(LED_RED, LOW);   // Включаем (LOW = включен на nRF52840)
  delay(500);
  digitalWrite(LED_RED, HIGH);  // Выключаем
  delay(200);
  
  Serial.println("  Зелёный светодиод...");
  digitalWrite(LED_GREEN, LOW);
  delay(500);
  digitalWrite(LED_GREEN, HIGH);
  delay(200);
  
  Serial.println("  Синий светодиод...");
  digitalWrite(LED_BLUE, LOW);
  delay(500);
  digitalWrite(LED_BLUE, HIGH);
  delay(200);
  
  Serial.println("  Встроенный светодиод...");
  digitalWrite(LED_PIN, HIGH);
  delay(500);
  digitalWrite(LED_PIN, LOW);
  delay(200);
  
  Serial.println("Тест светодиодов завершён!\n");
}