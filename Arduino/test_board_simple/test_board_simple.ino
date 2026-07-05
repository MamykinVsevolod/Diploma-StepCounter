/*
 * МАКСИМАЛЬНО ПРОСТОЙ ТЕСТ ПЛАТЫ
 * Seeed XIAO nRF52840
 * 
 * Что делает:
 * - Мигает встроенным светодиодом
 * - Выводит сообщения в Serial Monitor
 * 
 * Как использовать:
 * 1. Загрузите скетч на плату
 * 2. Откройте Serial Monitor (115200 baud)
 * 3. Если видите мигающий светодиод и сообщения - плата работает!
 */
#include <Adafruit_TinyUSB.h>
void setup() {
  // Запускаем Serial
  Serial.begin(115200);
  delay(2000);  // Ждём 2 секунды для подключения Serial Monitor
  
  // Настраиваем встроенный светодиод
  pinMode(LED_BUILTIN, OUTPUT);
  
  // Приветствие
  Serial.println("\n=============================");
  Serial.println("ТЕСТ ПЛАТЫ XIAO nRF52840");
  Serial.println("=============================");
  Serial.println("Плата работает!");
  Serial.println("Светодиод должен мигать...\n");
}

void loop() {
  // Включаем светодиод
  digitalWrite(LED_BUILTIN, HIGH);
  Serial.println("LED: ВКЛ");
  delay(500);
  
  // Выключаем светодиод
  digitalWrite(LED_BUILTIN, LOW);
  Serial.println("LED: ВЫКЛ");
  delay(500);
}