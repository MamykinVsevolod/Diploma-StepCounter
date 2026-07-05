#define BUTTON_PIN 2

void setup() {
  pinMode(LED_BUILTIN, OUTPUT);
  pinMode(BUTTON_PIN, INPUT_PULLUP);
}

void loop() {
  // Читаем состояние кнопки
  bool buttonPressed = (digitalRead(BUTTON_PIN) == LOW);
  
  if (buttonPressed) {
    // Кнопка нажата - светодиод горит
    digitalWrite(LED_BUILTIN, LOW);
  } else {
    // Кнопка не нажата - светодиод не горит
    digitalWrite(LED_BUILTIN, HIGH);
  }
  
  delay(50);
}
