/*
 * All Pin Input Test
 * Touch each pin with GND to test (INPUT_PULLUP = default HIGH).
 * Skips D0(RX) D1(TX) — used by Serial.
 */

void setup() {
  Serial.begin(115200);
  while (!Serial);

  for (int pin = 2; pin <= 53; pin++) {
    pinMode(pin, INPUT_PULLUP);
  }

  Serial.println("Input Test Ready");
  Serial.println("Touch any pin with GND to see it below");
  Serial.println("");
}

void loop() {
  for (int pin = 2; pin <= 53; pin++) {
    if (digitalRead(pin) == LOW) {
      Serial.print("LOW (touched): D");
      Serial.println(pin);
      delay(500);
    }
  }
}
