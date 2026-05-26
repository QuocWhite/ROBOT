/*
 * Limit Switch Test — CTHT1(D22), CTHT2(D23), CTHT3(D24)
 * NO → GND, INPUT_PULLUP.  LOW = triggered (switch pressed).
 * Serial prints state changes.
 */

const uint8_t CTHT1 = 22;
const uint8_t CTHT2 = 23;
const uint8_t CTHT3 = 24;

const uint8_t pins[] = {CTHT1, CTHT2, CTHT3};
const char*   names[] = {"CTHT1 (D22)", "CTHT2 (D23)", "CTHT3 (D24)"};
const int     COUNT = 3;

int last[3] = {HIGH, HIGH, HIGH};

void setup() {
  for (int i = 0; i < COUNT; i++) pinMode(pins[i], INPUT_PULLUP);

  Serial.begin(115200);
  while (!Serial);

  Serial.println("\n=== LIMIT SWITCH TEST ===");
  Serial.println("  CTHT1(D22)  CTHT2(D23)  CTHT3(D24)");
  Serial.println("  Press a switch to trigger (LOW = pressed)");
  Serial.println("  Initial states:");
  for (int i = 0; i < COUNT; i++) {
    int val = digitalRead(pins[i]);
    last[i] = val;
    Serial.print("  "); Serial.print(names[i]);
    Serial.print(": "); Serial.println(val == LOW ? "PRESSED" : "OPEN");
  }
  Serial.println("\nWaiting for changes...");
}

void loop() {
  for (int i = 0; i < COUNT; i++) {
    int val = digitalRead(pins[i]);
    if (val != last[i]) {
      delay(50);
      val = digitalRead(pins[i]);
      if (val != last[i]) {
        last[i] = val;
        Serial.print(names[i]);
        Serial.print(": ");
        Serial.println(val == LOW ? "PRESSED (LOW)" : "RELEASED (HIGH)");
      }
    }
  }
  delay(1000);
}
