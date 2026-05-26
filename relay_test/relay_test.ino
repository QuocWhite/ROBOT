/*
 * Relay Test — BT1(D5), BT2(D4), BOM(D3)
 * Commands:  1=BT1 toggle, 2=BT2 toggle, 3=BOM toggle
 *            0=all OFF,    9=all ON,     a=auto test
 */

const uint8_t BT1 = 5;
const uint8_t BT2 = 4;
const uint8_t BOM = 3;

const uint8_t pins[] = {BT1, BT2, BOM};
const char*   names[] = {"BT1 (D5)", "BT2 (D4)", "BOM (D3)"};
const int     COUNT = 3;

void all_off() { for (int i = 0; i < COUNT; i++) digitalWrite(pins[i], LOW); }
void all_on()  { for (int i = 0; i < COUNT; i++) digitalWrite(pins[i], HIGH); }

void toggle(uint8_t pin) {
  digitalWrite(pin, !digitalRead(pin));
}

void status() {
  for (int i = 0; i < COUNT; i++) {
    Serial.print(names[i]);
    Serial.print(": ");
    Serial.println(digitalRead(pins[i]) == HIGH ? "ON" : "OFF");
  }
}

void setup() {
  for (int i = 0; i < COUNT; i++) {
    pinMode(pins[i], OUTPUT);
    digitalWrite(pins[i], LOW);
  }

  Serial.begin(115200);
  while (!Serial);

  Serial.println("\n=== RELAY TEST ===");
  Serial.println("  BT1(D5)  BT2(D4)  BOM(D3)  HIGH=ON");
  Serial.println("  1=BT1    2=BT2    3=BOM   (toggle)");
  Serial.println("  0=all OFF  9=all ON  a=auto test");
  Serial.println("");
  status();
}

void loop() {
  while (Serial.available()) {
    char c = Serial.read();
    switch (c) {
      case '1': toggle(BT1); break;
      case '2': toggle(BT2); break;
      case '3': toggle(BOM); break;
      case '0': all_off();   break;
      case '9': all_on();    break;
      case 'a': case 'A':
        Serial.println("\n--- Auto Test ---");
        for (int i = 0; i < COUNT; i++) {
          Serial.print(names[i]); Serial.println(" ON 2s");
          digitalWrite(pins[i], HIGH);
          delay(2000);
          digitalWrite(pins[i], LOW);
        }
        Serial.println("Auto test done.");
        status();
        return;
      default: return;
    }
    status();
  }
}
