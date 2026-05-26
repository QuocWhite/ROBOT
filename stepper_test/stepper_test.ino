/*
 * Stepper Motor Test — Serial commands
 * J1(D6,D7)  J2(D8,D9)  J3(D10,D11)
 *
 * Commands:
 *   1f=J1 fwd  1b=J1 bwd  1h=J1 home  1s=J1 stop
 *   2f=J2 fwd  2b=J2 bwd  2h=J2 home  2s=J2 stop
 *   3f=J3 fwd  3b=J3 bwd  3h=J3 home  3s=J3 stop
 */

const uint8_t J1_STEP = 6,  J1_DIR  = 7,  J1_ENA = 12;
const uint8_t J2_STEP = 8,  J2_DIR  = 9,  J2_ENA = 14;
const uint8_t J3_STEP = 10, J3_DIR  = 11, J3_ENA = 15;

const uint8_t CTHT1 = 22, CTHT2 = 23, CTHT3 = 24;

const uint8_t step_pins[] = {J1_STEP, J2_STEP, J3_STEP};
const uint8_t dir_pins[]  = {J1_DIR, J2_DIR, J3_DIR};
const uint8_t ena_pins[]  = {J1_ENA, J2_ENA, J3_ENA};
const uint8_t lim_pins[]  = {CTHT1, CTHT2, CTHT3};

const uint16_t SPEED_US = 500;
const uint16_t HOME_SPEED_US = 350;
const uint16_t HOME_BACKOFF = 200;

struct {
  bool active;  uint8_t joint;  bool dir;
  int32_t remaining;  int32_t lim_debounce;
  bool home_mode;  uint32_t last_us;
} m;

void enable(uint8_t j) { digitalWrite(ena_pins[j], LOW); }
void disable(uint8_t j) { digitalWrite(ena_pins[j], HIGH); }

void step(uint8_t j) { digitalWrite(step_pins[j], HIGH); delayMicroseconds(3); digitalWrite(step_pins[j], LOW); }

bool start(uint8_t j, bool d, int32_t pulses, bool home) {
  if (m.active) return false;
  m.active = true; m.joint = j; m.dir = d; m.remaining = pulses;
  m.lim_debounce = 0; m.home_mode = home; m.last_us = 0;
  digitalWrite(dir_pins[j], d); enable(j);
  return true;
}

void stop() {
  if (m.active) { m.active = false; disable(m.joint); }
}

void tick() {
  if (!m.active) return;
  if (micros() - m.last_us < (m.home_mode ? HOME_SPEED_US : SPEED_US)) return;

  if (m.home_mode) {
    if (digitalRead(lim_pins[m.joint]) == LOW) {
      if (++m.lim_debounce >= 10) { stop(); Serial.println("HOME hit"); return; }
    } else { m.lim_debounce = 0; }
  }

  step(m.joint); m.last_us = micros();

  if (!m.home_mode && --m.remaining <= 0) { stop(); Serial.println("DONE"); }
}

void setup() {
  for (int i = 0; i < 3; i++) {
    pinMode(step_pins[i], OUTPUT); digitalWrite(step_pins[i], LOW);
    pinMode(dir_pins[i], OUTPUT);
    pinMode(ena_pins[i], OUTPUT); disable(i);
    pinMode(lim_pins[i], INPUT_PULLUP);
  }
  Serial.begin(115200); while (!Serial);
  Serial.println("\n=== STEPPER TEST ===");
  Serial.println("  1f=fwd  1b=bwd  1h=home  1s=stop");
  Serial.println("  2f=fwd  2b=bwd  2h=home  2s=stop");
  Serial.println("  3f=fwd  3b=bwd  3h=home  3s=stop");
}

String buf;
void loop() {
  tick();

  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n') {
      if (buf.length() >= 2) {
        uint8_t j = buf[0] - '1';
        char cmd = buf[1];
        if (j <= 2) {
          stop();
          if (cmd == 'f') start(j, LOW, 700, false);
          else if (cmd == 'b') start(j, HIGH, 700, false);
          else if (cmd == 'h') start(j, LOW, -1, true);
          else if (cmd == 's') stop();
        }
      }
      buf = "";
    } else {
      buf += c;
    }
  }
}
