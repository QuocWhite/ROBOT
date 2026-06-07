/*
 * Input Test — Tất cả input switches & sensors
 *
 * Liệt kê trạng thái real-time của tất cả đầu vào:
 *   - 6 jog switches (D16-D21)
 *   - 3 limit switches CTHT (D22-D24)
 *   - 4 system switches (D25-D28)
 *   - 2 NPN sensors (D29-D30)
 *   - RESETHOME (D31)
 *
 * Serial:
 *   STATUS — in snapshot
 *   MONITOR — bật/tắt chế độ theo dõi real-time (mặc định: bật)
 *   POLL_MS <n> — đặt thời gian poll (mặc định: 200ms)
 */

struct Input {
  uint8_t pin;
  const char* name;
  const char* label;
  int last;
  unsigned long last_change;
  int count;  // số lần thay đổi
};

Input inputs[] = {
  {16, "J1_JOG_L",   "D16 J1 Trái",     HIGH, 0, 0},
  {17, "J1_JOG_R",   "D17 J1 Phải",     HIGH, 0, 0},
  {18, "J2_JOG_L",   "D18 J2 Trái",     HIGH, 0, 0},
  {19, "J2_JOG_R",   "D19 J2 Phải",     HIGH, 0, 0},
  {20, "J3_JOG_L",   "D20 J3 Trái",     HIGH, 0, 0},
  {21, "J3_JOG_R",   "D21 J3 Phải",     HIGH, 0, 0},
  {22, "CTHT1",      "D22 Home J1",     HIGH, 0, 0},
  {23, "CTHT2",      "D23 Home J2",     HIGH, 0, 0},
  {24, "CTHT3",      "D24 Home J3",     HIGH, 0, 0},
  {25, "AUTO_MAN",   "D25 Auto/Man",    HIGH, 0, 0},
  {26, "EMG",        "D26 Emergency",   HIGH, 0, 0},
  {27, "PB_START",   "D27 Start",       HIGH, 0, 0},
  {28, "PB_STOP",    "D28 Stop",        HIGH, 0, 0},
  {29, "CAMBIEN1",   "D29 CBiến 1",     HIGH, 0, 0},
  {30, "CAMBIEN2",   "D30 CBiến 2",     HIGH, 0, 0},
  {31, "RESETHOME",  "D31 ResetHome",   HIGH, 0, 0},
};
const int COUNT = sizeof(inputs) / sizeof(inputs[0]);

const unsigned long DEBOUNCE_US = 5000;  // 5ms software debounce

bool monitoring = true;
unsigned long poll_ms = 200;
unsigned long last_poll = 0;

void setup() {
  for (int i = 0; i < COUNT; i++) {
    pinMode(inputs[i].pin, INPUT_PULLUP);
    inputs[i].last = digitalRead(inputs[i].pin);
    inputs[i].last_change = micros();
  }

  Serial.begin(115200);
  while (!Serial);

  Serial.println(F("\n=== INPUT TEST ==="));
  Serial.println(F("16 inputs: 6 jog, 3 limit, 4 system, 2 sensor, 1 reset"));
  Serial.println(F("LOW = active/pressed, HIGH = inactive/open"));
  Serial.println(F("Commands: STATUS, MONITOR, POLL_MS <n>"));
  printHeader();
  printSnapshot();
}

void loop() {
  handleSerial();

  unsigned long now = millis();
  if (monitoring && now - last_poll >= poll_ms) {
    last_poll = now;
    pollInputs();
  }
}

void pollInputs() {
  bool any_change = false;
  for (int i = 0; i < COUNT; i++) {
    int val = digitalRead(inputs[i].pin);
    unsigned long us = micros();
    if (val != inputs[i].last && (us - inputs[i].last_change) >= DEBOUNCE_US) {
      inputs[i].last = val;
      inputs[i].last_change = us;
      inputs[i].count++;
      any_change = true;
      Serial.print(F("CHANGE "));
      Serial.print(inputs[i].label);
      Serial.print(F(": "));
      Serial.println(val == LOW ? F("ACTIVE  (LOW)") : F("INACTIVE (HIGH)"));
    }
  }
  if (!any_change && (millis() % 2000 < poll_ms)) {
    // periodic heartbeat every 2s even when idle
    static unsigned long last_beat = 0;
    if (millis() - last_beat >= 2000) {
      last_beat = millis();
      for (int i = 0; i < COUNT; i++) printStatusLine(i);
    }
  }
}

void printHeader() {
  Serial.println();
  Serial.println(F("Pin  Name          State  Changes  Info"));
  Serial.println(F("---  ------------  -----  -------  -----------------------------"));
}

void printStatusLine(int i) {
  Serial.print(inputs[i].pin < 100 ? " " : "");
  Serial.print(inputs[i].pin);
  Serial.print(F("  "));
  printPad(inputs[i].name, 12);
  Serial.print(F("  "));
  Serial.print(inputs[i].last == LOW ? "ACTIVE " : "OPEN   ");
  Serial.print(F("  "));
  if (inputs[i].count < 10000) Serial.print(F(" "));
  if (inputs[i].count < 1000)  Serial.print(F(" "));
  if (inputs[i].count < 100)   Serial.print(F(" "));
  if (inputs[i].count < 10)    Serial.print(F(" "));
  Serial.print(inputs[i].count);
  Serial.print(F("  "));
  Serial.println(inputs[i].label);
}

void printSnapshot() {
  Serial.println();
  Serial.println(F("--- Snapshot ---"));
  printHeader();
  for (int i = 0; i < COUNT; i++) printStatusLine(i);
  Serial.println(F("----------------"));
}

void printPad(const char* s, int w) {
  int len = 0;
  for (const char* p = s; *p; p++) len++;
  Serial.print(s);
  for (int i = len; i < w; i++) Serial.print(F(" "));
}

// ===================== SERIAL COMMANDS =====================
void handleSerial() {
  static String buf;
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n') {
      buf.trim();
      String cmd = buf; buf = "";
      if (cmd == "STATUS" || cmd == "status") {
        printSnapshot();
      } else if (cmd == "MONITOR" || cmd == "monitor") {
        monitoring = !monitoring;
        Serial.print(F("MONITOR "));
        Serial.println(monitoring ? F("ON") : F("OFF"));
      } else if (cmd.startsWith("POLL_MS ") || cmd.startsWith("poll_ms ")) {
        unsigned long v = cmd.substring(8).toInt();
        if (v >= 10 && v <= 5000) {
          poll_ms = v;
          Serial.print(F("POLL_MS="));
          Serial.println(poll_ms);
        } else {
          Serial.println(F("POLL_MS must be 10-5000"));
        }
      } else if (cmd == "RESET" || cmd == "reset") {
        for (int i = 0; i < COUNT; i++) inputs[i].count = 0;
        Serial.println(F("COUNTERS_RESET"));
      } else if (cmd == "HELP" || cmd == "help") {
        Serial.println(F("Commands: STATUS, MONITOR, POLL_MS <n>, RESET, HELP"));
      } else {
        Serial.print(F("UNKNOWN: "));
        Serial.println(cmd);
      }
    } else {
      buf += c;
    }
  }
}
