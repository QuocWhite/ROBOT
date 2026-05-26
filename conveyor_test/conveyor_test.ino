/*
 * Conveyor Test — coordinated CONV1 + CONV2 with pick + pallet logic
 *
 * Flow:
 *   1. START → both CONV1 and CONV2 run
 *   2. CB2 LOW = pallet detected → CONV2 stop
 *   3. CB1 edge-detect (fall→rise) = object at pick position
 *      → CONV1 stop → simulate robot pick 3s → CONV1 resume
 *   4. After 2 picks → CONV2 runs to eject full pallet
 *      → CB2 HIGH (pallet clears) → CONV2 keeps running
 *      → CB2 LOW (new pallet arrives) → CONV2 stop
 *
 *   D5  = CONV1 (HIGH=run)
 *   D4  = CONV2 (HIGH=run)
 *   D29 = CB1   (LOW=detect)
 *   D30 = CB2   (LOW=detect)
 *
 * Serial commands:
 *   START  — begin coordinated cycle
 *   STOP   — stop both conveyors, reset
 *   STAT   — print status
 */

const uint8_t CONV1 = 5;
const uint8_t CONV2 = 4;
const uint8_t CB1   = 29;
const uint8_t CB2   = 30;

const uint16_t PICK_SIM_MS = 3000;
const uint8_t  PICKS_PER_PALLET = 2;

// --- CONV2 state ---
// FREE      : running, no pallet yet
// STOP      : CB2 LOW → stopped, waiting for picks
// EJECT_CLR : 2 picks done → running, wait for CB2 HIGH (pallet clears)
// EJECT_FIND: CB2 HIGH → keep running, wait for CB2 LOW (new pallet)
enum C2State { C2_FREE, C2_STOP, C2_EJECT_CLR, C2_EJECT_FIND };
C2State c2_state = C2_FREE;

bool conv1_running = false;
bool conv2_running = false;

// --- CB1 edge detection ---
bool cb1_last = HIGH;
bool cb1_fell = false;

// --- Pick simulation ---
bool picking = false;
uint32_t pick_start_ms = 0;

// --- Eject state tracking ---
uint8_t pick_count = 0;
bool running = false;


void conv1_run()  { digitalWrite(CONV1, HIGH); conv1_running = true; }
void conv1_stop() { digitalWrite(CONV1, LOW);  conv1_running = false; }
void conv2_run()  { digitalWrite(CONV2, HIGH); conv2_running = true; }
void conv2_stop() { digitalWrite(CONV2, LOW);  conv2_running = false; }

void start_both() {
  conv1_run();
  conv2_run();
  c2_state = C2_FREE;
  cb1_last = HIGH;
  cb1_fell = false;
  picking = false;
  pick_count = 0;
  running = true;
  Serial.println("START — both conveyors running");
}

void stop_both() {
  conv1_stop();
  conv2_stop();
  c2_state = C2_FREE;
  running = false;
  picking = false;
  cb1_fell = false;
  pick_count = 0;
  Serial.println("STOP — reset");
}

void report() {
  bool c1 = digitalRead(CB1);
  bool c2 = digitalRead(CB2);
  const char* cs = c2_state == C2_FREE       ? "FREE" :
                   c2_state == C2_STOP       ? "STOP" :
                   c2_state == C2_EJECT_CLR  ? "EJC" :
                   c2_state == C2_EJECT_FIND ? "EJF" : "?";
  Serial.print("CB1="); Serial.print(c1 == LOW ? 1 : 0);
  Serial.print(" CB2="); Serial.print(c2 == LOW ? 1 : 0);
  Serial.print(" C1="); Serial.print(conv1_running ? 1 : 0);
  Serial.print(" C2="); Serial.print(conv2_running ? 1 : 0);
  Serial.print(" C2S="); Serial.print(cs);
  Serial.print(" PICKING="); Serial.print(picking ? 1 : 0);
  Serial.print(" PCNT="); Serial.print(pick_count);
  Serial.println();
}

void process_cmd() {
  if (!Serial.available()) return;
  String cmd = Serial.readStringUntil('\n');
  cmd.trim();
  if (cmd == "START") { if (!running) start_both(); }
  else if (cmd == "STOP") { stop_both(); }
  else if (cmd == "STAT") { report(); }
}

void setup() {
  pinMode(CONV1, OUTPUT); pinMode(CONV2, OUTPUT);
  pinMode(CB1, INPUT_PULLUP); pinMode(CB2, INPUT_PULLUP);
  conv1_stop(); conv2_stop();

  Serial.begin(115200);
  while (!Serial);

  Serial.println(F("========================================"));
  Serial.println(F("  CONVEYOR TEST — coordinated CONV1+CONV2"));
  Serial.println(F("  D5=CONV1  D4=CONV2  D29=CB1  D30=CB2"));
  Serial.println(F(""));
  Serial.println(F("  Flow:"));
  Serial.println(F("  1. Both conveyors run"));
  Serial.println(F("  2. CB2 LOW → CONV2 stop (pallet ready)"));
  Serial.println(F("  3. CB1 fall→rise → CONV1 stop, pick 3s, resume"));
  Serial.println(F("  4. After 2 picks → CONV2 eject → CB2 clear → CB2 arrive → stop"));
  Serial.println(F("  Commands: START  STOP  STAT"));
  Serial.println(F("========================================"));
  report();
}

void loop() {
  process_cmd();
  if (!running) { delay(10); return; }

  bool cb1_now = digitalRead(CB1);
  bool cb2_now = digitalRead(CB2);

  // ========== CONV2 STATE MACHINE ==========
  switch (c2_state) {
    case C2_FREE:
      if (cb2_now == LOW) {
        conv2_stop();
        c2_state = C2_STOP;
        pick_count = 0;
        Serial.println("CB2 LOW — pallet arrived, CONV2 STOP");
      }
      break;

    case C2_STOP:
      break;

    case C2_EJECT_CLR:
      if (cb2_now == HIGH) {
        c2_state = C2_EJECT_FIND;
        Serial.println("CB2 HIGH — pallet cleared, searching for next...");
      }
      break;

    case C2_EJECT_FIND:
      if (cb2_now == LOW) {
        conv2_stop();
        c2_state = C2_STOP;
        pick_count = 0;
        Serial.println("CB2 LOW — new pallet found, CONV2 STOP");
      }
      break;
  }

  // ========== CB1 EDGE DETECT + PICK SIMULATION ==========
  if (!picking && conv1_running) {
    if (!cb1_fell) {
      if (cb1_last == HIGH && cb1_now == LOW) {
        cb1_fell = true;
        Serial.println("CB1 FALL — object approaching pick position...");
      }
    } else {
      if (cb1_last == LOW && cb1_now == HIGH) {
        conv1_stop();
        cb1_fell = false;
        picking = true;
        pick_start_ms = millis();
        Serial.println("CB1 RISE — object at pick position, CONV1 STOP");
        Serial.println("PICK_START — simulating 3s pick...");
      }
    }
  }
  cb1_last = cb1_now;

  if (picking && millis() - pick_start_ms >= PICK_SIM_MS) {
    picking = false;
    pick_count++;
    Serial.print("PICK_DONE — pick #"); Serial.println(pick_count);

    if (c2_state == C2_STOP && pick_count >= PICKS_PER_PALLET) {
      conv2_run();
      c2_state = C2_EJECT_CLR;
      pick_count = 0;
      Serial.println("PALLET FULL — CONV2 ejecting, wait for CB2 clear...");
    }

    conv1_run();
    Serial.println("CONV1 RESUME");
  }

  delay(10);
}
