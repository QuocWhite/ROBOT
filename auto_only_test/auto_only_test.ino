/**
 * auto_only_test.ino
 *
 * Overview : auto-mode-only firmware for testing the auto cycle.
 *            Removes manual mode, jog switches, mode switch, MOVEJ/IK commands.
 *            Started by PB_START (D27) or serial "START".
 *            EMG (D26) for emergency stop only.
 *
 * State flow:
 *   SYS_IDLE → (START) → SYS_HOMING → ... → SYS_WAIT_PALLET
 *   → CONV1+CONV2 run → CB2 stops CONV2 → CB1 rising edge → pick
 *   → vacuum → lift → home → place → vacuum off → home → cycle done
 *
 * Pins: see robot_arm_mega.ino for full reference.
 *       Only auto-relevant pins are used here.
 */

#include <Arduino.h>
#include <EEPROM.h>

// ===================== PIN DEFINITIONS =====================
#define J1_STEP 6
#define J1_DIR  7
#define J2_STEP 8
#define J2_DIR  9
#define J3_STEP 10
#define J3_DIR  11
#define J1_ENA  12
#define J2_ENA  14
#define J3_ENA  15
#define CTHT1 22
#define CTHT2 23
#define CTHT3 24
#define CONV1   5
#define CONV2   4
#define BOM     3
#define CAMBIEN1 29
#define CAMBIEN2 30
#define PB_START 27
#define EMG      26

// ===================== CONSTANTS =====================
// Note: pick/place defaults match main firmware.
// Change these via EEPROM or re-upload.
int32_t pick_j1 = 928, pick_j2 = 430, pick_j3 = 673;
int32_t place_j1[10] = {0}, place_j2[10] = {-5}, place_j3[10] = {909};
uint8_t place_count = 1, place_index = 0;
uint16_t batch_size = 1000, order_remaining = 0;
int part_count = 0;

// Timing (per-joint speeds matching main firmware defaults)
uint16_t SPEED_US_J1 = 900;
uint16_t SPEED_US_J2 = 900;
uint16_t SPEED_US_J3 = 900;
const uint16_t HOME_SPEED_US = 700;  // µs/step (homing)
const uint16_t ACCEL_STEPS = 30;
const uint16_t MOVE_SETTLE_MS = 40;
const uint16_t HOME_BACKOFF_J1 = 240;
const uint16_t HOME_BACKOFF_STEPS = 200;
const uint16_t LIFT_REDUCTION_STEPS = 200;
const uint16_t APPROACH_OFFSET = 150;
const uint16_t VACUUM_ON_MS = 500;
const uint16_t VACUUM_OFF_MS = 500;
const uint16_t CONV2_RUN_MS = 1000;
const uint16_t CYCLE_DONE_MS = 300;
const uint16_t WAIT_PALLET_TIMEOUT_MS = 3000;
const uint16_t CONVEYOR1_RUN_TIMEOUT_MS = 3000;

// ===================== STATE MACHINE =====================
enum State {
  ST_IDLE, ST_HOMING,
  ST_RETURN_HOME_J23, ST_BO_J23,
  ST_RETURN_HOME_J1, ST_BO_J1,
  ST_WAIT_PALLET, ST_CONVEYOR1_RUN,
  ST_MOVE_TO_PICK, ST_VACUUM_ON, ST_LIFT_AFTER_PICK,
  ST_MOVE_TO_PLACE, ST_VACUUM_OFF, ST_LIFT_AFTER_PLACE,
  ST_CYCLE_DONE, ST_EJECT_PALLET,
  ST_EMERGENCY
} state = ST_IDLE;

// ===================== GLOBAL STATE =====================
int32_t jpos[3] = {0};
bool jhomed[3] = {0};
bool all_homed = false;
bool vacuum = false;
bool sys_run = false;
bool emergency = false;
bool initial_homing = false;
bool home_before_place = false;
int pick_approach_phase = -1;
int cb1_last = HIGH;
bool cb1_fell = false;
bool pallet_cleared = false;
unsigned long tmr = 0, tdur = 0;

// ===================== DEBOUNCE =====================
struct Deb {
  uint8_t pin; int st, last; unsigned long ms, t;
  void init(uint8_t p, unsigned long m) { pin=p; ms=m; pinMode(p,INPUT_PULLUP); st=digitalRead(p); last=st; t=millis(); }
  int read() {
    int c = digitalRead(pin);
    if (c != last) { t = millis(); last = c; }
    if (millis()-t >= ms) st = c;
    return st;
  }
};
Deb db_start, db_emg;
Deb db_ctht[3];

const uint8_t sp[] = {J1_STEP,J2_STEP,J3_STEP};
const uint8_t dp[] = {J1_DIR,J2_DIR,J3_DIR};
const uint8_t ep[] = {J1_ENA,J2_ENA,J3_ENA};
const uint8_t lp[] = {CTHT1,CTHT2,CTHT3};

void initDeb() {
  db_start.init(PB_START, 50);
  db_emg.init(EMG, 50);
  for (int i=0;i<3;i++) db_ctht[i].init(lp[i], 200);
}

// ===================== STEPPER ENGINE (simplified) =====================
struct Mover {
  bool active;
  bool dir;
  int32_t remain;     // steps remaining in current segment
  int32_t seg;        // steps queued for next segments
  int32_t total;      // total steps (for accel calc)
  int32_t idx;        // step index within this segment
  uint16_t dmin, dus; // min delay, current delay
  unsigned long last;
  uint8_t step_pin, dir_pin;
  bool home_mode;
  uint8_t lim_pin;
  uint8_t skip, deb;
  unsigned long settle;
} m[3] = {{0}};

bool startMove(int j, bool d, int32_t pulses, uint16_t spd, bool home) {
  Mover &mv = m[j];
  if (mv.active) return false;
  if (millis() < mv.settle) return false;
  int32_t run = pulses;
  if (pulses > 0 && !home) {
    if (pulses > 200) { run = 200; pulses -= 200; }
    else pulses = 0;
  } else pulses = 0;
  mv.active = true; mv.dir = d; mv.remain = run; mv.seg = pulses;
  mv.total = run; mv.idx = 0; mv.dmin = spd; mv.dus = spd*3; mv.last = 0;
  mv.home_mode = home; mv.lim_pin = home ? lp[j] : 0;
  mv.skip = 0; mv.deb = 0;
  digitalWrite(ep[j], LOW);
  digitalWrite(dp[j], d);
  return true;
}

void stopAll() { for (int i=0;i<3;i++) { m[i].active=false; m[i].remain=0; m[i].seg=0; } }

int updateMoves() {
  int done = 0;
  unsigned long now = micros();
  for (int j=0;j<3;j++) {
    Mover &mv = m[j];
    if (!mv.active) continue;
    if (now - mv.last < (unsigned long)mv.dus) continue;
    if (mv.home_mode) {
      if (++mv.skip >= 16) {
        mv.skip = 0;
        if (digitalRead(lp[j]) == LOW) {
          if (++mv.deb >= 5) {
            mv.active = false; mv.settle = 0; done |= (1<<j);
            continue;
          }
        } else mv.deb = 0;
      }
    }
    digitalWrite(sp[j], HIGH); delayMicroseconds(3); digitalWrite(sp[j], LOW);
    mv.last = now;
    if (mv.dir == LOW) jpos[j]++; else jpos[j]--;
    if (!mv.home_mode) {
      mv.remain--; mv.idx++;
      int32_t re = ACCEL_STEPS, rs = mv.total - ACCEL_STEPS - 1;
      if (rs < re) rs = re;
      if (mv.idx < re) {
        float t = (float)mv.idx / (float)re;
        mv.dus = mv.dmin*3 - (mv.dmin*2)*t;
      } else if (mv.idx >= rs) {
        float t = (float)(mv.total-1-mv.idx) / (float)ACCEL_STEPS;
        mv.dus = mv.dmin*3 - (mv.dmin*2)*t;
      } else mv.dus = mv.dmin;
      if (mv.remain <= 0) {
        if (mv.seg > 0) {
          int32_t s = min(mv.seg, (int32_t)200);
          mv.remain = s; mv.seg -= s; mv.idx = 0; mv.total = s; mv.dus = mv.dmin*3;
        } else {
          mv.active = false; mv.settle = millis() + MOVE_SETTLE_MS;
          done |= (1<<j);
        }
      }
    }
  }
  return done;
}

bool moveTo(int j, int32_t tgt) {
  if (m[j].active) return false;
  int32_t cur = jpos[j];
  if (tgt == cur) return true;
  bool d = (tgt > cur) ? LOW : HIGH;
  uint32_t p = (tgt > cur) ? (tgt-cur) : (cur-tgt);
  uint16_t spd = (j == 0) ? SPEED_US_J1 : (j == 1) ? SPEED_US_J2 : SPEED_US_J3;
  return startMove(j, d, p, spd, false);
}

// ===================== IK MOVE =====================
struct { bool act; int32_t tgt[3]; int8_t idx; int8_t phase; } ik = {false,{0,0,0},-1,-1};
struct { bool act; int32_t tgt[3]; } pik = {false,{0,0,0}};

void advanceIK();
void onMoveDone(int j);

void onMoveDone(int j) {
  if (ik.act) {
    if (ik.idx < 0) return;
    for (int i=0;i<3;i++) if (m[i].active) return;
    bool more = false;
    for (int i=0;i<3;i++) { if (ik.tgt[i] != jpos[i]) { more=true; break; } }
    if (more) {
      ik.idx = -1;
      if (ik.phase == 0) ik.phase = 1;
      advanceIK();
      return;
    }
    ik.act = false;
    Serial.println("IK_DONE");
    if (pik.act) {
      ik.act = true; ik.idx = -1; ik.phase = -1;
      ik.tgt[0]=pik.tgt[0]; ik.tgt[1]=pik.tgt[1]; ik.tgt[2]=pik.tgt[2];
      pik.act = false; advanceIK();
    } else { runStateMachine(); }
    return;
  }
  runStateMachine();
}

void advanceIK() {
  if (!ik.act) return;
  ik.idx++;
  if (ik.idx == 0) {
    bool moving = false;
    if (ik.phase == 0) {
      if (ik.tgt[0] != jpos[0]) { m[0].settle=0; moveTo(0, ik.tgt[0]); moving = true; }
      if (!moving) { ik.phase = 1; ik.idx = -1; advanceIK(); return; }
    } else {
      int s = (ik.phase == 1) ? 1 : 0;
      for (int i=s;i<3;i++) {
        if (ik.tgt[i] != jpos[i]) { m[i].settle=0; moveTo(i, ik.tgt[i]); moving = true; }
      }
      if (!moving) {
        ik.act = false; Serial.println("IK_DONE");
        if (pik.act) {
          ik.act = true; ik.idx = -1; ik.phase = -1;
          ik.tgt[0]=pik.tgt[0]; ik.tgt[1]=pik.tgt[1]; ik.tgt[2]=pik.tgt[2];
          pik.act = false; advanceIK();
        } else { runStateMachine(); }
      }
    }
  }
}

// ===================== CONVEYOR / PUMP CONTROL =====================
void enableAllDrivers() { digitalWrite(J1_ENA, LOW); digitalWrite(J2_ENA, LOW); digitalWrite(J3_ENA, LOW); }
void disableAllDrivers() { digitalWrite(J1_ENA, HIGH); digitalWrite(J2_ENA, HIGH); digitalWrite(J3_ENA, HIGH); }
void runConv1() { digitalWrite(CONV1, HIGH); }
void stopConv1() { digitalWrite(CONV1, LOW); }
void runConv2() { digitalWrite(CONV2, HIGH); }
void stopConv2() { digitalWrite(CONV2, LOW); }
void pumpOn() { digitalWrite(BOM, HIGH); vacuum = true; }
void pumpOff() { digitalWrite(BOM, LOW); vacuum = false; }
bool isAnyMoverActive() { for (int i=0;i<3;i++) if (m[i].active) return true; return false; }

// ===================== STATE MACHINE =====================
void runStateMachine() {
  if (emergency) { if (state != ST_EMERGENCY) enterState(ST_EMERGENCY); return; }
  if (isAnyMoverActive()) return;
  for (int i=0;i<3;i++) { if (millis() < m[i].settle) return; }

  switch (state) {
    case ST_IDLE:
      break;
    case ST_HOMING:
      initial_homing = true;
      state = ST_RETURN_HOME_J23;
      startMove(1, HIGH, -1, HOME_SPEED_US, true);
      startMove(2, HIGH, -1, HOME_SPEED_US, true);
      break;
    case ST_RETURN_HOME_J23:
      enterState(ST_BO_J23);
      break;
    case ST_BO_J23:
      jhomed[1] = true; jpos[1] = 0;
      jhomed[2] = true; jpos[2] = 0;
      if (initial_homing) {
        enterState(ST_RETURN_HOME_J1);
      } else {
        all_homed = true;
        if (home_before_place) { home_before_place = false; enterState(ST_MOVE_TO_PLACE); }
        else enterState(ST_CYCLE_DONE);
      }
      break;
    case ST_RETURN_HOME_J1:
      enterState(ST_BO_J1);
      break;
    case ST_BO_J1:
      jhomed[0] = true; jpos[0] = 0;
      if (initial_homing) { initial_homing = false; all_homed = true; enterState(ST_IDLE); }
      else enterState(ST_RETURN_HOME_J23);
      break;
    case ST_WAIT_PALLET:
      runConv1(); runConv2();
      if (digitalRead(CAMBIEN2) == LOW) {
        stopConv2(); pallet_cleared = false;
        enterState(ST_CONVEYOR1_RUN);
      } else if (tdur && millis() - tmr >= tdur) {
        pallet_cleared = false;
        enterState(ST_CONVEYOR1_RUN);
      }
      break;
    case ST_CONVEYOR1_RUN:
      // Handled in loop (CB1 edge detection)
      break;
    case ST_MOVE_TO_PICK:
      if (pick_approach_phase == 0) {
        pick_approach_phase = 1;
        ik.act = true; ik.phase = 0; ik.idx = -1;
        ik.tgt[0]=pick_j1; ik.tgt[1]=pick_j2; ik.tgt[2]=pick_j3;
        advanceIK();
      } else {
        pick_approach_phase = -1;
        enterState(ST_VACUUM_ON);
      }
      break;
    case ST_VACUUM_ON:
      break;  // timer handled in loop
    case ST_LIFT_AFTER_PICK:
      home_before_place = true;
      enterState(ST_RETURN_HOME_J1);
      break;
    case ST_MOVE_TO_PLACE:
      enterState(ST_VACUUM_OFF);
      break;
    case ST_VACUUM_OFF:
      break;  // timer handled in loop
    case ST_LIFT_AFTER_PLACE:
      enterState(ST_RETURN_HOME_J1);
      break;
    case ST_CYCLE_DONE:
      break;  // timer handled in loop
    case ST_EJECT_PALLET:
      break;  // timer handled in loop
    case ST_EMERGENCY:
      break;
  }
}

// ===================== ENTER STATE =====================
void enterState(State s) {
  // Stop conveyors when leaving certain states
  switch (state) {
    case ST_CONVEYOR1_RUN: stopConv1(); delay(100); break;
    case ST_WAIT_PALLET: stopConv2(); break;
    case ST_EJECT_PALLET: stopConv2(); break;
    default: break;
  }
  state = s;
  tmr = 0;
  switch (s) {
    case ST_IDLE: sys_run = false; stopConv2(); break;
    case ST_WAIT_PALLET: tmr = millis(); tdur = WAIT_PALLET_TIMEOUT_MS; break;
    case ST_CONVEYOR1_RUN: cb1_last = HIGH; cb1_fell = false; tmr = millis(); tdur = CONVEYOR1_RUN_TIMEOUT_MS; break;
    case ST_HOMING:
      initial_homing = true;
      state = ST_RETURN_HOME_J23;
      startMove(1, HIGH, -1, HOME_SPEED_US, true);
      startMove(2, HIGH, -1, HOME_SPEED_US, true);
      break;
    case ST_RETURN_HOME_J1:
      startMove(0, HIGH, -1, HOME_SPEED_US, true); break;
    case ST_BO_J1:
      startMove(0, LOW, HOME_BACKOFF_J1, HOME_SPEED_US, false); break;
    case ST_RETURN_HOME_J23:
      startMove(1, HIGH, -1, HOME_SPEED_US, true);
      startMove(2, HIGH, -1, HOME_SPEED_US, true); break;
    case ST_BO_J23:
      startMove(1, LOW, HOME_BACKOFF_STEPS, HOME_SPEED_US, false);
      startMove(2, LOW, HOME_BACKOFF_STEPS, HOME_SPEED_US, false); break;
    case ST_MOVE_TO_PICK: {
      enableAllDrivers(); delay(250);
      int a2 = (pick_j2>0) ? max(0L, pick_j2-(int32_t)APPROACH_OFFSET) : min(0L, pick_j2+(int32_t)APPROACH_OFFSET);
      int a3 = (pick_j3>0) ? max(0L, pick_j3-(int32_t)APPROACH_OFFSET) : min(0L, pick_j3+(int32_t)APPROACH_OFFSET);
      if (abs(pick_j2-a2) < 20 && abs(pick_j3-a3) < 20) {
        pick_approach_phase = -1;
        ik.act = true; ik.phase = 0; ik.idx = -1;
        ik.tgt[0]=pick_j1; ik.tgt[1]=pick_j2; ik.tgt[2]=pick_j3;
        advanceIK();
      } else {
        pick_approach_phase = 0;
        ik.act = true; ik.phase = 0; ik.idx = -1;
        ik.tgt[0]=pick_j1; ik.tgt[1]=a2; ik.tgt[2]=a3;
        advanceIK();
      }
      break;
    }
    case ST_VACUUM_ON: tmr = millis(); tdur = VACUUM_ON_MS; pumpOn(); break;
    case ST_VACUUM_OFF: tmr = millis(); tdur = VACUUM_OFF_MS; pumpOff(); break;
    case ST_CYCLE_DONE:
      tmr = millis(); tdur = CYCLE_DONE_MS;
      stopConv2();
      part_count++; place_index++;
      if (place_index >= place_count) { place_index = 0; if (order_remaining > 0) order_remaining--; }
      break;
    case ST_EJECT_PALLET: tmr = millis(); tdur = 1000; runConv2(); break;
    case ST_LIFT_AFTER_PICK: {
      ik.act = true; ik.phase = -1; ik.idx = -1;
      ik.tgt[0]=pick_j1;
      ik.tgt[1]=(pick_j2>0)?max(0,pick_j2-(int32_t)LIFT_REDUCTION_STEPS):min(0,pick_j2+(int32_t)LIFT_REDUCTION_STEPS);
      ik.tgt[2]=(pick_j3>0)?max(0,pick_j3-(int32_t)LIFT_REDUCTION_STEPS):min(0,pick_j3+(int32_t)LIFT_REDUCTION_STEPS);
      advanceIK(); break;
    }
    case ST_MOVE_TO_PLACE: {
      ik.act = true; ik.phase = -1; ik.idx = -1;
      ik.tgt[0]=place_j1[place_index]; ik.tgt[1]=place_j2[place_index]; ik.tgt[2]=place_j3[place_index];
      advanceIK(); break;
    }
    case ST_LIFT_AFTER_PLACE: {
      ik.act = true; ik.phase = -1; ik.idx = -1;
      ik.tgt[0]=place_j1[place_index];
      ik.tgt[1]=(place_j2[place_index]>0)?max(0,place_j2[place_index]-(int32_t)LIFT_REDUCTION_STEPS):min(0,place_j2[place_index]+(int32_t)LIFT_REDUCTION_STEPS);
      ik.tgt[2]=(place_j3[place_index]>0)?max(0,place_j3[place_index]-(int32_t)LIFT_REDUCTION_STEPS):min(0,place_j3[place_index]+(int32_t)LIFT_REDUCTION_STEPS);
      advanceIK(); break;
    }
    case ST_EMERGENCY: stopAll(); break;
    default: break;
  }
}

// ===================== EMERGENCY =====================
void doEmergency() {
  if (emergency) return;
  emergency = true;
  stopAll(); stopConv1(); stopConv2(); pumpOff();
  state = ST_EMERGENCY;
  Serial.println("EMERGENCY_STOP");
}

void doReset() {
  emergency = false;
  ik.act = false; pik.act = false;
  state = ST_IDLE;
  Serial.println("EMERGENCY_RESET");
}

// ===================== SERIAL =====================
void handleSerial() {
  static String buf;
  if (buf.length() > 128) buf = "";
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n') {
      buf.trim();
      String cmd = buf; buf = "";
      if (cmd == "START") {
        if (emergency) { Serial.println("EMERGENCY_ACTIVE"); }
        else if (state == ST_IDLE && all_homed && !sys_run) {
          sys_run = true;
          Serial.println("AUTO_START");
          enterState(ST_WAIT_PALLET);
        } else if (!all_homed) {
          Serial.println("NOT_HOMED");
          enterState(ST_HOMING);
        } else { Serial.println("BUSY"); }
      } else if (cmd == "STOP") {
        sys_run = false; order_remaining = 0;
        enterState(ST_IDLE);
        Serial.println("AUTO_STOP");
      } else if (cmd == "EMG") { doEmergency();
      } else if (cmd == "RESET") { doReset();
      } else if (cmd == "STATUS") { sendStatus();
      } else if (cmd == "GETPOS") { sendPos();
      } else if (cmd.startsWith("BATCH")) {
        uint16_t v = cmd.substring(5).toInt();
        if (v >= 1) batch_size = v;
        Serial.println("BATCH_OK");
      } else if (cmd.startsWith("PLACEN")) {
        uint8_t v = cmd.substring(6).toInt();
        if (v >= 1 && v <= 10) place_count = v;
        if (place_index >= place_count) place_index = 0;
        Serial.println("PLACEN_OK");
      } else if (cmd == "HOME") {
        if (!isAnyMoverActive()) enterState(ST_HOMING);
      } else { Serial.print("UNKNOWN:"); Serial.println(cmd); }
    } else buf += c;
  }
}

void sendStatus() {
  char buf[200];
  snprintf(buf, sizeof(buf), "STATE=%d|HOME=%d|J1P=%ld|J2P=%ld|J3P=%ld|"
    "S1=%d|S2=%d|BT1=%d|BT2=%d|PUMP=%d|EMG=%d|MOV=%d|PC=%d|"
    "BS=%d|BR=%d|PI=%d|PCNT=%d",
    (int)state, all_homed?1:0, jpos[0], jpos[1], jpos[2],
    digitalRead(CAMBIEN1)?1:0, digitalRead(CAMBIEN2)?1:0,
    digitalRead(CONV1), digitalRead(CONV2), vacuum?1:0,
    emergency?1:0, isAnyMoverActive()?1:0, part_count,
    batch_size, order_remaining, place_index, place_count);
  Serial.println(buf);
}

void sendPos() {
  Serial.print("PICK="); Serial.print(pick_j1); Serial.print(",");
  Serial.print(pick_j2); Serial.print(","); Serial.println(pick_j3);
  for (uint8_t i=0;i<place_count;i++) {
    Serial.print("PLACE"); Serial.print(i); Serial.print("=");
    Serial.print(place_j1[i]); Serial.print(",");
    Serial.print(place_j2[i]); Serial.print(","); Serial.println(place_j3[i]);
  }
  Serial.print("PLACEN="); Serial.println(place_count);
  Serial.print("BATCH="); Serial.println(batch_size);
}

// ===================== SETUP =====================
void setup() {
  Serial.begin(115200);
  Serial.println("AUTO_ONLY_TEST_READY");

  // Init pins
  pinMode(J1_STEP, OUTPUT); pinMode(J1_DIR, OUTPUT); digitalWrite(J1_ENA, HIGH); pinMode(J1_ENA, OUTPUT);
  pinMode(J2_STEP, OUTPUT); pinMode(J2_DIR, OUTPUT); digitalWrite(J2_ENA, HIGH); pinMode(J2_ENA, OUTPUT);
  pinMode(J3_STEP, OUTPUT); pinMode(J3_DIR, OUTPUT); digitalWrite(J3_ENA, HIGH); pinMode(J3_ENA, OUTPUT);
  pinMode(CONV1, OUTPUT); pinMode(CONV2, OUTPUT); pinMode(BOM, OUTPUT);
  digitalWrite(CONV1, LOW); digitalWrite(CONV2, LOW); digitalWrite(BOM, LOW);

  // Let power stabilize before any motor movement
  delay(500);

  initDeb();

  // Auto-home on startup
  Serial.println("HOMING...");
  enterState(ST_HOMING);
}

// ===================== LOOP =====================
void loop() {
  static unsigned long last_status = 0;
  int done = updateMoves();
  for (int j=0;j<3;j++) if (done & (1<<j)) onMoveDone(j);

  // EMG check
  bool emg_now = db_emg.read() == HIGH;
  static bool was_emg = false;
  if (emg_now && !was_emg) { doEmergency(); was_emg = true; }
  else if (!emg_now && was_emg) { doReset(); was_emg = false; }

  // Handle serial commands
  handleSerial();

  // Handle per-loop state machine operations (edge detection, timers)
  switch (state) {
    case ST_CONVEYOR1_RUN: {
      runConv1();
      int cb1 = digitalRead(CAMBIEN1);
      if (!cb1_fell) {
        if (cb1_last == HIGH && cb1 == LOW) cb1_fell = true;
      } else {
        if (cb1_last == LOW && cb1 == HIGH) {
          enterState(ST_MOVE_TO_PICK);
          break;
        }
      }
      cb1_last = cb1;
      if (tdur && millis() - tmr >= tdur) enterState(ST_MOVE_TO_PICK);
      break;
    }
    case ST_VACUUM_ON:
      if (tdur && millis() - tmr >= tdur) enterState(ST_LIFT_AFTER_PICK);
      break;
    case ST_VACUUM_OFF:
      if (tdur && millis() - tmr >= tdur) enterState(ST_LIFT_AFTER_PLACE);
      break;
    case ST_CYCLE_DONE:
      if (tdur && millis() - tmr >= tdur) enterState(ST_EJECT_PALLET);
      break;
    case ST_EJECT_PALLET:
      if (tdur && millis() - tmr >= tdur) {
        pallet_cleared = true;
        stopConv2();
        enterState(ST_WAIT_PALLET);
      }
      break;
    default: break;
  }

  // Run state machine when no movers active (timer/conveyor transitions)
  if (!isAnyMoverActive()) runStateMachine();

  // Periodic status
  if (millis() - last_status >= 500) {
    last_status = millis();
    sendStatus();
  }

  // Start button (only respond when idle, matching serial "START")
  if (db_start.read() == LOW && state == ST_IDLE && all_homed && !sys_run && !emergency) {
    sys_run = true;
    enterState(ST_WAIT_PALLET);
  }
}
