/*
 * Robot Arm Control - Arduino Mega 2560 (Mega Mini compatible)
 * Replacement for Mitsubishi FX3U-32WT PLC
 *
 * Controls: 3-joint stepper robot arm (TB6600), 2 conveyors, vacuum pump
 * Communication: Serial (115200 baud) to Python HMI
 *
 * TB6600 wiring (common cathode - 5V logic):
 *   Arduino pin  -> TB6600 PUL+  (PUL- -> GND)
 *   Arduino pin  -> TB6600 DIR+  (DIR- -> GND)
 *   Arduino pin  -> TB6600 ENA+  (ENA- -> GND)
 *     HIGH = driver disabled (motor free, no heat)
 *     LOW  = driver enabled  (normal operation)
 *   ENA pins: J1=D12, J2=D14(A0), J3=D15(A1)
 *
 * Relay for 2 conveyor motors (active HIGH) + vacuum pump:
 *   Conveyors: HIGH = run (relay ON), LOW = stop (relay OFF)
 *   Pump: HIGH = ON, LOW = OFF
 *   No direction control (fixed by wiring)
 */

#include <EEPROM.h>

// ===================== EEPROM ADDRESS MAP =====================
#define EEPROM_MAGIC      0xAE
#define EE_ADDR_MAGIC     0
#define EE_ADDR_PICK_J1   1
#define EE_ADDR_PICK_J2   5
#define EE_ADDR_PICK_J3   9
#define EE_ADDR_PLACE_CNT 13
#define EE_ADDR_PLACE_J1  16
#define EE_ADDR_PLACE_J2  56
#define EE_ADDR_PLACE_J3  96

// Speed config EEPROM (persist across reboots)
#define EE_ADDR_SPEED_J1  136
#define EE_ADDR_SPEED_J2  138
#define EE_ADDR_SPEED_J3  140
#define EE_ADDR_AUTO_RESUME 232  // 1 byte: 0x01 = auto running, 0x00 = stopped

static void saveConfig();
static void loadConfig();

// ===================== PIN MAPPING =====================
// --- Stepper Motors (TB6600) ---
const uint8_t J1_STEP = 6;
const uint8_t J1_DIR  = 7;
const uint8_t J2_STEP = 8;
const uint8_t J2_DIR  = 9;
const uint8_t J3_STEP = 10;
const uint8_t J3_DIR  = 11;
const uint8_t J1_ENA  = 12;
const uint8_t J2_ENA  = 14;
const uint8_t J3_ENA  = 15;

// --- Jog Control Switches (manual hand switches, NO -> GND) ---
// step1left = twist left  = J1 goes toward Conveyor 1
const uint8_t J1_JOG_L = 16;
// step1right = twist right = J1 goes toward Conveyor 2
const uint8_t J1_JOG_R = 17;
const uint8_t J2_JOG_L = 18;
const uint8_t J2_JOG_R = 19;
const uint8_t J3_JOG_L = 20;
const uint8_t J3_JOG_R = 21;  // D20(SDA), D21(SCL) — OK as digital inputs on Mega

// --- Limit Switches / Home Sensors (công tắc hành trình, NO -> GND) ---
const uint8_t CTHT1 = 22;
const uint8_t CTHT2 = 23;
const uint8_t CTHT3 = 24;

// If you only have 1 shared limit switch, wire NC -> GND to one CTHT pin
// and change `home_lim_pins[]` below to use that pin for all 3 joints.

// --- System Inputs (INPUT_PULLUP) ---
const uint8_t AUTO_MAN   = 25;
const uint8_t EMG        = 26;
const uint8_t PB_START   = 27;
const uint8_t PB_STOP    = 28;
const uint8_t CAMBIEN1   = 29;
const uint8_t CAMBIEN2   = 30;
const uint8_t RESETHOME  = 31;

// --- Conveyor Motors (Relay, active HIGH) ---
// HIGH = relay ON = conveyor runs, LOW = relay OFF = stops
// No direction control (wired fixed direction)
const uint8_t CONV1 = 5;
const uint8_t CONV2 = 4;

// --- Vacuum Pump (via 5V relay -> 24V relay) ---
// Pin D3 (relay)
const uint8_t BOM = 3;

// ===================== CONFIGURATION =====================
// Pick position (single, signed)
int32_t pick_j1 = 970;
int32_t pick_j2 = 440;
int32_t pick_j3 = 660;

// Place positions array — supports multi-place per pallet (up to 10)
#define MAX_PLACES 10
int32_t place_j1[MAX_PLACES] = {0};
int32_t place_j2[MAX_PLACES] = {109};
int32_t place_j3[MAX_PLACES] = {827};
uint8_t place_count = 1;
uint8_t place_index = 0;



// Speed (microseconds between steps — lower = faster)
// Configurable via SPEEDJ1/J2/J3 serial commands, saved to EEPROM
uint16_t SPEED_US_J1 = 900;
uint16_t SPEED_US_J2 = 900;
uint16_t SPEED_US_J3 = 900;
uint16_t HOME_SPEED_US = 700;
uint16_t JOG_SPEED_US = 700;

// Disable ENA (cut motor current) after this many ms of inactivity
const uint16_t MOTOR_IDLE_TIMEOUT_MS = 200;

// Acceleration profile: ramp speed over this many steps (trapezoidal)
const uint16_t ACCEL_STEPS = 60;
// Settle delay between consecutive joint moves (ms)
const uint16_t MOVE_SETTLE_MS = 100;

// Approach offset: arm goes above pick position by this many steps, then descends
const int16_t APPROACH_OFFSET = 150;

// Jog direction mapping (JOG_L switch = LEFT direction)
const bool JOG_LEFT_DIR  = LOW;
const bool JOG_RIGHT_DIR = HIGH;

// Home direction per joint (move until CTHT triggers)
const bool DIR_HOME[] = {HIGH, HIGH, HIGH};

// Conveyor direction (relay: ON/OFF only, direction is cosmetic/HMI display)
bool conv1_dir_fwd = true;
bool conv2_dir_fwd = true;

void conv1_run()  { digitalWrite(CONV1, HIGH); }
void conv1_stop() { digitalWrite(CONV1, LOW); }
void conv2_run()  { digitalWrite(CONV2, HIGH); }
void conv2_stop() { digitalWrite(CONV2, LOW); }

// Backoff steps after hitting home limit
const uint16_t HOME_BACKOFF_STEPS = 200;
const uint16_t HOME_BACKOFF_J1 = 240;

// Lift steps after pick: J2 and J3 reduce by this amount (move arm up)
const int16_t LIFT_REDUCTION_STEPS = 200;

// Joint soft limits (steps from home). Calibrate for your mechanical range.
// MOVEJ commands beyond these limits will be rejected.
// J2 (shoulder) has tighter limits to avoid link collision.
const int32_t JOINT_MIN[] = {-10000, -500, -4000};
const int32_t JOINT_MAX[] = {10000, 2000, 4000};

// ===================== KINEMATICS PARAMETERS =====================
// DH-based forward & inverse kinematics for 3-DOF arm.
// Link lengths (cm) from design report (L1-L4, d).
const float KIN_D1 = 12.5;   // L1 = base height
const float KIN_A2 = 14.0;   // L2 = upper arm
const float KIN_A3 = 14.0;   // L3 = forearm
const float KIN_A4 = 4.5;    // L4 = tool length
const float KIN_A5 = 2.5;    // tool Z offset (not in doc, measured from robot)

// Calibration: steps per degree and home offset (deg) for each joint.
// Calculated: 200 motor steps/rev × 4 microsteps × 4:1 reduction / 360 = 8.889
float kin_spd[3] = {8.889, 8.889, 8.889};
float kin_hoff[3] = {0.0, 0.0, 0.0};
#define EE_ADDR_CALIB 200  // EEPROM address for calibration data (24 bytes)

// Forward kinematics: joint steps → (x, y, z) cm. Returns false if unreachable.
static bool forwardKinematics(int32_t j1, int32_t j2, int32_t j3, float &x, float &y, float &z) {
  float t1 = (j1 / kin_spd[0] + kin_hoff[0]) * DEG_TO_RAD;
  float t2 = (j2 / kin_spd[1] + kin_hoff[1]) * DEG_TO_RAD;
  float t3 = (j3 / kin_spd[2] + kin_hoff[2]) * DEG_TO_RAD;
  float c1 = cos(t1), s1 = sin(t1);
  float c2 = cos(t2), s2 = sin(t2);
  float c23 = cos(t2 + t3), s23 = sin(t2 + t3);
  float r = KIN_A2 * c2 + KIN_A3 * c23 + KIN_A4;
  x = c1 * r;
  y = s1 * r;
  z = KIN_A2 * s2 + KIN_A3 * s23 + (KIN_D1 - KIN_A5);
  return true;
}

// Inverse kinematics: (x, y, z) cm → joint steps. Returns false if unreachable.
static bool inverseKinematics(float x, float y, float z, int32_t &j1, int32_t &j2, int32_t &j3) {
  float t1 = atan2(y, x);
  float rp = sqrt(x * x + y * y) - KIN_A4;
  float zp = z - (KIN_D1 - KIN_A5);
  float d2 = rp * rp + zp * zp;
  float a2s = KIN_A2 * KIN_A2, a3s = KIN_A3 * KIN_A3;
  float c3 = (d2 - a2s - a3s) / (2.0 * KIN_A2 * KIN_A3);
  if (c3 < -1.0 || c3 > 1.0) return false;
  float t3 = acos(c3);
  float k1 = KIN_A2 + KIN_A3 * cos(t3);
  float k2 = KIN_A3 * sin(t3);
  float t2 = atan2(zp * k1 - rp * k2, rp * k1 + zp * k2);
  j1 = round((t1 * RAD_TO_DEG - kin_hoff[0]) * kin_spd[0]);
  j2 = round((t2 * RAD_TO_DEG - kin_hoff[1]) * kin_spd[1]);
  j3 = round((t3 * RAD_TO_DEG - kin_hoff[2]) * kin_spd[2]);
  if (j1 < JOINT_MIN[0] || j1 > JOINT_MAX[0]) return false;
  if (j2 < JOINT_MIN[1] || j2 > JOINT_MAX[1]) return false;
  if (j3 < JOINT_MIN[2] || j3 > JOINT_MAX[2]) return false;
  return true;
}

// Multi-move state for IK sequential moves
struct {
  bool active;
  int32_t targets[3];
  int8_t joint_idx;
  bool suppress_ik_done;
} ik_move = {false, {0, 0, 0}, -1, false};

// Pending ik_move after reaching home (for MOVEJ/MOVEXYZ homing-first)
struct {
  bool active;
  int32_t targets[3];
} pending_ik = {false, {0, 0, 0}};

static void advanceIKMove();

// Timers (milliseconds)
const uint32_t VACUUM_ON_DELAY_MS  = 500;
const uint32_t VACUUM_OFF_DELAY_MS = 500;
const uint32_t CONVEYOR2_RUN_MS    = 1000;
const uint32_t DOUBLE_CLICK_MS     = 600;
const uint32_t CONV1_RUN_TIMEOUT_MS = 8000;
const uint32_t WAIT_PALLET_TIMEOUT_MS = 8000;

// ===================== STATE MACHINE =====================
enum SystemState {
  SYS_IDLE, SYS_HOMING, SYS_CONVEYOR1_RUN,
  SYS_MOVE_TO_PICK, SYS_VACUUM_ON,
  SYS_LIFT_AFTER_PICK,
  SYS_MOVE_TO_PLACE,
  SYS_VACUUM_OFF, SYS_LIFT_AFTER_PLACE, SYS_CONVEYOR2_RUN,
  SYS_RETURN_HOME_J1, SYS_BACKOFF_J1,
  SYS_RETURN_HOME_J23, SYS_BACKOFF_J23,
  SYS_CYCLE_DONE, SYS_EJECT_PALLET, SYS_WAIT_PALLET,
  SYS_EMERGENCY, SYS_MANUAL
};

enum JointIndex { JOINT_1, JOINT_2, JOINT_3 };

// ===================== GLOBAL STATE =====================
SystemState state = SYS_IDLE;
bool system_running = false;
bool auto_mode = false;
bool mode_override = false;
bool all_homed = false;
bool emergency = false;
int32_t joint_pos[3] = {0, 0, 0};
bool joint_homed[3] = {false, false, false};
uint32_t timer_start = 0;
uint32_t timer_duration = 0;
bool vacuum_on = false;
uint32_t part_count = 0;

bool cb1_last = HIGH;
bool cb1_fell = false;
bool cb1_detected = false;
bool cb1_last_global = HIGH;
bool initial_homing = true; // true = initial homing (→SYS_IDLE), false = cycle return-home (→SYS_CYCLE_DONE)
bool home_before_place = false; // true = after lift, home to confirm position before moving to place
int8_t pick_approach_phase = -1; // -1=direct, 0=approach above, 1=descend to pick
bool pallet_cleared = false; // true = CB2 went HIGH (old pallet ejected), waiting for LOW (new pallet)

// Single-joint homing state (for systems with 1 shared limit switch)
int8_t home_single_joint = -1;   // -1 = none, 0/1/2 = joint being homed
bool   home_single_backoff = false; // false = moving to switch, true = backing off

// ===================== INPUT DEBOUNCE =====================
#define DEBOUNCE_MS 50

struct Debounce {
  uint8_t pin;
  bool state;
  bool last_raw;
  uint32_t last_ms;
  uint16_t ms;

  void init(uint8_t p, uint16_t debounce_ms = DEBOUNCE_MS) {
    pin = p; pinMode(p, INPUT_PULLUP);
    state = last_raw = digitalRead(p); last_ms = millis();
    ms = debounce_ms;
  }

  bool read() {
    bool r = digitalRead(pin);
    if (r != last_raw) last_ms = millis();
    last_raw = r;
    if (millis() - last_ms >= ms) state = r;
    return state;
  }
};

Debounce db_emg, db_start, db_stop, db_rh, db_am;
Debounce db_s1, db_s2;
Debounce db_j1l, db_j1r, db_j2l, db_j2r, db_j3l, db_j3r;
Debounce db_ctht[3];

// Explicit prototypes to prevent Arduino builder from generating
// its own forward declarations (which would appear before the enum definitions).
bool startMove(JointIndex joint, bool dir, int32_t pulses, uint16_t speed_us, bool home);
void enterState(SystemState new_state);
bool moveTo(int joint, int32_t target);
void moveToWithHome(int joint, int32_t target);
void manualJog(JointIndex joint, bool dir);
void manualHomeJoint(JointIndex joint);
void onMoveComplete(JointIndex joint);
void stopAllMoves();

// ===================== STATE NAMES (for debug logging) =====================

const char* state_names[] = {
  "IDLE","HOMING","CONV1","PICK",
  "VAC_ON","LIFT","PLACE",
  "VAC_OFF","LIFT_PL","CONV2",
  "H_J1","BO_J1","H_J23","BO_J23",
  "DONE","EJECT","WAIT_PAL","EMERGENCY","MANUAL"
};

// ===================== STEPPER MOVER ENGINE =====================

struct Mover {
  bool active;
  uint8_t step_pin;
  uint8_t dir_pin;
  bool direction;
  int32_t pulses_remaining;  // -1 = continuous
  int32_t step_index;        // current step within this move (0-based)
  int32_t total_pulses;      // total pulses (for accel/decel calc); 0 = no ramp
  int32_t seg_remaining;     // pending steps for 200-step segmentation
  uint16_t delay_min_us;     // target/fast delay (full speed)
  uint16_t delay_us;         // current computed delay
  unsigned long last_us;
  JointIndex joint;
  bool home_mode;      // true = stop at CTHT limit switch
  uint8_t lim_pin;     // valid if home_mode
  bool jog_mode;       // true = manual jog (no limit, no count)
  bool jog_by_switch;  // true = started by physical hand switch
  uint8_t lim_skip;     // skip counter (check limit every N steps)
  uint8_t lim_debounce; // consecutive LOW reads before triggering limit
  unsigned long disable_at_ms; // schedule ENA off at this time (0 = no schedule)
  unsigned long settle_until_ms; // don't start next move until this time
} movers[3] = {{0}, {0}, {0}};

static bool anyMoverActive() {
  for (int i = 0; i < 3; i++) { if (movers[i].active) return true; }
  return false;
}

// Each joint has its own limit switch pin.
// If you only have 1 shared switch, change all 3 to the same pin (e.g. CTHT1).
const uint8_t home_lim_pins[] = {CTHT1, CTHT2, CTHT3};
const uint8_t ena_pins[] = {J1_ENA, J2_ENA, J3_ENA};

// Convert signed position value to direction + absolute pulse count
void posToMove(int32_t signed_val, bool &dir, int32_t &pulses) {
  if (signed_val >= 0) { dir = LOW;  pulses =  signed_val; }
  else                  { dir = HIGH; pulses = -signed_val; }
}

bool startMove(JointIndex joint, bool dir, int32_t pulses, uint16_t speed_us, bool home) {
  if (movers[joint].active) return false;
  // Respect settle delay between moves
  if (millis() < movers[joint].settle_until_ms) return false;
  const uint8_t step_pins[] = {J1_STEP, J2_STEP, J3_STEP};
  const uint8_t dir_pins[]  = {J1_DIR, J2_DIR, J3_DIR};

  // Segment moves > 200 steps into 200-step chunks (not for home/jog)
  int32_t run_pulses = pulses;
  if (pulses > 0 && !home) {
    const int32_t SEGMENT = 200;
    if (pulses > SEGMENT) { run_pulses = SEGMENT; pulses -= SEGMENT; }
    else pulses = 0;
  } else {
    pulses = 0;
  }

  movers[joint].active = true;
  movers[joint].joint = joint;
  movers[joint].step_pin = step_pins[joint];
  movers[joint].dir_pin = dir_pins[joint];
  movers[joint].direction = dir;
  movers[joint].pulses_remaining = run_pulses;
  movers[joint].step_index = 0;
  movers[joint].total_pulses = (run_pulses > 0) ? run_pulses : 0;
  movers[joint].seg_remaining = pulses;  // overflow for next segments
  movers[joint].delay_min_us = speed_us;
  movers[joint].delay_us = speed_us * 3; // start at ~1/3 speed
  movers[joint].last_us = 0;
  movers[joint].home_mode = home;
  movers[joint].lim_pin = home ? home_lim_pins[joint] : 0;
  movers[joint].jog_mode = (!home && run_pulses < 0);
  movers[joint].jog_by_switch = false;
  movers[joint].lim_skip = 0;
  movers[joint].lim_debounce = 0;

  // Enable driver (ENA LOW = enabled for common-cathode wiring)
  digitalWrite(ena_pins[joint], LOW);
  movers[joint].disable_at_ms = 0;

  digitalWrite(dir_pins[joint], dir);
  return true;
}

void enableAllDrivers() {
  for (int i = 0; i < 3; i++) digitalWrite(ena_pins[i], LOW);
}

void disableAllDrivers() {
  for (int i = 0; i < 3; i++) digitalWrite(ena_pins[i], HIGH);
}

int updateMoves() {
  int completed = 0;
  unsigned long now_us = micros();
  for (int j = 0; j < 3; j++) {
    Mover &m = movers[j];
    if (!m.active) continue;
    if (now_us - m.last_us < (unsigned long)m.delay_us) continue;

    if (m.home_mode) {
      if (++m.lim_skip >= 16) {
        m.lim_skip = 0;
        if (digitalRead(home_lim_pins[j]) == LOW) {
          if (++m.lim_debounce >= 5) {
            m.active = false;
            m.settle_until_ms = 0;
            m.disable_at_ms = millis() + MOTOR_IDLE_TIMEOUT_MS;
            completed |= (1 << j);
            continue;
          }
        } else {
          m.lim_debounce = 0;
        }
      }
    }

    digitalWrite(m.step_pin, HIGH);
    delayMicroseconds(3);
    digitalWrite(m.step_pin, LOW);
    m.last_us = now_us;

    if (m.direction == LOW) joint_pos[j]++;
    else joint_pos[j]--;

    if (!m.home_mode && !m.jog_mode) {
      m.pulses_remaining--;
      m.step_index++;
      int32_t ramp_end = ACCEL_STEPS;
      int32_t ramp_start = m.total_pulses - ACCEL_STEPS - 1;
      if (ramp_start < ramp_end) ramp_start = ramp_end;
      if (m.step_index < ramp_end) {
        float t = (float)m.step_index / (float)ramp_end;
        m.delay_us = m.delay_min_us * 3 - (m.delay_min_us * 2) * t;
      } else if (m.step_index >= ramp_start) {
        float t = (float)(m.total_pulses - 1 - m.step_index) / (float)ACCEL_STEPS;
        m.delay_us = m.delay_min_us * 3 - (m.delay_min_us * 2) * t;
      } else {
        m.delay_us = m.delay_min_us;
      }
      if (m.pulses_remaining <= 0) {
        if (m.seg_remaining > 0) {
          // Continue with next 200-step segment
          int32_t seg = min(m.seg_remaining, (int32_t)200);
          m.pulses_remaining = seg;
          m.seg_remaining -= seg;
          m.step_index = 0;
          m.total_pulses = seg;
          m.delay_us = m.delay_min_us * 3;
        } else {
          m.active = false;
          m.settle_until_ms = millis() + MOVE_SETTLE_MS;
          m.disable_at_ms = millis() + MOTOR_IDLE_TIMEOUT_MS;
          completed |= (1 << j);
        }
      }
    }
  }
  return completed;
}

void stopAllMoves() {
  for (int i = 0; i < 3; i++) {
    if (movers[i].active) {
      digitalWrite(movers[i].step_pin, LOW);
      movers[i].active = false;
      movers[i].settle_until_ms = 0;
      movers[i].disable_at_ms = millis() + MOTOR_IDLE_TIMEOUT_MS;
    }
  }
}

bool moveTo(int joint, int32_t target) {
  if (movers[joint].active) return false;
  if (target < JOINT_MIN[joint] || target > JOINT_MAX[joint]) {
    Serial.print("LIMIT_REJECT J"); Serial.print(joint + 1);
    Serial.print(" target="); Serial.print(target);
    Serial.print(" limit=["); Serial.print(JOINT_MIN[joint]);
    Serial.print(","); Serial.print(JOINT_MAX[joint]); Serial.println("]");
    return false;
  }
  int32_t cur = joint_pos[joint];
  if (target == cur) return true;
  bool dir = (target > cur) ? LOW : HIGH;
  uint32_t pulses = (target > cur) ? (target - cur) : (cur - target);
  uint16_t speed = (joint == 0) ? SPEED_US_J1 : (joint == 1) ? SPEED_US_J2 : SPEED_US_J3;
  return startMove((JointIndex)joint, dir, pulses, speed, false);
}

void moveToWithHome(int joint, int32_t target) {
  if (movers[joint].active) return;
  if (ik_move.active) return;
  if (pending_ik.active) return;
  if (target < JOINT_MIN[joint] || target > JOINT_MAX[joint]) {
    Serial.print("LIMIT_REJECT J"); Serial.print(joint + 1);
    Serial.print(" target="); Serial.print(target);
    Serial.print(" limit=["); Serial.print(JOINT_MIN[joint]);
    Serial.print(","); Serial.print(JOINT_MAX[joint]); Serial.println("]");
    return;
  }
  if (joint_pos[joint] == 0) {
    moveTo(joint, target);
  } else {
    pending_ik.active = true;
    pending_ik.targets[0] = joint_pos[0];
    pending_ik.targets[1] = joint_pos[1];
    pending_ik.targets[2] = joint_pos[2];
    pending_ik.targets[joint] = target;
    ik_move.active = true;
    ik_move.joint_idx = -1;
    ik_move.targets[0] = joint_pos[0];
    ik_move.targets[1] = joint_pos[1];
    ik_move.targets[2] = joint_pos[2];
    ik_move.targets[joint] = 0;
    advanceIKMove();
  }
}

// ===================== AUTO STATE MACHINE =====================

const char* state_names[] = {
  "IDLE","HOMING","CONV1","PICK",
  "VAC_ON","LIFT","PLACE",
  "VAC_OFF","LIFT_PL","CONV2",
  "H_J1","BO_J1","H_J23","BO_J23",
  "DONE","EJECT","WAIT_PAL","EMERGENCY","MANUAL"
};

void enterState(SystemState new_state) {
  Serial.print(">> "); Serial.println(state_names[new_state]);
  switch (state) {
    case SYS_CONVEYOR1_RUN: break;
    case SYS_CONVEYOR2_RUN: conv2_stop(); break;
    case SYS_WAIT_PALLET: conv2_stop(); break;
    default: break;
  }
  state = new_state;
  timer_start = 0;

  switch (new_state) {
    case SYS_IDLE: conv1_stop(); system_running = false; break;
    case SYS_HOMING:
      initial_homing = true;
      state = SYS_RETURN_HOME_J23;
      startMove(JOINT_2, DIR_HOME[1], -1, HOME_SPEED_US, true);
      startMove(JOINT_3, DIR_HOME[2], -1, HOME_SPEED_US, true);
      break;
    case SYS_CONVEYOR1_RUN: {
      conv1_run();
      cb1_last = digitalRead(CAMBIEN1);
      cb1_fell = (cb1_last == LOW);
      timer_start = millis();
      break;
    }
    case SYS_MOVE_TO_PICK: {
      int32_t a_j2 = (pick_j2 > 0) ? max(0L, pick_j2 - (int32_t)APPROACH_OFFSET) : min(0L, pick_j2 + (int32_t)APPROACH_OFFSET);
      int32_t a_j3 = (pick_j3 > 0) ? max(0L, pick_j3 - (int32_t)APPROACH_OFFSET) : min(0L, pick_j3 + (int32_t)APPROACH_OFFSET);
      if (abs(pick_j2 - a_j2) < 20 && abs(pick_j3 - a_j3) < 20) {
        pick_approach_phase = -1;
        ik_move.active = true;
        ik_move.targets[0] = pick_j1; ik_move.targets[1] = pick_j2; ik_move.targets[2] = pick_j3;
        ik_move.joint_idx = -1;
        ik_move.suppress_ik_done = false;
      } else {
        pick_approach_phase = 0;
        ik_move.active = true;
        ik_move.targets[0] = pick_j1; ik_move.targets[1] = a_j2; ik_move.targets[2] = a_j3;
        ik_move.joint_idx = -1;
        ik_move.suppress_ik_done = true;
      }
      advanceIKMove();
      break;
    }
    case SYS_VACUUM_ON:
      timer_start = millis(); timer_duration = VACUUM_ON_DELAY_MS;
      digitalWrite(BOM, HIGH); vacuum_on = true; break;
    case SYS_LIFT_AFTER_PICK: {
      ik_move.active = true;
      ik_move.targets[0] = pick_j1;
      ik_move.targets[1] = (pick_j2 > 0) ? max(0, pick_j2 - LIFT_REDUCTION_STEPS) : min(0, pick_j2 + LIFT_REDUCTION_STEPS);
      ik_move.targets[2] = (pick_j3 > 0) ? max(0, pick_j3 - LIFT_REDUCTION_STEPS) : min(0, pick_j3 + LIFT_REDUCTION_STEPS);
      ik_move.joint_idx = -1;
      advanceIKMove();
      break;
    }
    case SYS_MOVE_TO_PLACE: {
      ik_move.active = true;
      ik_move.targets[0] = place_j1[place_index];
      ik_move.targets[1] = place_j2[place_index];
      ik_move.targets[2] = place_j3[place_index];
      ik_move.joint_idx = -1;
      advanceIKMove();
      break;
    }
    case SYS_VACUUM_OFF:
      initial_homing = false;
      digitalWrite(BOM, LOW); vacuum_on = false;
      delay(200);
      timer_start = millis(); timer_duration = VACUUM_OFF_DELAY_MS;
      break;
    case SYS_LIFT_AFTER_PLACE: {
      int32_t lj2 = (joint_pos[1] > 0) ? max(0L, joint_pos[1] - (int32_t)LIFT_REDUCTION_STEPS) : min(0L, joint_pos[1] + (int32_t)LIFT_REDUCTION_STEPS);
      int32_t lj3 = (joint_pos[2] > 0) ? max(0L, joint_pos[2] - (int32_t)LIFT_REDUCTION_STEPS) : min(0L, joint_pos[2] + (int32_t)LIFT_REDUCTION_STEPS);
      ik_move.active = true;
      ik_move.targets[0] = joint_pos[0];
      ik_move.targets[1] = lj2;
      ik_move.targets[2] = lj3;
      ik_move.joint_idx = -1;
      advanceIKMove();
      break;
    }
    case SYS_CONVEYOR2_RUN:
      conv2_run();
      timer_start = millis(); timer_duration = CONVEYOR2_RUN_MS; break;
    case SYS_RETURN_HOME_J1:
      startMove(JOINT_1, DIR_HOME[0], -1, HOME_SPEED_US, true); break;
    case SYS_BACKOFF_J1:
      startMove(JOINT_1, !DIR_HOME[0], HOME_BACKOFF_J1, HOME_SPEED_US, false); break;
    case SYS_RETURN_HOME_J23:
      startMove(JOINT_2, DIR_HOME[1], -1, HOME_SPEED_US, true);
      startMove(JOINT_3, DIR_HOME[2], -1, HOME_SPEED_US, true); break;
    case SYS_BACKOFF_J23:
      startMove(JOINT_2, !DIR_HOME[1], HOME_BACKOFF_STEPS, HOME_SPEED_US, false);
      startMove(JOINT_3, !DIR_HOME[2], HOME_BACKOFF_STEPS, HOME_SPEED_US, false); break;
    case SYS_CYCLE_DONE:
      timer_start = millis(); timer_duration = 300;
      part_count++;
      place_index++;
      if (place_index >= place_count) {
        place_index = 0;
      }
      break;
    case SYS_EJECT_PALLET:
      timer_start = millis(); timer_duration = 1000;
      pallet_cleared = false;
      conv2_run(); break;
    case SYS_WAIT_PALLET:
      timer_start = millis();
      conv1_run(); conv2_run();
      EEPROM.write(EE_ADDR_AUTO_RESUME, 0x01);
      break;
    case SYS_EMERGENCY:
      stopAllMoves();
      disableAllDrivers();
      conv1_stop(); conv2_stop(); digitalWrite(BOM, LOW);
      vacuum_on = false; system_running = false; break;
    case SYS_MANUAL: system_running = false; break;
    default: break;
  }
}

void runAutoStateMachine() {
  // Global CB1 rising edge detection — works in any state
  { bool cb1_now = db_s1.read();
    if (cb1_last_global == LOW && cb1_now == HIGH) { cb1_detected = true; Serial.println("CB1_DETECTED"); }
    cb1_last_global = cb1_now; }

  if (emergency) { if (state != SYS_EMERGENCY) enterState(SYS_EMERGENCY); return; }
  if (anyMoverActive()) return;
  // settling delay: wait until all movers are past settle time
  for (int i = 0; i < 3; i++) {
    if (millis() < movers[i].settle_until_ms) return;
  }

  switch (state) {
    case SYS_IDLE:
      if (system_running) enterState(SYS_WAIT_PALLET);
      else if (auto_mode && !emergency && EEPROM.read(EE_ADDR_AUTO_RESUME) == 0x01) {
        system_running = true;
        enterState(SYS_WAIT_PALLET);
      }
      break;
    case SYS_CONVEYOR1_RUN: {
      bool cb1_now = db_s1.read();
      if (!cb1_fell) {
        if (cb1_last == HIGH && cb1_now == LOW) { cb1_fell = true; Serial.println("CB1 FELL"); }
      } else {
        if (cb1_last == LOW && cb1_now == HIGH) {
          conv1_stop();
          Serial.println("CB1 RISE -> PICK");
          delay(200);
          enterState(SYS_MOVE_TO_PICK);
          break;
        }
      }
      cb1_last = cb1_now;
      if (millis() - timer_start >= CONV1_RUN_TIMEOUT_MS) {
        conv1_stop();
        delay(200);
        Serial.println("CONV1_TIMEOUT -> PICK");
        enterState(SYS_MOVE_TO_PICK);
      }
      break;
    }
    case SYS_MOVE_TO_PICK:
      if (pick_approach_phase == 0) {
        pick_approach_phase = 1;
        ik_move.active = true;
        ik_move.targets[0] = pick_j1;
        ik_move.targets[1] = pick_j2;
        ik_move.targets[2] = pick_j3;
        ik_move.joint_idx = -1;
        ik_move.suppress_ik_done = false;
        advanceIKMove();
      } else {
        pick_approach_phase = -1;
        enterState(SYS_VACUUM_ON);
      }
      break;
    case SYS_VACUUM_ON:
      if (millis() - timer_start >= timer_duration) enterState(SYS_LIFT_AFTER_PICK);
      break;
    case SYS_LIFT_AFTER_PICK:
      home_before_place = true;
      enterState(SYS_RETURN_HOME_J1); break;
    case SYS_MOVE_TO_PLACE: enterState(SYS_VACUUM_OFF); break;
    case SYS_VACUUM_OFF:
      if (millis() - timer_start >= timer_duration) enterState(SYS_LIFT_AFTER_PLACE);
      break;
    case SYS_LIFT_AFTER_PLACE: enterState(SYS_RETURN_HOME_J1); break;
    case SYS_CONVEYOR2_RUN:
      if (millis() - timer_start >= timer_duration) enterState(SYS_RETURN_HOME_J1);
      break;
    case SYS_RETURN_HOME_J1: enterState(SYS_BACKOFF_J1); break;
    case SYS_BACKOFF_J1:
      joint_homed[0] = true; joint_pos[0] = 0;
      if (initial_homing) { initial_homing = false; all_homed = true; enterState(SYS_IDLE); }
      else enterState(SYS_RETURN_HOME_J23); break;
    case SYS_RETURN_HOME_J23: enterState(SYS_BACKOFF_J23); break;
    case SYS_BACKOFF_J23:
      joint_homed[1] = true; joint_pos[1] = 0;
      joint_homed[2] = true; joint_pos[2] = 0;
      if (initial_homing) {
        enterState(SYS_RETURN_HOME_J1);  // J2+J3 done, now home J1
      } else {
        all_homed = true;
        if (home_before_place) { home_before_place = false; enterState(SYS_MOVE_TO_PLACE); }
        else enterState(SYS_CYCLE_DONE);
      }
      break;
    case SYS_CYCLE_DONE:
      if (millis() - timer_start >= timer_duration) {
        Serial.print("CYCLE_DONE pc="); Serial.print(part_count);
        Serial.print(" pi="); Serial.print(place_index);
        if (place_index == 0) { Serial.println(" > EJECT"); enterState(SYS_EJECT_PALLET); }
        else { Serial.println(" > CONVEY1"); enterState(SYS_CONVEYOR1_RUN); }
      }
      break;
    case SYS_EJECT_PALLET:
      if (millis() - timer_start >= timer_duration && db_s2.read() == HIGH) {
        pallet_cleared = true;
        enterState(SYS_WAIT_PALLET);
      } else if (millis() - timer_start >= 5000) {
        pallet_cleared = true;
        enterState(SYS_WAIT_PALLET);
      }
      break;
    case SYS_WAIT_PALLET:
      if (db_s2.read() == LOW || millis() - timer_start >= WAIT_PALLET_TIMEOUT_MS) {
        conv2_stop(); pallet_cleared = false;
        if (cb1_detected) { conv1_stop(); delay(200); Serial.println("CB1_FLAG -> PICK"); enterState(SYS_MOVE_TO_PICK); }
        else { enterState(SYS_CONVEYOR1_RUN); }
      }
      break;
    default: break;
  }
}

void onMoveComplete(JointIndex joint) {
  // Handle single-joint homing completion (manual mode)
  if (home_single_joint >= 0) {
    if (home_single_joint != joint) return; // not the joint we're waiting for
    if (!home_single_backoff) {
      home_single_backoff = true;
      movers[joint].settle_until_ms = 0;
      uint16_t bo = (joint == 0) ? HOME_BACKOFF_J1 : HOME_BACKOFF_STEPS;
      startMove(joint, !DIR_HOME[joint], bo, HOME_SPEED_US, false);
    } else {
      joint_homed[joint] = true;
      joint_pos[joint] = 0;
      all_homed = joint_homed[0] && joint_homed[1] && joint_homed[2];
      home_single_joint = -1;
      home_single_backoff = false;
      if (!auto_mode) enterState(SYS_MANUAL);
    }
    return;
  }
  // Handle IK coordinated move — segmented 200-step increments
  if (ik_move.active) {
    if (ik_move.joint_idx < 0) return;  // not yet started
    for (int i = 0; i < 3; i++) {
      if (movers[i].active) return;  // still moving
    }
    // Segment reached — check if more steps needed toward full target
    bool more = false;
    for (int i = 0; i < 3; i++) {
      if (ik_move.targets[i] != joint_pos[i]) {
        more = true;
        break;
      }
    }
    if (more) {
      ik_move.joint_idx = -1;
      advanceIKMove();
      return;
    }
    // All joints reached final target
    ik_move.active = false;
    if (!ik_move.suppress_ik_done) Serial.println("IK_DONE");
    if (pending_ik.active) {
      ik_move.active = true;
      ik_move.joint_idx = -1;
      ik_move.targets[0] = pending_ik.targets[0];
      ik_move.targets[1] = pending_ik.targets[1];
      ik_move.targets[2] = pending_ik.targets[2];
      pending_ik.active = false;
      advanceIKMove();
    } else {
      runAutoStateMachine();
    }
    return;
  }
  runAutoStateMachine();
}

static void advanceIKMove() {
  if (!ik_move.active) return;
  ik_move.joint_idx++;
  if (ik_move.joint_idx == 0) {
    bool any_moving = false;
    for (int i = 0; i < 3; i++) {
      if (ik_move.targets[i] != joint_pos[i]) {
        movers[i].settle_until_ms = 0;
        moveTo((JointIndex)i, ik_move.targets[i]);
        any_moving = true;
        delay(50);
      }
    }
    if (!any_moving) {
      ik_move.active = false;
      if (!ik_move.suppress_ik_done) Serial.println("IK_DONE");
      if (pending_ik.active) {
        ik_move.active = true;
        ik_move.joint_idx = -1;
        ik_move.targets[0] = pending_ik.targets[0];
        ik_move.targets[1] = pending_ik.targets[1];
        ik_move.targets[2] = pending_ik.targets[2];
        pending_ik.active = false;
        advanceIKMove();
      } else {
        runAutoStateMachine();
      }
    }
    // else: completion handled in onMoveComplete
  }
}

// ===================== MANUAL COMMANDS =====================

void manualJog(JointIndex joint, bool dir) {
  if (movers[joint].active) return;
  startMove(joint, dir, -1, JOG_SPEED_US, false);
}

void manualStopJog() { stopAllMoves(); }

void manualHomeAll() {
  if (auto_mode) { Serial.println("HOME_REJECT_AUTO"); return; }
  if (emergency) { Serial.println("HOME_REJECT_EMG"); return; }
  if (anyMoverActive()) stopAllMoves();
  home_single_joint = -1;
  home_single_backoff = false;
  for (int i = 0; i < 3; i++) joint_homed[i] = false;
  all_homed = false;
  enterState(SYS_HOMING);
  Serial.print("HOME_START J1 dir="); Serial.println(DIR_HOME[0] ? "HIGH" : "LOW");
}

void manualHomeJoint(JointIndex joint) {
  if (auto_mode) { Serial.print("HOME"); Serial.print(joint + 1); Serial.println("_REJECT_AUTO"); return; }
  if (emergency) { Serial.print("HOME"); Serial.print(joint + 1); Serial.println("_REJECT_EMG"); return; }
  if (movers[joint].active) stopAllMoves();
  home_single_joint = joint;
  home_single_backoff = false;
  joint_homed[joint] = false;
  all_homed = false;
  startMove(joint, DIR_HOME[joint], -1, HOME_SPEED_US, true);
  Serial.print("HOME"); Serial.print(joint + 1);
  Serial.print("_START dir="); Serial.println(DIR_HOME[joint] ? "HIGH" : "LOW");
}

void manualEmergencyStop() {
  emergency = true;
  home_single_joint = -1;
  home_single_backoff = false;
  stopAllMoves();
  disableAllDrivers();
  EEPROM.write(EE_ADDR_AUTO_RESUME, 0x00);
  enterState(SYS_EMERGENCY);
}
void manualReset() {
  emergency = false;
  enableAllDrivers();
  enterState(SYS_IDLE);
}

// ===================== JOG SWITCH HANDLER =====================

void handleJogSwitches() {
  if (auto_mode || emergency) return;

  bool j1l = db_j1l.read() == LOW;
  bool j1r = db_j1r.read() == LOW;
  bool j2l = db_j2l.read() == LOW;
  bool j2r = db_j2r.read() == LOW;
  bool j3l = db_j3l.read() == LOW;
  bool j3r = db_j3r.read() == LOW;

  // Check each jog mover: stop if physical switch released
  for (int j = 0; j < 3; j++) {
    Mover &m = movers[j];
    if (!m.active || !m.jog_mode || !m.jog_by_switch) continue;
    bool keep = false;
    bool left = (j == 0) ? j1l : (j == 1) ? j2l : j3l;
    bool right = (j == 0) ? j1r : (j == 1) ? j2r : j3r;
    if (m.direction == JOG_LEFT_DIR) keep = left;
    else keep = right;
    if (!keep) {
      digitalWrite(m.step_pin, LOW);
      m.active = false;
      m.settle_until_ms = 0;
      m.disable_at_ms = millis() + MOTOR_IDLE_TIMEOUT_MS;
    }
  }

  // Don't start new jog if any mover active (single-jog-at-a-time policy)
  if (anyMoverActive()) return;

  // Priority scan: J1 > J2 > J3
  if (j1l && !j1r) { manualJog(JOINT_1, JOG_LEFT_DIR); movers[JOINT_1].jog_by_switch = true; }
  else if (j1r && !j1l) { manualJog(JOINT_1, JOG_RIGHT_DIR); movers[JOINT_1].jog_by_switch = true; }
  else if (j2l && !j2r) { manualJog(JOINT_2, JOG_LEFT_DIR); movers[JOINT_2].jog_by_switch = true; }
  else if (j2r && !j2l) { manualJog(JOINT_2, JOG_RIGHT_DIR); movers[JOINT_2].jog_by_switch = true; }
  else if (j3l && !j3r) { manualJog(JOINT_3, JOG_LEFT_DIR); movers[JOINT_3].jog_by_switch = true; }
  else if (j3r && !j3l) { manualJog(JOINT_3, JOG_RIGHT_DIR); movers[JOINT_3].jog_by_switch = true; }
}

// ===================== SERIAL PROTOCOL (Python HMI) =====================

String serial_buffer;

void processSerialCommand(const String &cmd) {
  if (cmd == "START") {
    if (auto_mode && !anyMoverActive()) { place_index = 0; system_running = true; EEPROM.write(EE_ADDR_AUTO_RESUME, 0x01); enterState(SYS_WAIT_PALLET); }
  } else if (cmd == "STOP" && auto_mode) { conv1_stop(); conv2_stop(); system_running = false; EEPROM.write(EE_ADDR_AUTO_RESUME, 0x00); enterState(SYS_IDLE);
  } else if (cmd == "EMG") { manualEmergencyStop();
  } else if (cmd == "RESET") { manualReset();
  } else if (cmd == "MODE") {
    mode_override = true;
    if (anyMoverActive()) stopAllMoves();
    auto_mode = !auto_mode;
    conv1_stop(); conv2_stop();
    if (auto_mode) {
      enterState(SYS_HOMING);
    } else { system_running = false; enterState(SYS_HOMING); }
  } else if (cmd == "HOME") { manualHomeAll();
  } else if (cmd == "HOME1") { manualHomeJoint(JOINT_1);
  } else if (cmd == "HOME2") { manualHomeJoint(JOINT_2);
  } else if (cmd == "HOME3") { manualHomeJoint(JOINT_3);
  } else if (cmd == "J1F") { if (!auto_mode) manualJog(JOINT_1, LOW);
  } else if (cmd == "J1B") { if (!auto_mode) manualJog(JOINT_1, HIGH);
  } else if (cmd == "J1S") { if (!auto_mode) manualStopJog();
  } else if (cmd == "J2F") { if (!auto_mode) manualJog(JOINT_2, LOW);
  } else if (cmd == "J2B") { if (!auto_mode) manualJog(JOINT_2, HIGH);
  } else if (cmd == "J2S") { if (!auto_mode) manualStopJog();
  } else if (cmd == "J3F") { if (!auto_mode) manualJog(JOINT_3, LOW);
  } else if (cmd == "J3B") { if (!auto_mode) manualJog(JOINT_3, HIGH);
  } else if (cmd == "J3S") { if (!auto_mode) manualStopJog();
  } else if (cmd.startsWith("MOVEJ1 ")) { if (!auto_mode) moveToWithHome(0, cmd.substring(7).toInt());
  } else if (cmd.startsWith("MOVEJ2 ")) { if (!auto_mode) moveToWithHome(1, cmd.substring(7).toInt());
  } else if (cmd.startsWith("MOVEJ3 ")) { if (!auto_mode) moveToWithHome(2, cmd.substring(7).toInt());
  } else if (cmd == "VON") { if (!auto_mode) { digitalWrite(BOM, HIGH); vacuum_on = true; }
  } else if (cmd == "VOFF") { if (!auto_mode) { digitalWrite(BOM, LOW); vacuum_on = false; }
  } else if (cmd == "C1ON") { if (!auto_mode) conv1_run();
  } else if (cmd == "C1OFF") { if (!auto_mode) conv1_stop();
  } else if (cmd == "C2ON") { if (!auto_mode) conv2_run();
  } else if (cmd == "C2OFF") { if (!auto_mode) conv2_stop();
  } else if (cmd == "C1FWD") { conv1_dir_fwd = true;
  } else if (cmd == "C1REV") { conv1_dir_fwd = false;
  } else if (cmd == "C2FWD") { conv2_dir_fwd = true;
  } else if (cmd == "C2REV") { conv2_dir_fwd = false;
  } else if (cmd == "STATUS") { reportStatus(); }
  else if (cmd == "SETPICK") {
    if (!auto_mode) { pick_j1 = joint_pos[0]; pick_j2 = joint_pos[1]; pick_j3 = joint_pos[2]; saveConfig(); }
  } else if (cmd.startsWith("SETPLACE")) {
    if (!auto_mode) {
      uint8_t idx = 0;
      if (cmd.length() > 8) idx = cmd.substring(8).toInt();
      if (idx >= MAX_PLACES) idx = MAX_PLACES - 1;
      place_j1[idx] = joint_pos[0]; place_j2[idx] = joint_pos[1]; place_j3[idx] = joint_pos[2];
      if (idx + 1 > place_count) place_count = idx + 1;
      saveConfig();
    }
  } else if (cmd.startsWith("PLACEN")) {
    uint8_t v = cmd.substring(6).toInt();
    if (v >= 1 && v <= MAX_PLACES) { place_count = v; saveConfig(); }
    if (place_index >= place_count) place_index = 0;
  } else if (cmd == "GETPOS") {
    Serial.print("PICK="); Serial.print(pick_j1); Serial.print(",");
    Serial.print(pick_j2); Serial.print(","); Serial.println(pick_j3);
    for (uint8_t i = 0; i < place_count; i++) {
      Serial.print("PLACE"); Serial.print(i); Serial.print("=");
      Serial.print(place_j1[i]); Serial.print(",");
      Serial.print(place_j2[i]); Serial.print(","); Serial.println(place_j3[i]);
    }
    Serial.print("PLACEN="); Serial.println(place_count);
  } else if (cmd.startsWith("SPEEDJ1 ")) {
    uint16_t v = cmd.substring(8).toInt();
    if (v >= 100 && v <= 5000) { SPEED_US_J1 = v; saveConfig(); Serial.println("SPEED_OK"); }
  } else if (cmd.startsWith("SPEEDJ2 ")) {
    uint16_t v = cmd.substring(8).toInt();
    if (v >= 100 && v <= 5000) { SPEED_US_J2 = v; saveConfig(); Serial.println("SPEED_OK"); }
  } else if (cmd.startsWith("SPEEDJ3 ")) {
    uint16_t v = cmd.substring(8).toInt();
    if (v >= 100 && v <= 5000) { SPEED_US_J3 = v; saveConfig(); Serial.println("SPEED_OK"); }
  } else if (cmd.startsWith("PKJ1 ")) { pick_j1 = cmd.substring(5).toInt(); saveConfig(); Serial.println("PICK_OK");
  } else if (cmd.startsWith("PKJ2 ")) { pick_j2 = cmd.substring(5).toInt(); saveConfig(); Serial.println("PICK_OK");
  } else if (cmd.startsWith("PKJ3 ")) { pick_j3 = cmd.substring(5).toInt(); saveConfig(); Serial.println("PICK_OK");
  } else if (cmd.startsWith("PLJ1 ")) {
    int sp = cmd.indexOf(' ', 5); if (sp > 0) { uint8_t idx = cmd.substring(5, sp).toInt(); if (idx < MAX_PLACES) { place_j1[idx] = cmd.substring(sp+1).toInt(); saveConfig(); Serial.println("PLACE_OK"); } }
  } else if (cmd.startsWith("PLJ2 ")) {
    int sp = cmd.indexOf(' ', 5); if (sp > 0) { uint8_t idx = cmd.substring(5, sp).toInt(); if (idx < MAX_PLACES) { place_j2[idx] = cmd.substring(sp+1).toInt(); saveConfig(); Serial.println("PLACE_OK"); } }
  } else if (cmd.startsWith("PLJ3 ")) {
    int sp = cmd.indexOf(' ', 5); if (sp > 0) { uint8_t idx = cmd.substring(5, sp).toInt(); if (idx < MAX_PLACES) { place_j3[idx] = cmd.substring(sp+1).toInt(); saveConfig(); Serial.println("PLACE_OK"); } }
  } else if (cmd == "GETXYZ") {
    float x, y, z;
    forwardKinematics(joint_pos[0], joint_pos[1], joint_pos[2], x, y, z);
    Serial.print("XYZ="); Serial.print(x); Serial.print(",");
    Serial.print(y); Serial.print(","); Serial.println(z);
  } else if (cmd.startsWith("MOVEXYZ ")) {
    float x, y, z;
    int count = sscanf(cmd.c_str() + 8, "%f %f %f", &x, &y, &z);
    if (count == 3) {
      if (auto_mode) { Serial.println("IK_AUTO_ONLY_MANUAL"); }
      else if (anyMoverActive()) { Serial.println("IK_BUSY"); }
      else {
        int32_t j1, j2, j3;
        if (inverseKinematics(x, y, z, j1, j2, j3)) {
          if (joint_pos[0] == 0 && joint_pos[1] == 0 && joint_pos[2] == 0) {
            ik_move.active = true;
            ik_move.targets[0] = j1; ik_move.targets[1] = j2; ik_move.targets[2] = j3;
            ik_move.joint_idx = -1;
            Serial.print("IK_MOVING J1="); Serial.print(j1);
            Serial.print(" J2="); Serial.print(j2);
            Serial.print(" J3="); Serial.println(j3);
            advanceIKMove();
          } else {
            pending_ik.active = true;
            pending_ik.targets[0] = j1; pending_ik.targets[1] = j2; pending_ik.targets[2] = j3;
            ik_move.active = true;
            ik_move.joint_idx = -1;
            ik_move.targets[0] = 0; ik_move.targets[1] = 0; ik_move.targets[2] = 0;
            Serial.print("IK_MOVING J1=0 J2=0 J3=0");
            Serial.println(" (home first)");
            advanceIKMove();
          }
        } else {
          Serial.println("IK_UNREACHABLE");
        }
      }
    }
  } else if (cmd.startsWith("SETCALIB ")) {
    int j; float spd, hoff;
    if (sscanf(cmd.c_str() + 9, "%d %f %f", &j, &spd, &hoff) == 3) {
      if (j >= 0 && j <= 2 && spd > 0) {
        kin_spd[j] = spd; kin_hoff[j] = hoff;
        EEPROM.put(EE_ADDR_CALIB + j * 8, kin_spd[j]);
        EEPROM.put(EE_ADDR_CALIB + j * 8 + 4, kin_hoff[j]);
        Serial.print("CALIB_OK J"); Serial.print(j);
        Serial.print(" spd="); Serial.print(spd);
        Serial.print(" hoff="); Serial.println(hoff);
      }
    }
  } else if (cmd == "GETCALIB") {
    for (int j = 0; j < 3; j++) {
      Serial.print("CALIB "); Serial.print(j);
      Serial.print(" spd="); Serial.print(kin_spd[j]);
      Serial.print(" hoff="); Serial.println(kin_hoff[j]);
    }
  } else if (cmd == "SAVECFG") {
    saveConfig();
    Serial.println("CFG_SAVED");
  } else if (cmd == "EEDEFAULT") {
    EEPROM.write(EE_ADDR_MAGIC, 0);
    Serial.println("EE_DEFAULT_OK");
  } else if (cmd == "TEST_LIMIT") {
    for (int j = 0; j < 3; j++) {
      int raw = digitalRead(home_lim_pins[j]);
      int deb = db_ctht[j].read();
      Serial.print("CTHT"); Serial.print(j + 1);
      Serial.print(" raw="); Serial.print(raw);
      Serial.print(" deb="); Serial.println(deb);
    }
  }
}

void reportStatus() {
  char buf[350];
  snprintf(buf, sizeof(buf),
    "STATE=%s|MODE=%s|RUN=%d|HOME=%d|"
    "J1P=%ld|J1H=%d|J2P=%ld|J2H=%d|J3P=%ld|J3H=%d|"
    "S1=%d|S2=%d|BT1=%d|BT2=%d|PUMP=%d|EMG=%d|MOV=%d|PC=%lu|"
    "C1D=%d|C2D=%d|"
    "JL=%d|JR=%d|J2L=%d|J2R=%d|J3L=%d|J3R=%d|"
    "AM=%d|ST=%d|SP=%d|RH=%d|"
    "PI=%d|PCNT=%d",
    state_names[state], auto_mode?"AUTO":"MANUAL",
    system_running, all_homed,
    joint_pos[0], joint_homed[0],
    joint_pos[1], joint_homed[1],
    joint_pos[2], joint_homed[2],
    db_s1.read()==LOW?1:0, db_s2.read()==LOW?1:0,
    digitalRead(CONV1)==HIGH?1:0,
    digitalRead(CONV2)==HIGH?1:0,
    vacuum_on, emergency?1:0, anyMoverActive()?1:0, part_count,
    conv1_dir_fwd?1:0, conv2_dir_fwd?1:0,
    db_j1l.read()==LOW?1:0, db_j1r.read()==LOW?1:0,
    db_j2l.read()==LOW?1:0, db_j2r.read()==LOW?1:0,
    db_j3l.read()==LOW?1:0, db_j3r.read()==LOW?1:0,
    auto_mode?1:0,
    db_start.read()==LOW?1:0,
    db_stop.read()==LOW?1:0,
    db_rh.read()==LOW?1:0,
    place_index, place_count
  );
  Serial.println(buf);
}

// ===================== EEPROM SAVE/LOAD =====================

static void saveConfig() {
  EEPROM.write(EE_ADDR_MAGIC, EEPROM_MAGIC);
  EEPROM.put(EE_ADDR_PICK_J1, pick_j1);
  EEPROM.put(EE_ADDR_PICK_J2, pick_j2);
  EEPROM.put(EE_ADDR_PICK_J3, pick_j3);
  EEPROM.write(EE_ADDR_PLACE_CNT, place_count);
  for (uint8_t i = 0; i < MAX_PLACES; i++) {
    int32_t addr1 = EE_ADDR_PLACE_J1 + i * sizeof(int32_t);
    int32_t addr2 = EE_ADDR_PLACE_J2 + i * sizeof(int32_t);
    int32_t addr3 = EE_ADDR_PLACE_J3 + i * sizeof(int32_t);
    EEPROM.put(addr1, place_j1[i]);
    EEPROM.put(addr2, place_j2[i]);
    EEPROM.put(addr3, place_j3[i]);
  }
  // Save kinematics calibration
  for (uint8_t j = 0; j < 3; j++) {
    EEPROM.put(EE_ADDR_CALIB + j * 8, kin_spd[j]);
    EEPROM.put(EE_ADDR_CALIB + j * 8 + 4, kin_hoff[j]);
  }
  // Save speed configuration
  EEPROM.put(EE_ADDR_SPEED_J1, SPEED_US_J1);
  EEPROM.put(EE_ADDR_SPEED_J2, SPEED_US_J2);
  EEPROM.put(EE_ADDR_SPEED_J3, SPEED_US_J3);
}

static void loadConfig() {
  if (EEPROM.read(EE_ADDR_MAGIC) != EEPROM_MAGIC) return;
  EEPROM.get(EE_ADDR_PICK_J1, pick_j1);
  EEPROM.get(EE_ADDR_PICK_J2, pick_j2);
  EEPROM.get(EE_ADDR_PICK_J3, pick_j3);
  uint8_t cnt = EEPROM.read(EE_ADDR_PLACE_CNT);
  if (cnt >= 1 && cnt <= MAX_PLACES) place_count = cnt;
  for (uint8_t i = 0; i < MAX_PLACES; i++) {
    int32_t addr1 = EE_ADDR_PLACE_J1 + i * sizeof(int32_t);
    int32_t addr2 = EE_ADDR_PLACE_J2 + i * sizeof(int32_t);
    int32_t addr3 = EE_ADDR_PLACE_J3 + i * sizeof(int32_t);
    EEPROM.get(addr1, place_j1[i]);
    EEPROM.get(addr2, place_j2[i]);
    EEPROM.get(addr3, place_j3[i]);
  }
  // Ensure valid place_count (1..MAX_PLACES)
  if (place_count < 1 || place_count > MAX_PLACES) place_count = 1;
  // Load speed configuration
  uint16_t spd;
  EEPROM.get(EE_ADDR_SPEED_J1, spd); if (spd >= 100) SPEED_US_J1 = spd;
  EEPROM.get(EE_ADDR_SPEED_J2, spd); if (spd >= 100) SPEED_US_J2 = spd;
  EEPROM.get(EE_ADDR_SPEED_J3, spd); if (spd >= 100) SPEED_US_J3 = spd;
}

// ===================== SETUP =====================

void setup() {
  pinMode(J1_STEP, OUTPUT); pinMode(J1_DIR, OUTPUT);
  pinMode(J2_STEP, OUTPUT); pinMode(J2_DIR, OUTPUT);
  pinMode(J3_STEP, OUTPUT); pinMode(J3_DIR, OUTPUT);
  digitalWrite(J1_STEP, LOW); digitalWrite(J1_DIR, LOW);
  digitalWrite(J2_STEP, LOW); digitalWrite(J2_DIR, LOW);
  digitalWrite(J3_STEP, LOW); digitalWrite(J3_DIR, LOW);
  pinMode(J1_ENA, OUTPUT); pinMode(J2_ENA, OUTPUT); pinMode(J3_ENA, OUTPUT);
  disableAllDrivers();

  // Jog control switches (NO -> GND)
  pinMode(J1_JOG_L, INPUT_PULLUP); pinMode(J1_JOG_R, INPUT_PULLUP);
  pinMode(J2_JOG_L, INPUT_PULLUP); pinMode(J2_JOG_R, INPUT_PULLUP);
  pinMode(J3_JOG_L, INPUT_PULLUP); pinMode(J3_JOG_R, INPUT_PULLUP);

  // Limit switches / home sensors (CTHT, NO -> GND, LOW = triggered)
  pinMode(CTHT1, INPUT_PULLUP); pinMode(CTHT2, INPUT_PULLUP); pinMode(CTHT3, INPUT_PULLUP);

  // System inputs
  pinMode(AUTO_MAN, INPUT_PULLUP); pinMode(EMG, INPUT_PULLUP);
  pinMode(PB_START, INPUT_PULLUP); pinMode(PB_STOP, INPUT_PULLUP);
  pinMode(CAMBIEN1, INPUT_PULLUP); pinMode(CAMBIEN2, INPUT_PULLUP);
  pinMode(RESETHOME, INPUT_PULLUP);

  // Initialize debounce for all input switches (200ms for EMI-prone inputs)
  db_am.init(AUTO_MAN, 100);  db_emg.init(EMG, 100);
  db_start.init(PB_START, 200); db_stop.init(PB_STOP, 500);
  db_rh.init(RESETHOME, 200);
  db_s1.init(CAMBIEN1, 5); db_s2.init(CAMBIEN2, 20);
  db_j1l.init(J1_JOG_L); db_j1r.init(J1_JOG_R);
  db_j2l.init(J2_JOG_L); db_j2r.init(J2_JOG_R);
  db_j3l.init(J3_JOG_L); db_j3r.init(J3_JOG_R);
  db_ctht[0].init(CTHT1, 200); db_ctht[1].init(CTHT2, 200); db_ctht[2].init(CTHT3, 200);

  // Relay conveyor outputs
  pinMode(CONV1, OUTPUT); pinMode(CONV2, OUTPUT);
  conv1_stop(); conv2_stop();

  // Vacuum pump
  pinMode(BOM, OUTPUT); digitalWrite(BOM, LOW);

  Serial.begin(115200);
  while (!Serial);
  loadConfig();
  place_count = 1;  // Force single-place mode
  Serial.println("ROBOT_ARM_MEGA_READY");
  state = SYS_IDLE;
}

// ===================== MAIN LOOP =====================

unsigned long last_status_ms = 0;

void loop() {
  unsigned long now = millis();

  // Read inputs
  bool emg_pressed = db_emg.read() == HIGH;  // NC switch: pressed = NO/floating = HIGH
  bool start_pressed = db_start.read() == LOW;
  bool stop_pressed = db_stop.read() == LOW;
  bool resethome_pressed = db_rh.read() == LOW;

  static bool last_start = HIGH, last_stop = HIGH;
  bool start_rise = start_pressed && !last_start;
  bool stop_rise  = stop_pressed && !last_stop;
  last_start = start_pressed;
  last_stop  = stop_pressed;

  // EMG NC switch — HIGH (NO/floating) = pressed = emergency, release (LOW/GND) = auto-recover
  static bool was_emg_pressed = false;
  if (emg_pressed && !emergency) manualEmergencyStop();
  if (!emg_pressed && emergency && was_emg_pressed) manualReset();
  was_emg_pressed = emg_pressed;

  // Disable motor drivers after idle timeout
  for (int i = 0; i < 3; i++) {
    if (movers[i].disable_at_ms > 0 && millis() >= movers[i].disable_at_ms) {
      digitalWrite(ena_pins[i], HIGH);
      movers[i].disable_at_ms = 0;
    }
  }

  // Update all movers (stepper motors)
  if (anyMoverActive()) {
    int completed = updateMoves();
    for (int j = 0; j < 3; j++) {
      if (completed & (1 << j)) onMoveComplete((JointIndex)j);
    }
    // Jog mode: check limit switch per joint (only when jogging toward home)
    if (!auto_mode) {
      for (int j = 0; j < 3; j++) {
        Mover &m = movers[j];
        if (!m.active || !m.jog_mode || m.direction != DIR_HOME[j]) continue;
        if (++m.lim_skip >= 16) {
          m.lim_skip = 0;
          if (digitalRead(home_lim_pins[j]) == LOW) {
            if (++m.lim_debounce >= 5) {
              JointIndex ji = (JointIndex)j;
              bool backoff_dir = !m.direction;
              m.active = false;
              digitalWrite(m.step_pin, LOW);
              home_single_joint = ji;
              home_single_backoff = true;
              uint16_t bo = (j == 0) ? HOME_BACKOFF_J1 : HOME_BACKOFF_STEPS;
              m.settle_until_ms = 0;
              if (!startMove(ji, backoff_dir, bo, JOG_SPEED_US, false)) {
                home_single_joint = -1;
              }
            }
          } else {
            m.lim_debounce = 0;
          }
        }
      }
    }
  }

  // Mode switching — respect serial override, but clear override when physical switch matches
  if (!mode_override) {
    static uint32_t mode_debounce_ms = 0;
    bool auto_switch = db_am.read() == LOW;
    if (auto_switch != auto_mode) {
      if (mode_debounce_ms == 0) {
        mode_debounce_ms = now;
      } else if (now - mode_debounce_ms >= 100) {
        mode_debounce_ms = 0;
        if (anyMoverActive()) stopAllMoves();
        auto_mode = auto_switch;
        conv1_stop(); conv2_stop();
        Serial.print("MODE_SWITCH auto="); Serial.println(auto_mode);
        if (auto_mode) {
          enterState(SYS_HOMING);
        } else {
          system_running = false;
          enterState(SYS_HOMING);
        }
      }
    } else {
      mode_debounce_ms = 0;
    }
  } else {
    // Clear override when physical switch gets flipped to match software-set mode
    if ((db_am.read() == LOW) == auto_mode) {
      mode_override = false;
    }
  }

  // Manual mode: jog switches (highest priority in manual)
  if (!auto_mode && !emergency) {
    handleJogSwitches();
    if (resethome_pressed && !anyMoverActive()) manualHomeAll();
    // PB_START toggles BOM pump on each press
    if (start_rise) { vacuum_on = !vacuum_on; digitalWrite(BOM, vacuum_on ? HIGH : LOW); }
    // PB_STOP: single click toggles CONV1, double click toggles CONV2
    static uint32_t last_stop_ms = 0;
    static bool stop_click_pending = false;
    if (stop_rise) {
      if (stop_click_pending && now - last_stop_ms <= DOUBLE_CLICK_MS) {
        stop_click_pending = false;
        if (digitalRead(CONV2) == HIGH) conv2_stop(); else conv2_run();
      } else {
        stop_click_pending = true;
        last_stop_ms = now;
      }
    }
    if (stop_click_pending && now - last_stop_ms > DOUBLE_CLICK_MS) {
      stop_click_pending = false;
      if (digitalRead(CONV1) == HIGH) conv1_stop(); else conv1_run();
    }
  }

  // Auto mode: start/stop via PB_START / PB_STOP (with 500ms cooldown to filter EMI)
  if (auto_mode && !emergency) {
    static uint32_t last_start_stop_ms = 0;
    if (start_rise && !anyMoverActive() && now - last_start_stop_ms >= 500) {
      last_start_stop_ms = now;
      place_index = 0; system_running = true;
      EEPROM.write(EE_ADDR_AUTO_RESUME, 0x01);
      enterState(SYS_WAIT_PALLET);
    }
    if (stop_rise && system_running && now - last_start_stop_ms >= 500) {
      last_start_stop_ms = now;
      conv1_stop(); conv2_stop(); system_running = false;
      EEPROM.write(EE_ADDR_AUTO_RESUME, 0x00);
      enterState(SYS_IDLE);
    }
    if (resethome_pressed && !anyMoverActive()) manualHomeAll();
  }
  // Always run state machine (handles both auto cycle and manual homing sequence)
  if (!emergency) runAutoStateMachine();

  // Serial commands
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n') { String cmd = serial_buffer; serial_buffer = ""; cmd.trim();
      if (cmd.length() > 0) processSerialCommand(cmd); }
    else serial_buffer += c;
  }

  // Periodic status
  if (now - last_status_ms >= 500) { last_status_ms = now; reportStatus(); }
}
