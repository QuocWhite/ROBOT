# Robot Arm Control with Arduino Mega Mini

Thay thế PLC Mitsubishi FX3U-32WT bằng Arduino Mega 2560 (Mini) cho hệ thống robot 3 khớp.

## Tổng Quan

| Thành phần | Gốc (PLC) | Mới (Arduino) |
|---|---|---|
| Bộ điều khiển | Mitsubishi FX3U-32WT | Arduino Mega 2560 / Mega Mini |
| Ngôn ngữ lập trình | Ladder Logic | C++ (Arduino) |
| Giao diện giám sát | Mitsubishi GOT (GT Designer) | Python HMI (tkinter) |
| Truyền thông | Cáp PLC/USB | Serial USB (115200 baud) |

Phần cứng giữ nguyên: 3x TB6600, 3x step motor, 2 băng tải, bơm chân không,
cảm biến tiệm cận, công tắc hành trình (CTHT), công tắc tay gạt (jog switch).

---

## Cấu Trúc Thư Mục

```
robot_arm_mega/
├── robot_arm_mega.ino      # Arduino Mega firmware (main)
├── hmi_robot.py            # Python HMI (tkinter)
├── conveyor_test/
│   └── conveyor_test.ino   # Test firmware cho băng tải (active HIGH)
├── relay_test/
│   ├── relay_test.ino      # Test relay BT1, BT2, BOM (active HIGH)
│   └── relay_test.py       # Python script gửi lệnh 1/2/3
├── limit_test/
│   └── limit_test.ino      # Test limit switch CTHT1-3
├── stepper_test/
│   └── stepper_test.ino    # Test stepper motor từng joint (Serial commands)
├── pin_test/
│   └── pin_test.ino        # Kiểm tra chân Arduino
├── pin_mapping.md          # Sơ đồ chân chi tiết
└── README_ARDUINO.md       # This file
```

---

## Sơ Đồ Chân (Pin Mapping)

> **Lưu ý:** Do chân D32-D36 trên board gốc bị hỏng, đã chuyển relay xuống D3-D5.
> CONV1 = D5, CONV2 = D4, BOM = D3.
> Relay active HIGH: HIGH = ON (chạy), LOW = OFF (dừng).
> **Wiring relay 5V:** Nối 0V (GND) vào chân COM vì output cần 0V.
>
> **Tất cả input switches (AUTO_MAN, EMG, PB_START, PB_STOP, RESETHOME, jog switches):**
> NO → GND, INPUT_PULLUP. LOW = nhấn/active, HIGH = không nhấn.
>
> **Home sensor:** Mỗi joint có 1 limit switch riêng (CTHT1=D22, CTHT2=D23, CTHT3=D24).

Xem chi tiết tại [pin_mapping.md](pin_mapping.md).

### Stepper Motor (TB6600)

| Label | Arduino Pin |
|-------|-------------|
| `J1_STEP` | **D6** |
| `J1_DIR` | **D7** |
| `J2_STEP` | **D8** |
| `J2_DIR` | **D9** |
| `J3_STEP` | **D10** |
| `J3_DIR` | **D11** |
| `J1_ENA` | **D12** |
| `J2_ENA` | **D14 (A0)** |
| `J3_ENA` | **D15 (A1)** |

### Actuator (Băng tải & Bơm)

| Label | Arduino Pin | Ghi chú |
|-------|-------------|---------|
| `CONV1` (BT1) | **D5** | Relay băng tải 1 (active HIGH) |
| `BOM` | **D3** | Relay bơm chân không (active HIGH) |
| `CONV2` (BT2) | **D4** | Relay băng tải 2 (active HIGH) |

> Relay active HIGH: HIGH = chạy, LOW = dừng.

### Jog Switches (công tắc tay gạt, NO → GND)

| Label | Arduino Pin | Chức năng |
|-------|-------------|-----------|
| `J1_JOG_L` | **D16 (A2)** | J1 twist LEFT |
| `J1_JOG_R` | **D17 (A3)** | J1 twist RIGHT |
| `J2_JOG_L` | **D18 (A4)** | J2 twist LEFT |
| `J2_JOG_R` | **D19 (A5)** | J2 twist RIGHT |
| `J3_JOG_L` | **D20 (SDA)** | J3 twist LEFT |
| `J3_JOG_R` | **D21 (SCL)** | J3 twist RIGHT |

### Limit Switches / Home Sensors (CTHT, NO → GND)

| Label | Arduino Pin |
|-------|-------------|
| `CTHT1` | **D22** |
| `CTHT2` | **D23** |
| `CTHT3` | **D24** |

### System I/O

| Label | Arduino Pin | Chức năng |
|-------|-------------|-----------|
| `AUTO_MAN` | **D25** | Auto=GND / Manual=hở |
| `EMG` | **D26** | Emergency stop (NC → GND, pressed = NO/floating = HIGH). Auto-recovery khi nhả |
| `PB_START` | **D27** | Start button / Manual: toggle BOM |
| `PB_STOP` | **D28** | Emergency stop (NO → GND, momentary, rising edge trigger) |
| `CAMBIEN1` | **D29** | Cảm biến tiệm cận băng tải 1 — rising edge = pack at pick position |
| `CAMBIEN2` | **D30** | Cảm biến tiệm cận băng tải 2 — LOW = pallet present |
| `RESETHOME` | **D31** | Reset về Home (NO → GND) |

---

## Đấu Nối

### TB6600 (Common Cathode — 5V logic)

```
Arduino Mega              TB6600
GND  ------------------| PUL-|
Dx (STEP) ------------| PUL+|
GND  ------------------| DIR-|
Dx (DIR)  ------------| DIR+|
Dx (ENA)  ------------| ENA+|
GND  ------------------| ENA-|
```

- STEP/DIR: **HIGH** = active
- ENA: **LOW** = enabled (motor giữ), **HIGH** = disabled (motor tự do)
- ENA pins: J1=D12, J2=D14(A0), J3=D15(A1)

### Relay (băng tải & bơm) — active HIGH

```
Signal | Relay  | Băng tải
HIGH   | Đóng   | Chạy
LOW    | Hở     | Dừng
```

> **Lưu ý:** Main firmware dùng active HIGH. `conveyor_test.ino` (legacy) dùng active LOW — không upload nhầm.

---

## Tính Năng Phần Mềm

### Tổng quan

| Tính năng | Mô tả |
|-----------|-------|
| **Trapezoidal acceleration** | Tăng/giảm tốc dần (`ACCEL_STEPS = 30`), giảm rung khi start/stop |
| **Motor holding torque** | ENA luôn bật khi không di chuyển → motor giữ vị trí |
| **Settle delay** | Chờ 40ms giữa các lần di chuyển joint → ổn định cơ khí |
| **Home backoff** | Sau khi chạm CTHT, lùi lại 460 bước (J1) / 200 bước (J2,J3) |
| **Jog switch hold detection** | Giữ tay gạt → joint chạy liên tục; nhả → dừng ngay |
| **SETPICK / SETPLACE** | Lưu vị trí pick/place tại chỗ, không cần upload lại firmware |
| **Multi-place** | Mảng place_j1..3[10] — lưu đến 10 vị trí place khác nhau |
| **Batch / Order** | batch_size = số pallet, place_count = số pack/pallet |
| **CAMBIEN2 pallet detection** | CONV2 chạy đầu chu kỳ; CAMBIEN2 (LOW) = pallet vào → start |
| **CAMBIEN1 rising edge** | LOW→HIGH = pack head đã qua sensor → tại vị trí pick |
| **PB_START / PB_STOP for auto** | D27 = start cycle, D28 = graceful stop. EMG (D26) = emergency only |
| **Debounce 50ms** | Hầu hết input switches debounce 50ms non-blocking (trừ limit switch) |
| **Limit switch debounce** | 200ms timer-based Debounce + skip 16 lần loop + 20 lần đọc LOW liên tiếp — chống nhiễu TB6600 |
| **Limit check raw pin** | Limit checks dùng `digitalRead()` raw (không qua timer Debounce) — counter-based filtering tránh timer reset do nhiễu EMI |
| **Absolute joint move (MOVEJ)** | Đặt vị trí khớp bằng số (±step), HMI gửi từng joint tuần tự |
| **EMG (D26) emergency, PB_STOP (D28) graceful** | EMG = emergency stop (NC switch, mất holding torque). Auto-recovery khi nhả. PB_STOP = dừng auto cycle nhẹ nhàng (dừng băng tải, về IDLE) |
| **Mode switch always allowed** | Gạt mode giữa chừng → stopMove() trước, chuyển mode ngay |
| **Forward Kinematics (FK)** | Joint steps → XYZ (cm), hiển thị real-time trên HMI |
| **Inverse Kinematics (IK)** | XYZ → joint steps, nhập tọa độ trên HMI → tự động di chuyển |
| **Joint soft limits** | Giới hạn step từng joint (J2 hẹp nhất), reject MOVEJ ngoài bounds |
| **Limit switch debounce 50ms** | Dùng `db_ctht[].read()` thay raw `digitalRead()` — chống nhiễu rung motor |
| **FK on firmware (GETXYZ)** | Forward kinematics chạy trên Arduino, HMI query qua Serial |
| **IK on firmware (MOVEXYZ)** | Inverse kinematics + multi-move sequencing trên Arduino, HMI chỉ gửi tọa độ |
| **Calibration EEPROM (SETCALIB)** | `steps_per_deg` + `home_offset` lưu trong EEPROM, persist qua restart |
| **HMI thin client** | HMI không còn tự tính FK/IK — chỉ query firmware, hiển thị kết quả |

### Chế độ Manual
- Gạt công tắc tay gạt (D16-D21) → từng joint chạy trái/phải
- Reset Home (D31) → chạy về home (chỉ khi không moving)
- Qua Python HMI: J1F/J1B/J1S, J2F/J2B/J2S, J3F/J3B/J3S
- VON/VOFF, C1ON/C1OFF, C2ON/C2OFF
- **Home từng joint riêng lẻ:** HOME1/HOME2/HOME3 (dùng CTHT1/2/3)
- **Cài đặt pick/place:** Jog → Lưu Pick / Lưu Place qua HMI (index 0~9)
- **Đặt vị trí bằng số:** Nhập J1/J2/J3 → GO (gửi MOVEJ tuần tự, poll MOV đến khi dừng)

### Chế độ Auto
1. Gạt AUTO/MAN sang Auto / khởi động → homing J1 → J23 (nếu chưa homed)
2. Nhấn PB_START (D27) hoặc serial `START` → chu kỳ tự động bắt đầu
3. **Cả hai băng tải chạy** (CONV1 đưa pack, CONV2 đưa pallet)
4. CAMBIEN2 (LOW) phát hiện pallet → CONV2 dừng, CONV1 tiếp tục
5. CAMBIEN1 rising edge (LOW→HIGH) → pack tại vị trí pick → CONV1 dừng
6. Robot pick: ik_move J1→J2→J3 (dùng `pick_j1/2/3`)
7. Bơm hút ON (500ms)
8. **Robot lift** (J2/J3 giảm `LIFT_REDUCTION_STEPS` = 200)
9. **Về home xác nhận vị trí** (J1 → backoff → J23 → backoff), **bơm vẫn ON**
10. Robot place: ik_move J1→J2→J3 (dùng `place_j1/2/3[place_index]`)
11. Bơm OFF — chờ 9000ms nhả chân không
12. Robot về home cuối chu kỳ: J1→backoff→J23→backoff
13. `part_count++`, `place_index++`
14. Nếu hết 1 pallet → CONV2 chạy đẩy pallet ra, CB2 clear→arrive → CONV2 dừng, chờ cycle mới
15. Lặp lại đến khi hết đơn (`order_remaining == 0`)

> **initial_homing flag:** `true` trong lần homing đầu tiên → routing đến SYS_WAIT_PALLET.
> **home_before_place flag:** Sau lift, homing trước place để xác nhận vị trí.
> Về home cuối chu kỳ (`initial_homing=false, home_before_place=false`) → SYS_CYCLE_DONE.
> Pick/place/lift dùng ik_move multi-move sequencer (J1→J2→J3 tự động).

---

## Giao Thức Serial

### Arduino → Python (mỗi 500ms)
```
STATE=CONV1|MODE=AUTO|RUN=1|HOME=1|J1P=1000|J1H=1|J2P=800|J2H=1|J3P=800|J3H=1|
S1=0|S2=0|BT1=0|BT2=0|PUMP=0|EMG=0|MOV=0|PC=5|
C1D=1|C2D=1|
JL=0|JR=0|J2L=0|J2R=0|J3L=0|J3R=0|
AM=1|ST=0|SP=0|RH=0|
BS=2|BR=3|PI=1|PCNT=4
```

Các trạng thái (STATE):
`IDLE`,`HOMING`,`CONV1`,`P_J1`..`P_J3` (pick),`VAC_ON`,
`PL_J1`..`PL_J3` (place),`VAC_OFF`,`CONV2`,
`H_J1`..`H_J3` (home),`BO_J1`..`BO_J3` (backoff),
`DONE`,`EJECT`,`WAIT_PAL`,`EMERGENCY`,`MANUAL`

Các key:
- `J1P/J2P/J3P` = joint position (signed steps), `J1H/J2H/J3H` = homed flag
- `S1/S2` = cảm biến 1/2 (0=trống, 1=phát hiện)
- `BT1/BT2` = băng tải 1/2 (0=dừng, 1=chạy)
- `PUMP` = bơm, `EMG` = emergency flag, `MOV` = mover active
- `PC` = part count (tổng sản phẩm)
- `C1D/C2D` = hướng băng tải (1=tiến, 0=lùi)
- `JL/JR/J2L/J2R/J3L/J3R` = jog switch states
- `AM` = Auto/Manual switch, `ST` = Start, `SP` = Stop, `RH` = Reset Home
- `BS` = batch size, `BR` = order remaining, `PI` = place index, `PCNT` = place count

### Python → Arduino

| Lệnh | Chức năng | Chế độ |
|------|-----------|--------|
| `START` | Bắt đầu Auto | Auto |
| `STOP` | Dừng Auto | Auto |
| `EMG` | Emergency stop | All |
| `RESET` | Reset sau EMG | All |
| `HOME` | Home tất cả các joint | Manual |
| `HOME1/2/3` | Home riêng Joint 1/2/3 | Manual |
| `J1F/B/S` | Jog J1 (Fwd/Back/Stop) | Manual |
| `J2F/B/S` | Jog J2 | Manual |
| `J3F/B/S` | Jog J3 | Manual |
| `MOVEJ1/2/3 {val}` | Di chuyển đến vị trí tuyệt đối (steps) | Manual |
| `VON/OFF` | Bơm ON/OFF | Manual |
| `C1ON/OFF` | Băng tải 1 ON/OFF | Manual |
| `C2ON/OFF` | Băng tải 2 ON/OFF | Manual |
| `C1FWD/REV` | Hướng băng tải 1 | Manual |
| `C2FWD/REV` | Hướng băng tải 2 | Manual |
| `STATUS` | Yêu cầu trạng thái | All |
| `BATCH{n}` | Đặt số đơn hàng (>=1) | All |
| `SETPICK` | Lưu vị trí hiện tại làm pick | Manual |
| `SETPLACE{n}` | Lưu vị trí hiện tại làm place index n | Manual |
| `PKJ1/2/3 {v}` | Set pick joint 1/2/3 = v (không chạy motor), ghi EEPROM | All |
| `PLJ1/2/3 {idx} {v}` | Set place joint 1/2/3 tại index idx = v, ghi EEPROM | All |
| `PLACEN{n}` | Đặt số lượng vị trí place (1~10) | All |
| `GETPOS` | In pick/place positions ra Serial | All |
| `SAVECFG` | Ghi cấu hình vào EEPROM | All |
| `EEDEFAULT` | Xóa magic byte EEPROM (load defaults) | All |
| `GETXYZ` | Báo cáo tọa độ XYZ (forward kinematics) | All |
| `MOVEXYZ {x} {y} {z}` | Di chuyển đến XYZ (IK tự động, tuần tự J1→J2→J3) | Manual |
| `SETCALIB {joint} {spd} {hoff}` | Cài calibration steps_per_deg + home_offset cho joint (0-2) | All |
| `GETCALIB` | Báo cáo tham số calibration hiện tại | All |
| `TEST_LIMIT` | Báo cáo trạng thái raw + debounced của CTHT1-3 (chẩn đoán nhiễu) | All |

### Arduino → Python (Phản hồi lỗi)

| Message | Ý nghĩa |
|---------|---------|
| `LIMIT_REJECT J{n} target={v} limit=[{min},{max}]` | MOVEJ bị reject do target vượt quá soft limit |
| `ROBOT_ARM_MEGA_READY` | Khởi động xong, sẵn sàng nhận lệnh |
| `PICK_OK` / `PLACE_OK` | Config pick/place đã lưu |
| `CFG_SAVED` | EEPROM save hoàn tất |
| `XYZ=12.3,45.6,78.9` | Phản hồi GETXYZ: tọa độ end-effector (cm) |
| `IK_MOVING J1=123 J2=45 J3=67` | Phản hồi MOVEXYZ: target steps đã tính, đang di chuyển |
| `IK_DONE` | MOVEXYZ hoàn tất (cả 3 joint đã đến vị trí) |
| `IK_UNREACHABLE` | MOVEXYZ: target ngoài vùng với tới |
| `IK_BUSY` | MOVEXYZ: robot đang bận (mover active) |
| `IK_AUTO_ONLY_MANUAL` | MOVEXYZ bị từ chối (đang ở Auto mode) |
| `CALIB J0 spd=10.00 hoff=0.00` | Phản hồi GETCALIB (từng joint) |
| `CALIB_OK J0 spd=12.50 hoff=-2.30` | SETCALIB thành công |
| `CTHT1 raw=0 deb=0` (x3) | Phản hồi TEST_LIMIT: trạng thái raw + debounced từng CTHT |

### Nút nhấn vật lý (trên tủ)

| Nút | Chân | Chức năng |
|-----|------|-----------|
| **AUTO/MAN** | D25 | Chỉ báo chế độ (LOW=Auto). Gạt Auto → không auto-start, chờ PB_START |
| **PB_START** | D27 | Auto mode: start cycle. Manual mode: toggle BOM pump (mỗi lần nhấn đổi trạng thái) |
| **PB_STOP** | D28 | Auto mode: dừng cycle (graceful, không emergency). Không ảnh hưởng emergency |
| **EMG** | D26 | Dừng khẩn cấp (NC → GND, pressed = HIGH). Nhả → auto-recovery |
| **RESETHOME** | D31 | Manual/Auto: Home tất cả các joint (chỉ khi không moving) |

---

## Cài Đặt

### 1. Arduino IDE
1. Cài [Arduino IDE](https://www.arduino.cc/en/software) hoặc `arduino-cli`
2. Board: **Arduino Mega or Mega 2560**
3. Compile:
   ```bash
   arduino-cli compile --fqbn arduino:avr:mega robot_arm_mega.ino
   ```
4. Upload:
   ```bash
   arduino-cli upload -p /dev/ttyACM0 --fqbn arduino:avr:mega robot_arm_mega.ino
   ```

> **Chế độ test:** Các test riêng trong thư mục `conveyor_test/`, `relay_test/`, `limit_test/`, `stepper_test/`.
> Upload trực tiếp từng file `.ino` tương ứng để chạy test. Không còn define test mode trong firmware chính.

### 2. Python HMI
```bash
pip install pyserial
python hmi_robot.py
```
HMI tự động tìm cổng USB Serial và kết nối.

---

## Tham Số Cấu Hình

### Vị trí & Tốc độ

| Hằng số | Default | Mô tả |
|---------|---------|-------|
| `pick_j1/2/3` | 978, 377, 642 | Vị trí pick (signed steps, load từ EEPROM) |
| `place_j1/2/3[0]` | 0, 84, 782 | Vị trí place index 0 (load từ EEPROM) |
| `place_count` | 1 | Số vị trí place |
| `batch_size` | 1 | Số pallet mỗi đơn |
| `SPEED_US_J1..3` | 500,500,500 | Tốc độ di chuyển auto (µs/step) |
| `HOME_SPEED_US` | 350 | Tốc độ về home (µs/step) |
| `JOG_SPEED_US` | 500 | Tốc độ jog tay (µs/step) |

### Chiều di chuyển

| Hằng số | Default | Mô tả |
|---------|---------|-------|
| `DIR_HOME[]` | HIGH, HIGH, HIGH | Chiều về home (từng joint) |
| `JOG_LEFT_DIR` | LOW | Chiều gạt LEFT |
| `JOG_RIGHT_DIR` | HIGH | Chiều gạt RIGHT |

### Timing & Backoff

| Hằng số | Default | Mô tả |
|---------|---------|-------|
| `ACCEL_STEPS` | 30 | Số bước tăng/giảm tốc (trapezoidal) |
| `MOVE_SETTLE_MS` | 40 | Thời gian chờ giữa các joint (ms) |
| `HOME_BACKOFF_STEPS` | 200 | Lùi lại sau chạm CTHT (J2, J3) |
| `HOME_BACKOFF_J1` | 240 | Lùi lại J1 sau chạm CTHT |
| `LIFT_REDUCTION_STEPS` | 200 | Số bước giảm J2/J3 khi lift sau pick |
| `VACUUM_ON_DELAY_MS` | 500 | Thời gian bơm hút (ms) |
| `VACUUM_OFF_DELAY_MS` | 9000 | Thời gian nhả bơm (ms) |
| `DEBOUNCE_MS` | 50 | Debounce input switches thường (ms) |
| `LIMIT_DEBOUNCE_MS` | 200 | Debounce limit switch CTHT (ms, per-instance) |
| `LIMIT_SKIP` | 16 | Chỉ kiểm tra limit mỗi 16 lần loop/step |
| `LIMIT_DEBOUNCE_COUNT` | 5 | Số lần đọc LOW liên tiếp xác nhận limit (home + jog) |

---

## Cấu Trúc Code

### State Machine (SystemState)
```
SYS_IDLE → SYS_HOMING → SYS_RETURN_HOME_J1 → SYS_BACKOFF_J1 → ... 
  → SYS_WAIT_PALLET (both conveyors run)
  → SYS_CONVEYOR1_RUN → SYS_MOVE_TO_PICK (ik_move J1→J2→J3)
  → SYS_VACUUM_ON → SYS_LIFT_AFTER_PICK (ik_move)
  → SYS_RETURN_HOME_J1 → SYS_BACKOFF_J1 → SYS_RETURN_HOME_J23 → SYS_BACKOFF_J23
  → SYS_MOVE_TO_PLACE (ik_move J1→J2→J3) → SYS_VACUUM_OFF
  → SYS_RETURN_HOME_J1 → ... → SYS_BACKOFF_J23
  → SYS_CYCLE_DONE → SYS_EJECT_PALLET (nếu hết pallet) → SYS_WAIT_PALLET → repeat
```

### State Flow Detail
- **SYS_WAIT_PALLET**: Chạy cả CONV1 + CONV2. CB2 LOW → CONV2 dừng, CONV1 tiếp tục
- **SYS_MOVE_TO_PICK**: enterState khởi tạo `ik_move` với target = `{pick_j1, pick_j2, pick_j3}`
- **SYS_LIFT_AFTER_PICK**: `ik_move` với J1 giữ nguyên, J2/J3 giảm LIFT_REDUCTION_STEPS
- **SYS_LIFT_AFTER_PICK → SYS_RETURN_HOME_J1**: Set `home_before_place = true` → về home để xác nhận vị trí (bơm vẫn ON)
- **SYS_BACKOFF_J23**: Kiểm tra:
  - `initial_homing == true` → `SYS_WAIT_PALLET` (homing khởi tạo)
  - `home_before_place == true` → `SYS_MOVE_TO_PLACE` (sau lift, trước place)
  - else → `SYS_CYCLE_DONE` (cuối chu kỳ)

---

## Sơ Đồ Khối

```
┌─────────────────────────────────────────────────────────┐
│                    ARDUINO MEGA 2560                     │
│                                                          │
│  ┌──── TB6600 (Stepper) ────┐  ┌── Relay ────────────┐  │
│  │ D6   J1 STEP             │  │ D5   CONV1 (BT1)    │  │
│  │ D7   J1 DIR              │  │ D4   CONV2 (BT2)    │  │
│  │ D8   J2 STEP             │  │ D3   BOM (pump)     │  │
│  │ D9   J2 DIR              │  └──────────────────────┘  │
│  │ D10  J3 STEP             │                            │
│  │ D11  J3 DIR              │                            │
│  │ D12  J1 ENA              │                            │
│  │ D14  J2 ENA (=A0)        │  ┌── Jog Switches ──────┐  │
│  │ D15  J3 ENA (=A1)        │  │ D16  J1 Twist L (=A2)│  │
│  └──────────────────────────┘  │ D17  J1 Twist R (=A3)│  │
│                                │ D18  J2 Twist L (=A4)│  │
│  ┌── Limit / Home ─────────┐  │ D19  J2 Twist R (=A5)│  │
│  │ D22  CTHT1 (J1 home)    │  │ D20  J3 Twist L (SDA)│  │
│  │ D23  CTHT2 (J2 home)    │  │ D21  J3 Twist R (SCL)│  │
│  │ D24  CTHT3 (J3 home)    │  └──────────────────────┘  │
│  └──────────────────────────┘                            │
│                              ┌── System I/O ──────────┐  │
│  ┌── Sensors ─────────────┐  │ D25  Auto/Manual       │  │
│  │ D29  Cambien1 (NPN)    │  │ D26  Emergency Stop    │  │
│  │ D30  Cambien2 (NPN)    │  │ D27  Start button      │  │
│  └──────────────────────────┘  │ D28  Stop button       │  │
│                                │ D31  Reset Home btn    │  │
│                                └────────────────────────┘  │
│                                                          │
│     Serial USB ──── Python HMI (hmi_robot.py)            │
└─────────────────────────────────────────────────────────┘
```

---

## Test Modes

Các firmware test riêng trong thư mục tương ứng, upload trực tiếp bằng Arduino IDE.
Ngoài ra có thể bật test bằng define ở đầu `robot_arm_mega.ino`.

### Conveyor Test (`conveyor_test.ino`)
- Test 2 băng tải relay (D5=CONV1, D4=CONV2) + 2 cảm biến (D29=CB1, D30=CB2) — **Active HIGH**
- START → cả hai băng tải chạy
- CB2 LOW (pallet đến) → CONV2 dừng
- CB1 edge fall→rise (pack đến vị trí pick) → CONV1 dừng, mô phỏng pick 3s
- Sau 2 picks → CONV2 chạy (eject pallet đầy) → CB2 clear (HIGH) → CB2 arrive (LOW) → CONV2 dừng
- Lệnh Serial: `START`, `STOP`, `STAT`

### Relay Test (`relay_test/`)
- Test 3 relay BT1(D5) BT2(D4) BOM(D3) — **active HIGH** (đồng bộ main firmware)
- Serial commands: `1`=BT1 toggle, `2`=BT2 toggle, `3`=BOM toggle
- `0`=all OFF, `9`=all ON, `a`=auto test
- Kèm Python script `relay_test.py`

### Limit Switch Test (`limit_test.ino`)
- Test 3 limit switch CTHT1(D22) CTHT2(D23) CTHT3(D24)
- In ra Serial mỗi lần nhấn/nhả (debounce 50ms + 1s poll)

### Stepper Test (`stepper_test.ino`)
- Điều khiển từng joint qua Serial
- `1f`/`1b`/`1h`/`1s` (J1), `2f`/`2b`/`2h`/`2s` (J2), `3f`/`3b`/`3h`/`3s` (J3)
- f=fwd 700 steps, b=bwd 700 steps, h=home (chạm CTHT), s=stop

### Pin Test (`pin_test.ino`)
- Test tất cả chân digital D2-D53 (INPUT_PULLUP), chạm GND để kiểm tra

---

## Xử Lý Sự Cố

| Vấn đề | Nguyên nhân | Fix |
|--------|-------------|-----|
| Motor không quay | Thiếu GND chung TB6600-Arduino | Nối GND Arduino với PUL-/DIR- |
| Motor rung không quay | Dòng TB6600 chưa đủ | Chỉnh DIP switch TB6600 (0.5A~4A) |
| Motor rung không quay | Driver hỏng | Thay TB6600 mới |
| Jog switch không hoạt động | Sai chiều đấu dây | Kiểm tra: gạt ON → pin = LOW |
| Home không phát hiện | CTHT chưa gạt (nối GND) | Gạt switch để nối pin xuống GND |
| Home sai chiều | DIR_HOME sai | Đảo DIR_HOME cho joint đó |
| Limit switch nhiễu (false trigger) | EMI từ TB6600 driver | 200ms timer Debounce + skip 16 loop/step + 20 lần đọc LOW liên tiếp |
| Limit switch không phát hiện khi chạm | Timer Debounce bị reset bởi nhiễu liên tục | Limit check dùng `digitalRead()` raw với counter-based filter, không qua timer |
| Python HMI không kết nối | Sai port / thiếu driver | Chọn đúng cổng COM, baud 115200 |
| Motor chạy ồn / giật | Acceleration quá nhanh | Tăng `ACCEL_STEPS` hoặc giảm tốc độ |
| Chế độ Auto không chạy | Homing chưa hoàn thành | Chờ homing xong, kiểm tra CTHT đã gạt |
| CAMBIEN2 không phát hiện | Cảm biến sai vị trí / đấu dây | Kiểm tra NPN output: có vật = GND |
| Driver nóng | ENA luôn bật (holding torque) | Cố ý: motor giữ vị trí; lắp tản nhiệt nếu cần |
| MOVEJ "Hoàn tất" nhưng không chạy | Tốc độ poll chưa đủ | 200ms delay trước poll đầu tiên (đã fix) |
| Emergency → không thể điều khiển bằng nút vật lý | EMG NC switch chưa release | Nhả nút EMG (D26) → auto-recovery. Hoặc serial `RESET` |
| PB_START không bật pump | `emergency = true` → manual mode block bị skip | Nhả nút EMG hoặc gửi `RESET` |

---

## Hiệu Chỉnh Calibration

### steps_per_deg và home_offset

Mỗi joint có 2 tham số calibration lưu trong EEPROM:

| Tham số | Kiểu | Bytes | Mô tả |
|---------|------|-------|-------|
| `kin_spd[j]` | float32 | 4 | Số step ứng với 1 độ (steps_per_deg) |
| `kin_hoff[j]` | float32 | 4 | Góc offset tại home (độ) |

Địa chỉ EEPROM bắt đầu từ 200, mỗi joint 8 bytes.

### Quy trình hiệu chỉnh

1. **Đo steps_per_deg cho từng joint:**
   - Jog joint đến 2 vị trí cách nhau biết trước (vd: 90°)
   - Ghi lại số step chênh lệch → `steps_per_deg = delta_steps / delta_deg`
   - Gửi: `SETCALIB 0 12.5 0.0` (J1, spd=12.5, hoff=0.0)

2. **Đo home_offset:**
   - Home joint (chạm CTHT, backoff)
   - Dùng thước đo góc thực tế so với tính toán
   - `home_offset = actual_deg - computed_deg`
   - Gửi: `SETCALIB 0 12.5 -2.3` (J1, spd=12.5, hoff=-2.3°)

3. **Kiểm tra:**
   - Dùng `GETCALIB` để xem tham số hiện tại
   - Jog đến vị trí bất kỳ, dùng `GETXYZ` kiểm tra tọa độ FK
   - Gửi `MOVEXYZ` với tọa độ biết trước, verify bằng thước đo

### Giá trị mặc định

- `kin_spd[] = 10.0` (ước lượng ban đầu, cần hiệu chỉnh)
- `kin_hoff[] = 0.0` (chưa offset)
- Có thể reset về mặc định bằng `EEDEFAULT` (chỉ áp dụng cho pick/place/calib — cần restart)

---

## Lịch Sử Thay Đổi

### Session 2026-05-25 — Firmware-side kinematics + HMI thin client

#### Tính năng mới: Kinematics trên firmware

- Forward Kinematics (`forwardKinematics()`): joint steps → (x, y, z) cm, dùng DH parameters
- Inverse Kinematics (`inverseKinematics()`): (x, y, z) cm → joint steps, kiểm tra joint limits
- Multi-move sequencer (`ik_move` struct + `advanceIKMove()`): MOVEJ J1→J2→J3 tuần tự qua `onMoveComplete()` callback
- Calibration params `kin_spd[]`, `kin_hoff[]` lưu EEPROM (địa chỉ 200+, 8 bytes/joint)
- Serial commands mới: `GETXYZ`, `MOVEXYZ`, `SETCALIB`, `GETCALIB`

#### HMI thin client (kinematics)

- **FK display**: HMI gửi `GETXYZ` định kỳ (500ms), hiển thị XYZ từ firmware (fallback local FK nếu chưa có response)
- **IK Move**: HMI gửi `MOVEXYZ x y z`, firmware tự tính IK + chạy MOVEJ tuần tự
- HMI parse: `XYZ=`, `IK_MOVING`, `IK_DONE`, `IK_UNREACHABLE`, `IK_BUSY`
- `kin.check_step_limits()` vẫn dùng cho GO button (MOVEJ trực tiếp)

#### Files thay đổi

| File | Thay đổi |
|------|----------|
| `robot_arm_mega.ino` | Thêm FK/IK functions, `ik_move` struct, `advanceIKMove()`, GETXYZ/MOVEXYZ/SETCALIB/GETCALIB commands, EEPROM calibration save/load |
| `hmi_robot.py` | XYZ/IK response parsing (`_parse_xyz`, `_parse_ik_moving`), GETXYZ display thay local FK, MOVEXYZ thay local IK + MOVEJ sequence |

---

### Session 2026-05-24 — Hoàn thiện firmware + HMI bug fixes + MOVEJ feature

#### Pin & Relay
- CONV1 từ D2 → D5 (do D2-D36 hỏng)
- BT2 và BOM swap: BT2=D4, BOM=D3
- Relay chuyển từ active LOW → HIGH (code đúng, sửa comment dòng 16 và 86)

#### Input logic
- Tất cả input switches: NO → GND, INPUT_PULLUP (không đổi)
- EMG: maintained switch, kiểm tra mỗi loop (db_emg.read() == LOW)
- PB_STOP: momentary switch, rising edge trigger
- Cả 2 gọi `manualEmergencyStop()`

#### CAMBIEN logic
- CAMBIEN1: level-based → **rising edge detection** (LOW→HIGH = pack tại vị trí pick)
  - `cb1_last` tracks previous state, `cb1_fell` set on falling edge
  - Rising edge → SYS_MOVE_TO_PICK_J1
  - Both reset khi vào SYS_CONVEYOR1_RUN
- CAMBIEN2: LOW = pallet present (không đổi)

#### State machine fixes
- `SYS_BACKOFF_J3` → `SYS_CYCLE_DONE` (fix bug counter không tăng part_count/place_index/order_remaining)
- Thêm `initial_homing` flag:
  - `true` trong SYS_HOMING enterState
  - `false` trong SYS_VACUUM_OFF enterState
  - Routing: SYS_BACKOFF_J3 → SYS_WAIT_PALLET (initial) vs SYS_CYCLE_DONE (cycle return)
- **Auto start bằng PB_START (D27), Stop bằng PB_STOP (D28) — không auto-start khi gạt mode**
  - D25 (AUTO_MAN): chỉ báo mode, không còn tự động chạy cycle
  - D27 (PB_START): auto mode → start cycle với config đã load (batch_size, place_count)
  - D28 (PB_STOP): auto mode → dừng cycle graceful (conv1/2 stop, SYS_IDLE)
  - D26 (EMG): giữ nguyên emergency stop
- Mode switch gọi `stopMove()` nếu mover active (không block)
- RESETHOME hoạt động trong cả manual và auto mode

#### Timing & Backoff
- `VACUUM_OFF_DELAY_MS`: 500 → **9000ms** (9s nhả chân không)
- `HOME_BACKOFF_J1` = **190** (riêng J1, J2/J3 dùng HOME_BACKOFF_STEPS = 200)
- Motor idle timeout: **disabled** (commented out) — ENA luôn bật, giữ vị trí

#### Serial commands mới
- `MOVEJ1/2/3 {value}` — absolute joint move (manual mode only, auto_mode guard)
- `SAVECFG` — flush config to EEPROM
- `EEDEFAULT` — clear EEPROM magic byte (load firmware defaults on next boot)
- `moveTo(int joint, int32_t target)` — uses `int` parameter (Arduino builder workaround)

#### Firmware defaults
- pick: {1128, 118, 39}
- place[0]: {-4, -59, -3}
- place_count = 1, batch_size = 1

#### HMI improvements
- Restructure UI: Thanh thông tin ngang + khối chức năng (INPUT/OUTPUT)
  - Block: Băng Tải & Cảm Biến (CB1/CB2 input → BT1/BT2 output)
  - Block: Bơm Chân Không (Pump ON/OFF)
  - Block: Tay Máy & Jog (jog switch input → jog button output)
  - Block: Điều Khiển Tự Động (A/M/Run/Home input → START/STOP/batch/EMG output)
  - Block: Cài Đặt Vị Trí (Set joint + Pick/Place)
- Log với màu sắc theo level: INFO(green), WARN(orange), ERROR(red), ARDUINO(blue)
- Log tự động giới hạn 500 dòng, nút Xóa log
- Mũi tên hướng di chuyển (▲/▼) cạnh J1/J2/J3 khi joint đang chạy
- Nút jog hiển thị "◀ LÙI" / "TIẾN ▶" thay vì "<<"/">>"
- Đã sửa: `_jv_send_next` cleanup nằm trong if block (tránh NoneType error)
- Đã sửa: `self.after()` → `self.root.after()` (HmiApp không phải tk widget)
- Đã sửa: `_jv_poll()` synchronous call → `self.root.after(200, self._jv_poll)`
- `_last_mov` tracking từ MOV field trong status parse
- `_jv_focus` flag: FocusIn/FocusOut trên joint spinboxes
- OK buttons + Enter key binding cho batch/place spinboxes
- Joint position + direction arrows + homed status trên dashboard
- Đóng gói bottom frame TRƯỚC content frame để log không bị che

### Session 2026-05-24 — Config display & direct-edit trên HMI

#### Firmware commands mới
- `PKJ1/2/3 {v}` — set pick joint 1/2/3 = v (không chạy motor), ghi EEPROM
- `PLJ1/2/3 {idx} {v}` — set place joint 1/2/3 tại index idx = v, ghi EEPROM

#### HMI improvements
- SerialWorker mới parse config lines (PICK=/PLACE/PLACEN=/BATCH=) từ GETPOS response vào `config_data`
- Block "Cài Đặt Vị Trí": thêm section "Xem / Sửa thông số cấu hình"
  - Nút "Lấy Config" gọi GETPOS, hiển thị pick/place/batch/placen trong spinboxes
  - Pick [J1 J2 J3]: 3 spinboxes + "Áp Dụng Pick" gửi PKJ1/2/3
  - Place [J1 J2 J3] + place index spinbox + "Áp Dụng Place" gửi PLJ1/2/3
  - Batch + PlaceN spinboxes với nút OK riêng
- Auto-fetch config sau khi kết nối thành công (delay 1s)
- Place index trace tự động cập nhật display khi đổi index

---

### Session 2026-05-25 — Kinematics & Joint soft limits & Bug fixes

#### Tính năng mới: Động học Robot (Kinematics)

**File mới: `kinematics.py`** — Engine động học dùng thông số D-H từ báo cáo ĐATN.

| Thông số | Giá trị | Mô tả |
|---------|---------|-------|
| d1 | 13 cm | Chiều cao đế đến khớp 2 |
| a2 | 14 cm | Chiều dài upper arm (link 2) |
| a3 | 14 cm | Chiều dài forearm (link 3) |
| a4 | 5.5 cm | Chiều dài cổ tay (link 4) |
| a5 | 2.5 cm | Offset đầu kẹp (link 5) |

- **Forward Kinematics (FK)**: `joint steps → (x, y, z) cm` — hiển thị real-time trên HMI
- **Inverse Kinematics (IK)**: `(x, y, z) cm → joint steps` — nhập XYZ → tự động tính MOVEJ
- **Calibration**: `steps_per_deg`, `home_offset_deg` cho từng khớp (configurable)
- **Workspace check**: Kiểm tra vùng với tới trước khi di chuyển
- **Joint limit check**: `_STEP_LIMITS` kiểm tra bounds trước khi gửi lệnh

**Tích hợp HMI:**
- Hiển thị XYZ trong thanh thông tin hệ thống (cập nhật 500ms)
- Mục "IK: Nhập XYZ (cm) → tính góc khớp" trong block Cài Đặt Vị Trí
  - 3 ô nhập X, Y, Z + nút "IK Move"
  - Tự động tính toán IK, gửi MOVEJ1/2/3 tuần tự
  - Báo "Ngoài vùng với tới" nếu không với tới được

#### Joint Soft Limits (Firmware)

```cpp
const int32_t JOINT_MIN[] = {-10000, -500, -4000};
const int32_t JOINT_MAX[] = {10000, 2000, 4000};
```

- `moveTo()` kiểm tra target trước khi di chuyển — reject nếu ngoài giới hạn
- Gửi `LIMIT_REJECT J<n> target=... limit=[...]` ra Serial → HMI log
- J2 (shoulder) có giới hạn hẹp nhất để tránh va chạm cơ khí
- HMI cũng validate trước khi gửi (`kin.check_step_limits()`)

#### Auto-home behavior change

- **Không còn auto-home khi restart/khởi tạo**. Hệ thống vào `SYS_IDLE` ngay.
- **Auto-home khi chuyển sang Auto mode**: Nếu chưa homed (`!all_homed`), tự động vào `SYS_HOMING` trước khi cho phép chạy cycle.
- Vẫn có thể home thủ công qua nút HOME (HMI), HOME1/2/3, hoặc RESETHOME vật lý.

#### Bug fixes

| Bug | Nguyên nhân | Fix |
|-----|-------------|-----|
| **MOVEJ dừng ở J1** (không chạy J2, J3) | `_jv_poll` dùng `_last_mov` (cập nhật 500ms) — bỏ lỡ MOV=1 cho chuyển động ngắn | Dùng real-time `serial_worker.get_status()`, thêm fallback `_mov_seen = True` |
| **Jog dừng sớm** (trước khi chạm limit) | Limit check dùng `digitalRead()` raw — nhiễu rung motor gây false LOW | Dùng `db_ctht[mover.joint].read()` (50ms debounce) thay vì raw read |
| **Auto restart → home không mong muốn** | `SYS_IDLE` auto-homing khi `!all_homed` | Bỏ auto-home khỏi `SYS_IDLE`, chỉ home khi chuyển sang Auto mode |

#### HMI improvements
- Thêm module `kinematics.py` (FK, IK, step limits, workspace check)
- Thêm hiển thị XYZ real-time trên dashboard
- Thêm IK input (X, Y, Z) + nút "IK Move" với validation
- `_jv_poll` sửa dùng real-time MOV từ `serial_worker.get_status()`
- Joint step validation trước khi gửi MOVEJ (cả GO và IK Move)
- Log tự động hiển thị `LIMIT_REJECT` từ Arduino

### Session 2026-05-27 — Auto cycle dùng ik_move + limit backoff + EMG NC

#### Auto cycle ik_move

- Gộp `SYS_MOVE_TO_PICK_J1/J2/J3` → `SYS_MOVE_TO_PICK` dùng ik_move multi-move sequencer
- Gộp `SYS_MOVE_TO_PLACE_J1/J2/J3` → `SYS_MOVE_TO_PLACE` dùng ik_move
- `advanceIKMove()` gọi `runAutoStateMachine()` khi IK_DONE → state machine tiếp tục
- Pick/place không còn qua state machine từng joint — nhanh hơn, code gọn hơn
- Default pick: 978, 261, 702
- Default place[0]: 22, 47, 885

#### Limit home threshold

- `lim_debounce` homing giảm từ 20 → 5 (đồng nhất với jog) — overshoot từ ~336 steps xuống ~96 steps

#### EMG NC switch

- Xác nhận EMG là NC → GND: released = LOW, pressed = NO/floating = HIGH
- `emg_pressed = db_emg.read() == HIGH`
- Auto-recovery: `was_emg_pressed` tracking → khi release (HIGH→LOW) gọi `manualReset()`

#### Files thay đổi

| File | Thay đổi |
|------|----------|
| `robot_arm_mega.ino` | State enum gộp pick/place, ik_move auto cycle, advanceIKMove gọi runAutoStateMachine, lim_debounce 5 cả home+jog, EMG NC logic, default pick/place mới |
| `README_ARDUINO.md` | State flow pick/place ik_move, default values, EMG NC, lim_debounce 5, change log |

---

### Session 2026-05-26 — Noise rejection fix + EMG auto-recovery + limit check rewrite

#### Limit switch noise rejection (3-layer filter)

| Layer | Mô tả | Giá trị |
|-------|-------|---------|
| 1 | Per-instance timer Debounce (`db_ctht[]`) | 200ms (riêng CTHT, các input khác giữ 50ms) |
| 2 | Skip counter (`lim_skip`) | Check limit mỗi 16 lần loop/step |
| 3 | Consecutive LOW counter (`lim_debounce`) | 5 lần đọc LOW liên tiếp (cả home và jog) |

- `Debounce` struct: thêm field `ms` cho phép per-instance debounce time
- `db_ctht[0..2].init(pin, 200)` — limit switch debounce 200ms (các input khác 50ms)

#### Limit check dùng raw pin thay vì timer Debounce

- **Problem**: Timer-based Debounce reset timer trên mỗi transition. EMI từ TB6600 gây transition liên tục → timer không bao giờ expire → `state` không bao giờ flip sang LOW dù switch vật lý đã nhấn.
- **Fix**: Chuyển từ `db_ctht[].read()` → `digitalRead(home_lim_pins[])` trong cả `updateMove()` (home mode) và jog limit check. Noise rejection dùng counter (`lim_skip + lim_debounce`) thay vì timer — counter không bị reset bởi nhiễu EMI, chỉ reset khi pin đọc HIGH.

#### Jog limit backoff

- Khi jog chạm limit switch: `stopMove()` → `startMove()` backoff (`HOME_BACKOFF_J1`=190 / `HOME_BACKOFF_STEPS`=200)
- Backoff dùng `home_single_joint` mechanism: `onMoveComplete()` tự động mark homed sau backoff
- Jog limit `lim_debounce = 5`, home limit `lim_debounce = 5` (đồng nhất, 80 steps = ~28ms từ phát hiện đến dừng)

#### EMG auto-recovery (NC switch)

- EMG switch là NC → GND: released = LOW (GND), pressed = NO/floating = HIGH
- `emg_pressed = db_emg.read() == HIGH` — HIGH = pressed = emergency
- Dùng `was_emg_pressed` static bool tracking rising → falling edge
- Khi nhả EMG (HIGH→LOW transition): `!emg_pressed && was_emg_pressed` → tự động `manualReset()`
- Không cần serial `RESET` command để phục hồi — chỉ cần nhả nút EMG vật lý

#### Fix bug chain: Emergency → pump không hoạt động

- **Problem**: Khi `emergency = true`, block `if (!auto_mode && !emergency)` bị skip → physical PB_START không toggle pump
- **Root cause**: Không có cơ chế thoát emergency bằng nút vật lý
- **Fix**: EMG auto-recovery (ở trên) giải quyết gốc vấn đề

#### Files thay đổi

| File | Thay đổi |
|------|----------|
| `robot_arm_mega.ino` | Debounce struct per-instance ms, db_ctht init(,200), limit check dùng digitalRead, lim_debounce 5 (home+jog), lim_skip 16, jog limit backoff, EMG auto-recovery NC switch |
| `README_ARDUINO.md` | Cập nhật docs debounce limit switch, EMG auto-recovery NC switch, jog limit backoff, change log |
| `pin_mapping.md` | Cập nhật EMG thành NC → GND, HIGH = pressed |
| `test_limit_noise.py` | Script mới: poll TEST_LIMIT 100ms để quan sát nhiễu |

---

### Session 2026-05-26 — Lift-after-pick + home-before-place + both conveyors at init

#### Tính năng mới

- **SYS_LIFT_AFTER_PICK**: Sau khi bơm hút ON, arm lift lên (J2/J3 giảm `LIFT_REDUCTION_STEPS=200`) trước khi về home → place
- **home_before_place flag**: Sau lift, arm về home (J1 → J23 limit switches) để xác nhận vị trí trước khi place. Bơm vẫn ON trong suốt quá trình.
- **SYS_WAIT_PALLET chạy cả 2 băng tải**: CONV1 + CONV2 cùng chạy khi bắt đầu chu kỳ. CB2 LOW → CONV2 dừng, CONV1 tiếp tục.

#### Conveyor test update

- Logic coordinated: START → cả hai chạy → CB2 stop → CB1 edge pick → 2 picks eject → sensor clear → sensor arrive → stop

#### Limit switch noise

- Reverted `updateMoves()` limit check to original (before step, `lim_skip=16`, `lim_debounce=5`)

#### Files thay đổi

| File | Thay đổi |
|------|----------|
| `robot_arm_mega.ino` | Thêm `home_before_place` flag, SYS_LIFT_AFTER_PICK → homing → SYS_MOVE_TO_PLACE, SYS_WAIT_PALLET chạy cả 2 conv, revert limit check |
| `conveyor_test/conveyor_test.ino` | Logic coordinated CONV1+CONV2 với CB1 edge pick + CB2 pallet eject sensor-based |
| `README_ARDUINO.md` | Updated auto cycle flow, state diagram, defaults, conveyor test, changelog |
