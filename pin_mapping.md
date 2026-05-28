# Pin Mapping: PLC Mitsubishi FX3U-32WT → Arduino Mega 2560

Tất cả chân được sắp xếp từ D2 đến D31. Dễ đấu nối, dễ kiểm tra.

> **Lưu ý:** Do chân D32-D36 trên board gốc bị hỏng, băng tải chuyển xuống D3-D5 và bơm xuống D3.
> BT2 & BOM đã swap: CONV2(BT2)=D4, BOM=D3.
> CONV1 = D5.
> Tất cả relay active HIGH: HIGH = chạy, LOW = dừng.
> Tất cả input switches (AUTO_MAN, EMG, PB_START, PB_STOP, RESETHOME, jog): NO → GND, INPUT_PULLUP.

## Legend

| Symbol | Meaning |
|--------|---------|
| NO | Normally Open (nhấn → đóng) |
| NC | Normally Closed (thường đóng, nhấn → hở) |
| NPN | Cảm biến loại NPN (output kéo xuống GND khi phát hiện) |
| INPUT_PULLUP | Arduino dùng điện trở kéo lên nội bộ 5V (~20kΩ) |
| Relay | HIGH = run, LOW = stop, direction fixed by wiring |
| 5V relay | Relay trung gian 5V kích 24V relay cũ |

---

## Output Mapping — Stepper Motors (TB6600)

| # | PLC | Label | Mô tả | Arduino Pin | Kiểu tín hiệu | Ghi chú |
|---|-----|-------|-------|-------------|---------------|---------|
| 1 | Y000 | `J1_STEP` | Xung STEP — Joint 1 | **D6** | 5V → TB6600 PUL+ | PUL- nối GND chung |
| — | — | `J1_DIR` | Chiều quay — Joint 1 | **D7** | 5V → TB6600 DIR+ | DIR- nối GND chung |
| 2 | Y001 | `J2_STEP` | Xung STEP — Joint 2 | **D8** | 5V → TB6600 PUL+ | PUL- nối GND chung |
| — | — | `J2_DIR` | Chiều quay — Joint 2 | **D9** | 5V → TB6600 DIR+ | DIR- nối GND chung |
| 3 | Y002 | `J3_STEP` | Xung STEP — Joint 3 | **D10** | 5V → TB6600 PUL+ | PUL- nối GND chung |
| — | — | `J3_DIR` | Chiều quay — Joint 3 | **D11** | 5V → TB6600 DIR+ | DIR- nối GND chung |
| — | — | `J1_ENA` | Enable J1 (LOW=chạy) | **D12** | 5V → TB6600 ENA+ | ENA- nối GND chung |
| — | — | `J2_ENA` | Enable J2 (LOW=chạy) | **D14 (A0)** | 5V → TB6600 ENA+ | ENA- nối GND chung |
| — | — | `J3_ENA` | Enable J3 (LOW=chạy) | **D15 (A1)** | 5V → TB6600 ENA+ | ENA- nối GND chung |

## Output Mapping — Actuator (Relay)

| # | PLC | Label | Mô tả | Arduino Pin | Kiểu tín hiệu | Ghi chú |
|---|-----|-------|-------|-------------|---------------|---------|
| 9 | Y010 | `CONV1` | Băng tải 1 — Relay | **D5** | 5V relay (active HIGH) | HIGH=chạy, LOW=dừng |
| 10 | Y011 | `CONV2` | Băng tải 2 — Relay | **D4** | 5V relay (active HIGH) | HIGH=chạy, LOW=dừng |
| 11 | Y012 | `BOM` | Bơm chân không | **D3** | 5V relay → 24V relay | HIGH=bật, LOW=tắt |

> Relay active HIGH: HIGH = chạy (relay đóng), LOW = dừng (relay hở).
> Không điều khiển chiều (chiều cố định theo cách đấu dây).

## Input Mapping — Jog Switches (Công tắc tay gạt)

| # | PLC | Label | Mô tả | Arduino Pin | Kiểu tín hiệu | Ghi chú |
|---|-----|-------|-------|-------------|---------------|---------|
| 7 | X006 | `J1_JOG_L` | J1 Twist LEFT | **D16 (A2)** | NO → GND | Gạt trái = LOW |
| 8 | X007 | `J1_JOG_R` | J1 Twist RIGHT | **D17 (A3)** | NO → GND | Gạt phải = LOW |
| 10 | X011 | `J2_JOG_L` | J2 Twist LEFT | **D18 (A4)** | NO → GND | Gạt trái = LOW |
| 11 | X012 | `J2_JOG_R` | J2 Twist RIGHT | **D19 (A5)** | NO → GND | Gạt phải = LOW |
| 13 | X014 | `J3_JOG_L` | J3 Twist LEFT | **D20 (SDA)** | NO → GND | Gạt trái = LOW |
| 14 | X015 | `J3_JOG_R` | J3 Twist RIGHT | **D21 (SCL)** | NO → GND | Gạt phải = LOW |

## Input Mapping — Limit Switches / Home Sensors (CTHT)

| # | PLC | Label | Mô tả | Arduino Pin | Kiểu tín hiệu | Ghi chú |
|---|-----|-------|-------|-------------|---------------|---------|
| 9 | X010 | `CTHT1` | Home sensor Joint 1 | **D22** | NO → GND | Nhấn = LOW → home |
| 12 | X013 | `CTHT2` | Home sensor Joint 2 | **D23** | NO → GND | |
| 15 | X016 | `CTHT3` | Home sensor Joint 3 | **D24** | NO → GND | |

## Input Mapping — System I/O

| # | PLC | Label | Mô tả | Arduino Pin | Kiểu tín hiệu | Ghi chú |
|---|-----|-------|-------|-------------|---------------|---------|
| 1 | X000 | `AUTO_MAN` | Công tắc Auto/Manual | **D25** | NO → GND | Gạt Auto = LOW (chỉ báo mode, không auto-start) |
| 2 | X001 | `EMG` | Dừng khẩn cấp | **D26** | NC → GND | Nhấn = NO/floating = HIGH → emergency stop. Nhả → auto-recovery |
| 3 | X002 | `PB_START` | Nút Start / Toggle BOM | **D27** | NO → GND | Auto: start. Manual: mỗi lần nhấn đổi trạng thái bơm |
| 4 | X003 | `PB_STOP` | Nút Stop Auto | **D28** | NO → GND | Nhấn = LOW → dừng auto (graceful, không emergency) |
| 5 | X004 | `CAMBIEN1` | Cảm biến băng tải 1 | **D29** | NPN | Phát hiện = LOW |
| 6 | X005 | `CAMBIEN2` | Cảm biến băng tải 2 | **D30** | NPN | Phát hiện = LOW |
| 16 | X017 | `RESETHOME` | Reset về Home | **D31** | NO → GND | Nhấn = LOW |

---

## Noise Filter Wiring Table

| Pin | Label | Type | Filter Component | Wiring |
|-----|-------|------|-----------------|--------|
| **D22** | CTHT1 | Input (limit switch) | 1µF electrolytic (+) → D22, (-) → GND | Cap in parallel with switch |
| **D23** | CTHT2 | Input (limit switch) | 1µF electrolytic (+) → D23, (-) → GND | Cap in parallel with switch |
| **D24** | CTHT3 | Input (limit switch) | 1µF electrolytic (+) → D24, (-) → GND | Cap in parallel with switch |
| **D29** | CAMBIEN1 | Input (NPN sensor) | 0.5µF electrolytic (+) → D29, (-) → GND | Cap at Arduino pin to GND |
| **D30** | CAMBIEN2 | Input (NPN sensor) | 0.5µF electrolytic (+) → D30, (-) → GND | Cap at Arduino pin to GND |
| **D6** | J1_STEP | Output (TB6600) | 220Ω series resistor | Arduino D6 → 220Ω → TB6600 PUL+ |
| **D7** | J1_DIR | Output (TB6600) | 220Ω series resistor | Arduino D7 → 220Ω → TB6600 DIR+ |
| **D8** | J2_STEP | Output (TB6600) | 220Ω series resistor | Arduino D8 → 220Ω → TB6600 PUL+ |
| **D9** | J2_DIR | Output (TB6600) | 220Ω series resistor | Arduino D9 → 220Ω → TB6600 DIR+ |
| **D10** | J3_STEP | Output (TB6600) | 220Ω series resistor | Arduino D10 → 220Ω → TB6600 PUL+ |
| **D11** | J3_DIR | Output (TB6600) | 220Ω series resistor | Arduino D11 → 220Ω → TB6600 DIR+ |

> **Note:** Internal 20kΩ pullup on D22-D24, D29-D30 forms RC with the cap. No external resistor needed.

## Summary: Tất cả chân đã dùng

| Khoảng | Số chân | Chức năng |
|--------|---------|-----------|
| D2 | 1 | Trống |
| D3 | 1 | BOM (bơm chân không) |
| D4 | 1 | CONV2 (băng tải 2) |
| D5 | 1 | CONV1 (băng tải 1) |
| D6–D12 | 7 | Stepper: STEP(3) + DIR(3) + ENA_J1 |
| D13 | 1 | Built-in LED (debug) |
| D14–D15 | 2 | ENA_J2, ENA_J3 (A0, A1) |
| D16–D21 | 6 | Jog switches (A2–A5, SDA, SCL) |
| D22–D24 | 3 | CTHT home sensors |
| D25–D31 | 7 | System I/O |
| **Tổng** | **30** | |

Còn trống: D32–D53, A6–A15 (mở rộng sau).

---

## TB6600 — Sơ đồ đấu nối chi tiết

```
Cách đấu đúng (Common Cathode):

  Arduino Mega                   TB6600
  ────────────                  ─────────
  GND (chung)  ──────────────── PUL-
  D6 (STEP)    ──────────────── PUL+
  GND (chung)  ──────────────── DIR-           (Joint 1)
  D7 (DIR)     ──────────────── DIR+
  D12 (ENA)    ──────────────── ENA+
  GND (chung)  ──────────────── ENA-

  GND (chung)  ──────────────── PUL-
  D8 (STEP)    ──────────────── PUL+
  GND (chung)  ──────────────── DIR-           (Joint 2)
  D9 (DIR)     ──────────────── DIR+
  D14 (ENA)    ──────────────── ENA+
  GND (chung)  ──────────────── ENA-

  GND (chung)  ──────────────── PUL-
  D10 (STEP)   ──────────────── PUL+
  GND (chung)  ──────────────── DIR-           (Joint 3)
  D11 (DIR)    ──────────────── DIR+
  D15 (ENA)    ──────────────── ENA+
  GND (chung)  ──────────────── ENA-

TB6600 VCC: +24V (nguồn hệ thống)
TB6600 GND: 0V (nguồn hệ thống)
```

---

## Relay — Sơ đồ đấu nối băng tải

```
                    5V Relay Module (x2)
              ┌──────────────────────┐
 Arduino      │                      │       Motor DC
 ────────     │                      │       (băng tải)
               │                      │
  D5 ────────► IN1 (Signal)           │
               │                      │─── COM1 ──── 24V+ (nguồn)
 GND ────────► GND                   │─── NO1  ──── Motor 1 (+)
 5V  ────────► VCC                   │
               │                      │   Motor 1 (-) ──── GND nguồn
               │   (Relay 1: CONV1)   │
               │                      │
 D4 ────────► IN2 (Signal)           │
               │                      │─── COM2 ──── 24V+ (nguồn)
               │                      │─── NO2  ──── Motor 2 (+)
               │   (Relay 2: CONV2)   │
               └──────────────────────┘   Motor 2 (-) ──── GND nguồn

Bảng điều khiển:
┌──────────┬──────────────────┐
│ Tín hiệu │ Băng tải         │
├──────────┼──────────────────┤
│ HIGH     │ Chạy (relay đóng)│
│ LOW      │ Dừng (relay hở)  │
└──────────┴──────────────────┘
```

---

## Vacuum Pump — Sơ đồ đấu nối relay

```
Arduino (5V)       5V Relay Module         24V Relay (cũ)         Tải
D3 ──────────────► SIGNAL IN
                   │
              [5V coil]                   RL3 COM ──── Bơm 220V
                   │                      RL3 NO  ──── 220V/L
              COM ────┬─── [24V coil+]
              NO  ────┘
GND ──────────► GND         [24V coil-] ─── GND nguồn 24V
5V  ──────────► VCC
```

---

## Cảm biến NPN — Sơ đồ đấu nối

```
Arduino Mega          Cảm biến tiệm cận NPN (3 dây)
────────────          ─────────────────────────────
D29 (INPUT) ───────── Brown  (V+)  ─── +24V
                      Black   (Out) ─── D29
GND          ───────── Blue    (GND) ─── 0V nguồn 24V

D30 (INPUT) ───────── Brown  (V+)  ─── +24V
                      Black   (Out) ─── D30
GND          ───────── Blue    (GND) ─── 0V nguồn 24V
```

---

## Tổng kết sử dụng chân

| Nhóm | Số chân | Cụ thể |
|------|---------|--------|
| Điều khiển Step motor | 9 | D6(D7), D8(D9), D10(D11) + ENA D12,D14,D15 |
| Jog switches (tay gạt) | 6 | D16,D17,D18,D19,D20,D21 |
| CTHT / Home sensors | 3 | D22,D23,D24 |
| Nút nhấn / Công tắc | 4 | D25(D26),D27,D28,D31 |
| Cảm biến tiệm cận | 2 | D29,D30 |
| Relay băng tải | 2 | D4 (CONV2), D5 (CONV1) |
| Bơm chân không | 1 | D3 (BOM) |
| LED (built-in) | 1 | D13 (debug) |
| Trống | 1 | D2 |
| **Tổng** | **30** | |

Còn dư **22 chân digital** (D32-D53) và **16 chân analog** (A6-A15, A0-A1 used as D14-D15) để mở rộng sau.

---

## Bảng tra nhanh X/Y → GPIO

| PLC | Chức năng | Arduino Pin | I/O | Logic |
|-----|-----------|-------------|-----|-------|
| X000 | Auto/Manual switch | D25 | Input | LOW=Auto (chỉ báo) |
| X001 | EMG (emergency stop) | D26 | Input | HIGH (NO/floating) = pressed → emergency. LOW (GND) = released. Auto-recovery |
| X002 | PB_START (Start/Toggle) | D27 | Input | LOW=nhấn → auto: start, manual: toggle BOM |
| X003 | PB_STOP (Stop Auto) | D28 | Input | LOW=nhấn → stop auto |
| X004 | CAMBIEN1 (sensor BT1) | D29 | Input | NPN, LOW=phát hiện |
| X005 | CAMBIEN2 (sensor BT2) | D30 | Input | NPN, LOW=phát hiện |
| X006 | J1_JOG_L (xoay trái) | D16 | Input | LOW=gạt |
| X007 | J1_JOG_R (xoay phải) | D17 | Input | LOW=gạt |
| X010 | CTHT1 (home J1) | D22 | Input | LOW=chạm |
| X011 | J2_JOG_L (xoay trái) | D18 | Input | LOW=gạt |
| X012 | J2_JOG_R (xoay phải) | D19 | Input | LOW=gạt |
| X013 | CTHT2 (home J2) | D23 | Input | LOW=chạm |
| X014 | J3_JOG_L (xoay trái) | D20 | Input | LOW=gạt |
| X015 | J3_JOG_R (xoay phải) | D21 | Input | LOW=gạt |
| X016 | CTHT3 (home J3) | D24 | Input | LOW=chạm |
| X017 | RESETHOME | D31 | Input | LOW=nhấn |
| Y000 | J1_STEP + J1_DIR | D6, D7 | Output | STEP+DIR |
| Y001 | J2_STEP + J2_DIR | D8, D9 | Output | STEP+DIR |
| Y002 | J3_STEP + J3_DIR | D10, D11 | Output | STEP+DIR |
| — | J1_ENA | D12 | Output | LOW=enabled |
| — | J2_ENA | D14(A0) | Output | LOW=enabled |
| — | J3_ENA | D15(A1) | Output | LOW=enabled |
| Y010 | CONV1 (băng tải 1) | D5 | Output | HIGH=chạy |
| Y011 | CONV2 (băng tải 2) | D4 | Output | HIGH=chạy |
| Y012 | BOM (bơm chân không) | D3 | Output | HIGH=bật |

*So sánh với PLC gốc: Dùng 16 đầu vào X000-X017 và 9 đầu ra Y000-Y012*


D25         X000
D26         X001
D27         X002
D28         X003
D29         X004
D30         X005
D16         X006
D17         X007
D22         X010
D18         X011
D19         X012
D23         X013
D20         X014
D21         X015
D24         X016
D31         X017
D6          Y000
D8          Y001
D10         Y002
NC          Y003
D7          Y004
D9          Y005
D11         Y006
NC          Y007
NC          Y008
NC          Y009
D5    BT1      IN1    Y010
D4    BT2      IN2    Y011
D3    BOM      IN3    Y012

V-OUT mạch --> Công tắc --> V-IN Arduino

COM relay 5v - GND









