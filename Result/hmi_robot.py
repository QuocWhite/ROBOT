#!/usr/bin/env python3
"""
HMI Robot Arm - Python GUI for Arduino Mega Robot Control
Giao diện giám sát bằng Python, thay thế Mitsubishi GOT (GT Designer 3)

Giao tiếp Arduino Mega qua Serial (115200 baud).
Hỗ trợ chế độ Auto và Manual.
"""

import tkinter as tk
from tkinter import ttk, messagebox, scrolledtext
import serial
import serial.tools.list_ports
import threading
import time
from datetime import datetime
import kinematics as kin

BAUD_RATE = 115200
STATUS_INTERVAL_MS = 500


class SerialWorker:
    def __init__(self, log_callback=None):
        self.ser = None
        self.connected = False
        self.rx_buffer = ""
        self.status_data = {}
        self.lock = threading.RLock()
        self.running = False
        self.read_thread = None
        self.log_cb = log_callback
        self.config_data = {}
        self._last_xyz = (0.0, 0.0, 0.0)
        self.ik_state = "idle"
        self.ik_targets = [0, 0, 0]

    def list_ports(self):
        all_ports = serial.tools.list_ports.comports()
        # Filter: only show USB serial or ACM ports (skip internal ttyS*)
        usb_ports = [p.device for p in all_ports if 'USB' in p.description.upper() or 'ACM' in p.description.upper() or 'usb' in p.device.lower()]
        # Fallback: show all if no USB found
        return usb_ports if usb_ports else [p.device for p in all_ports if 'ttyS' not in p.device]

    def connect(self, port):
        try:
            self.ser = serial.Serial(port, BAUD_RATE, timeout=1)
            self.connected = True
            self.running = True
            self.read_thread = threading.Thread(target=self._read_loop, daemon=True)
            self.read_thread.start()
            time.sleep(2)
            self.send("STATUS")
            # Verify we get data
            with self.lock:
                has_data = bool(self.status_data)
            if not has_data:
                time.sleep(0.5)  # wait a bit more
            return True
        except Exception as e:
            print(f"[DEBUG] Connect error: {e}", file=__import__('sys').stderr)
            self.connected = False
            return False

    def disconnect(self):
        self.running = False
        if self.read_thread:
            self.read_thread.join(timeout=2)
        if self.ser and self.ser.is_open:
            self.ser.close()
        self.connected = False

    def send(self, cmd):
        if self.ser and self.ser.is_open and self.connected:
            try:
                self.ser.write((cmd + "\n").encode())
            except:
                pass

    def _read_loop(self):
        while self.running:
            try:
                if self.ser and self.ser.is_open and self.ser.in_waiting:
                    data = self.ser.read(self.ser.in_waiting).decode("utf-8", errors="replace")
                    lines = []
                    ignored = []
                    with self.lock:
                        self.rx_buffer += data
                        while "\n" in self.rx_buffer:
                            line, self.rx_buffer = self.rx_buffer.split("\n", 1)
                            line = line.strip()
                            if line.startswith("STATE="):
                                lines.append(line)
                            elif line.startswith(("PICK=", "PLACE", "PLACEN=", "BATCH=")):
                                self._parse_config(line)
                                ignored.append(line)
                            elif line.startswith("XYZ="):
                                self._parse_xyz(line)
                            elif line.startswith("IK_MOVING"):
                                self._parse_ik_moving(line)
                                ignored.append(line)
                            elif line == "IK_DONE":
                                self.ik_state = "done"
                                ignored.append(line)
                            elif line == "IK_UNREACHABLE":
                                self.ik_state = "unreachable"
                                ignored.append(line)
                            elif line.startswith("IK_BUSY"):
                                ignored.append(line)
                            elif line.startswith("IK_AUTO_ONLY_MANUAL"):
                                ignored.append(line)
                            elif line:
                                ignored.append(line)
                    # Parse lines OUTSIDE the lock to avoid deadlock
                    for line in lines:
                        self._parse_status(line)
                    for line in ignored:
                        if self.log_cb:
                            self.log_cb(line, "ARDUINO")
            except Exception as e:
                print(f"[SERIAL:ERROR] {e}", file=__import__('sys').stderr)
            time.sleep(0.05)

    def _parse_status(self, line):
        data = {}
        for pair in line.split("|"):
            if "=" in pair:
                k, v = pair.split("=", 1)
                data[k.strip()] = v.strip()
        with self.lock:
            self.status_data = data

    def _parse_config(self, line):
        # Format examples:
        #   PICK=1128,118,39
        #   PLACE0=-4,-59,-3
        #   PLACEN=2
        #   BATCH=1
        if line.startswith("PICK="):
            vals = line[5:].split(",")
            if len(vals) == 3:
                self.config_data["pick_j1"] = vals[0]
                self.config_data["pick_j2"] = vals[1]
                self.config_data["pick_j3"] = vals[2]
        elif line.startswith("PLACE") and "=" in line:
            if line.startswith("PLACEN="):
                self.config_data["placen"] = line[7:]
            elif len(line) > 6 and line[5].isdigit():
                idx = line[5]
                vals = line[7:].split(",")
                if len(vals) == 3:
                    self.config_data[f"place{idx}_j1"] = vals[0]
                    self.config_data[f"place{idx}_j2"] = vals[1]
                    self.config_data[f"place{idx}_j3"] = vals[2]
        elif line.startswith("BATCH="):
            self.config_data["batch"] = line[6:]

    def _parse_xyz(self, line):
        vals = line[4:].split(",")
        if len(vals) == 3:
            try:
                self._last_xyz = (float(vals[0]), float(vals[1]), float(vals[2]))
            except ValueError:
                pass

    def _parse_ik_moving(self, line):
        self.ik_state = "moving"
        for pair in line.split():
            if "=" in pair:
                k, v = pair.split("=", 1)
                if k == "J1": self.ik_targets[0] = int(v)
                elif k == "J2": self.ik_targets[1] = int(v)
                elif k == "J3": self.ik_targets[2] = int(v)

    def get_config(self):
        with self.lock:
            return dict(self.config_data)

    def get_xyz(self):
        with self.lock:
            return self._last_xyz

    def get_ik_state(self):
        with self.lock:
            return self.ik_state, list(self.ik_targets)

    def get_status(self):
        with self.lock:
            return dict(self.status_data)


class HmiApp:
    def __init__(self, root):
        self.root = root
        self.root.title("HMI Giám Sát Robot - Arduino Mega")
        self.root.geometry("960x880")
        self.root.minsize(860, 750)

        self.serial_worker = SerialWorker(log_callback=self.log_from_thread)
        self.status_data = {}
        self._prev_state = ""
        self._prev_emg = 0
        self._prev_jp = [None, None, None]
        self._jdir = ["", "", ""]
        self._batch_focus = False
        self._placen_focus = False
        self._pp_targets = None
        self._pp_phase = 0
        self.auto_refresh_id = None
        self._xyz = [tk.StringVar(value="--"), tk.StringVar(value="--"), tk.StringVar(value="--")]
        self._ik_inputs = [tk.StringVar(value="0"), tk.StringVar(value="0"), tk.StringVar(value="0")]
        self._build_ui()
        self.root.after(500, self._auto_connect)  # try auto-connect after GUI loads
        self._start_auto_refresh()
        self.root.after(100, lambda: self.log("HMI đã sẵn sàng", "INFO"))

    def _auto_connect(self):
        ports = self.serial_worker.list_ports()
        if ports:
            port = ports[0]
            self.port_combo["values"] = ports
            self.port_combo.set(port)
            print(f"[HMI] Auto-connecting to {port}...", file=__import__('sys').stderr)
            if self.do_connect(port):
                return
        print("[HMI] No USB port found for auto-connect", file=__import__('sys').stderr)

    def _build_ui(self):
        style = ttk.Style()
        style.theme_use("clam")
        style.configure("Header.TLabel", font=("Arial", 11, "bold"))
        style.configure("Danger.TButton", foreground="red", font=("Arial", 10, "bold"))

        main = ttk.Frame(self.root, padding=10)
        main.pack(fill=tk.BOTH, expand=True)

        # === Thanh kết nối ===
        cf = ttk.LabelFrame(main, text="Kết Nối", padding=5)
        cf.pack(fill=tk.X, pady=(0, 5))
        ttk.Label(cf, text="Cổng:").grid(row=0, column=0, padx=5)
        self.port_combo = ttk.Combobox(cf, width=20, state="readonly")
        self.port_combo.grid(row=0, column=1, padx=5)
        ttk.Button(cf, text="Tìm", command=self.refresh_ports).grid(row=0, column=2, padx=5)
        self.connect_btn = ttk.Button(cf, text="Kết Nối", command=self.toggle_connect)
        self.connect_btn.grid(row=0, column=3, padx=5)
        self.conn_status = ttk.Label(cf, text="Chưa kết nối", foreground="red")
        self.conn_status.grid(row=0, column=4, padx=10)

        # === Nội dung chính ===
        content = ttk.Frame(main)

        # Bottom section: status bar + log (pack BEFORE content so it gets space)
        bottom = ttk.Frame(main)
        bottom.pack(side=tk.BOTTOM, fill=tk.BOTH)

        content.pack(fill=tk.BOTH, expand=True)

        # --- THANH THÔNG TIN HỆ THỐNG (horizontal) ---
        sys = ttk.LabelFrame(content, text="Thông Tin Hệ Thống", padding=5)
        sys.pack(fill=tk.X, pady=(0, 5))

        # Row 0: Quick overview
        r0 = ttk.Frame(sys)
        r0.pack(fill=tk.X, pady=1)
        self.lbl_state = ttk.Label(r0, text="State: --", style="Header.TLabel")
        self.lbl_state.pack(side=tk.LEFT, padx=8)
        ttk.Separator(r0, orient=tk.VERTICAL).pack(side=tk.LEFT, fill=tk.Y, padx=4)
        self.lbl_parts = ttk.Label(r0, text="SP: 0", style="Header.TLabel")
        self.lbl_parts.pack(side=tk.LEFT, padx=8)
        ttk.Separator(r0, orient=tk.VERTICAL).pack(side=tk.LEFT, fill=tk.Y, padx=4)
        self.lbl_mode = ttk.Label(r0, text="Mode: --")
        self.lbl_mode.pack(side=tk.LEFT, padx=8)

        # Row 1: Joint positions only (simplified)
        r1 = ttk.Frame(sys)
        r1.pack(fill=tk.X, pady=1)
        ttk.Label(r1, text="Vị trí khớp:", font=("Arial", 9, "bold")).pack(side=tk.LEFT, padx=8)
        self.lbl_j1 = ttk.Label(r1, text="J1: --")
        self.lbl_j1.pack(side=tk.LEFT, padx=8)
        self.lbl_j2 = ttk.Label(r1, text="J2: --")
        self.lbl_j2.pack(side=tk.LEFT, padx=8)
        self.lbl_j3 = ttk.Label(r1, text="J3: --")
        self.lbl_j3.pack(side=tk.LEFT, padx=8)
        ttk.Separator(r1, orient=tk.VERTICAL).pack(side=tk.LEFT, fill=tk.Y, padx=4)
        ttk.Label(r1, text="XYZ:", font=("Arial", 9, "bold")).pack(side=tk.LEFT, padx=4)
        self.lbl_x = ttk.Label(r1, text="X: --", width=10)
        self.lbl_x.pack(side=tk.LEFT)
        self.lbl_y = ttk.Label(r1, text="Y: --", width=10)
        self.lbl_y.pack(side=tk.LEFT)
        self.lbl_z = ttk.Label(r1, text="Z: --", width=10)
        self.lbl_z.pack(side=tk.LEFT)
        ttk.Separator(r1, orient=tk.VERTICAL).pack(side=tk.LEFT, fill=tk.Y, padx=4)
        self.lbl_mover = ttk.Label(r1, text="Move: --")
        self.lbl_mover.pack(side=tk.LEFT, padx=8)

        # --- KHỐI CHỨC NĂNG (INPUT / OUTPUT) ---
        ctrl = ttk.Frame(content)
        ctrl.pack(fill=tk.BOTH, expand=True, pady=(2, 0))

        col_l = ttk.Frame(ctrl)
        col_l.pack(side=tk.LEFT, fill=tk.BOTH, expand=True, padx=(0, 3))
        col_r = ttk.Frame(ctrl)
        col_r.pack(side=tk.RIGHT, fill=tk.BOTH, expand=True, padx=(3, 0))

        # ========== BLOCK: BĂNG TẢI & CẢM BIẾN (col_l) ==========
        conv = ttk.LabelFrame(col_l, text="Băng Tải & Cảm Biến", padding=5)
        conv.pack(fill=tk.X, pady=(0, 5))
        b1 = ttk.LabelFrame(conv, text="Băng Tải 1", padding=3)
        b1.pack(fill=tk.X, pady=1)
        t1 = ttk.Frame(b1)
        t1.pack(fill=tk.X)
        self.lbl_s1 = ttk.Label(t1, text="CB1: --", width=12)
        self.lbl_s1.pack(side=tk.LEFT, padx=2)
        ttk.Separator(t1, orient=tk.VERTICAL).pack(side=tk.LEFT, fill=tk.Y, padx=4)
        ttk.Button(t1, text="ON", width=5, command=lambda: self.send_cmd("C1ON")).pack(side=tk.LEFT, padx=1)
        ttk.Button(t1, text="OFF", width=5, command=lambda: self.send_cmd("C1OFF")).pack(side=tk.LEFT, padx=1)
        self.lbl_bt1 = ttk.Label(t1, text="BT1: --", width=8)
        self.lbl_bt1.pack(side=tk.LEFT, padx=2)
        b2 = ttk.LabelFrame(conv, text="Băng Tải 2", padding=3)
        b2.pack(fill=tk.X, pady=(1, 0))
        t2 = ttk.Frame(b2)
        t2.pack(fill=tk.X)
        self.lbl_s2 = ttk.Label(t2, text="CB2: --", width=12)
        self.lbl_s2.pack(side=tk.LEFT, padx=2)
        ttk.Separator(t2, orient=tk.VERTICAL).pack(side=tk.LEFT, fill=tk.Y, padx=4)
        ttk.Button(t2, text="ON", width=5, command=lambda: self.send_cmd("C2ON")).pack(side=tk.LEFT, padx=1)
        ttk.Button(t2, text="OFF", width=5, command=lambda: self.send_cmd("C2OFF")).pack(side=tk.LEFT, padx=1)
        self.lbl_bt2 = ttk.Label(t2, text="BT2: --", width=8)
        self.lbl_bt2.pack(side=tk.LEFT, padx=2)

        # ========== BLOCK: BƠM CHÂN KHÔNG (col_l) ==========
        pump = ttk.LabelFrame(col_l, text="Bơm Chân Không", padding=5)
        pump.pack(fill=tk.X)
        ttk.Label(pump, text="▸ OUTPUT", font=("Arial", 8, "bold"), foreground="green").pack(anchor=tk.W)
        fp = ttk.Frame(pump)
        fp.pack(pady=2)
        ttk.Button(fp, text="Bơm ON", width=8, command=lambda: self.send_cmd("VON")).pack(side=tk.LEFT, padx=2)
        ttk.Button(fp, text="Bơm OFF", width=8, command=lambda: self.send_cmd("VOFF")).pack(side=tk.LEFT, padx=2)
        self.lbl_pump = ttk.Label(fp, text="--", width=8)
        self.lbl_pump.pack(side=tk.LEFT, padx=5)

        # ========== BLOCK: TAY MÁY & JOG (col_l) ==========
        arm = ttk.LabelFrame(col_l, text="Tay Máy & Jog", padding=5)
        arm.pack(fill=tk.X, pady=(3, 0))
        ttk.Label(arm, text="▸ INPUT (Công tắc tay gạt)", font=("Arial", 8, "bold"), foreground="blue").pack(anchor=tk.W)
        fj = ttk.Frame(arm)
        fj.pack(fill=tk.X, padx=5)
        self.lbl_j1l = ttk.Label(fj, text="J1◀: --", width=8)
        self.lbl_j1l.pack(side=tk.LEFT)
        self.lbl_j1r = ttk.Label(fj, text="J1▶: --", width=8)
        self.lbl_j1r.pack(side=tk.LEFT)
        self.lbl_j2l = ttk.Label(fj, text="J2◀: --", width=8)
        self.lbl_j2l.pack(side=tk.LEFT)
        self.lbl_j2r = ttk.Label(fj, text="J2▶: --", width=8)
        self.lbl_j2r.pack(side=tk.LEFT)
        self.lbl_j3l = ttk.Label(fj, text="J3◀: --", width=8)
        self.lbl_j3l.pack(side=tk.LEFT)
        self.lbl_j3r = ttk.Label(fj, text="J3▶: --", width=8)
        self.lbl_j3r.pack(side=tk.LEFT)
        ttk.Separator(arm, orient=tk.HORIZONTAL).pack(fill=tk.X, pady=2)
        ttk.Label(arm, text="▸ OUTPUT (Điều khiển HMI)", font=("Arial", 8, "bold"), foreground="green").pack(anchor=tk.W)
        for name, fb, bb, sb, hc in [
            ("Khớp 1", "J1F", "J1B", "J1S", "HOME1"),
            ("Khớp 2", "J2F", "J2B", "J2S", "HOME2"),
            ("Khớp 3", "J3F", "J3B", "J3S", "HOME3"),
        ]:
            ff = ttk.Frame(arm)
            ff.pack(pady=1)
            ttk.Label(ff, text=name, width=7).pack(side=tk.LEFT)
            ttk.Button(ff, text="HOME", width=5, command=lambda c=hc: self.send_cmd(c)).pack(side=tk.LEFT, padx=1)
            ttk.Button(ff, text="◀ LÙI", width=5, command=lambda c=bb: self.send_cmd(c)).pack(side=tk.LEFT, padx=1)
            ttk.Button(ff, text="STOP", width=5, command=lambda c=sb: self.send_cmd(c)).pack(side=tk.LEFT, padx=1)
            ttk.Button(ff, text="TIẾN ▶", width=5, command=lambda c=fb: self.send_cmd(c)).pack(side=tk.LEFT, padx=1)
        ttk.Label(arm, text="(Công tắc tay gạt trên tủ cũng hoạt động)", foreground="gray").pack()
        ppf = ttk.Frame(arm)
        ppf.pack(pady=2)
        ttk.Button(ppf, text="→ Đến Pick", width=10, command=self._go_pick).pack(side=tk.LEFT, padx=3)
        ttk.Button(ppf, text="→ Đến Place", width=10, command=self._go_place).pack(side=tk.LEFT, padx=3)
        self.lbl_pp_status = ttk.Label(ppf, text="", foreground="blue")
        self.lbl_pp_status.pack(side=tk.LEFT, padx=5)

        # ========== TOP ROW: ĐIỀU KHIỂN TỰ ĐỘNG + ĐIỀU KHIỂN TAY MÁY (col_r) ==========
        auto_row = ttk.Frame(col_r)
        auto_row.pack(fill=tk.X, pady=(0, 3))

        auto = ttk.LabelFrame(auto_row, text="Điều Khiển Tự Động", padding=5)
        auto.pack(side=tk.LEFT, fill=tk.BOTH, expand=True, padx=(0, 2))
        ttk.Label(auto, text="▸ INPUT", font=("Arial", 8, "bold"), foreground="blue").pack(anchor=tk.W)
        fi_auto = ttk.Frame(auto)
        fi_auto.pack(fill=tk.X, padx=5, pady=1)
        self.lbl_am = ttk.Label(fi_auto, text="A/M: --", width=10)
        self.lbl_am.pack(side=tk.LEFT)
        self.lbl_run = ttk.Label(fi_auto, text="Run: --", width=8)
        self.lbl_run.pack(side=tk.LEFT)
        self.lbl_home = ttk.Label(fi_auto, text="Home: --", width=10)
        self.lbl_home.pack(side=tk.LEFT)
        self.lbl_start = ttk.Label(fi_auto, text="Start: --")
        self.lbl_start.pack(side=tk.LEFT, padx=3)
        self.lbl_stop = ttk.Label(fi_auto, text="Stop: --")
        self.lbl_stop.pack(side=tk.LEFT, padx=3)
        self.lbl_rh = ttk.Label(fi_auto, text="RHome: --")
        self.lbl_rh.pack(side=tk.LEFT, padx=3)
        ttk.Separator(auto, orient=tk.HORIZONTAL).pack(fill=tk.X, pady=2)
        ttk.Label(auto, text="▸ OUTPUT", font=("Arial", 8, "bold"), foreground="green").pack(anchor=tk.W)
        fo_auto = ttk.Frame(auto)
        fo_auto.pack(pady=2)
        ttk.Button(fo_auto, text="START", width=7, command=lambda: self.send_cmd("START")).pack(side=tk.LEFT, padx=1)
        ttk.Button(fo_auto, text="STOP", width=7, command=lambda: self.send_cmd("STOP")).pack(side=tk.LEFT, padx=1)
        ttk.Button(fo_auto, text="HOME", width=7, command=lambda: self.send_cmd("HOME")).pack(side=tk.LEFT, padx=1)
        self.btn_mode = ttk.Button(fo_auto, text="→MANUAL", command=lambda: self.send_cmd("MODE"))
        self.btn_mode.pack(side=tk.LEFT, padx=1)
        bf_batch = ttk.Frame(auto)
        bf_batch.pack(pady=2, fill=tk.X)
        ttk.Label(bf_batch, text="Đơn hàng:").pack(side=tk.LEFT)
        self.batch_var = tk.StringVar(value="1")
        self.batch_spin = ttk.Spinbox(bf_batch, from_=1, to=999, width=5, textvariable=self.batch_var)
        self.batch_spin.pack(side=tk.LEFT, padx=2)
        self.batch_spin.bind("<Return>", lambda e: self._send_batch())
        self.batch_spin.bind("<FocusIn>", lambda e: setattr(self, '_batch_focus', True))
        self.batch_spin.bind("<FocusOut>", lambda e: setattr(self, '_batch_focus', False))
        ttk.Button(bf_batch, text="OK", width=3, command=self._send_batch).pack(side=tk.LEFT)
        ttk.Label(bf_batch, text="Còn:").pack(side=tk.LEFT, padx=(6, 2))
        self.lbl_batch_remain = ttk.Label(bf_batch, text="0")
        self.lbl_batch_remain.pack(side=tk.LEFT)
        emg_reset = ttk.Frame(auto)
        emg_reset.pack(pady=2, fill=tk.X)
        emg = tk.Button(emg_reset, text="DỪNG KHẨN CẤP", command=lambda: self.send_cmd("EMG"),
                        bg="red", fg="white", font=("Arial", 10, "bold"))
        emg.pack(side=tk.LEFT, padx=1, fill=tk.X, expand=True)
        ttk.Button(emg_reset, text="RESET", command=lambda: self.send_cmd("RESET")).pack(side=tk.LEFT, padx=1, fill=tk.X, expand=True)

        jog_gui = ttk.LabelFrame(auto_row, text="Điều Khiển Tay Máy", padding=5)
        jog_gui.pack(side=tk.RIGHT, fill=tk.BOTH, expand=True, padx=(2, 0))
        ttk.Label(jog_gui, text="▸ Set vị trí khớp bằng số", font=("Arial", 8, "bold"), foreground="green").pack(anchor=tk.W)
        self._jv = {}
        for i, name in enumerate(["Khớp 1", "Khớp 2", "Khớp 3"], 1):
            ff = ttk.Frame(jog_gui)
            ff.pack(pady=1)
            ttk.Label(ff, text=name, width=7).pack(side=tk.LEFT)
            v = tk.StringVar(value="0")
            self._jv[f"J{i}"] = v
            sp = ttk.Spinbox(ff, from_=-99999, to=99999, width=8, textvariable=v,
                validate="key", validatecommand=(ff.register(lambda c: c.isdigit() or c == '-'), '%S'))
            sp.pack(side=tk.LEFT, padx=2)
            sp.bind("<FocusIn>", lambda e: setattr(self, '_jv_focus', True))
            sp.bind("<FocusOut>", lambda e: setattr(self, '_jv_focus', False))
        bf_jv = ttk.Frame(jog_gui)
        bf_jv.pack(pady=2)
        self._jv_seq = None
        self._last_mov = 0
        self._jv_focus = False
        ttk.Button(bf_jv, text="GO", width=6, command=self._go_jv).pack(side=tk.LEFT, padx=2)
        self.lbl_jv_status = ttk.Label(bf_jv, text="", foreground="blue")
        self.lbl_jv_status.pack(side=tk.LEFT)

        # ========== BLOCK: CÀI ĐẶT VỊ TRÍ (col_r) ==========
        setup = ttk.LabelFrame(col_r, text="Cài Đặt Vị Trí", padding=5)
        setup.pack(fill=tk.X, pady=(0, 3))

        ttk.Label(setup, text="▸ IK: Nhập XYZ (cm) → tính góc khớp", font=("Arial", 8, "bold"), foreground="purple").pack(anchor=tk.W)
        ikf = ttk.Frame(setup)
        ikf.pack(pady=1)
        labels = ["X", "Y", "Z"]
        self._ik_spins = []
        for i in range(3):
            ttk.Label(ikf, text=labels[i], width=2).pack(side=tk.LEFT)
            sp = ttk.Spinbox(ikf, from_=-500, to=500, width=7, textvariable=self._ik_inputs[i])
            sp.pack(side=tk.LEFT, padx=1)
            self._ik_spins.append(sp)
        ttk.Button(ikf, text="IK Move", width=7, command=self._go_ik).pack(side=tk.LEFT, padx=3)
        self.lbl_ik_status = ttk.Label(ikf, text="", foreground="blue")
        self.lbl_ik_status.pack(side=tk.LEFT)

        ttk.Separator(setup, orient=tk.HORIZONTAL).pack(fill=tk.X, pady=2)
        ttk.Label(setup, text="▸ Lưu vị trí Pick / Place", font=("Arial", 8, "bold"), foreground="green").pack(anchor=tk.W)
        pf = ttk.Frame(setup)
        pf.pack(pady=1)
        ttk.Label(pf, text="Jog đến vị trí →").pack(side=tk.LEFT, padx=2)
        ttk.Button(pf, text="Lưu Pick", command=lambda: self.send_cmd("SETPICK")).pack(side=tk.LEFT, padx=2)
        sf = ttk.Frame(setup)
        sf.pack(pady=1)
        ttk.Label(sf, text="Jog đến Place (số: 0~9) →").pack(side=tk.LEFT, padx=2)
        self.place_idx_var = tk.StringVar(value="0")
        self.place_idx_spin = ttk.Spinbox(sf, from_=0, to=9, width=3, textvariable=self.place_idx_var)
        self.place_idx_spin.pack(side=tk.LEFT, padx=1)
        ttk.Button(sf, text="Lưu Place", command=self._save_place).pack(side=tk.LEFT, padx=2)
        tf_pp = ttk.Frame(setup)
        tf_pp.pack(pady=1)
        ttk.Label(tf_pp, text="Số vị trí Place:").pack(side=tk.LEFT, padx=2)
        self.place_n_var = tk.StringVar(value="1")
        self.place_n_spin = ttk.Spinbox(tf_pp, from_=1, to=10, width=3, textvariable=self.place_n_var)
        self.place_n_spin.pack(side=tk.LEFT, padx=1)
        self.place_n_spin.bind("<Return>", lambda e: self._send_placen())
        self.place_n_spin.bind("<FocusIn>", lambda e: setattr(self, '_placen_focus', True))
        self.place_n_spin.bind("<FocusOut>", lambda e: setattr(self, '_placen_focus', False))
        ttk.Button(tf_pp, text="OK", width=3, command=self._send_placen).pack(side=tk.LEFT)
        self.lbl_place_idx = ttk.Label(tf_pp, text="--/--")
        self.lbl_place_idx.pack(side=tk.LEFT, padx=5)

        # === Config display / edit section ===
        ttk.Separator(setup, orient=tk.HORIZONTAL).pack(fill=tk.X, pady=2)
        ttk.Label(setup, text="▸ Xem / Sửa thông số cấu hình", font=("Arial", 8, "bold"), foreground="purple").pack(anchor=tk.W)
        cfg_top = ttk.Frame(setup)
        cfg_top.pack(fill=tk.X, pady=1)
        ttk.Button(cfg_top, text="Lấy Config", command=self._get_config).pack(side=tk.LEFT, padx=2)
        self.lbl_cfg_status = ttk.Label(cfg_top, text="", foreground="blue")
        self.lbl_cfg_status.pack(side=tk.LEFT, padx=5)

        ttk.Label(setup, text="Pick [J1 J2 J3]:", font=("Arial", 8, "bold")).pack(anchor=tk.W, padx=5)
        pick_frame = ttk.Frame(setup)
        pick_frame.pack(fill=tk.X, padx=5)
        self._cfg_pick = {}
        for i in range(1, 4):
            v = tk.StringVar(value="0")
            self._cfg_pick[f"J{i}"] = v
            sp = ttk.Spinbox(pick_frame, from_=-99999, to=99999, width=8, textvariable=v)
            sp.pack(side=tk.LEFT, padx=1)
        ttk.Button(pick_frame, text="Áp Dụng Pick", command=self._apply_pick).pack(side=tk.LEFT, padx=3)

        ttk.Label(setup, text="Place [J1 J2 J3]:", font=("Arial", 8, "bold")).pack(anchor=tk.W, padx=5)
        place_frame = ttk.Frame(setup)
        place_frame.pack(fill=tk.X, padx=5)
        self._cfg_place_idx_var = tk.StringVar(value="0")
        self._cfg_place_idx_var.trace("w", lambda *_: self._read_config())
        ttk.Spinbox(place_frame, from_=0, to=9, width=3, textvariable=self._cfg_place_idx_var).pack(side=tk.LEFT, padx=1)
        self._cfg_place = {}
        for i in range(1, 4):
            v = tk.StringVar(value="0")
            self._cfg_place[f"J{i}"] = v
            sp = ttk.Spinbox(place_frame, from_=-99999, to=99999, width=8, textvariable=v)
            sp.pack(side=tk.LEFT, padx=1)
        ttk.Button(place_frame, text="Áp Dụng Place", command=self._apply_place).pack(side=tk.LEFT, padx=3)

        cfg_bot = ttk.Frame(setup)
        cfg_bot.pack(fill=tk.X, padx=5, pady=2)
        ttk.Label(cfg_bot, text="Batch:").pack(side=tk.LEFT)
        self._cfg_batch_var = tk.StringVar(value="1")
        ttk.Spinbox(cfg_bot, from_=1, to=999, width=5, textvariable=self._cfg_batch_var).pack(side=tk.LEFT, padx=1)
        ttk.Button(cfg_bot, text="OK", width=3, command=lambda: self.send_cmd(f"BATCH{self._cfg_batch_var.get()}")).pack(side=tk.LEFT)
        ttk.Label(cfg_bot, text="PlaceN:").pack(side=tk.LEFT, padx=(10, 0))
        self._cfg_placen_var = tk.StringVar(value="1")
        ttk.Spinbox(cfg_bot, from_=1, to=10, width=3, textvariable=self._cfg_placen_var).pack(side=tk.LEFT, padx=1)
        ttk.Button(cfg_bot, text="OK", width=3, command=lambda: self.send_cmd(f"PLACEN{self._cfg_placen_var.get()}")).pack(side=tk.LEFT)

        # === Tốc độ ===
        ttk.Separator(setup, orient=tk.HORIZONTAL).pack(fill=tk.X, pady=2)
        ttk.Label(setup, text="▸ Tốc độ (us/step, lớn = chậm)", font=("Arial", 8, "bold"), foreground="green").pack(anchor=tk.W)
        spd_frame = ttk.Frame(setup)
        spd_frame.pack(fill=tk.X, padx=5, pady=1)
        self._spd_vars = {}
        for label in ["J1", "J2", "J3"]:
            ttk.Label(spd_frame, text=label).pack(side=tk.LEFT, padx=1)
            v = tk.StringVar(value="500")
            v.trace_add("write", lambda *_, lb=label: self.log(f"Tốc độ {lb} thay đổi thành {self._spd_vars[lb].get()}", "INFO") if self._spd_vars[lb].get() == "0" else None)
            self._spd_vars[label] = v
            ttk.Spinbox(spd_frame, from_=100, to=5000, width=5, textvariable=v).pack(side=tk.LEFT, padx=1)
        ttk.Button(spd_frame, text="Áp Dụng", command=self._apply_speed).pack(side=tk.LEFT, padx=3)
        self.lbl_spd_status = ttk.Label(spd_frame, text="", foreground="blue")
        self.lbl_spd_status.pack(side=tk.LEFT, padx=2)

        self.status_bar = ttk.Label(bottom, text="Sẵn sàng", relief=tk.SUNKEN, anchor=tk.W)
        self.status_bar.pack(fill=tk.X, pady=(3, 0))

        # Log area (1 line)
        lf = ttk.LabelFrame(bottom, text="Log", padding=2)
        lf.pack(fill=tk.X, pady=(2, 0))
        lf_top = ttk.Frame(lf)
        lf_top.pack(fill=tk.X)
        ttk.Button(lf_top, text="Xóa", width=3, command=self._clear_log).pack(side=tk.RIGHT, padx=2)
        self.log_text = scrolledtext.ScrolledText(lf, height=3, state=tk.DISABLED,
            font=("Consolas", 9), wrap=tk.WORD)
        self.log_text.pack(fill=tk.X)

    def log(self, msg, level="INFO"):
        t = datetime.now().strftime("%H:%M:%S")
        tags = {"INFO": "green", "WARN": "orange", "ERROR": "red", "ARDUINO": "blue"}
        tag = level.upper() if level.upper() in tags else "INFO"
        color = tags.get(tag, "black")
        line = f"[{t}] [{tag}] {msg}\n"
        self.log_text.config(state=tk.NORMAL)
        self.log_text.insert(tk.END, line)
        last_line_start = self.log_text.index(f"end-1c linestart")
        self.log_text.tag_add(tag, last_line_start, "end-1c")
        self.log_text.tag_config(tag, foreground=color)
        self.log_text.see(tk.END)
        self.log_text.config(state=tk.DISABLED)
        # Limit buffer: keep last 500 lines
        line_count = int(self.log_text.index("end-1c").split(".")[0])
        if line_count > 500:
            self.log_text.config(state=tk.NORMAL)
            self.log_text.delete("1.0", f"{line_count-400}.0")
            self.log_text.config(state=tk.DISABLED)

    def _clear_log(self):
        self.log_text.config(state=tk.NORMAL)
        self.log_text.delete("1.0", tk.END)
        self.log_text.config(state=tk.DISABLED)

    def log_from_thread(self, msg, level="INFO"):
        self.root.after(0, self.log, msg, level)

    def send_cmd(self, cmd):
        if self.serial_worker.connected:
            self.serial_worker.send(cmd)
            self.status_bar.config(text=f"Đã gửi: {cmd}")
            self.log(f"Gửi lệnh: {cmd}", "INFO")
        else:
            self.log("Lỗi: chưa kết nối", "WARN")
            messagebox.showwarning("Chưa kết nối", "Kết nối Arduino trước.")

    def _save_place(self):
        idx = self.place_idx_var.get()
        self.send_cmd(f"SETPLACE{idx}")

    def _send_batch(self):
        self.send_cmd(f"BATCH{self.batch_var.get()}")

    def _send_placen(self):
        self.send_cmd(f"PLACEN{self.place_n_var.get()}")

    def _go_pick(self):
        try:
            j1 = int(self._cfg_pick["J1"].get())
            j2 = int(self._cfg_pick["J2"].get())
            j3 = int(self._cfg_pick["J3"].get())
        except ValueError:
            self.lbl_pp_status.config(text="Pick chưa có dữ liệu", foreground="red")
            return
        steps = [j1, j2, j3]
        errs = kin.check_step_limits(steps)
        if errs:
            self.lbl_pp_status.config(text="Quá giới hạn: " + "; ".join(errs), foreground="red")
            return
        self.lbl_pp_status.config(text="→ Đang Home...", foreground="blue")
        self._pp_targets = [j1, j2, j3]
        self.send_cmd("HOME")
        self.root.after(500, self._pp_home_poll)

    def _go_place(self):
        try:
            j1 = int(self._cfg_place["J1"].get())
            j2 = int(self._cfg_place["J2"].get())
            j3 = int(self._cfg_place["J3"].get())
        except ValueError:
            self.lbl_pp_status.config(text="Place chưa có dữ liệu", foreground="red")
            return
        steps = [j1, j2, j3]
        errs = kin.check_step_limits(steps)
        if errs:
            self.lbl_pp_status.config(text="Quá giới hạn: " + "; ".join(errs), foreground="red")
            return
        self.lbl_pp_status.config(text="→ Đang Home...", foreground="blue")
        self._pp_targets = [j1, j2, j3]
        self.send_cmd("HOME")
        self.root.after(500, self._pp_home_poll)

    def _pp_home_poll(self):
        if not self._pp_targets:
            return
        data = self.serial_worker.get_status()
        state = data.get("STATE", "")
        if state in ("HOMING", "H_J1", "BO_J1", "H_J23", "BO_J23"):
            self.root.after(500, self._pp_home_poll)
            return
        self.lbl_pp_status.config(text="→ J1...", foreground="blue")
        self.send_cmd(f"MOVEJ1 {self._pp_targets[0]}")
        self._mov_seen = False
        self._pp_phase = 1
        self.root.after(300, self._pp_poll)

    def _pp_poll(self):
        if not self._pp_targets:
            return
        data = self.serial_worker.get_status()
        mov = int(data.get("MOV", "0"))
        if mov == 1:
            self._mov_seen = True
            self.root.after(100, self._pp_poll)
        elif self._mov_seen:
            if self._pp_phase == 1:
                self.lbl_pp_status.config(text="→ J2+J3...", foreground="blue")
                self.send_cmd(f"MOVEJ2 {self._pp_targets[1]}")
                self.send_cmd(f"MOVEJ3 {self._pp_targets[2]}")
                self._mov_seen = False
                self._pp_phase = 2
                self.root.after(300, self._pp_poll)
            else:
                self.lbl_pp_status.config(text="Hoàn tất")
                self._pp_targets = None
        else:
            self._mov_seen = True
            self.root.after(300, self._pp_poll)

    def _go_jv(self):
        vals = [self._jv["J1"].get(), self._jv["J2"].get(), self._jv["J3"].get()]
        try:
            steps = [int(v) for v in vals]
        except ValueError:
            self.lbl_jv_status.config(text="Giá trị không hợp lệ", foreground="red")
            return
        errs = kin.check_step_limits(steps)
        if errs:
            self.lbl_jv_status.config(text="Quá giới hạn: " + "; ".join(errs), foreground="red")
            return
        self._jv_seq = [("J1", vals[0]), ("J2", vals[1]), ("J3", vals[2])]
        self._jv_idx = 0
        self._jv_send_next()

    def _jv_send_next(self):
        if not self._jv_seq or self._jv_idx >= len(self._jv_seq):
            self.lbl_jv_status.config(text="Hoàn tất")
            self.lbl_pp_status.config(text="")
            self._jv_seq = None
            return
        joint, val = self._jv_seq[self._jv_idx]
        self.lbl_jv_status.config(text=f"Đang chạy {joint}...", foreground="blue")
        self.send_cmd(f"MOVE{joint} {val}")
        self._mov_seen = False
        self.root.after(300, self._jv_poll)

    def _jv_poll(self):
        if not self._jv_seq:
            return
        data = self.serial_worker.get_status()
        mov = int(data.get("MOV", "0"))
        if mov == 1:
            self._mov_seen = True
            self.root.after(100, self._jv_poll)
        elif self._mov_seen:
            self._jv_idx += 1
            self.root.after(300, self._jv_send_next)
        else:
            self._mov_seen = True
            self.root.after(300, self._jv_poll)

    def _go_ik(self):
        try:
            x = float(self._ik_inputs[0].get())
            y = float(self._ik_inputs[1].get())
            z = float(self._ik_inputs[2].get())
        except ValueError:
            self.lbl_ik_status.config(text="Số không hợp lệ", foreground="red")
            return
        if not self.serial_worker.connected:
            self.lbl_ik_status.config(text="Chưa kết nối", foreground="red")
            return
        ik_state, _ = self.serial_worker.get_ik_state()
        if ik_state in ("requested", "moving"):
            self.lbl_ik_status.config(text="IK đang chạy...", foreground="orange")
            return
        self.serial_worker.send(f"MOVEXYZ {x} {y} {z}")
        self.lbl_ik_status.config(text=f"→ MOVEXYZ ({x:.1f}, {y:.1f}, {z:.1f})", foreground="blue")

    def _get_config(self):
        self.lbl_cfg_status.config(text="Đang lấy...", foreground="blue")
        with self.serial_worker.lock:
            self.serial_worker.config_data.clear()
        self.send_cmd("GETPOS")
        self.root.after(600, self._read_config)

    def _read_config(self):
        if not self.serial_worker.connected:
            return
        cfg = self.serial_worker.get_config()
        if not cfg:
            self.lbl_cfg_status.config(text="Không có dữ liệu", foreground="red")
            return
        for i in range(1, 4):
            v = cfg.get(f"pick_j{i}")
            if v is not None:
                self._cfg_pick[f"J{i}"].set(v)
        idx = self._cfg_place_idx_var.get()
        for i in range(1, 4):
            v = cfg.get(f"place{idx}_j{i}")
            if v is not None:
                self._cfg_place[f"J{i}"].set(v)
        if "batch" in cfg:
            self._cfg_batch_var.set(cfg["batch"])
        if "placen" in cfg:
            self._cfg_placen_var.set(cfg["placen"])
        self.lbl_cfg_status.config(text=f"Đã lấy (idx={idx})", foreground="green")

    def _apply_pick(self):
        for i in range(1, 4):
            self.send_cmd(f"PKJ{i} {self._cfg_pick[f'J{i}'].get()}")

    def _apply_place(self):
        idx = self._cfg_place_idx_var.get()
        for i in range(1, 4):
            self.send_cmd(f"PLJ{i} {idx} {self._cfg_place[f'J{i}'].get()}")

    def _apply_speed(self):
        bad = []
        for label in ["J1", "J2", "J3"]:
            raw = self._spd_vars[label].get().strip()
            if not raw or int(raw) < 100:
                self._spd_vars[label].set("500")
                bad.append(label)
                continue
            self.send_cmd(f"SPEED{label} {raw}")
        if bad:
            self.lbl_spd_status.config(text=f"{', '.join(bad)} reset về 500", foreground="red")
        else:
            self.lbl_spd_status.config(text="Đã gửi", foreground="green")
        self.root.after(2000, lambda: self.lbl_spd_status.config(text=""))

    def refresh_ports(self):
        ports = self.serial_worker.list_ports()
        self.port_combo["values"] = ports
        if ports and not self.port_combo.get():
            self.port_combo.set(ports[0])

    def do_connect(self, port):
        if self.serial_worker.connect(port):
            self.connect_btn.config(text="Ngắt")
            self.conn_status.config(text=f"Đã kết nối: {port}", foreground="green")
            self.status_bar.config(text=f"Kết nối {port} thành công")
            self.log(f"Kết nối {port} thành công", "INFO")
            self.root.update()  # force GUI update
            print(f"[HMI] Connected OK to {port}", file=__import__('sys').stderr)
            self.root.after(1000, self._get_config)  # auto-fetch config
            return True
        else:
            self.log(f"Kết nối {port} thất bại", "ERROR")
            print(f"[HMI] Connect FAILED to {port}", file=__import__('sys').stderr)
            return False

    def toggle_connect(self):
        if self.serial_worker.connected:
            self.serial_worker.disconnect()
            self.connect_btn.config(text="Kết Nối")
            self.conn_status.config(text="Chưa kết nối", foreground="red")
            self.status_bar.config(text="Đã ngắt kết nối")
            self.log("Đã ngắt kết nối", "INFO")
            print("[HMI] Disconnected", file=__import__('sys').stderr)
        else:
            port = self.port_combo.get()
            if not port:
                messagebox.showwarning("Thiếu cổng", "Chọn cổng COM trước.")
                return
            self.do_connect(port)

    def _start_auto_refresh(self):
        self._update_status()

    def _update_status(self):
        try:
            data = self.serial_worker.get_status()
            self.status_data = data
            if data:
                sn = {"IDLE":"IDLE","HOMING":"ĐANG HOME","CONV1":"BĂNG TẢI 1",
                      "PICK":"ĐẾN PICK","VAC_ON":"BƠM HÚT",
                      "LIFT":"NÂNG ARM","PLACE":"ĐẾN PLACE",
                      "VAC_OFF":"NHẢ BƠM","LIFT_PL":"NÂNG SAU PLACE","CONV2":"BĂNG TẢI 2",
                      "H_J1":"HOME J1","BO_J1":"LÙI J1",
                      "H_J23":"HOME J23","BO_J23":"LÙI J23",
                      "DONE":"XONG CHU KỲ",
                      "EJECT":"ĐẨY PALLET","WAIT_PAL":"CHỜ PALLET",
                      "EMERGENCY":"KHẨN CẤP","MANUAL":"MANUAL"}
                sd = sn.get(data.get("STATE",""), data.get("STATE",""))
                self.lbl_state.config(text=f"State: {sd}")

                mode = data.get("MODE","")
                self.lbl_mode.config(text=f"Mode: {'AUTO' if mode=='AUTO' else 'MANUAL'}",
                    foreground="green" if mode=="AUTO" else "orange")
                self.btn_mode.config(text=f"Chuyển {'MANUAL' if mode=='AUTO' else 'AUTO'}")
                r = data.get("RUN","0")
                self.lbl_run.config(text=f"Run: {'ON' if r=='1' else 'OFF'}",
                    foreground="green" if r=='1' else "gray")
                h = data.get("HOME","0")
                self.lbl_home.config(text=f"Home: {'OK' if h=='1' else 'NO'}",
                    foreground="green" if h=='1' else "red")
                pc = data.get("PC","0")
                self.lbl_parts.config(text=f"SP: {pc}")

                bs = data.get("BS","1")
                br = data.get("BR","0")
                if not self._batch_focus:
                    self.batch_var.set(bs)
                self.lbl_batch_remain.config(text=br)

                pi = data.get("PI","0")
                pn = data.get("PCNT","1")
                if not self._placen_focus:
                    self.place_n_var.set(pn)
                self.lbl_place_idx.config(text=f"{pi}/{pn}")

                j1h = data.get('J1H','0')
                j2h = data.get('J2H','0')
                j3h = data.get('J3H','0')
                mov = int(data.get("MOV","0"))
                for idx, key, prev, d in [
                    (0, "J1P", "_prev_jp", "_jdir"),
                    (1, "J2P", "_prev_jp", "_jdir"),
                    (2, "J3P", "_prev_jp", "_jdir"),
                ]:
                    jp = data.get(key, "?")
                    try:
                        jpv = int(jp)
                        if getattr(self, prev)[idx] is not None and jpv != getattr(self, prev)[idx] and mov:
                            getattr(self, d)[idx] = "▲" if jpv > getattr(self, prev)[idx] else "▼"
                        else:
                            getattr(self, d)[idx] = ""
                        getattr(self, prev)[idx] = jpv
                    except:
                        pass
                hl = ["[H]" if [j1h, j2h, j3h][i]=="1" else "" for i in range(3)]
                self.lbl_j1.config(text=f"J1: {data.get('J1P','?')}{self._jdir[0]} {hl[0]}")
                self.lbl_j2.config(text=f"J2: {data.get('J2P','?')}{self._jdir[1]} {hl[1]}")
                self.lbl_j3.config(text=f"J3: {data.get('J3P','?')}{self._jdir[2]} {hl[2]}")
                # Joint spinboxes are for INPUT only; current position shown in status bar above
                xyz = self.serial_worker.get_xyz()
                if xyz and xyz != (0.0, 0.0, 0.0):
                    self.lbl_x.config(text=f"X: {xyz[0]:.1f}")
                    self.lbl_y.config(text=f"Y: {xyz[1]:.1f}")
                    self.lbl_z.config(text=f"Z: {xyz[2]:.1f}")
                else:
                    try:
                        jp = [int(data.get("J1P","0")), int(data.get("J2P","0")), int(data.get("J3P","0"))]
                        x, y, z = kin.forward_kinematics(jp)
                        self.lbl_x.config(text=f"X: {x:.1f}")
                        self.lbl_y.config(text=f"Y: {y:.1f}")
                        self.lbl_z.config(text=f"Z: {z:.1f}")
                    except:
                        pass

                s1 = int(data.get("S1","0"))
                s2 = int(data.get("S2","0"))
                self.lbl_s1.config(text=f"CB1: {'ON' if s1 else 'OFF'}",
                    foreground="green" if s1 else "gray")
                self.lbl_s2.config(text=f"CB2: {'ON' if s2 else 'OFF'}",
                    foreground="green" if s2 else "gray")

                bt1 = int(data.get("BT1","0"))
                bt2 = int(data.get("BT2","0"))
                pump = int(data.get("PUMP","0"))
                self._last_mov = mov
                self.lbl_bt1.config(text=f"BT1: {'ON' if bt1 else 'OFF'}",
                    foreground="green" if bt1 else "gray")
                self.lbl_bt2.config(text=f"BT2: {'ON' if bt2 else 'OFF'}",
                    foreground="green" if bt2 else "gray")
                self.lbl_pump.config(text=f"Bơm: {'ON' if pump else 'OFF'}",
                    foreground="green" if pump else "gray")
                self.lbl_mover.config(text=f"Move: {'YES' if mov else 'NO'}",
                    foreground="green" if mov else "gray")

                am = int(data.get("AM","0"))
                st = int(data.get("ST","0"))
                sp = int(data.get("SP","0"))
                rh = int(data.get("RH","0"))
                self.lbl_am.config(text=f"A/M: {'AUTO' if am else 'MANUAL'}",
                    foreground="green" if am else "orange")
                self.lbl_start.config(text=f"Start: {'ON' if st else '--'}",
                    foreground="green" if st else "gray")
                self.lbl_stop.config(text=f"Stop: {'ON' if sp else '--'}",
                    foreground="red" if sp else "gray")
                self.lbl_rh.config(text=f"RHome: {'ON' if rh else '--'}",
                    foreground="green" if rh else "gray")

                j1l = int(data.get("JL","0"))
                j1r = int(data.get("JR","0"))
                j2l = int(data.get("J2L","0"))
                j2r = int(data.get("J2R","0"))
                j3l = int(data.get("J3L","0"))
                j3r = int(data.get("J3R","0"))
                self.lbl_j1l.config(text=f"J1◀: {'ON' if j1l else '--'}",
                    foreground="green" if j1l else "gray")
                self.lbl_j1r.config(text=f"J1▶: {'ON' if j1r else '--'}",
                    foreground="green" if j1r else "gray")
                self.lbl_j2l.config(text=f"J2◀: {'ON' if j2l else '--'}",
                    foreground="green" if j2l else "gray")
                self.lbl_j2r.config(text=f"J2▶: {'ON' if j2r else '--'}",
                    foreground="green" if j2r else "gray")
                self.lbl_j3l.config(text=f"J3◀: {'ON' if j3l else '--'}",
                    foreground="green" if j3l else "gray")
                self.lbl_j3r.config(text=f"J3▶: {'ON' if j3r else '--'}",
                    foreground="green" if j3r else "gray")

                emg = int(data.get("EMG","0"))
                cur_state = data.get("STATE","")
                if cur_state and cur_state != self._prev_state:
                    self.log(f"Trạng thái: {sd}", "INFO")
                    self._prev_state = cur_state
                if emg and not self._prev_emg:
                    self.log("DỪNG KHẨN CẤP!", "ERROR")
                    self._prev_emg = 1
                elif not emg and self._prev_emg:
                    self.log("Đã RESET khẩn cấp", "INFO")
                    self._prev_emg = 0
                if emg:
                    self.lbl_state.config(foreground="red")
                else:
                    self.lbl_state.config(foreground="black")

                self.serial_worker.send("GETXYZ")

                ik_state, ik_targets = self.serial_worker.get_ik_state()
                if ik_state == "moving":
                    self.lbl_ik_status.config(text=f"IK: J1={ik_targets[0]} J2={ik_targets[1]} J3={ik_targets[2]}", foreground="green")
                elif ik_state == "done":
                    self.lbl_ik_status.config(text="Hoàn tất", foreground="green")
                    self.serial_worker.ik_state = "idle"
                elif ik_state == "unreachable":
                    self.lbl_ik_status.config(text="Ngoài vùng với tới", foreground="red")
                    self.serial_worker.ik_state = "idle"

            self.auto_refresh_id = self.root.after(STATUS_INTERVAL_MS, self._update_status)
        except Exception as e:
            self.status_bar.config(text=f"Lỗi: {e}")
            self.auto_refresh_id = self.root.after(STATUS_INTERVAL_MS, self._update_status)

    def on_closing(self):
        if self.auto_refresh_id:
            self.root.after_cancel(self.auto_refresh_id)
        self.serial_worker.disconnect()
        self.root.destroy()


if __name__ == "__main__":
    root = tk.Tk()
    app = HmiApp(root)
    root.protocol("WM_DELETE_WINDOW", app.on_closing)
    root.mainloop()