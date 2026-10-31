"""
Teach Pendant module — Dynamic multi-point sequence execution with + Add Position control.
"""
import time
import math
import tkinter as tk
from tkinter import ttk, messagebox
from . import kinematics as kin
from .command import Rejection

# Industrial Dark HMI Color Palette
BG           = "#080c10"   # Root background (deep void)
PANEL        = "#0f151d"   # Sidebar/panel background
CARD_BG      = "#141c26"   # Section card background
LINE         = "#212d3d"   # Structural border divider
INPUT_BG     = "#0a0e14"   # Input field background
INK          = "#edf4f8"   # Primary text
DIM          = "#728496"   # Secondary muted label
ACC          = "#00d8b4"   # High-visibility industrial cyan/teal
BAD          = "#ef4444"   # Fault / collision red
GOAL         = "#ffd166"   # Waypoint target gold
AMBER        = "#f59e0b"   # Warning / dwell amber
GREEN        = "#10b981"   # Safety green


class TeachPendantWindow(tk.Toplevel):
    """
    Dedicated Teach Pendant screen for multi-position (Pos 1 -> Pos 2 -> Pos 3...) sequence execution.
    Allows dynamic position addition with '+', teaching positions, individual delays, speed tuning,
    and monitoring execution.
    """

    def __init__(self, app):
        super().__init__(app.root)
        self.app = app
        self.title("TEACH PENDANT — MULTI-POINT TRAJECTORY SEQUENCER")
        self.configure(bg=BG)
        self.geometry("600x820")
        self.minsize(540, 700)
        self.resizable(True, True)

        # State machine variables
        self.state = "IDLE"  # IDLE, MOVING_TO_POS, DWELL_AT_POS, PAUSED, STOPPED, COMPLETED
        self.current_pos_idx = 0
        self.current_cycle = 0
        self.total_cycles = 5
        self.is_continuous = False
        self.dwell_end_time = 0.0

        # Position data list: list of dicts with entry widgets and data
        self.positions_data = []

        # Connect to / initialize ZController for Teensy 4.1 pneumatic cylinder
        if not hasattr(self.app, "z_ctrl") or self.app.z_ctrl is None:
            try:
                from .z_controller import ZController
                port = getattr(self.app.cfg, "teensy_port", "AUTO") if hasattr(self.app, "cfg") else "AUTO"
                baud = getattr(self.app.cfg, "teensy_baud", 115200) if hasattr(self.app, "cfg") else 115200
                self.app.z_ctrl = ZController(port=port, baudrate=baud)
            except Exception:
                pass
        if hasattr(self.app, "z_ctrl") and self.app.z_ctrl is not None:
            self.app.z_ctrl.add_listener(self._on_z_state_change)

        # UI elements initialization
        self._build_ui()

        # Add initial Pos 1 and Pos 2
        self._add_position_item(-100.0, 350.0, 1.0, default_z="UP")
        self._add_position_item(100.0, 350.0, 1.0, default_z="DOWN")

        # Update initial fields from robot state
        self._update_ui_from_state()

        # Timer loop for non-blocking execution state updates
        self._scheduled_tick = None
        self._tick()

        # Handle window close
        self.protocol("WM_DELETE_WINDOW", self._on_close)

    # ---------------- Properties for Backward Compatibility ----------------
    @property
    def target_a(self):
        if self.positions_data:
            try:
                return (float(self.positions_data[0]["entry_x"].get()), float(self.positions_data[0]["entry_y"].get()))
            except Exception:
                pass
        return (-100.0, 350.0)

    @property
    def target_b(self):
        if len(self.positions_data) > 1:
            try:
                return (float(self.positions_data[1]["entry_x"].get()), float(self.positions_data[1]["entry_y"].get()))
            except Exception:
                pass
        return (100.0, 350.0)

    @property
    def delay_a(self):
        if self.positions_data:
            try:
                return float(self.positions_data[0]["entry_delay"].get())
            except Exception:
                pass
        return 1.0

    @property
    def delay_b(self):
        if len(self.positions_data) > 1:
            try:
                return float(self.positions_data[1]["entry_delay"].get())
            except Exception:
                pass
        return 1.0

    @property
    def entry_a_x(self):
        return self.positions_data[0]["entry_x"] if self.positions_data else None

    @property
    def entry_a_y(self):
        return self.positions_data[0]["entry_y"] if self.positions_data else None

    @property
    def entry_b_x(self):
        return self.positions_data[1]["entry_x"] if len(self.positions_data) > 1 else None

    @property
    def entry_b_y(self):
        return self.positions_data[1]["entry_y"] if len(self.positions_data) > 1 else None

    @property
    def entry_delay_a(self):
        return self.positions_data[0]["entry_delay"] if self.positions_data else None

    @property
    def entry_delay_b(self):
        return self.positions_data[1]["entry_delay"] if len(self.positions_data) > 1 else None

    @property
    def speed_val(self):
        if self.positions_data:
            try:
                return float(self.positions_data[0]["entry_speed"].get())
            except Exception:
                pass
        return self.app.cfg.max_vel

    @property
    def accel_val(self):
        if self.positions_data:
            try:
                return float(self.positions_data[0]["entry_accel"].get())
            except Exception:
                pass
        return self.app.cfg.max_acc

    @property
    def entry_speed(self):
        return self.positions_data[0]["entry_speed"] if self.positions_data else None

    @property
    def entry_accel(self):
        return self.positions_data[0]["entry_accel"] if self.positions_data else None

    # ---------------- UI Construction ----------------
    def _build_ui(self):
        main = tk.Frame(self, bg=BG)
        main.pack(fill="both", expand=True, padx=12, pady=10)

        # Top Header Banner
        banner = tk.Frame(main, bg=CARD_BG, highlightthickness=1, highlightbackground=LINE)
        banner.pack(fill="x", pady=(0, 8))

        tbox = tk.Frame(banner, bg=CARD_BG)
        tbox.pack(side="left", padx=12, pady=8)
        tk.Label(
            tbox,
            text="🎮 TEACH PENDANT — WAYPOINT SEQUENCER",
            bg=CARD_BG,
            fg=INK,
            font=("Segoe UI", 11, "bold"),
        ).pack(anchor="w")
        tk.Label(
            tbox,
            text="MULTI-POINT TEACHING & REPEAT EXECUTION",
            bg=CARD_BG,
            fg=DIM,
            font=("Segoe UI", 8),
        ).pack(anchor="w")

        # Mode Indicator Badge
        self.mode_badge = tk.Label(
            banner,
            text=self.app.mode_var.get(),
            bg="#1e293b",
            fg=ACC,
            font=("Segoe UI", 9, "bold"),
            padx=10,
            pady=4,
        )
        self.mode_badge.pack(side="right", padx=12)

        # Scrollable Canvas container for Positions
        pos_outer = tk.LabelFrame(
            main,
            text=" WAYPOINT POSITIONS ",
            bg=PANEL,
            fg=ACC,
            font=("Segoe UI", 9, "bold"),
            relief="solid",
            highlightthickness=0,
            bd=1,
        )
        pos_outer.pack(fill="both", expand=True, pady=4)

        # Scrollable frame for positions
        self.canvas_pos = tk.Canvas(pos_outer, bg=PANEL, highlightthickness=0)
        scrollbar = ttk.Scrollbar(pos_outer, orient="vertical", command=self.canvas_pos.yview)
        self.pos_container = tk.Frame(self.canvas_pos, bg=PANEL)

        self.pos_container.bind(
            "<Configure>",
            lambda e: self.canvas_pos.configure(scrollregion=self.canvas_pos.bbox("all")),
        )
        self.canvas_pos.create_window((0, 0), window=self.pos_container, anchor="nw")
        self.canvas_pos.configure(yscrollcommand=scrollbar.set)

        self.canvas_pos.pack(side="left", fill="both", expand=True, padx=4, pady=4)
        scrollbar.pack(side="right", fill="y", pady=4)

        # Add Position Button (+) Bar
        add_bar = tk.Frame(pos_outer, bg=PANEL)
        add_bar.pack(fill="x", padx=10, pady=(0, 6))
        self.btn_add_pos = tk.Button(
            add_bar,
            text="➕  ADD NEW WAYPOINT",
            command=self._on_add_click,
            bg="#142c38",
            fg=ACC,
            font=("Segoe UI", 9, "bold"),
            relief="flat",
            activebackground=LINE,
            cursor="hand2",
            pady=4,
        )
        self.btn_add_pos.pack(side="left", fill="x", expand=True, padx=(0, 4))

        self.btn_reverse = tk.Button(
            add_bar,
            text="⟲  REVERSE SEQUENCE",
            command=self._reverse_sequence,
            bg="#142c38",
            fg=ACC,
            font=("Segoe UI", 9, "bold"),
            relief="flat",
            activebackground=LINE,
            cursor="hand2",
            pady=4,
        )
        self.btn_reverse.pack(side="left", fill="x", expand=True, padx=(4, 0))

        # Pneumatic Cylinder (Z-Axis / Relay) Direct Control Bar
        z_frame = tk.LabelFrame(
            main,
            text=" ⚙️ PNEUMATIC CYLINDER (Z-AXIS / RELAY) ",
            bg=PANEL,
            fg=ACC,
            font=("Segoe UI", 9, "bold"),
            relief="solid",
            highlightthickness=0,
            bd=1,
        )
        z_frame.pack(fill="x", pady=4)

        # Row 1: Cylinder Up / Down Controls
        z_row = tk.Frame(z_frame, bg=PANEL)
        z_row.pack(fill="x", padx=10, pady=(5, 2))

        tk.Label(z_row, text="CYLINDER (Pin 1):", bg=PANEL, fg=DIM, font=("Segoe UI", 8, "bold")).pack(side="left")
        init_z_is_down = (hasattr(self.app, "z_ctrl") and self.app.z_ctrl and self.app.z_ctrl.is_down)
        init_z_text = "DOWN (EXTENDED)" if init_z_is_down else "UP (LIFTED)"
        init_z_fg = GOAL if init_z_is_down else ACC
        init_z_bg = "#362511" if init_z_is_down else "#1e293b"
        self.lbl_tp_z_state = tk.Label(
            z_row,
            text=init_z_text,
            bg=init_z_bg,
            fg=init_z_fg,
            font=("Consolas", 8, "bold"),
            padx=8,
            pady=2,
        )
        self.lbl_tp_z_state.pack(side="left", padx=6)

        self.btn_set_down = tk.Button(
            z_row,
            text="▼ SET DOWN (EXTEND)",
            command=self._set_z_down,
            bg="#362511",
            fg=GOAL,
            font=("Segoe UI", 8, "bold"),
            relief="flat",
            activebackground=LINE,
            cursor="hand2",
            padx=8,
            pady=3,
        )
        self.btn_set_down.pack(side="right", padx=(4, 0))

        self.btn_set_up = tk.Button(
            z_row,
            text="▲ SET UP (LIFT)",
            command=self._set_z_up,
            bg="#142c38",
            fg=ACC,
            font=("Segoe UI", 8, "bold"),
            relief="flat",
            activebackground=LINE,
            cursor="hand2",
            padx=8,
            pady=3,
        )
        self.btn_set_up.pack(side="right", padx=4)

        # Row 2: Gripper Open / Close Controls
        grip_row = tk.Frame(z_frame, bg=PANEL)
        grip_row.pack(fill="x", padx=10, pady=(2, 5))

        tk.Label(grip_row, text="GRIPPER (Pin 2):", bg=PANEL, fg=DIM, font=("Segoe UI", 8, "bold")).pack(side="left")
        init_grip_open = (hasattr(self.app, "z_ctrl") and self.app.z_ctrl and getattr(self.app.z_ctrl, "valve_is_open", False))
        init_grip_text = "OPEN (70°)" if init_grip_open else "CLOSED (130°)"
        init_grip_fg = GREEN if init_grip_open else DIM
        init_grip_bg = "#0e2e22" if init_grip_open else "#1e293b"
        self.lbl_tp_gripper_state = tk.Label(
            grip_row,
            text=init_grip_text,
            bg=init_grip_bg,
            fg=init_grip_fg,
            font=("Consolas", 8, "bold"),
            padx=8,
            pady=2,
        )
        self.lbl_tp_gripper_state.pack(side="left", padx=6)

        teensy_conn = (hasattr(self.app, "z_ctrl") and self.app.z_ctrl and self.app.z_ctrl.connected)
        teensy_port = self.app.z_ctrl.active_port if teensy_conn else "SIMULATED"
        self.lbl_tp_teensy = tk.Label(
            grip_row,
            text=f"PORT: {teensy_port}",
            bg=PANEL,
            fg=GREEN if teensy_conn else DIM,
            font=("Consolas", 8)
        )
        self.lbl_tp_teensy.pack(side="left", padx=4)

        self.btn_tp_grip_close = tk.Button(
            grip_row,
            text="✊ CLOSE (130°)",
            command=self._set_gripper_close,
            bg="#1e293b",
            fg=INK,
            font=("Segoe UI", 8, "bold"),
            relief="flat",
            activebackground=LINE,
            cursor="hand2",
            padx=8,
            pady=3,
        )
        self.btn_tp_grip_close.pack(side="right", padx=(4, 0))

        self.btn_tp_grip_open = tk.Button(
            grip_row,
            text="👐 OPEN (70°)",
            command=self._set_gripper_open,
            bg="#0e2e22",
            fg=GREEN,
            font=("Segoe UI", 8, "bold"),
            relief="flat",
            activebackground=LINE,
            cursor="hand2",
            padx=8,
            pady=3,
        )
        self.btn_tp_grip_open.pack(side="right", padx=4)

        # Repetition Control Section
        rep_frame = tk.LabelFrame(
            main,
            text=" EXECUTION & CYCLE CONTROL ",
            bg=PANEL,
            fg=ACC,
            font=("Segoe UI", 9, "bold"),
            relief="solid",
            highlightthickness=0,
            bd=1,
        )
        rep_frame.pack(fill="x", pady=4)

        r_cnt = tk.Frame(rep_frame, bg=PANEL)
        r_cnt.pack(fill="x", padx=12, pady=4)
        tk.Label(r_cnt, text="Repeat Count (Cycles):", bg=PANEL, fg=INK, font=("Segoe UI", 9), width=20, anchor="w").pack(side="left")
        self.entry_cycles = tk.Entry(
            r_cnt, width=8, bg=INPUT_BG, fg=INK, insertbackground=INK, relief="flat",
            highlightthickness=1, highlightbackground=LINE, font=("Consolas", 9)
        )
        self.entry_cycles.pack(side="left")
        self.entry_cycles.insert(0, str(self.total_cycles))

        self.continuous_var = tk.BooleanVar(value=False)
        tk.Checkbutton(
            r_cnt,
            text="Continuous Loop (∞)",
            variable=self.continuous_var,
            bg=PANEL,
            fg=INK,
            selectcolor=INPUT_BG,
            activebackground=PANEL,
            activeforeground=INK,
            font=("Segoe UI", 9),
            command=self._on_toggle_continuous,
        ).pack(side="right")

        # Action Buttons
        btn_row = tk.Frame(rep_frame, bg=PANEL)
        btn_row.pack(fill="x", padx=12, pady=4)

        self.btn_start = tk.Button(
            btn_row,
            text="▶ START SEQUENCE",
            command=self._start_task,
            bg=GREEN,
            fg="#031b12",
            font=("Segoe UI", 9, "bold"),
            relief="flat",
            activebackground="#059669",
            cursor="hand2",
            pady=4,
        )
        self.btn_start.pack(side="left", fill="x", expand=True, padx=(0, 4))

        self.btn_pause = tk.Button(
            btn_row,
            text="❚❚ PAUSE",
            command=self._toggle_pause,
            bg=AMBER,
            fg="#1f1606",
            font=("Segoe UI", 9, "bold"),
            relief="flat",
            state="disabled",
            cursor="hand2",
            pady=4,
        )
        self.btn_pause.pack(side="left", fill="x", expand=True, padx=2)

        self.btn_stop = tk.Button(
            btn_row,
            text="◼ STOP",
            command=self._stop_task,
            bg="#293542",
            fg=INK,
            font=("Segoe UI", 9, "bold"),
            relief="flat",
            state="disabled",
            cursor="hand2",
            pady=4,
        )
        self.btn_stop.pack(side="left", fill="x", expand=True, padx=(4, 0))

        tk.Button(
            rep_frame,
            text="🛑 EMERGENCY STOP (E-STOP)",
            command=self._estop,
            bg=BAD,
            fg="white",
            font=("Segoe UI", 9, "bold"),
            relief="flat",
            activebackground="#dc2626",
            cursor="hand2",
            pady=3,
        ).pack(fill="x", padx=12, pady=(2, 6))

        # Real-time Status Panel
        status_frame = tk.Frame(main, bg=CARD_BG, highlightthickness=1, highlightbackground=LINE)
        status_frame.pack(fill="x", pady=4)

        s_r1 = tk.Frame(status_frame, bg=CARD_BG)
        s_r1.pack(fill="x", padx=12, pady=6)
        tk.Label(s_r1, text="STATE:", bg=CARD_BG, fg=DIM, font=("Segoe UI", 9, "bold")).pack(side="left")
        self.lbl_state = tk.Label(s_r1, text="IDLE", bg=CARD_BG, fg=ACC, font=("Consolas", 10, "bold"))
        self.lbl_state.pack(side="left", padx=8)

        self.lbl_cycle = tk.Label(s_r1, text="CYCLE: 0 / 5", bg=CARD_BG, fg=INK, font=("Consolas", 10, "bold"))
        self.lbl_cycle.pack(side="right")

        # Activity Log Box
        self.log_box = tk.Listbox(
            main,
            bg=INPUT_BG,
            fg=INK,
            font=("Consolas", 8),
            relief="flat",
            highlightthickness=1,
            highlightbackground=LINE,
            height=5,
        )
        self.log_box.pack(fill="x", pady=(4, 0))
        self._log("Teach Pendant initialized.")

    # ---------------- Dynamic Position Management ----------------
    def _add_position_item(self, default_x=0.0, default_y=350.0, default_delay=1.0, default_speed=None, default_accel=None, default_z="UP", default_gripper="CLOSED"):
        if default_speed is None:
            default_speed = self.app.cfg.max_vel
        if default_accel is None:
            default_accel = self.app.cfg.max_acc

        idx = len(self.positions_data) + 1
        pos_frame = tk.Frame(self.pos_container, bg=CARD_BG, bd=1, relief="solid", highlightthickness=0)
        pos_frame.pack(fill="x", padx=4, pady=3, expand=True)

        # Header line inside position card
        hdr_line = tk.Frame(pos_frame, bg=CARD_BG)
        hdr_line.pack(fill="x", padx=8, pady=(4, 2))
        lbl_title = tk.Label(
            hdr_line,
            text=f"WAYPOINT {idx:02d}",
            bg=CARD_BG,
            fg=ACC,
            font=("Segoe UI", 9, "bold"),
        )
        lbl_title.pack(side="left")

        # Delete button for positions > 2
        btn_del = tk.Button(
            hdr_line,
            text="✕ Remove",
            command=lambda f=pos_frame: self._remove_position_item(f),
            bg="#2c1a1d",
            fg=BAD,
            relief="flat",
            font=("Segoe UI", 8, "bold"),
            activebackground=LINE,
            cursor="hand2",
        )
        btn_del.pack(side="right")

        # Row 1: X, Y, Delay, Cylinder Z Action, Gripper Action
        row1 = tk.Frame(pos_frame, bg=CARD_BG)
        row1.pack(fill="x", padx=8, pady=2)

        tk.Label(row1, text="X (mm):", bg=CARD_BG, fg=DIM, font=("Segoe UI", 8)).pack(side="left")
        entry_x = tk.Entry(row1, width=6, bg=INPUT_BG, fg=INK, insertbackground=INK, relief="flat", highlightthickness=1, highlightbackground=LINE, font=("Consolas", 9))
        entry_x.pack(side="left", padx=(2, 4))
        entry_x.insert(0, str(default_x))

        tk.Label(row1, text="Y (mm):", bg=CARD_BG, fg=DIM, font=("Segoe UI", 8)).pack(side="left")
        entry_y = tk.Entry(row1, width=6, bg=INPUT_BG, fg=INK, insertbackground=INK, relief="flat", highlightthickness=1, highlightbackground=LINE, font=("Consolas", 9))
        entry_y.pack(side="left", padx=(2, 4))
        entry_y.insert(0, str(default_y))

        tk.Label(row1, text="Delay (s):", bg=CARD_BG, fg=DIM, font=("Segoe UI", 8)).pack(side="left")
        entry_delay = tk.Entry(row1, width=4, bg=INPUT_BG, fg=INK, insertbackground=INK, relief="flat", highlightthickness=1, highlightbackground=LINE, font=("Consolas", 9))
        entry_delay.pack(side="left", padx=(2, 4))
        entry_delay.insert(0, str(default_delay))

        # Waypoint Z State Toggle Button (Set UP / Set DOWN)
        tk.Label(row1, text="Cyl:", bg=CARD_BG, fg=DIM, font=("Segoe UI", 8, "bold")).pack(side="left", padx=(3, 1))
        z_var = tk.StringVar(value=default_z)
        btn_z = tk.Button(
            row1,
            text=f"{default_z} " + ("▲" if default_z == "UP" else "▼"),
            bg="#162e3b" if default_z == "UP" else "#362511",
            fg=ACC if default_z == "UP" else GOAL,
            relief="flat",
            font=("Segoe UI", 8, "bold"),
            activebackground=LINE,
            cursor="hand2",
            padx=5,
        )
        def _toggle_z_btn(b=btn_z, v=z_var):
            new_v = "DOWN" if v.get() == "UP" else "UP"
            v.set(new_v)
            b.config(
                text=f"{new_v} " + ("▲" if new_v == "UP" else "▼"),
                bg="#162e3b" if new_v == "UP" else "#362511",
                fg=ACC if new_v == "UP" else GOAL,
            )
        btn_z.config(command=_toggle_z_btn)
        btn_z.pack(side="left", padx=(1, 4))

        # Waypoint Gripper State Toggle Button (OPEN / CLOSED)
        tk.Label(row1, text="Grip:", bg=CARD_BG, fg=DIM, font=("Segoe UI", 8, "bold")).pack(side="left", padx=(2, 1))
        grip_var = tk.StringVar(value=default_gripper)
        btn_grip = tk.Button(
            row1,
            text=f"{default_gripper} " + ("👐" if default_gripper == "OPEN" else "✊"),
            bg="#0e2e22" if default_gripper == "OPEN" else "#1e293b",
            fg=GREEN if default_gripper == "OPEN" else DIM,
            relief="flat",
            font=("Segoe UI", 8, "bold"),
            activebackground=LINE,
            cursor="hand2",
            padx=5,
        )
        def _toggle_grip_btn(b=btn_grip, v=grip_var):
            new_v = "OPEN" if v.get() == "CLOSED" else "CLOSED"
            v.set(new_v)
            b.config(
                text=f"{new_v} " + ("👐" if new_v == "OPEN" else "✊"),
                bg="#0e2e22" if new_v == "OPEN" else "#1e293b",
                fg=GREEN if new_v == "OPEN" else DIM,
            )
        btn_grip.config(command=_toggle_grip_btn)
        btn_grip.pack(side="left", padx=(1, 2))

        # Row 2: Speed (rad/s), Accel (rad/s²)
        row2 = tk.Frame(pos_frame, bg=CARD_BG)
        row2.pack(fill="x", padx=8, pady=2)

        tk.Label(row2, text="Speed (rad/s):", bg=CARD_BG, fg=DIM, font=("Segoe UI", 8)).pack(side="left")
        entry_speed = tk.Entry(row2, width=6, bg=INPUT_BG, fg=INK, insertbackground=INK, relief="flat", highlightthickness=1, highlightbackground=LINE, font=("Consolas", 9))
        entry_speed.pack(side="left", padx=(2, 8))
        entry_speed.insert(0, str(default_speed))

        tk.Label(row2, text="Accel (rad/s²):", bg=CARD_BG, fg=DIM, font=("Segoe UI", 8)).pack(side="left")
        entry_accel = tk.Entry(row2, width=6, bg=INPUT_BG, fg=INK, insertbackground=INK, relief="flat", highlightthickness=1, highlightbackground=LINE, font=("Consolas", 9))
        entry_accel.pack(side="left", padx=2)
        entry_accel.insert(0, str(default_accel))

        # Row 3: Action buttons for this position
        row3 = tk.Frame(pos_frame, bg=CARD_BG)
        row3.pack(fill="x", padx=8, pady=(2, 4))

        p_dict = {
            "frame": pos_frame,
            "lbl_title": lbl_title,
            "entry_x": entry_x,
            "entry_y": entry_y,
            "entry_delay": entry_delay,
            "entry_speed": entry_speed,
            "entry_accel": entry_accel,
            "z_var": z_var,
            "btn_z": btn_z,
            "grip_var": grip_var,
            "btn_grip": btn_grip,
            "btn_del": btn_del,
        }

        btn_teach = tk.Button(
            row3,
            text="📍 Teach Arm Pose",
            command=lambda pd=p_dict: self._teach_position(pd),
            bg="#162e3b",
            fg=ACC,
            relief="flat",
            font=("Segoe UI", 8, "bold"),
            activebackground=LINE,
            cursor="hand2",
        )
        btn_teach.pack(side="left", padx=(0, 4))

        btn_test = tk.Button(
            row3,
            text="▶ Test Move",
            command=lambda pd=p_dict: self._test_move_position(pd),
            bg="#1e2833",
            fg=INK,
            relief="flat",
            font=("Segoe UI", 8),
            activebackground=LINE,
            cursor="hand2",
        )
        btn_test.pack(side="left", padx=(0, 4))

        btn_actuate_z = tk.Button(
            row3,
            text="⚡ Set Z",
            command=lambda pd=p_dict: self._actuate_waypoint_z(pd),
            bg="#252c38",
            fg=GOAL,
            relief="flat",
            font=("Segoe UI", 8),
            activebackground=LINE,
            cursor="hand2",
        )
        btn_actuate_z.pack(side="left", padx=(0, 4))

        btn_actuate_grip = tk.Button(
            row3,
            text="⚡ Set Grip",
            command=lambda pd=p_dict: self._actuate_waypoint_gripper(pd),
            bg="#18332a",
            fg=GREEN,
            relief="flat",
            font=("Segoe UI", 8),
            activebackground=LINE,
            cursor="hand2",
        )
        btn_actuate_grip.pack(side="left")

        p_dict["btn_teach"] = btn_teach
        p_dict["btn_test"] = btn_test
        p_dict["btn_actuate_z"] = btn_actuate_z
        p_dict["btn_actuate_grip"] = btn_actuate_grip

        self.positions_data.append(p_dict)
        self._reindex_positions()

    def _on_add_click(self):
        # Capture current end-effector coordinates or default
        t1, t2 = self.app.backend.read_angles()
        ee = kin.fk(self.app.cfg, t1, t2, self.app.cmd.assembly)
        def_x = round(ee[0], 1) if ee else 0.0
        def_y = round(ee[1], 1) if ee else 350.0
        def_z = self.app.z_ctrl.state_str if (hasattr(self.app, "z_ctrl") and self.app.z_ctrl) else "UP"
        def_grip = ("OPEN" if getattr(self.app.z_ctrl, "valve_is_open", False) else "CLOSED") if (hasattr(self.app, "z_ctrl") and self.app.z_ctrl) else "CLOSED"
        self._add_position_item(def_x, def_y, 1.0, default_z=def_z, default_gripper=def_grip)
        self._log(f"Added Waypoint {len(self.positions_data)} [Z: {def_z}, Grip: {def_grip}]")

    def _remove_position_item(self, frame):
        if len(self.positions_data) <= 2:
            messagebox.showwarning("Position Limit", "At least 2 positions are required for task repetition.")
            return
        idx_to_remove = None
        for i, pd in enumerate(self.positions_data):
            if pd["frame"] == frame:
                idx_to_remove = i
                break
        if idx_to_remove is not None:
            pd = self.positions_data.pop(idx_to_remove)
            pd["frame"].destroy()
            self._reindex_positions()
            self._log(f"Removed Waypoint {idx_to_remove + 1}")

    def _reverse_sequence(self):
        """Reverse the taught waypoint order in place, so START SEQUENCE runs the
        same path backward. Re-packs the cards so the on-screen order matches."""
        if self.state not in ("IDLE", "STOPPED", "COMPLETED"):
            messagebox.showwarning("Task Running", "Stop the current task before reversing the sequence.")
            return
        if len(self.positions_data) < 2:
            return
        self.positions_data.reverse()
        for pd in self.positions_data:
            pd["frame"].pack_forget()
            pd["frame"].pack(fill="x", padx=4, pady=3, expand=True)
        self._reindex_positions()
        self._log("Waypoint sequence reversed.")

    def _reindex_positions(self):
        for i, pd in enumerate(self.positions_data):
            pd["lbl_title"].config(text=f"WAYPOINT {i + 1:02d}")
            if len(self.positions_data) <= 2:
                pd["btn_del"].config(state="disabled")
            else:
                pd["btn_del"].config(state="normal")

    # ---------------- Helper Methods ----------------
    def _log(self, msg):
        self.log_box.insert(0, time.strftime("[%H:%M:%S] ") + msg)

    def _update_ui_from_state(self):
        self.mode_badge.config(text=self.app.mode_var.get())
        if hasattr(self.app, "z_ctrl") and self.app.z_ctrl:
            self._update_z_ui(self.app.z_ctrl.is_down, self.app.z_ctrl.state_str)

    def _on_toggle_continuous(self):
        self.is_continuous = self.continuous_var.get()
        if self.is_continuous:
            self.entry_cycles.config(state="disabled")
        else:
            self.entry_cycles.config(state="normal")

    def _teach_position(self, p_dict):
        t1, t2 = self.app.backend.read_angles()
        ee = kin.fk(self.app.cfg, t1, t2, self.app.cmd.assembly)
        if ee is None:
            messagebox.showerror("Teach Error", "Current kinematics configuration invalid.")
            return
        x, y = round(ee[0], 1), round(ee[1], 1)
        p_dict["entry_x"].delete(0, tk.END)
        p_dict["entry_x"].insert(0, str(x))
        p_dict["entry_y"].delete(0, tk.END)
        p_dict["entry_y"].insert(0, str(y))

        # Also teach current Z state if available
        if hasattr(self.app, "z_ctrl") and self.app.z_ctrl and "z_var" in p_dict:
            cur_z = self.app.z_ctrl.state_str
            p_dict["z_var"].set(cur_z)
            if "btn_z" in p_dict:
                p_dict["btn_z"].config(
                    text=f"{cur_z} " + ("▲" if cur_z == "UP" else "▼"),
                    bg="#162e3b" if cur_z == "UP" else "#362511",
                    fg=ACC if cur_z == "UP" else GOAL,
                )

        # Also teach current Gripper state if available
        if hasattr(self.app, "z_ctrl") and self.app.z_ctrl and "grip_var" in p_dict:
            cur_grip = "OPEN" if getattr(self.app.z_ctrl, "valve_is_open", False) else "CLOSED"
            p_dict["grip_var"].set(cur_grip)
            if "btn_grip" in p_dict:
                p_dict["btn_grip"].config(
                    text=f"{cur_grip} " + ("👐" if cur_grip == "OPEN" else "✊"),
                    bg="#0e2e22" if cur_grip == "OPEN" else "#1e293b",
                    fg=GREEN if cur_grip == "OPEN" else DIM,
                )

        title = p_dict["lbl_title"].cget("text")
        z_str = p_dict["z_var"].get() if "z_var" in p_dict else "UP"
        grip_str = p_dict["grip_var"].get() if "grip_var" in p_dict else "CLOSED"
        self._log(f"Teached {title}: ({x}, {y}) [Z: {z_str}, Grip: {grip_str}]")

    def _parse_params(self):
        parsed_positions = []
        for i, pd in enumerate(self.positions_data):
            try:
                x = float(pd["entry_x"].get())
                y = float(pd["entry_y"].get())
                delay = float(pd["entry_delay"].get())
                spd = float(pd["entry_speed"].get())
                acc = float(pd["entry_accel"].get())
            except ValueError:
                messagebox.showerror("Input Error", f"Invalid numeric parameters in Waypoint {i + 1}.")
                return False
            if delay < 0:
                messagebox.showerror("Input Error", f"Delay cannot be negative in Waypoint {i + 1}.")
                return False
            if spd <= 0:
                messagebox.showerror("Input Error", f"Speed must be positive in Waypoint {i + 1}.")
                return False
            if acc <= 0:
                messagebox.showerror("Input Error", f"Acceleration must be positive in Waypoint {i + 1}.")
                return False
            z_val = pd["z_var"].get() if "z_var" in pd else "UP"
            grip_val = pd["grip_var"].get() if "grip_var" in pd else "CLOSED"
            parsed_positions.append({"x": x, "y": y, "delay": delay, "speed": spd, "accel": acc, "z": z_val, "gripper": grip_val, "name": f"Pos {i + 1}"})

        if len(parsed_positions) < 2:
            messagebox.showerror("Input Error", "At least 2 positions are required for repeat sequence.")
            return False

        try:
            cnt = int(self.entry_cycles.get()) if not self.continuous_var.get() else 0
        except ValueError:
            messagebox.showerror("Input Error", "Please enter valid numeric repeat count.")
            return False

        self.parsed_positions = parsed_positions
        self.total_cycles = max(1, cnt)
        self.is_continuous = self.continuous_var.get()
        return True

    def _test_move_position(self, p_dict):
        try:
            x = float(p_dict["entry_x"].get())
            y = float(p_dict["entry_y"].get())
            spd = float(p_dict["entry_speed"].get())
            acc = float(p_dict["entry_accel"].get())
        except ValueError:
            messagebox.showerror("Input Error", "Please enter valid coordinates, speed, and acceleration.")
            return
        if spd <= 0 or acc <= 0:
            messagebox.showerror("Input Error", "Speed and acceleration must be positive.")
            return
        try:
            self.app.cfg.max_vel = spd
            self.app.cfg.max_acc = acc
            if hasattr(self.app, "g_speed"):
                self.app.g_speed.set(str(spd))
            if hasattr(self.app, "g_accel"):
                self.app.g_accel.set(str(acc))
            self.app.cmd.move_to(x, y)
            title = p_dict["lbl_title"].cget("text")
            self._log(f"Test move to {title} ({x}, {y}) sent [Speed: {spd}, Accel: {acc}].")
        except Rejection as e:
            title = p_dict["lbl_title"].cget("text")
            self._log(f"{title} move rejected: {e}")
            messagebox.showwarning("Move Blocked", f"{title} move blocked: {e}")

    # Backward compatibility helpers for Pos A & B test buttons
    def _teach_pos_a(self):
        if self.positions_data:
            self._teach_position(self.positions_data[0])

    def _teach_pos_b(self):
        if len(self.positions_data) > 1:
            self._teach_position(self.positions_data[1])

    def _test_move_a(self):
        if self.positions_data:
            self._test_move_position(self.positions_data[0])

    def _test_move_b(self):
        if len(self.positions_data) > 1:
            self._test_move_position(self.positions_data[1])

    # ---------------- Task Execution Logic ----------------
    def _start_task(self):
        if not self._parse_params():
            return

        # 1. Validate all target positions individually
        for pos in self.parsed_positions:
            try:
                self.app.cmd.validate_target(pos["x"], pos["y"])
            except Rejection as e:
                messagebox.showerror("Invalid Position", f"{pos['name']} ({pos['x']}, {pos['y']}) is invalid: {e}")
                return

        # 2. Pre-validate collision-free paths between consecutive sequence positions
        from . import planner
        cur_angles = self.app.backend.read_angles()
        assembly = self.app.cmd.assembly

        # Path from current position to first waypoint
        sol_0, target_asm_0, _ = self.app.cmd.validate_target(self.parsed_positions[0]["x"], self.parsed_positions[0]["y"])
        traj, fail = planner.plan(self.app.cfg, cur_angles, sol_0, assembly=assembly, target_assembly=target_asm_0)
        if traj is None:
            f, rep = fail
            reason = rep.reason if rep else "collision"
            messagebox.showerror("Path Collision", f"Path to {self.parsed_positions[0]['name']} collides at {f*100:.0f}%: {reason}")
            return

        # Paths between waypoints
        for i in range(len(self.parsed_positions) - 1):
            p_from = self.parsed_positions[i]
            p_to = self.parsed_positions[i + 1]
            sol_from, asm_from, _ = self.app.cmd.validate_target(p_from["x"], p_from["y"])
            sol_to, asm_to, _ = self.app.cmd.validate_target(p_to["x"], p_to["y"])
            traj, fail = planner.plan(self.app.cfg, sol_from, sol_to, assembly=asm_from, target_assembly=asm_to)
            if traj is None:
                f, rep = fail
                reason = rep.reason if rep else "collision"
                messagebox.showerror("Path Collision", f"Path from {p_from['name']} to {p_to['name']} collides at {f*100:.0f}%: {reason}")
                return

        # Return path from last waypoint to first waypoint (if repeating)
        if len(self.parsed_positions) > 1 and (self.is_continuous or self.total_cycles > 1):
            p_last = self.parsed_positions[-1]
            p_first = self.parsed_positions[0]
            sol_last, asm_last, _ = self.app.cmd.validate_target(p_last["x"], p_last["y"])
            sol_first, asm_first, _ = self.app.cmd.validate_target(p_first["x"], p_first["y"])
            traj, fail = planner.plan(self.app.cfg, sol_last, sol_first, assembly=asm_last, target_assembly=asm_first)
            if traj is None:
                f, rep = fail
                reason = rep.reason if rep else "collision"
                messagebox.showerror("Path Collision", f"Return path from {p_last['name']} to {p_first['name']} collides at {f*100:.0f}%: {reason}")
                return

        self.current_cycle = 1
        self.current_pos_idx = 0
        self.state = "MOVING_TO_POS"
        self._log(f"Starting Multi-Point Task: {len(self.parsed_positions)} positions, {self.total_cycles if not self.is_continuous else '∞'} cycles.")

        # Disable configuration inputs during run
        self._set_inputs_enabled(False)
        self.btn_start.config(state="disabled")
        self.btn_pause.config(state="normal", text="❚❚ PAUSE")
        self.btn_stop.config(state="normal")

        # Execute first position move
        self._send_move_to_pos(0)

    def _send_move_to_pos(self, idx):
        if hasattr(self, "positions_data") and idx < len(self.positions_data):
            try:
                spd_val = float(self.positions_data[idx]["entry_speed"].get())
                acc_val = float(self.positions_data[idx]["entry_accel"].get())
                if spd_val > 0 and acc_val > 0:
                    self.parsed_positions[idx]["speed"] = spd_val
                    self.parsed_positions[idx]["accel"] = acc_val
            except Exception:
                pass

        target_pos = self.parsed_positions[idx]
        try:
            self.app.cfg.max_vel = target_pos["speed"]
            self.app.cfg.max_acc = target_pos["accel"]
            if hasattr(self.app, "g_speed"):
                self.app.g_speed.set(str(target_pos["speed"]))
            if hasattr(self.app, "g_accel"):
                self.app.g_accel.set(str(target_pos["accel"]))
            self.app.cmd.move_to(target_pos["x"], target_pos["y"])
            self.state = "MOVING_TO_POS"
            self._log(f"[Cycle {self.current_cycle}] Moving to {target_pos['name']} ({target_pos['x']}, {target_pos['y']}) [Speed: {target_pos['speed']}, Accel: {target_pos['accel']}]")
        except Rejection as e:
            self._log(f"Collision/Error moving to {target_pos['name']}: {e}")
            self._stop_task(reason=f"{target_pos['name']} rejected: {e}")

    def _has_arrived(self, target_xy, tol_mm=3.0):
        # Check active trajectory points in SimBackend
        if hasattr(self.app.backend, "traj") and self.app.backend.traj:
            return False

        # Check CAN backend CSP stream thread
        if hasattr(self.app.backend, "_stream_thread") and self.app.backend._stream_thread and self.app.backend._stream_thread.is_alive():
            return False

        t1, t2 = self.app.backend.read_angles()
        ee = kin.fk(self.app.cfg, t1, t2, self.app.cmd.assembly)
        if ee is None:
            return False
        dist = math.hypot(ee[0] - target_xy[0], ee[1] - target_xy[1])
        return dist <= tol_mm

    def _toggle_pause(self):
        if self.state in ("MOVING_TO_POS", "DWELL_AT_POS"):
            self._prev_state = self.state
            self.state = "PAUSED"
            self.btn_pause.config(text="▶ RESUME", bg=ACC)
            self._log("Task PAUSED.")
        elif self.state == "PAUSED":
            self.state = getattr(self, "_prev_state", "MOVING_TO_POS")
            self.btn_pause.config(text="❚❚ PAUSE", bg=AMBER)
            self._log("Task RESUMED.")
            if self.state == "MOVING_TO_POS":
                self._send_move_to_pos(self.current_pos_idx)

    def _stop_task(self, reason=None):
        self.state = "STOPPED"
        msg = f"Task STOPPED. {reason if reason else ''}"
        self._log(msg)
        self._set_inputs_enabled(True)
        self.btn_start.config(state="normal")
        self.btn_pause.config(state="disabled", text="❚❚ PAUSE", bg=AMBER)
        self.btn_stop.config(state="disabled")

    def _estop(self):
        self.app._estop()
        self._stop_task(reason="E-STOP Pressed!")

    def _set_inputs_enabled(self, enabled: bool):
        st = "normal" if enabled else "disabled"
        for pd in self.positions_data:
            pd["entry_x"].config(state=st)
            pd["entry_y"].config(state=st)
            pd["entry_delay"].config(state=st)
            pd["entry_speed"].config(state=st)
            pd["entry_accel"].config(state=st)
            pd["btn_teach"].config(state=st)
            pd["btn_test"].config(state=st)
            if "btn_z" in pd:
                pd["btn_z"].config(state=st)
            if "btn_actuate_z" in pd:
                pd["btn_actuate_z"].config(state=st)
            if "btn_grip" in pd:
                pd["btn_grip"].config(state=st)
            if "btn_actuate_grip" in pd:
                pd["btn_actuate_grip"].config(state=st)
            pd["btn_del"].config(state=st if len(self.positions_data) > 2 else "disabled")
        self.btn_add_pos.config(state=st)
        self.btn_reverse.config(state=st)
        if not self.is_continuous:
            self.entry_cycles.config(state=st)

    def _set_z_up(self):
        """Manually actuate pneumatic cylinder UP (pen lifted)."""
        if hasattr(self.app, "z_ctrl") and self.app.z_ctrl:
            self.app.z_ctrl.pen_up()
            self._log("Manual command: Cylinder UP (Relay OFF).")
            self._update_z_ui(self.app.z_ctrl.is_down, self.app.z_ctrl.state_str)

    def _set_z_down(self):
        """Manually actuate pneumatic cylinder DOWN (pen contact)."""
        if hasattr(self.app, "z_ctrl") and self.app.z_ctrl:
            self.app.z_ctrl.pen_down()
            self._log("Manual command: Cylinder DOWN (Relay ON).")
            self._update_z_ui(self.app.z_ctrl.is_down, self.app.z_ctrl.state_str)

    def _set_gripper_open(self):
        """Manually open servo gripper / valve (70 deg)."""
        if hasattr(self.app, "z_ctrl") and self.app.z_ctrl:
            self.app.z_ctrl.open_valve()
            self._log("Manual command: Gripper OPEN (70°).")
            self._update_z_ui(self.app.z_ctrl.is_down, self.app.z_ctrl.state_str)

    def _set_gripper_close(self):
        """Manually close servo gripper / valve (130 deg)."""
        if hasattr(self.app, "z_ctrl") and self.app.z_ctrl:
            self.app.z_ctrl.close_valve()
            self._log("Manual command: Gripper CLOSED (130°).")
            self._update_z_ui(self.app.z_ctrl.is_down, self.app.z_ctrl.state_str)

    def _actuate_waypoint_z(self, pd):
        target_z = pd["z_var"].get() if "z_var" in pd else "UP"
        if hasattr(self.app, "z_ctrl") and self.app.z_ctrl:
            if target_z == "DOWN":
                self.app.z_ctrl.pen_down()
            else:
                self.app.z_ctrl.pen_up()
            self._update_z_ui(self.app.z_ctrl.is_down, self.app.z_ctrl.state_str)
        self._log(f"Set Z to waypoint setting: {target_z}")

    def _actuate_waypoint_gripper(self, pd):
        target_grip = pd["grip_var"].get() if "grip_var" in pd else "CLOSED"
        if hasattr(self.app, "z_ctrl") and self.app.z_ctrl:
            if target_grip == "OPEN":
                self.app.z_ctrl.open_valve()
            else:
                self.app.z_ctrl.close_valve()
            self._update_z_ui(self.app.z_ctrl.is_down, self.app.z_ctrl.state_str)
        self._log(f"Set Gripper to waypoint setting: {target_grip}")

    def _on_z_state_change(self, is_down: bool, state_str: str):
        if self.winfo_exists():
            self._update_z_ui(is_down, state_str)

    def _update_z_ui(self, is_down: bool, state_str: str):
        if hasattr(self, "lbl_tp_z_state") and self.lbl_tp_z_state.winfo_exists():
            if is_down:
                self.lbl_tp_z_state.config(text="DOWN (EXTENDED)", fg=GOAL, bg="#362511")
            else:
                self.lbl_tp_z_state.config(text="UP (LIFTED)", fg=ACC, bg="#1e293b")

        if hasattr(self, "lbl_tp_gripper_state") and self.lbl_tp_gripper_state.winfo_exists():
            grip_open = hasattr(self.app, "z_ctrl") and self.app.z_ctrl and getattr(self.app.z_ctrl, "valve_is_open", False)
            if grip_open:
                self.lbl_tp_gripper_state.config(text="OPEN (70°)", fg=GREEN, bg="#0e2e22")
            else:
                self.lbl_tp_gripper_state.config(text="CLOSED (130°)", fg=DIM, bg="#1e293b")

        if hasattr(self, "lbl_tp_teensy") and self.lbl_tp_teensy.winfo_exists():
            if hasattr(self.app, "z_ctrl") and self.app.z_ctrl and self.app.z_ctrl.connected:
                self.lbl_tp_teensy.config(text=f"PORT: {self.app.z_ctrl.active_port}", fg=GREEN)
            else:
                self.lbl_tp_teensy.config(text="PORT: SIMULATED", fg=DIM)

    # ---------------- State Machine Tick Loop ----------------
    def _tick(self):
        try:
            now = time.time()
            self._update_ui_from_state()

            # Update Cycle Display
            c_str = f"{self.current_cycle} / ∞" if self.is_continuous else f"{self.current_cycle} / {self.total_cycles}"
            self.lbl_cycle.config(text=f"CYCLE: {c_str}")

            # Update State Label
            if self.state == "IDLE":
                self.lbl_state.config(text="IDLE", fg=DIM)
            elif self.state == "PAUSED":
                self.lbl_state.config(text="PAUSED", fg=AMBER)
            elif self.state == "STOPPED":
                self.lbl_state.config(text="STOPPED", fg=BAD)
            elif self.state == "COMPLETED":
                self.lbl_state.config(text="COMPLETED", fg=ACC)

            elif self.state == "MOVING_TO_POS":
                if not hasattr(self, "parsed_positions") or not self.parsed_positions or self.current_pos_idx >= len(self.parsed_positions):
                    self._stop_task(reason="Invalid position index")
                else:
                    cur_pos = self.parsed_positions[self.current_pos_idx]
                    self.lbl_state.config(text=f"MOVING TO {cur_pos['name'].upper()}", fg=GOAL)
                    if self._has_arrived((cur_pos["x"], cur_pos["y"])):
                        self.state = "DWELL_AT_POS"
                        target_z = cur_pos.get("z", "UP")
                        target_grip = cur_pos.get("gripper", "CLOSED")
                        # Command Teensy pneumatic cylinder and gripper to waypoint's configured states
                        if hasattr(self.app, "z_ctrl") and self.app.z_ctrl:
                            if target_z == "DOWN":
                                self.app.z_ctrl.pen_down()
                            else:
                                self.app.z_ctrl.pen_up()
                            if target_grip == "OPEN":
                                self.app.z_ctrl.open_valve()
                            else:
                                self.app.z_ctrl.close_valve()
                            self._update_z_ui(self.app.z_ctrl.is_down, self.app.z_ctrl.state_str)

                        z_dwell = getattr(self.app.cfg, "z_down_delay", 0.25) if target_z == "DOWN" else getattr(self.app.cfg, "z_up_delay", 0.20)
                        actual_delay = max(cur_pos["delay"], z_dwell)
                        self.dwell_end_time = now + actual_delay
                        self._log(f"[Cycle {self.current_cycle}] {cur_pos['name']} reached (Z: {target_z}, Grip: {target_grip}). Dwelling for {actual_delay:.1f}s")

            elif self.state == "DWELL_AT_POS":
                if not hasattr(self, "parsed_positions") or not self.parsed_positions or self.current_pos_idx >= len(self.parsed_positions):
                    self._stop_task(reason="Invalid position index")
                else:
                    cur_pos = self.parsed_positions[self.current_pos_idx]
                    rem = max(0.0, self.dwell_end_time - now)
                    self.lbl_state.config(text=f"DWELL AT {cur_pos['name'].upper()} ({rem:.1f}s)", fg=AMBER)
                    if now >= self.dwell_end_time:
                        # Advance to next position
                        if self.current_pos_idx + 1 < len(self.parsed_positions):
                            self.current_pos_idx += 1
                            self._send_move_to_pos(self.current_pos_idx)
                        else:
                            # Completed all positions in current cycle
                            if self.is_continuous or self.current_cycle < self.total_cycles:
                                self.current_cycle += 1
                                self.current_pos_idx = 0
                                self._send_move_to_pos(0)
                            else:
                                self.state = "COMPLETED"
                                # Safe state: lift cylinder UP when sequence completes
                                if hasattr(self.app, "z_ctrl") and self.app.z_ctrl:
                                    self.app.z_ctrl.pen_up()
                                self._log(f"Multi-Point Task Completed ({self.total_cycles} cycles). Cylinder UP.")
                                self._set_inputs_enabled(True)
                                self.btn_start.config(state="normal")
                                self.btn_pause.config(state="disabled")
                                self.btn_stop.config(state="disabled")
        except Exception as e:
            print(f"Error in TeachPendant _tick: {e}")
        finally:
            # Schedule next tick every 30ms (protected by try/finally so tick loop never dies)
            if self.winfo_exists():
                self._scheduled_tick = self.after(30, self._tick)

    def _stop_task(self, reason=None):
        self.state = "STOPPED"
        msg = f"Task STOPPED. {reason if reason else ''}"
        self._log(msg)
        # Safe state: lift cylinder UP on task stop
        if hasattr(self.app, "z_ctrl") and self.app.z_ctrl:
            self.app.z_ctrl.pen_up()
        self._set_inputs_enabled(True)
        self.btn_start.config(state="normal")
        self.btn_pause.config(state="disabled", text="❚❚ PAUSE", bg=AMBER)
        self.btn_stop.config(state="disabled")

    def _on_close(self):
        if self._scheduled_tick is not None:
            self.after_cancel(self._scheduled_tick)
        if hasattr(self.app, "z_ctrl") and self.app.z_ctrl:
            self.app.z_ctrl.remove_listener(self._on_z_state_change)
        self.destroy()
