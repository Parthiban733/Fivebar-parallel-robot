"""
5-Bar Parallel Robot — Digital Twin & Industrial Control HMI.

Run:  python app.py
The collision checker guards every move for both the simulator and real hardware.
"""
import math
import time
import tkinter as tk
from tkinter import ttk, messagebox

from fivebar.config import default_config
from fivebar import kinematics as kin
from fivebar import workspace as ws
from fivebar import collision as col
from fivebar.backends import SimBackend, CanBackend
from fivebar.command import CommandManager, Rejection
from fivebar.teach_pendant import TeachPendantWindow
from fivebar.pen_writer import PenWriterWindow
from fivebar.z_controller import ZController

# Industrial Dark HMI Color Palette
BG_ROOT      = "#080c10"   # Root background (deep void)
PANEL_BG     = "#0f151d"   # Sidebar/panel background
CARD_BG      = "#141c26"   # Section card background
CARD_BORDER  = "#212d3d"   # Subtle structural border
INPUT_BG     = "#0a0e14"   # Textbox/entry field background
INK_MAIN     = "#edf4f8"   # Primary high-contrast text
INK_MUTED    = "#728496"   # Secondary muted label text
INK_ACCENT   = "#00d8b4"   # High-visibility industrial cyan/teal
STATUS_GREEN = "#10b981"   # Safety / ready / in-workspace green
STATUS_AMBER = "#f59e0b"   # Warning / near singularity / dwell amber
STATUS_RED   = "#ef4444"   # Fault / collision / E-STOP red
STATUS_DISC  = "#475569"   # Disconnected slate grey
LINE_GRID    = "#16202c"   # Viewport background grid


class App:
    def __init__(self, root):
        self.root = root
        root.title("ROBSTRIDE 5-BAR INDUSTRIAL HMI — DIGITAL TWIN CONTROLLER")
        root.configure(bg=BG_ROOT)
        root.geometry("1240x820")
        root.minsize(1120, 720)

        self.cfg = default_config()
        home_y = self.cfg.L1a + math.sqrt(max(0, self.cfg.L2a**2 - (self.cfg.d / 2.0)**2))
        self.home_xy = (0.0, home_y)
        self.goal_xy = (0.0, home_y)
        start = (math.pi / 2, math.pi / 2)
        self.backend = SimBackend(self.cfg, start=start)
        self.cmd = CommandManager(self.cfg, self.backend, assembly=+1)
        self.goal_valid = True
        self.live_confirmed = False
        self.ws_image = None
        self.teach_pendant_win = None
        self.pen_writer_win = None
        self.z_ctrl = ZController(self.cfg.teensy_port, self.cfg.teensy_baud)
        self.z_ctrl.add_listener(lambda is_down, state: self.root.after(0, self._update_actuator_labels))
        self._last = time.time()
        self._loop_count = 0
        self._fps_timer = time.time()
        self._fps_display = "33 Hz"

        self._build_layout()
        self._bind_shortcuts()
        self._recompute_workspace()
        self._loop()

    # ---------------- Layout Construction ----------------
    def _build_layout(self):
        # 1. Top Header Banner & E-STOP
        self._build_header(self.root)

        # 2. Main Work Area (Left Controls, Center Viewport, Right Telemetry)
        main_body = tk.Frame(self.root, bg=BG_ROOT)
        main_body.pack(side="top", fill="both", expand=True, padx=8, pady=(4, 0))

        # Left Rail (Controls, Jog, Targets, Geometry)
        left_rail = tk.Frame(main_body, bg=PANEL_BG, width=285, highlightthickness=1, highlightbackground=CARD_BORDER)
        left_rail.pack(side="left", fill="y", padx=(0, 6), pady=0)
        left_rail.pack_propagate(False)

        # Scrollable container for left rail
        left_canvas = tk.Canvas(left_rail, bg=PANEL_BG, highlightthickness=0)
        left_scroll = ttk.Scrollbar(left_rail, orient="vertical", command=left_canvas.yview)
        self.left_inner = tk.Frame(left_canvas, bg=PANEL_BG)

        self.left_inner.bind("<Configure>", lambda e: left_canvas.configure(scrollregion=left_canvas.bbox("all")))
        left_canvas.create_window((0, 0), window=self.left_inner, anchor="nw", width=265)
        left_canvas.configure(yscrollcommand=left_scroll.set)

        left_canvas.pack(side="left", fill="both", expand=True)
        left_scroll.pack(side="right", fill="y")
        self._build_left(self.left_inner)

        # Center Viewport (Dominant Visualizer)
        center_frame = tk.Frame(main_body, bg=BG_ROOT, highlightthickness=1, highlightbackground=CARD_BORDER)
        center_frame.pack(side="left", fill="both", expand=True, padx=0, pady=0)

        # Viewport Top Bar
        vp_header = tk.Frame(center_frame, bg=CARD_BG, height=32)
        vp_header.pack(fill="x", side="top")
        tk.Label(
            vp_header, text="WORKSPACE VISUALIZER (TOP-DOWN 2D)", bg=CARD_BG, fg=INK_MUTED,
            font=("Segoe UI", 9, "bold")
        ).pack(side="left", padx=10, pady=6)

        self.coord_tracker = tk.Label(
            vp_header, text="CURSOR: (0, 0) mm", bg=CARD_BG, fg=INK_ACCENT,
            font=("Consolas", 9, "bold")
        )
        self.coord_tracker.pack(side="right", padx=10)

        # Viewport Canvas
        self.canvas = tk.Canvas(center_frame, bg="#070a0e", highlightthickness=0)
        self.canvas.pack(side="top", fill="both", expand=True)
        self.canvas.bind("<Button-1>", self._on_click)
        self.canvas.bind("<B1-Motion>", self._on_click)
        self.canvas.bind("<Motion>", self._on_mouse_move)
        self.canvas.bind("<Configure>", lambda e: self._recompute_workspace())

        # Right Rail (Telemetry, Diagnosis, Event Log)
        right_rail = tk.Frame(main_body, bg=PANEL_BG, width=285, highlightthickness=1, highlightbackground=CARD_BORDER)
        right_rail.pack(side="left", fill="y", padx=(6, 0), pady=0)
        right_rail.pack_propagate(False)
        self._build_right(right_rail)

        # 3. Persistent Bottom Status Strip
        self._build_status_bar(self.root)

    def _build_header(self, parent):
        hdr = tk.Frame(parent, bg=CARD_BG, height=54, highlightthickness=1, highlightbackground=CARD_BORDER)
        hdr.pack(side="top", fill="x", padx=8, pady=(8, 4))

        # Title & Subtitle
        tbox = tk.Frame(hdr, bg=CARD_BG)
        tbox.pack(side="left", padx=14, pady=8)
        tk.Label(
            tbox, text="⚡ ROBSTRIDE 5-BAR INDUSTRIAL CONTROLLER",
            bg=CARD_BG, fg=INK_MAIN, font=("Segoe UI", 12, "bold")
        ).pack(anchor="w")
        tk.Label(
            tbox, text="CLOSED-LOOP KINEMATICS & COLLISION GUARD DIGITAL TWIN",
            bg=CARD_BG, fg=INK_MUTED, font=("Segoe UI", 8)
        ).pack(anchor="w")

        # Top System Mode & Connection Indicator Badge
        self.hdr_mode_badge = tk.Label(
            hdr, text="SIMULATION", bg="#1e293b", fg=STATUS_GREEN,
            font=("Segoe UI", 9, "bold"), padx=10, pady=4, relief="flat"
        )
        self.hdr_mode_badge.pack(side="left", padx=20)

        # BIG UNMISTAKABLE E-STOP BUTTON (Always Visible)
        self.btn_estop = tk.Button(
            hdr,
            text="🛑 EMERGENCY STOP",
            command=self._estop,
            bg=STATUS_RED,
            fg="white",
            font=("Segoe UI", 11, "bold"),
            relief="flat",
            activebackground="#dc2626",
            activeforeground="white",
            padx=16,
            pady=4,
            cursor="hand2"
        )
        self.btn_estop.pack(side="right", padx=12, pady=8)

        # Teach Pendant Launcher in Header
        tk.Button(
            hdr,
            text="🎮 TEACH PENDANT",
            command=self._open_teach_pendant,
            bg="#1e323e",
            fg=INK_ACCENT,
            font=("Segoe UI", 9, "bold"),
            relief="flat",
            activebackground=CARD_BORDER,
            padx=10,
            pady=4,
            cursor="hand2"
        ).pack(side="right", padx=6)

        # Pen Writer Launcher in Header
        tk.Button(
            hdr,
            text="✍️ PEN WRITER",
            command=self._open_pen_writer,
            bg="#162e3b",
            fg=INK_ACCENT,
            font=("Segoe UI", 9, "bold"),
            relief="flat",
            activebackground=CARD_BORDER,
            padx=10,
            pady=4,
            cursor="hand2"
        ).pack(side="right", padx=6)

    def _build_status_bar(self, parent):
        bar = tk.Frame(parent, bg=CARD_BG, height=28, highlightthickness=1, highlightbackground=CARD_BORDER)
        bar.pack(side="bottom", fill="x", padx=8, pady=(4, 6))

        self.bar_loop = tk.Label(bar, text="Loop: 33 Hz", bg=CARD_BG, fg=INK_MUTED, font=("Consolas", 9))
        self.bar_loop.pack(side="left", padx=12)

        tk.Label(bar, text="|", bg=CARD_BG, fg=CARD_BORDER).pack(side="left")
        self.bar_assembly = tk.Label(bar, text="Assembly: +1 (Elbow-Up)", bg=CARD_BG, fg=INK_MUTED, font=("Consolas", 9))
        self.bar_assembly.pack(side="left", padx=12)

        tk.Label(bar, text="|", bg=CARD_BG, fg=CARD_BORDER).pack(side="left")
        self.bar_can = tk.Label(bar, text="Backend: SIM", bg=CARD_BG, fg=INK_MUTED, font=("Consolas", 9))
        self.bar_can.pack(side="left", padx=12)

        tk.Label(bar, text="|", bg=CARD_BG, fg=CARD_BORDER).pack(side="left")
        self.bar_z = tk.Label(bar, text="Cylinder: Z UP", bg=CARD_BG, fg=INK_ACCENT, font=("Consolas", 9))
        self.bar_z.pack(side="left", padx=12)

        tk.Label(bar, text="|", bg=CARD_BG, fg=CARD_BORDER).pack(side="left")
        self.bar_gripper = tk.Label(bar, text="Gripper: CLOSED (130°)", bg=CARD_BG, fg=INK_MUTED, font=("Consolas", 9))
        self.bar_gripper.pack(side="left", padx=12)

        tk.Label(bar, text="|", bg=CARD_BG, fg=CARD_BORDER).pack(side="left")
        self.bar_teensy = tk.Label(bar, text="Teensy: SIM", bg=CARD_BG, fg=INK_MUTED, font=("Consolas", 9))
        self.bar_teensy.pack(side="left", padx=12)

        self.bar_fault = tk.Label(bar, text="SYSTEM READY", bg=CARD_BG, fg=STATUS_GREEN, font=("Consolas", 9, "bold"))
        self.bar_fault.pack(side="right", padx=14)

    def _hdr(self, parent, text):
        f = tk.Frame(parent, bg=PANEL_BG)
        f.pack(fill="x", pady=(10, 3), padx=8)
        tk.Label(
            f, text=f"■  {text}", bg=PANEL_BG, fg=INK_ACCENT,
            font=("Segoe UI", 8, "bold"), anchor="w"
        ).pack(side="left")
        tk.Frame(f, bg=CARD_BORDER, height=1).pack(side="left", fill="x", expand=True, padx=(8, 0), pady=4)

    def _entry(self, parent, label, val):
        row = tk.Frame(parent, bg=PANEL_BG)
        row.pack(fill="x", padx=8, pady=2)
        tk.Label(
            row, text=label, bg=PANEL_BG, fg=INK_MUTED,
            font=("Segoe UI", 8), width=15, anchor="w"
        ).pack(side="left")
        v = tk.StringVar(value=str(val))
        e = tk.Entry(
            row, textvariable=v, width=9, bg=INPUT_BG, fg=INK_MAIN,
            insertbackground=INK_MAIN, relief="flat",
            highlightthickness=1, highlightbackground=CARD_BORDER, font=("Consolas", 9)
        )
        e.pack(side="right")
        return v

    def _build_left(self, p):
        # 1. Target Positioning Section
        self._hdr(p, "TARGET COORDINATES (mm)")
        self.t_x = self._entry(p, "Target X (mm)", 0)
        self.t_y = self._entry(p, "Target Y (mm)", f"{self.home_xy[1]:.0f}")

        btn_row_target = tk.Frame(p, bg=PANEL_BG)
        btn_row_target.pack(fill="x", padx=8, pady=(4, 2))

        tk.Button(
            btn_row_target, text="Set Home", command=self._set_home_position,
            bg="#16222d", fg=INK_MAIN, relief="flat", font=("Segoe UI", 8),
            activebackground=CARD_BORDER, cursor="hand2"
        ).pack(side="left", fill="x", expand=True, padx=(0, 2))

        tk.Button(
            btn_row_target, text="Validate Target", command=self._validate_target,
            bg="#16222d", fg=INK_MAIN, relief="flat", font=("Segoe UI", 8),
            activebackground=CARD_BORDER, cursor="hand2"
        ).pack(side="left", fill="x", expand=True, padx=(2, 0))

        tk.Button(
            p, text="📐 CALIBRATE AT MEASURED (X, Y)", command=self._calibrate_to_measured_xy,
            bg="#132c37", fg=INK_ACCENT, relief="flat", font=("Segoe UI", 9, "bold"),
            activebackground=CARD_BORDER, cursor="hand2"
        ).pack(fill="x", padx=8, pady=2)

        tk.Button(
            p, text="🏠 TARE HOME (90°, 90°)", command=self._tare_software_zero,
            bg="#2a2315", fg=STATUS_AMBER, relief="flat", font=("Segoe UI", 8, "bold"),
            activebackground=CARD_BORDER, cursor="hand2"
        ).pack(fill="x", padx=8, pady=2)

        self.move_btn = tk.Button(
            p, text="▶ MOVE / EXECUTE TARGET", command=self._move,
            bg=STATUS_GREEN, fg="#041a12", relief="flat", font=("Segoe UI", 10, "bold"),
            activebackground="#059669", cursor="hand2"
        )
        self.move_btn.pack(fill="x", padx=8, pady=(4, 6))

        # 2. Manual Jogging Section
        self._hdr(p, "MANUAL JOG CONTROL (deg)")
        step_row = tk.Frame(p, bg=PANEL_BG)
        step_row.pack(fill="x", padx=8, pady=2)
        tk.Label(step_row, text="Step Size (°):", bg=PANEL_BG, fg=INK_MUTED, font=("Segoe UI", 8)).pack(side="left")
        self.jog_step = tk.StringVar(value="5")
        tk.Entry(
            step_row, textvariable=self.jog_step, width=6, bg=INPUT_BG, fg=INK_MAIN,
            relief="flat", highlightthickness=1, highlightbackground=CARD_BORDER, font=("Consolas", 9)
        ).pack(side="right")

        jog_grid = tk.Frame(p, bg=PANEL_BG)
        jog_grid.pack(fill="x", padx=8, pady=3)
        jog_btns = [
            ("θ1 −", 0, -1, 0, 0),
            ("θ1 +", 0, +1, 0, 1),
            ("θ2 −", 1, -1, 1, 0),
            ("θ2 +", 1, +1, 1, 1),
        ]
        for lbl, m, sgn, r, c in jog_btns:
            b = tk.Button(
                jog_grid, text=lbl, command=lambda mm=m, ss=sgn: self._jog(mm, ss),
                bg="#1a2530", fg=INK_MAIN, relief="flat", font=("Segoe UI", 9, "bold"),
                activebackground=CARD_BORDER, cursor="hand2"
            )
            b.grid(row=r, column=c, sticky="ew", padx=2, pady=2)
        jog_grid.columnconfigure(0, weight=1)
        jog_grid.columnconfigure(1, weight=1)

        # 3. Actuator Control: Pneumatic Cylinder & Servo Gripper
        self._hdr(p, "ACTUATORS (CYLINDER & GRIPPER)")
        act_card = tk.Frame(p, bg=CARD_BG, highlightthickness=1, highlightbackground=CARD_BORDER)
        act_card.pack(fill="x", padx=8, pady=3)

        # Cylinder Header & Status
        cyl_hdr = tk.Frame(act_card, bg=CARD_BG)
        cyl_hdr.pack(fill="x", padx=8, pady=(6, 2))
        tk.Label(cyl_hdr, text="CYLINDER (Pin 1):", bg=CARD_BG, fg=INK_MUTED, font=("Segoe UI", 8, "bold")).pack(side="left")
        self.lbl_cyl_status = tk.Label(
            cyl_hdr, text="UP (LIFTED)", bg="#162e3b", fg=INK_ACCENT,
            font=("Consolas", 8, "bold"), padx=6, pady=1
        )
        self.lbl_cyl_status.pack(side="right")

        # Cylinder Action Buttons
        cyl_btns = tk.Frame(act_card, bg=CARD_BG)
        cyl_btns.pack(fill="x", padx=8, pady=(2, 6))
        tk.Button(
            cyl_btns, text="▲ SET UP (LIFT)", command=self._cylinder_up,
            bg="#132632", fg=INK_ACCENT, relief="flat", font=("Segoe UI", 8, "bold"),
            activebackground=CARD_BORDER, cursor="hand2"
        ).pack(side="left", fill="x", expand=True, padx=(0, 2))
        tk.Button(
            cyl_btns, text="▼ SET DOWN (EXTEND)", command=self._cylinder_down,
            bg="#362511", fg=STATUS_AMBER, relief="flat", font=("Segoe UI", 8, "bold"),
            activebackground=CARD_BORDER, cursor="hand2"
        ).pack(side="left", fill="x", expand=True, padx=(2, 0))

        # Gripper Header & Status
        grip_hdr = tk.Frame(act_card, bg=CARD_BG)
        grip_hdr.pack(fill="x", padx=8, pady=(2, 2))
        tk.Label(grip_hdr, text="GRIPPER (Pin 2):", bg=CARD_BG, fg=INK_MUTED, font=("Segoe UI", 8, "bold")).pack(side="left")
        self.lbl_grip_status = tk.Label(
            grip_hdr, text="CLOSED (130°)", bg="#1e293b", fg=INK_MUTED,
            font=("Consolas", 8, "bold"), padx=6, pady=1
        )
        self.lbl_grip_status.pack(side="right")

        # Gripper Action Buttons
        grip_btns = tk.Frame(act_card, bg=CARD_BG)
        grip_btns.pack(fill="x", padx=8, pady=(2, 6))
        tk.Button(
            grip_btns, text="👐 OPEN (70°)", command=self._gripper_open,
            bg="#0e2e22", fg=STATUS_GREEN, relief="flat", font=("Segoe UI", 8, "bold"),
            activebackground=CARD_BORDER, cursor="hand2"
        ).pack(side="left", fill="x", expand=True, padx=(0, 2))
        tk.Button(
            grip_btns, text="✊ CLOSE (130°)", command=self._gripper_close,
            bg="#1e293b", fg=INK_MAIN, relief="flat", font=("Segoe UI", 8, "bold"),
            activebackground=CARD_BORDER, cursor="hand2"
        ).pack(side="left", fill="x", expand=True, padx=(2, 0))

        # Combined Coordinated Actions
        comb_btns = tk.Frame(act_card, bg=CARD_BG)
        comb_btns.pack(fill="x", padx=8, pady=(0, 6))
        tk.Button(
            comb_btns, text="▲ UP & CLOSE", command=self._actuators_up_close,
            bg="#16222d", fg=INK_MAIN, relief="flat", font=("Segoe UI", 7, "bold"),
            activebackground=CARD_BORDER, cursor="hand2"
        ).pack(side="left", fill="x", expand=True, padx=(0, 2))
        tk.Button(
            comb_btns, text="▼ DOWN & OPEN", command=self._actuators_down_open,
            bg="#21231a", fg=STATUS_AMBER, relief="flat", font=("Segoe UI", 7, "bold"),
            activebackground=CARD_BORDER, cursor="hand2"
        ).pack(side="left", fill="x", expand=True, padx=(2, 0))

        # 4. Operational Mode
        self._hdr(p, "SYSTEM OPERATING MODE")
        self.mode_var = tk.StringVar(value="SIM")
        mode_card = tk.Frame(p, bg=CARD_BG, highlightthickness=1, highlightbackground=CARD_BORDER)
        mode_card.pack(fill="x", padx=8, pady=3)

        ttk.Radiobutton(mode_card, text="Simulation (Digital Twin)", variable=self.mode_var, value="SIM", command=self._set_mode).pack(anchor="w", padx=8, pady=3)
        ttk.Radiobutton(mode_card, text="Live Hardware (RobStride CAN)", variable=self.mode_var, value="LIVE", command=self._set_mode).pack(anchor="w", padx=8, pady=2)
        ttk.Radiobutton(mode_card, text="Monitor Mode (Passive Read)", variable=self.mode_var, value="MONITOR", command=self._set_mode).pack(anchor="w", padx=8, pady=3)

        tk.Button(
            p, text="🎯 FLASH HARDWARE ZERO", command=self._set_hardware_zero,
            bg="#221e16", fg=STATUS_AMBER, relief="flat", font=("Segoe UI", 8, "bold"),
            activebackground=CARD_BORDER, cursor="hand2"
        ).pack(fill="x", padx=8, pady=3)

        # 4. Robot Kinematic Geometry & Limits
        self._hdr(p, "GEOMETRY & LIMITS")
        self.g_L1a = self._entry(p, "Prox L (L1a)", self.cfg.L1a)
        self.g_L1b = self._entry(p, "Prox R (L1b)", self.cfg.L1b)
        self.g_L2a = self._entry(p, "Dist L (L2a)", self.cfg.L2a)
        self.g_L2b = self._entry(p, "Dist R (L2b)", self.cfg.L2b)
        self.g_d   = self._entry(p, "Base sep (d)", self.cfg.d)
        self.g_dh  = self._entry(p, "Height off (dh)", self.cfg.dh)
        self.g_margin = self._entry(p, "Safety Margin", self.cfg.margin)
        self.g_speed  = self._entry(p, "Max Vel (rad/s)", self.cfg.max_vel)
        self.g_accel  = self._entry(p, "Max Acc (rad/s²)", self.cfg.max_acc)
        self.g_dir_left  = self._entry(p, "Dir Left (±1)", getattr(self.cfg, "dir_left", 1.0))
        self.g_dir_right = self._entry(p, "Dir Right (±1)", getattr(self.cfg, "dir_right", 1.0))

        tk.Button(
            p, text="Apply Geometry Parameters", command=self._apply_geom,
            bg="#16222d", fg=INK_MAIN, relief="flat", font=("Segoe UI", 8),
            activebackground=CARD_BORDER, cursor="hand2"
        ).pack(fill="x", padx=8, pady=(4, 12))

    def _build_right(self, p):
        # 1. Real-time Telemetry Section
        self._hdr(p, "REAL-TIME TELEMETRY")
        t_card = tk.Frame(p, bg=CARD_BG, highlightthickness=1, highlightbackground=CARD_BORDER)
        t_card.pack(fill="x", padx=8, pady=3)

        self.status = {}
        fields = [
            ("mode", "Mode"),
            ("conn", "CAN Status"),
            ("t1", "Joint θ1 (L)"),
            ("t2", "Joint θ2 (R)"),
            ("x", "Tool X (mm)"),
            ("y", "Tool Y (mm)"),
            ("margin", "Min Margin"),
            ("check", "Guard State"),
        ]
        for key, label in fields:
            row = tk.Frame(t_card, bg=CARD_BG)
            row.pack(fill="x", padx=10, pady=2)
            tk.Label(row, text=label, bg=CARD_BG, fg=INK_MUTED, font=("Segoe UI", 8), width=14, anchor="w").pack(side="left")
            val_lbl = tk.Label(row, text="—", bg=CARD_BG, fg=INK_MAIN, font=("Consolas", 9, "bold"), anchor="e")
            val_lbl.pack(side="right")
            self.status[key] = val_lbl

        # Prominent Reachability Pill
        reach_box = tk.Frame(p, bg=PANEL_BG)
        reach_box.pack(fill="x", padx=8, pady=6)
        self.reach_lbl = tk.Label(
            reach_box, text="REACHABLE", bg="#092920", fg=STATUS_GREEN,
            font=("Segoe UI", 9, "bold"), relief="solid", bd=1
        )
        self.reach_lbl.pack(fill="x", ipady=3)

        # 2. Event & Diagnostics Log
        self._hdr(p, "SYSTEM EVENT & REJECTION LOG")
        log_frame = tk.Frame(p, bg=INPUT_BG, highlightthickness=1, highlightbackground=CARD_BORDER)
        log_frame.pack(fill="both", expand=True, padx=8, pady=(2, 6))

        self.log_box = tk.Listbox(
            log_frame, bg=INPUT_BG, fg=STATUS_RED, font=("Consolas", 8),
            relief="flat", highlightthickness=0, selectbackground="#1e293b", selectforeground=INK_MAIN
        )
        log_scroll = ttk.Scrollbar(log_frame, orient="vertical", command=self.log_box.yview)
        self.log_box.configure(yscrollcommand=log_scroll.set)

        self.log_box.pack(side="left", fill="both", expand=True, padx=4, pady=4)
        log_scroll.pack(side="right", fill="y", pady=4)

        # Quick Log Clear Button
        tk.Button(
            p, text="Clear Log", command=lambda: self.log_box.delete(0, tk.END),
            bg=PANEL_BG, fg=INK_MUTED, relief="flat", font=("Segoe UI", 8),
            activebackground=CARD_BORDER, cursor="hand2"
        ).pack(anchor="e", padx=8, pady=(0, 6))

    # ---------------- Keyboard Shortcuts ----------------
    def _bind_shortcuts(self):
        self.root.bind("<space>", lambda e: self._estop())
        self.root.bind("<Return>", lambda e: self._validate_target())

        def _handle_key(action):
            focused = self.root.focus_get()
            if isinstance(focused, (tk.Entry, ttk.Entry, tk.Text, tk.Listbox)):
                return
            action()

        self.root.bind("<u>", lambda e: _handle_key(self._cylinder_up))
        self.root.bind("<U>", lambda e: _handle_key(self._cylinder_up))
        self.root.bind("<d>", lambda e: _handle_key(self._cylinder_down))
        self.root.bind("<D>", lambda e: _handle_key(self._cylinder_down))
        self.root.bind("<o>", lambda e: _handle_key(self._gripper_open))
        self.root.bind("<O>", lambda e: _handle_key(self._gripper_open))
        self.root.bind("<c>", lambda e: _handle_key(self._gripper_close))
        self.root.bind("<C>", lambda e: _handle_key(self._gripper_close))

    def _on_mouse_move(self, e):
        x, y = self.s2w(e.x, e.y)
        self.coord_tracker.config(text=f"CURSOR: ({x:+.1f}, {y:+.1f}) mm")

    # ---------------- Coordinate Transforms ----------------
    def _view(self):
        x0, x1, y0, y1 = ws.bounds(self.cfg)
        W = max(50, self.canvas.winfo_width())
        H = max(50, self.canvas.winfo_height())
        sc = min(W / (x1 - x0), H / (y1 - y0)) * 0.92
        ox = W / 2 - (x0 + x1) / 2 * sc
        oy = H / 2 + (y0 + y1) / 2 * sc
        return sc, ox, oy

    def w2s(self, x, y):
        sc, ox, oy = self._view()
        return ox + x * sc, oy - y * sc

    def s2w(self, px, py):
        sc, ox, oy = self._view()
        return (px - ox) / sc, (oy - py) / sc

    def _recompute_workspace(self):
        W = max(50, self.canvas.winfo_width())
        H = max(50, self.canvas.winfo_height())
        if W < 60 or H < 60:
            return
        block = 6
        nx, ny = W // block, H // block
        img = tk.PhotoImage(width=nx, height=ny)
        colmap = {ws.SAFE: "#0d2b24", ws.FORBIDDEN: "#3d1417", ws.UNREACHABLE: "#080c10"}
        for jy in range(ny):
            row = []
            py = jy * block + block / 2
            for jx in range(nx):
                px = jx * block + block / 2
                x, y = self.s2w(px, py)
                row.append(colmap[ws.classify(self.cfg, x, y)[0]])
            img.put("{" + " ".join(row) + "}", to=(0, jy))
        self.ws_image = img.zoom(block)
        self._validate_target(silent=True)

    # ---------------- Actions & Controller Handlers ----------------
    def _on_click(self, e):
        """Click / drag on the canvas -> set that point as the target."""
        x, y = self.s2w(e.x, e.y)
        self.t_x.set(f"{x:.0f}")
        self.t_y.set(f"{y:.0f}")
        self._validate_target()

    def _apply_geom(self):
        try:
            self.cfg.L1a = float(self.g_L1a.get())
            self.cfg.L1b = float(self.g_L1b.get())
            self.cfg.L2a = float(self.g_L2a.get())
            self.cfg.L2b = float(self.g_L2b.get())
            self.cfg.d   = float(self.g_d.get())
            self.cfg.dh  = float(self.g_dh.get())
            self.cfg.margin = float(self.g_margin.get())
            self.cfg.max_vel = float(self.g_speed.get())
            self.cfg.max_acc = float(self.g_accel.get())
            self.cfg.dir_left = float(self.g_dir_left.get())
            self.cfg.dir_right = float(self.g_dir_right.get())
        except ValueError:
            messagebox.showerror("Bad value", "All parameters must be valid numbers.")
            return
        self.home_xy = (0.0, self.cfg.L1a + math.sqrt(max(0, self.cfg.L2a**2 - (self.cfg.d / 2.0)**2)))
        self._recompute_workspace()

    def _jog(self, motor, sgn):
        try:
            deg = float(self.jog_step.get())
            step = math.radians(deg)
        except ValueError:
            return
        try:
            self.cmd.jog(motor, sgn * step)
            m_lbl = "θ1 (Left)" if motor == 0 else "θ2 (Right)"
            self._log(f"Jog {m_lbl} {sgn * deg:+.1f}°")
        except Rejection as e:
            self._log(f"Jog blocked: {e}")

    def _set_home_position(self):
        hx, hy = self.home_xy
        self.t_x.set(f"{hx:.0f}")
        self.t_y.set(f"{hy:.0f}")
        self._validate_target()

    def _calibrate_to_measured_xy(self):
        if self.mode_var.get() == "SIM":
            messagebox.showinfo(
                "Hardware Mode Required",
                "Calibration is for physical CAN motors in LIVE or MONITOR mode.\n\n"
                "Recommended Procedure:\n"
                "1. Select 'Monitor (Read-Only)' mode so motors are unpowered.\n"
                "2. Move the robot end-effector by hand to your measured (X, Y) mark.\n"
                "3. Enter the measured X and Y in the Target boxes.\n"
                "4. Click this button to calibrate!"
            )
            return

        try:
            x = float(self.t_x.get())
            y = float(self.t_y.get())
        except ValueError:
            messagebox.showerror("Invalid Input", "Please enter valid numeric X and Y target values.")
            return

        sol = kin.ik(self.cfg, x, y, self.cmd.assembly)
        if sol is None:
            messagebox.showerror(
                "Unreachable Position",
                f"Position X = {x:.1f} mm, Y = {y:.1f} mm is geometrically unreachable.\n"
                "Please check the coordinates or link lengths."
            )
            return

        deg1 = math.degrees(sol[0])
        deg2 = math.degrees(sol[1])

        confirm = messagebox.askyesno(
            "Confirm Measured Calibration",
            f"Calibrate to Measured Position:\n\n"
            f"• Measured End-Effector: X = {x:.1f} mm, Y = {y:.1f} mm\n"
            f"• Computed Motor Angles: θ1 = {deg1:.1f}°, θ2 = {deg2:.1f}°\n\n"
            f"Is your physical robot end-effector placed at ({x:.1f}, {y:.1f}) right now?\n\n"
            f"Click YES to calibrate and save offsets to zero_offsets.json."
        )
        if not confirm:
            return

        if hasattr(self.backend, "calibrate_offset_to_target") and self.backend.calibrate_offset_to_target(*sol):
            self.goal_xy = (x, y)
            self._validate_target(silent=True)
            self._log(f"Calibrated to measured position ({x:.1f}, {y:.1f}) -> θ1={deg1:.1f}°, θ2={deg2:.1f}°")
            messagebox.showinfo(
                "Calibration Successful",
                f"Robot successfully calibrated!\n\n"
                f"Physical pose is now mapped to X = {x:.1f} mm, Y = {y:.1f} mm.\n"
                f"Zero offsets saved to zero_offsets.json."
            )
        else:
            messagebox.showerror("Error", "Could not read motor positions over CAN to calibrate.")

    def _tare_software_zero(self):
        target_t1, target_t2 = math.pi / 2, math.pi / 2
        if hasattr(self.backend, "tare_software_zero"):
            self.backend.tare_software_zero(target_t1, target_t2)
            self.t_x.set(f"{self.home_xy[0]:.0f}")
            self.t_y.set(f"{self.home_xy[1]:.0f}")
            self._validate_target(silent=True)
            self._log("Software Zero Tared: Pose set to Home (90.0°, 90.0°)")
            messagebox.showinfo(
                "Software Zero Applied",
                "Software Zero Tared!\n\nCurrent encoder position is treated as Home (θ1 = 90.0°, θ2 = 90.0°).\nDigital twin updated to Home pose."
            )

    def _set_hardware_zero(self):
        if self.mode_var.get() == "SIM":
            messagebox.showinfo("Set Zero", "Zero calibration is for physical CAN motors in LIVE or MONITOR mode.")
            return

        x, y = self.goal_xy
        sol = kin.ik(self.cfg, x, y, self.cmd.assembly)
        if sol is None:
            messagebox.showerror("Invalid Pose", f"Current target position ({x:.0f},{y:.0f}) is unreachable.")
            return

        ans = messagebox.askyesnocancel(
            "Zero / Calibration Option",
            f"Target pose on screen: X={x:.0f} mm, Y={y:.0f} mm (θ1={math.degrees(sol[0]):.1f}°, θ2={math.degrees(sol[1]):.1f}°)\n\n"
            "YES: Calibrate software offset (Maps real physical robot pose to target on screen).\n"
            "NO: Flash hardware RS01 encoder ZERO (Sets hardware 0.0, requires arms pointing 90° straight UP).\n"
            "CANCEL: Abort."
        )

        if ans is True:
            if hasattr(self.backend, "calibrate_offset_to_target") and self.backend.calibrate_offset_to_target(*sol):
                messagebox.showinfo("Calibrated", f"Software zero offset applied!\nMotor pose mapped to X={x:.0f}, Y={y:.0f}.")
                self._log(f"Calibrated software offset to pose ({x:.0f},{y:.0f})")
            else:
                messagebox.showerror("Error", "Could not read motor positions over CAN to calibrate offset.")
        elif ans is False:
            if hasattr(self.backend, "set_zero") and self.backend.set_zero(*sol):
                messagebox.showinfo("Success", f"RobStride hardware zero saved!\nDigital twin set to {math.degrees(sol[0]):.1f}°, {math.degrees(sol[1]):.1f}°.")
                self._log("Set RS01 hardware zero point")
            else:
                messagebox.showerror("Failed", "Could not send zero command over CAN.")

    def _validate_target(self, silent=False):
        try:
            x = float(self.t_x.get())
            y = float(self.t_y.get())
        except ValueError:
            return
        self.goal_xy = (x, y)
        try:
            self.cmd.validate_target(x, y)
            self.goal_valid = True
            self.move_btn.config(state="normal", bg=STATUS_GREEN)
            self.status["check"].config(text="CLEAR / OK", fg=STATUS_GREEN)
            self.reach_lbl.config(text="TARGET REACHABLE", bg="#092920", fg=STATUS_GREEN)
        except Rejection as e:
            self.goal_valid = False
            self.move_btn.config(state="disabled", bg="#222f3d")
            self.status["check"].config(text="BLOCKED", fg=STATUS_RED)
            self.reach_lbl.config(text="NOT REACHABLE / COLLISION", bg="#3d1417", fg=STATUS_RED)
            if not silent:
                self._log(f"Target ({x:.0f}, {y:.0f}): {e}")

    def _move(self):
        x, y = self.goal_xy
        if self.mode_var.get() == "LIVE" and not self.live_confirmed:
            if not messagebox.askyesno("Live Hardware Execution", "Send trajectory to PHYSICAL robot over CAN bus?"):
                return
            self.live_confirmed = True
        try:
            self._log(f"Executing move to ({x:.1f}, {y:.1f})...")
            self.cmd.move_to(x, y)
        except Rejection as e:
            self._log(f"Move blocked: {e}")

    def _set_mode(self):
        mode = self.mode_var.get()
        prev_angles = (math.pi / 2, math.pi / 2)
        if hasattr(self, "backend") and hasattr(self.backend, "read_angles"):
            try:
                prev_angles = self.backend.read_angles()
            except Exception:
                pass
        if hasattr(self, "backend") and hasattr(self.backend, "close"):
            try:
                self.backend.close()
            except Exception:
                pass
        if mode in ("LIVE", "MONITOR"):
            try:
                is_mon = (mode == "MONITOR")
                be = CanBackend(self.cfg, is_monitor=is_mon, start_angles=prev_angles)
                be.connect()
                self.backend = be
                self.cmd.backend = be
                self.live_confirmed = False
                if is_mon:
                    self._log("Mode: MONITOR ONLY (Passive encoder telemetry, motors unpowered)")
                    self.move_btn.config(state="disabled", text="MONITOR MODE (Read-Only)")
                    self.hdr_mode_badge.config(text="MONITOR ONLY", fg=STATUS_AMBER, bg="#2d2415")
                else:
                    self._log("Mode: LIVE CAN BUS (RobStride Powered)")
                    self.move_btn.config(state="normal", text="▶ MOVE / EXECUTE TARGET")
                    self.hdr_mode_badge.config(text="LIVE CAN (POWERED)", fg=STATUS_RED, bg="#3b1518")
            except Exception as e:
                messagebox.showerror("CAN Connect Failed", f"{e}\n\nFalling back to Simulation Twin.")
                self.mode_var.set("SIM")
                self.backend = SimBackend(self.cfg, start=prev_angles)
                self.cmd.backend = self.backend
                self.move_btn.config(state="normal", text="▶ MOVE / EXECUTE TARGET")
                self.hdr_mode_badge.config(text="SIMULATION", fg=STATUS_GREEN, bg="#1e293b")
        else:
            self.backend = SimBackend(self.cfg, start=prev_angles)
            self.cmd.backend = self.backend
            self._log("Mode: SIMULATION TWIN")
            self.move_btn.config(state="normal", text="▶ MOVE / EXECUTE TARGET")
            self.hdr_mode_badge.config(text="SIMULATION", fg=STATUS_GREEN, bg="#1e293b")

    def _open_teach_pendant(self):
        if self.teach_pendant_win is not None and self.teach_pendant_win.winfo_exists():
            self.teach_pendant_win.lift()
            self.teach_pendant_win.focus_force()
        else:
            self.teach_pendant_win = TeachPendantWindow(self)

    def _open_pen_writer(self):
        if self.pen_writer_win is not None and self.pen_writer_win.winfo_exists():
            self.pen_writer_win.lift()
            self.pen_writer_win.focus_force()
        else:
            self.pen_writer_win = PenWriterWindow(self)

    def _estop(self):
        cur = self.backend.read_angles()
        self.backend.send_angles(*cur)
        if hasattr(self.backend, "target"):
            self.backend.target = list(cur)
        if hasattr(self, "z_ctrl") and self.z_ctrl:
            self.z_ctrl.pen_up()
        if self.teach_pendant_win is not None and self.teach_pendant_win.winfo_exists():
            self.teach_pendant_win._stop_task(reason="E-STOP pressed on main UI")
        if self.pen_writer_win is not None and self.pen_writer_win.winfo_exists():
            self.pen_writer_win._stop_action()
        self._log("🛑 E-STOP ACTIVATED — MOTION HALTED & PEN LIFTED")
        self.bar_fault.config(text="E-STOP ACTIVE", fg=STATUS_RED)

    def _log(self, msg):
        ts = time.strftime("%H:%M:%S")
        self.log_box.insert(0, f"[{ts}] {msg}")
        # Retain last 200 entries to prevent memory leak
        if self.log_box.size() > 200:
            self.log_box.delete(200, tk.END)

    # ---------------- Actuator Controls (Cylinder & Gripper) ----------------
    def _cylinder_up(self):
        if hasattr(self, "z_ctrl") and self.z_ctrl:
            self.z_ctrl.pen_up()
            self._log("Actuator: Cylinder UP (Pin 1 Relay OFF)")
            self._update_actuator_labels()

    def _cylinder_down(self):
        if hasattr(self, "z_ctrl") and self.z_ctrl:
            self.z_ctrl.pen_down()
            self._log("Actuator: Cylinder DOWN (Pin 1 Relay ON)")
            self._update_actuator_labels()

    def _gripper_open(self):
        if hasattr(self, "z_ctrl") and self.z_ctrl:
            self.z_ctrl.open_valve()
            self._log("Actuator: Gripper / Valve OPEN (Servo 70°)")
            self._update_actuator_labels()

    def _gripper_close(self):
        if hasattr(self, "z_ctrl") and self.z_ctrl:
            self.z_ctrl.close_valve()
            self._log("Actuator: Gripper / Valve CLOSED (Servo 130°)")
            self._update_actuator_labels()

    def _actuators_up_close(self):
        if hasattr(self, "z_ctrl") and self.z_ctrl:
            self.z_ctrl.pen_up()
            self.z_ctrl.close_valve()
            self._log("Actuator: Cylinder UP & Gripper CLOSED")
            self._update_actuator_labels()

    def _actuators_down_open(self):
        if hasattr(self, "z_ctrl") and self.z_ctrl:
            self.z_ctrl.pen_down()
            self.z_ctrl.open_valve()
            self._log("Actuator: Cylinder DOWN & Gripper OPEN")
            self._update_actuator_labels()

    def _update_actuator_labels(self):
        if not hasattr(self, "z_ctrl") or not self.z_ctrl:
            return
        z_down = self.z_ctrl.is_down
        if hasattr(self, "lbl_cyl_status") and self.lbl_cyl_status.winfo_exists():
            if z_down:
                self.lbl_cyl_status.config(text="DOWN (EXTENDED)", fg=STATUS_AMBER, bg="#362511")
            else:
                self.lbl_cyl_status.config(text="UP (LIFTED)", fg=INK_ACCENT, bg="#162e3b")

        grip_open = getattr(self.z_ctrl, "valve_is_open", False)
        if hasattr(self, "lbl_grip_status") and self.lbl_grip_status.winfo_exists():
            if grip_open:
                self.lbl_grip_status.config(text="OPEN (70°)", fg=STATUS_GREEN, bg="#0d2f24")
            else:
                self.lbl_grip_status.config(text="CLOSED (130°)", fg=INK_MUTED, bg="#1e293b")

    # ---------------- Render Loop & Telemetry ----------------
    def _loop(self):
        now = time.time()
        dt = min(0.05, now - self._last)
        self._last = now

        # Update FPS calculation every second
        self._loop_count += 1
        if now - self._fps_timer >= 1.0:
            fps = self._loop_count / (now - self._fps_timer)
            self._fps_display = f"{fps:.0f} Hz"
            self.bar_loop.config(text=f"Loop: {self._fps_display}")
            self._loop_count = 0
            self._fps_timer = now

        if hasattr(self.backend, "step"):
            self.backend.step(dt)

        self._draw()
        self._update_status()
        self.root.after(30, self._loop)

    def _draw(self):
        c = self.canvas
        c.delete("robot")

        # Background Workspace Heatmap
        if self.ws_image is not None:
            c.delete("ws")
            c.create_image(0, 0, anchor="nw", image=self.ws_image, tags="ws")

        # Subtle Visualizer Coordinate Grid & Origin Axes
        w_w = c.winfo_width()
        w_h = c.winfo_height()
        ox, oy = self.w2s(0, 0)
        c.create_line(0, oy, w_w, oy, fill="#121a24", dash=(2, 4), tags="robot")
        c.create_line(ox, 0, ox, w_h, fill="#121a24", dash=(2, 4), tags="robot")

        # Goal Target Marker
        gx, gy = self.w2s(*self.goal_xy)
        gc = STATUS_AMBER if self.goal_valid else STATUS_RED
        # Target crosshair + target circle
        c.create_line(gx - 12, gy, gx + 12, gy, fill=gc, width=2, tags="robot")
        c.create_line(gx, gy - 12, gx, gy + 12, fill=gc, width=2, tags="robot")
        c.create_oval(gx - 6, gy - 6, gx + 6, gy + 6, outline=gc, width=1, tags="robot")

        # Current Robot Linkage Pose
        t1, t2 = self.backend.read_angles()
        ee = kin.fk(self.cfg, t1, t2, self.cmd.assembly)
        (A1x, A1y), (A2x, A2y) = self.cfg.bases()
        a1 = self.w2s(A1x, A1y)
        a2 = self.w2s(A2x, A2y)

        # Base Structural Beam
        c.create_line(*a1, *a2, fill="#233140", width=6, capstyle="round", tags="robot")
        c.create_line(*a1, *a2, fill="#374d63", width=2, capstyle="round", tags="robot")

        if ee is not None:
            C1, C2 = kin.elbows(self.cfg, t1, t2)
            c1 = self.w2s(*C1)
            c2 = self.w2s(*C2)
            p = self.w2s(*ee)

            # Proximal Links (Upper Arms) - Styled with depth
            # Left proximal (z = 0)
            c.create_line(*a1, *c1, fill="#1b334a", width=8, capstyle="round", tags="robot")
            c.create_line(*a1, *c1, fill="#7ba3c7", width=5, capstyle="round", tags="robot")
            # Right proximal (z = dh, elevated)
            c.create_line(*a2, *c2, fill="#1b334a", width=8, capstyle="round", tags="robot")
            c.create_line(*a2, *c2, fill="#9ec5e8", width=5, capstyle="round", tags="robot")

            # Distal Links (Forearms) - High-tech Cyan/Teal
            c.create_line(*c1, *p, fill="#044d42", width=6, capstyle="round", tags="robot")
            c.create_line(*c1, *p, fill=INK_ACCENT, width=3, capstyle="round", tags="robot")
            c.create_line(*c2, *p, fill="#044d42", width=6, capstyle="round", tags="robot")
            c.create_line(*c2, *p, fill=INK_ACCENT, width=3, capstyle="round", tags="robot")

            # Passive Elbow Joints (Bearing Rings)
            for cx, cy in (c1, c2):
                c.create_oval(cx - 6, cy - 6, cx + 6, cy + 6, fill="#0c1219", outline="#7ba3c7", width=2, tags="robot")
                c.create_oval(cx - 2, cy - 2, cx + 2, cy + 2, fill=INK_ACCENT, outline="", tags="robot")

            # End-Effector Tool Point
            c.create_oval(p[0] - 8, p[1] - 8, p[0] + 8, p[1] + 8, fill=INK_ACCENT, outline="#080c10", width=2, tags="robot")
            c.create_oval(p[0] - 3, p[1] - 3, p[0] + 3, p[1] + 3, fill="white", outline="", tags="robot")

        # Base Shoulder Motor Hubs
        for ax, ay in (a1, a2):
            c.create_oval(ax - 9, ay - 9, ax + 9, ay + 9, fill="#141d27", outline="#4b6580", width=2, tags="robot")
            c.create_oval(ax - 3, ay - 3, ax + 3, ay + 3, fill=INK_ACCENT, outline="", tags="robot")

    def _update_status(self):
        t1, t2 = self.backend.read_angles()
        ee = kin.fk(self.cfg, t1, t2, self.cmd.assembly)
        rep = col.check_angles(self.cfg, t1, t2, self.cmd.assembly)

        mode_name = self.mode_var.get()
        self.status["mode"].config(text=f"{mode_name}")
        conn = "CONNECTED" if getattr(self.backend, "connected", False) else "DISCONNECTED"
        conn_color = STATUS_GREEN if conn == "CONNECTED" else STATUS_DISC
        self.status["conn"].config(text=conn, fg=conn_color)

        # Monospace formatted telemetry to eliminate width jitter
        self.status["t1"].config(text=f"{math.degrees(t1):>7.2f}°")
        self.status["t2"].config(text=f"{math.degrees(t2):>7.2f}°")

        if ee:
            self.status["x"].config(text=f"{ee[0]:>7.1f}")
            self.status["y"].config(text=f"{ee[1]:>7.1f}")
        else:
            self.status["x"].config(text="   SING")
            self.status["y"].config(text="   SING")

        m = rep.min_clearance
        m_color = STATUS_GREEN if m > 10.0 else (STATUS_AMBER if m > self.cfg.margin else STATUS_RED)
        self.status["margin"].config(text=f"{m:>7.1f} mm", fg=m_color)

        check_text = "CLEAR / OK" if rep.ok else "COLLISION"
        check_color = STATUS_GREEN if rep.ok else STATUS_RED
        self.status["check"].config(text=check_text, fg=check_color)

        # Bottom status strip updates
        self.bar_assembly.config(text=f"Assembly: {'+1 (Elbow-Up)' if self.cmd.assembly >= 0 else '-1 (Elbow-Down)'}")
        self.bar_can.config(text=f"Backend: {mode_name}")
        if rep.ok:
            self.bar_fault.config(text="SYSTEM CLEAR", fg=STATUS_GREEN)
        else:
            self.bar_fault.config(text="SAFETY INTERLOCK TRIPPED", fg=STATUS_RED)

        # Update Z cylinder & Gripper status in footer and panels
        if hasattr(self, "z_ctrl") and self.z_ctrl:
            z_down = self.z_ctrl.is_down
            z_txt = "Z DOWN (Ext)" if z_down else "Z UP (Lift)"
            z_fg = STATUS_AMBER if z_down else INK_ACCENT
            self.bar_z.config(text=f"Cylinder: {z_txt}", fg=z_fg)

            grip_open = getattr(self.z_ctrl, "valve_is_open", False)
            grip_txt = "OPEN (70°)" if grip_open else "CLOSED (130°)"
            grip_fg = STATUS_GREEN if grip_open else INK_MUTED
            if hasattr(self, "bar_gripper"):
                self.bar_gripper.config(text=f"Gripper: {grip_txt}", fg=grip_fg)

            t_conn = f"COM: {self.z_ctrl.active_port}" if self.z_ctrl.connected else "SIM"
            t_fg = STATUS_GREEN if self.z_ctrl.connected else INK_MUTED
            self.bar_teensy.config(text=f"Teensy: {t_conn}", fg=t_fg)
            self._update_actuator_labels()

        # Rejection command history pop
        while len(self.cmd.log):
            ts, what, why = self.cmd.log.pop(0)
            self._log(f"{what}: {why}")


if __name__ == "__main__":
    root = tk.Tk()
    try:
        style = ttk.Style()
        style.theme_use("clam")
        style.configure("TRadiobutton", background=CARD_BG, foreground=INK_MAIN, font=("Segoe UI", 9))
        style.map("TRadiobutton", background=[("active", CARD_BG)], foreground=[("active", INK_ACCENT)])
        style.configure("Vertical.TScrollbar", background=CARD_BG, troughcolor=PANEL_BG, borderwidth=0, arrowsize=10)
    except Exception:
        pass
    app = App(root)

    def on_closing():
        if hasattr(app, "z_ctrl") and hasattr(app.z_ctrl, "close"):
            try:
                app.z_ctrl.close()
            except Exception:
                pass
        if hasattr(app, "backend") and hasattr(app.backend, "close"):
            try:
                app.backend.close()
            except Exception:
                pass
        root.destroy()

    root.protocol("WM_DELETE_WINDOW", on_closing)
    root.mainloop()
