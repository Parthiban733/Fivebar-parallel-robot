"""
Pen Writer & Text Plotting module for 5-bar parallel robot.

Converts arbitrary text strings into single-stroke vector coordinates,
interpolates dense continuous Cartesian paths, validates kinematics and collisions,
displays live simulation writing on a virtual paper pad, and executes writing
trajectories on the robot.
"""
import time
import math
import tkinter as tk
from tkinter import ttk, messagebox
from typing import List, Tuple, Dict, Optional

from . import kinematics as kin
from . import collision as col
from .command import Rejection

# Theme colors matching Industrial Dark HMI
BG_ROOT      = "#080c10"
PANEL_BG     = "#0f151d"
CARD_BG      = "#141c26"
CARD_BORDER  = "#212d3d"
INPUT_BG     = "#0a0e14"
INK_MAIN     = "#edf4f8"
INK_MUTED    = "#728496"
INK_ACCENT   = "#00d8b4"
STATUS_GREEN = "#10b981"
STATUS_AMBER = "#f59e0b"
STATUS_RED   = "#ef4444"
PREVIEW_GOLD = "#ffd166"

# Single-Stroke Vector Font Table (Normalized 0.0 to 1.0 in X and Y)
FONT: Dict[str, Tuple[float, List[List[Tuple[float, float]]]]] = {
    'A': (0.8, [ [(0.0, 0.0), (0.4, 1.0), (0.8, 0.0)], [(0.15, 0.38), (0.65, 0.38)] ]),
    'B': (0.8, [ [(0.0, 0.0), (0.0, 1.0), (0.55, 1.0), (0.75, 0.85), (0.75, 0.65), (0.55, 0.5), (0.0, 0.5)],
                 [(0.55, 0.5), (0.8, 0.35), (0.8, 0.15), (0.55, 0.0), (0.0, 0.0)] ]),
    'C': (0.8, [ [(0.8, 0.85), (0.6, 1.0), (0.25, 1.0), (0.05, 0.85), (0.0, 0.5), (0.05, 0.15), (0.25, 0.0), (0.6, 0.0), (0.8, 0.15)] ]),
    'D': (0.8, [ [(0.0, 0.0), (0.0, 1.0), (0.45, 1.0), (0.75, 0.8), (0.8, 0.5), (0.75, 0.2), (0.45, 0.0), (0.0, 0.0)] ]),
    'E': (0.75, [ [(0.7, 1.0), (0.0, 1.0), (0.0, 0.0), (0.7, 0.0)], [(0.0, 0.5), (0.55, 0.5)] ]),
    'F': (0.7, [ [(0.0, 0.0), (0.0, 1.0), (0.7, 1.0)], [(0.0, 0.5), (0.5, 0.5)] ]),
    'G': (0.85, [ [(0.8, 0.85), (0.6, 1.0), (0.25, 1.0), (0.05, 0.85), (0.0, 0.5), (0.05, 0.15), (0.25, 0.0), (0.6, 0.0), (0.8, 0.2), (0.8, 0.5), (0.45, 0.5)] ]),
    'H': (0.8, [ [(0.0, 0.0), (0.0, 1.0)], [(0.8, 0.0), (0.8, 1.0)], [(0.0, 0.5), (0.8, 0.5)] ]),
    'I': (0.35, [ [(0.0, 1.0), (0.35, 1.0)], [(0.175, 1.0), (0.175, 0.0)], [(0.0, 0.0), (0.35, 0.0)] ]),
    'J': (0.6, [ [(0.6, 1.0), (0.6, 0.25), (0.45, 0.0), (0.2, 0.0), (0.0, 0.2)] ]),
    'K': (0.8, [ [(0.0, 0.0), (0.0, 1.0)], [(0.75, 1.0), (0.0, 0.45)], [(0.2, 0.55), (0.8, 0.0)] ]),
    'L': (0.7, [ [(0.0, 1.0), (0.0, 0.0), (0.7, 0.0)] ]),
    'M': (0.95, [ [(0.0, 0.0), (0.0, 1.0), (0.475, 0.35), (0.95, 1.0), (0.95, 0.0)] ]),
    'N': (0.8, [ [(0.0, 0.0), (0.0, 1.0), (0.8, 0.0), (0.8, 1.0)] ]),
    'O': (0.8, [ [(0.4, 1.0), (0.15, 0.85), (0.0, 0.5), (0.15, 0.15), (0.4, 0.0), (0.65, 0.15), (0.8, 0.5), (0.65, 0.85), (0.4, 1.0)] ]),
    'P': (0.75, [ [(0.0, 0.0), (0.0, 1.0), (0.55, 1.0), (0.75, 0.85), (0.75, 0.65), (0.55, 0.5), (0.0, 0.5)] ]),
    'Q': (0.85, [ [(0.4, 1.0), (0.15, 0.85), (0.0, 0.5), (0.15, 0.15), (0.4, 0.0), (0.65, 0.15), (0.8, 0.5), (0.65, 0.85), (0.4, 1.0)],
                  [(0.5, 0.3), (0.85, -0.05)] ]),
    'R': (0.8, [ [(0.0, 0.0), (0.0, 1.0), (0.55, 1.0), (0.75, 0.85), (0.75, 0.65), (0.55, 0.5), (0.0, 0.5)],
                 [(0.4, 0.5), (0.8, 0.0)] ]),
    'S': (0.75, [ [(0.75, 0.85), (0.55, 1.0), (0.2, 1.0), (0.05, 0.8), (0.1, 0.6), (0.35, 0.5), (0.65, 0.4), (0.75, 0.2), (0.6, 0.0), (0.2, 0.0), (0.05, 0.15)] ]),
    'T': (0.75, [ [(0.0, 1.0), (0.75, 1.0)], [(0.375, 1.0), (0.375, 0.0)] ]),
    'U': (0.8, [ [(0.0, 1.0), (0.0, 0.25), (0.2, 0.0), (0.6, 0.0), (0.8, 0.25), (0.8, 1.0)] ]),
    'V': (0.8, [ [(0.0, 1.0), (0.4, 0.0), (0.8, 1.0)] ]),
    'W': (1.05, [ [(0.0, 1.0), (0.25, 0.0), (0.525, 0.65), (0.8, 0.0), (1.05, 1.0)] ]),
    'X': (0.8, [ [(0.0, 1.0), (0.8, 0.0)], [(0.8, 1.0), (0.0, 0.0)] ]),
    'Y': (0.8, [ [(0.0, 1.0), (0.4, 0.5), (0.8, 1.0)], [(0.4, 0.5), (0.4, 0.0)] ]),
    'Z': (0.75, [ [(0.0, 1.0), (0.75, 1.0), (0.0, 0.0), (0.75, 0.0)] ]),
    '0': (0.75, [ [(0.375, 1.0), (0.1, 0.85), (0.0, 0.5), (0.1, 0.15), (0.375, 0.0), (0.65, 0.15), (0.75, 0.5), (0.65, 0.85), (0.375, 1.0)],
                  [(0.65, 0.85), (0.1, 0.15)] ]),
    '1': (0.45, [ [(0.1, 0.8), (0.35, 1.0), (0.35, 0.0)], [(0.1, 0.0), (0.6, 0.0)] ]),
    '2': (0.75, [ [(0.05, 0.8), (0.25, 1.0), (0.55, 1.0), (0.75, 0.8), (0.75, 0.6), (0.0, 0.0), (0.75, 0.0)] ]),
    '3': (0.75, [ [(0.05, 0.85), (0.25, 1.0), (0.55, 1.0), (0.75, 0.8), (0.55, 0.55), (0.35, 0.55)],
                  [(0.55, 0.55), (0.75, 0.35), (0.6, 0.0), (0.25, 0.0), (0.05, 0.15)] ]),
    '4': (0.75, [ [(0.6, 0.0), (0.6, 1.0), (0.0, 0.35), (0.8, 0.35)] ]),
    '5': (0.75, [ [(0.75, 1.0), (0.1, 1.0), (0.05, 0.55), (0.4, 0.6), (0.75, 0.45), (0.75, 0.2), (0.55, 0.0), (0.1, 0.0)] ]),
    '6': (0.75, [ [(0.7, 0.9), (0.35, 1.0), (0.1, 0.75), (0.0, 0.4), (0.1, 0.1), (0.4, 0.0), (0.7, 0.15), (0.75, 0.4), (0.6, 0.6), (0.35, 0.6), (0.05, 0.45)] ]),
    '7': (0.75, [ [(0.0, 1.0), (0.75, 1.0), (0.35, 0.0)] ]),
    '8': (0.75, [ [(0.375, 0.5), (0.15, 0.65), (0.15, 0.85), (0.375, 1.0), (0.6, 0.85), (0.6, 0.65), (0.375, 0.5), (0.1, 0.35), (0.1, 0.15), (0.375, 0.0), (0.65, 0.15), (0.65, 0.35), (0.375, 0.5)] ]),
    '9': (0.75, [ [(0.7, 0.55), (0.45, 0.4), (0.2, 0.4), (0.05, 0.6), (0.1, 0.85), (0.4, 1.0), (0.7, 0.9), (0.75, 0.6), (0.65, 0.25), (0.4, 0.0), (0.1, 0.1)] ]),
    ' ': (0.5, []),
    '-': (0.6, [ [(0.05, 0.5), (0.55, 0.5)] ]),
    '+': (0.65, [ [(0.05, 0.5), (0.6, 0.5)], [(0.325, 0.2), (0.325, 0.8)] ]),
    '.': (0.3, [ [(0.1, 0.0), (0.2, 0.0), (0.2, 0.1), (0.1, 0.1), (0.1, 0.0)] ]),
    ',': (0.3, [ [(0.15, 0.15), (0.15, 0.0), (0.05, -0.15)] ]),
    '!': (0.3, [ [(0.15, 1.0), (0.15, 0.35)], [(0.1, 0.0), (0.2, 0.0), (0.2, 0.1), (0.1, 0.1), (0.1, 0.0)] ]),
    '?': (0.65, [ [(0.1, 0.8), (0.25, 1.0), (0.5, 1.0), (0.65, 0.8), (0.65, 0.6), (0.35, 0.4), (0.35, 0.25)],
                  [(0.3, 0.0), (0.4, 0.0), (0.4, 0.1), (0.3, 0.1), (0.3, 0.0)] ]),
    ':': (0.3, [ [(0.1, 0.7), (0.2, 0.7), (0.2, 0.8), (0.1, 0.8)], [(0.1, 0.15), (0.2, 0.15), (0.2, 0.25), (0.1, 0.25)] ]),
    '/': (0.6, [ [(0.05, 0.0), (0.55, 1.0)] ]),
    '_': (0.7, [ [(0.0, 0.0), (0.7, 0.0)] ]),
}


def text_to_strokes(text: str, origin_xy: Tuple[float, float], letter_height: float = 25.0,
                    char_spacing_ratio: float = 0.25) -> List[List[Tuple[float, float]]]:
    """Converts a text string into a list of Cartesian line strokes."""
    x0, y0 = origin_xy
    cur_x = x0
    cur_y = y0
    all_strokes: List[List[Tuple[float, float]]] = []

    for ch in text.upper():
        if ch not in FONT:
            ch = '?'
        w_factor, strokes = FONT[ch]
        char_w = w_factor * letter_height

        for stroke in strokes:
            transformed = []
            for u, v in stroke:
                px = cur_x + u * letter_height
                py = cur_y + v * letter_height
                transformed.append((round(px, 2), round(py, 2)))
            all_strokes.append(transformed)

        cur_x += char_w + (char_spacing_ratio * letter_height)

    return all_strokes


def interpolate_stroke_dense(stroke: List[Tuple[float, float]], max_step_mm: float = 0.8) -> List[Tuple[float, float]]:
    """Generates closely spaced Cartesian points along a stroke for smooth motion."""
    dense_pts: List[Tuple[float, float]] = []
    if not stroke:
        return dense_pts
    dense_pts.append(stroke[0])
    for i in range(len(stroke) - 1):
        pA = stroke[i]
        pB = stroke[i + 1]
        dist = math.hypot(pB[0] - pA[0], pB[1] - pA[1])
        steps = max(1, int(math.ceil(dist / max_step_mm)))
        for s in range(1, steps + 1):
            frac = s / steps
            ix = pA[0] + (pB[0] - pA[0]) * frac
            iy = pA[1] + (pB[1] - pA[1]) * frac
            dense_pts.append((ix, iy))
    return dense_pts


class PenWriterWindow(tk.Toplevel):
    """
    Dedicated Pen Writer and Vector Text Plotting Controller Window with
    integrated live simulation writing pad display.
    """

    def __init__(self, app):
        super().__init__(app.root)
        self.app = app
        self.title("✍️ PEN WRITER & VECTOR TEXT PLOTTER")
        self.configure(bg=BG_ROOT)
        self.geometry("680x880")
        self.minsize(620, 750)

        self.state = "IDLE"  # IDLE, PLOTTING, SIMULATING, STOPPED
        self.active_strokes: List[List[Tuple[float, float]]] = []
        self._dense_points: List[Tuple[float, float]] = []
        self._sim_index = 0
        self._sim_speed_multiplier = 2.0
        self._scheduled_tick = None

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

        self._build_ui()
        self._on_update_preview()
        self._tick()
        self.protocol("WM_DELETE_WINDOW", self._on_close)

    def _build_ui(self):
        main = tk.Frame(self, bg=BG_ROOT)
        main.pack(fill="both", expand=True, padx=12, pady=10)

        # 1. Header Banner
        banner = tk.Frame(main, bg=CARD_BG, highlightthickness=1, highlightbackground=CARD_BORDER)
        banner.pack(fill="x", pady=(0, 6))
        tbox = tk.Frame(banner, bg=CARD_BG)
        tbox.pack(side="left", padx=12, pady=8)
        tk.Label(
            tbox, text="✍️ 5-BAR ROBOT PEN WRITER",
            bg=CARD_BG, fg=INK_MAIN, font=("Segoe UI", 11, "bold")
        ).pack(anchor="w")
        tk.Label(
            tbox, text="VECTOR TEXT PLOTTER & REAL-TIME SIMULATION WRITING PAD",
            bg=CARD_BG, fg=INK_MUTED, font=("Segoe UI", 8)
        ).pack(anchor="w")

        # 2. Configuration Frame
        cfg_frame = tk.LabelFrame(
            main, text=" TEXT & PLACEMENT CONFIGURATION ",
            bg=PANEL_BG, fg=INK_ACCENT, font=("Segoe UI", 9, "bold"),
            relief="solid", bd=1
        )
        cfg_frame.pack(fill="x", pady=4)

        # Row 1: Text
        r1 = tk.Frame(cfg_frame, bg=PANEL_BG)
        r1.pack(fill="x", padx=12, pady=4)
        tk.Label(r1, text="Text to Write:", bg=PANEL_BG, fg=INK_MAIN, font=("Segoe UI", 9, "bold"), width=16, anchor="w").pack(side="left")
        self.entry_text = tk.Entry(
            r1, bg=INPUT_BG, fg=INK_ACCENT, insertbackground=INK_MAIN,
            relief="flat", highlightthickness=1, highlightbackground=CARD_BORDER,
            font=("Consolas", 11, "bold")
        )
        self.entry_text.pack(side="left", fill="x", expand=True, padx=(0, 6))
        self.entry_text.insert(0, "HELLO ROBOT")
        self.entry_text.bind("<KeyRelease>", lambda e: self._on_update_preview())

        # Row 2: Origin (X0, Y0) + Use Current Robot Position Button
        r2 = tk.Frame(cfg_frame, bg=PANEL_BG)
        r2.pack(fill="x", padx=12, pady=3)
        tk.Label(r2, text="Start Origin X (mm):", bg=PANEL_BG, fg=INK_MUTED, font=("Segoe UI", 8), width=16, anchor="w").pack(side="left")
        self.entry_ox = tk.Entry(r2, width=8, bg=INPUT_BG, fg=INK_MAIN, relief="flat", highlightthickness=1, highlightbackground=CARD_BORDER, font=("Consolas", 9))
        self.entry_ox.pack(side="left", padx=(0, 16))
        self.entry_ox.insert(0, "-168")
        self.entry_ox.bind("<KeyRelease>", lambda e: self._on_update_preview())

        tk.Label(r2, text="Start Origin Y (mm):", bg=PANEL_BG, fg=INK_MUTED, font=("Segoe UI", 8)).pack(side="left")
        self.entry_oy = tk.Entry(r2, width=8, bg=INPUT_BG, fg=INK_MAIN, relief="flat", highlightthickness=1, highlightbackground=CARD_BORDER, font=("Consolas", 9))
        self.entry_oy.pack(side="left", padx=(4, 0))
        self.entry_oy.insert(0, "475")
        self.entry_oy.bind("<KeyRelease>", lambda e: self._on_update_preview())

        # Button to set start writing position to the robot's current position
        self.btn_cur_pos = tk.Button(
            r2, text="📍 Current Pos", command=self._set_origin_to_current,
            bg="#162e3b", fg=INK_ACCENT, font=("Segoe UI", 8, "bold"),
            relief="flat", activebackground=CARD_BORDER, cursor="hand2", padx=8, pady=1
        )
        self.btn_cur_pos.pack(side="left", padx=(12, 0))

        # Row 3: Height & Spacing
        r3 = tk.Frame(cfg_frame, bg=PANEL_BG)
        r3.pack(fill="x", padx=12, pady=3)
        tk.Label(r3, text="Letter Height (mm):", bg=PANEL_BG, fg=INK_MUTED, font=("Segoe UI", 8), width=16, anchor="w").pack(side="left")
        self.entry_height = tk.Entry(r3, width=8, bg=INPUT_BG, fg=INK_MAIN, relief="flat", highlightthickness=1, highlightbackground=CARD_BORDER, font=("Consolas", 9))
        self.entry_height.pack(side="left", padx=(0, 16))
        self.entry_height.insert(0, "25")
        self.entry_height.bind("<KeyRelease>", lambda e: self._on_update_preview())

        tk.Label(r3, text="Spacing Factor:", bg=PANEL_BG, fg=INK_MUTED, font=("Segoe UI", 8)).pack(side="left")
        self.entry_spacing = tk.Entry(r3, width=8, bg=INPUT_BG, fg=INK_MAIN, relief="flat", highlightthickness=1, highlightbackground=CARD_BORDER, font=("Consolas", 9))
        self.entry_spacing.pack(side="left", padx=(4, 0))
        self.entry_spacing.insert(0, "0.25")
        self.entry_spacing.bind("<KeyRelease>", lambda e: self._on_update_preview())

        # Row 4: Speed & Ligatures
        r4 = tk.Frame(cfg_frame, bg=PANEL_BG)
        r4.pack(fill="x", padx=12, pady=(3, 6))
        tk.Label(r4, text="Drawing Speed (rad/s):", bg=PANEL_BG, fg=INK_MUTED, font=("Segoe UI", 8), width=16, anchor="w").pack(side="left")
        self.entry_speed = tk.Entry(r4, width=8, bg=INPUT_BG, fg=INK_MAIN, relief="flat", highlightthickness=1, highlightbackground=CARD_BORDER, font=("Consolas", 9))
        self.entry_speed.pack(side="left", padx=(0, 16))
        self.entry_speed.insert(0, "0.35")

        self.var_continuous = tk.BooleanVar(value=True)
        tk.Checkbutton(
            r4, text="Continuous Cursive Ligatures (No Pen Lift Needed)",
            variable=self.var_continuous, bg=PANEL_BG, fg=INK_MAIN,
            selectcolor=INPUT_BG, activebackground=PANEL_BG, activeforeground=INK_MAIN,
            font=("Segoe UI", 8), command=self._on_update_preview
        ).pack(side="left")

        # 3. Dedicated Simulation Writing Pad (Virtual Paper Display)
        pad_frame = tk.LabelFrame(
            main, text=" 📜 VIRTUAL WRITING PAD (SIMULATION DISPLAY) ",
            bg=CARD_BG, fg=INK_ACCENT, font=("Segoe UI", 9, "bold"),
            relief="solid", bd=1
        )
        pad_frame.pack(fill="both", expand=True, pady=4)

        pad_top = tk.Frame(pad_frame, bg=CARD_BG)
        pad_top.pack(fill="x", padx=8, pady=2)
        self.lbl_pad_info = tk.Label(
            pad_top, text="PAPER VIEWPORT: 100% AUTO-FIT",
            bg=CARD_BG, fg=INK_MUTED, font=("Consolas", 8)
        )
        self.lbl_pad_info.pack(side="left")

        self.lbl_pen_cursor = tk.Label(
            pad_top, text="PEN: IDLE | (0.0, 0.0) mm",
            bg=CARD_BG, fg=PREVIEW_GOLD, font=("Consolas", 8, "bold")
        )
        self.lbl_pen_cursor.pack(side="right")

        self.canvas_pad = tk.Canvas(pad_frame, bg="#06090e", height=190, highlightthickness=1, highlightbackground=CARD_BORDER)
        self.canvas_pad.pack(fill="both", expand=True, padx=6, pady=(2, 6))

        # Pneumatic Cylinder (Z-Axis) Control Bar
        z_bar = tk.Frame(main, bg=CARD_BG, highlightthickness=1, highlightbackground=CARD_BORDER)
        z_bar.pack(fill="x", pady=2)
        z_inner = tk.Frame(z_bar, bg=CARD_BG)
        z_inner.pack(fill="x", padx=10, pady=3)

        tk.Label(z_inner, text="PNEUMATIC CYLINDER (Z):", bg=CARD_BG, fg=INK_MUTED, font=("Segoe UI", 8, "bold")).pack(side="left")
        init_z_text = "DOWN (WRITING)" if (hasattr(self.app, "z_ctrl") and self.app.z_ctrl and self.app.z_ctrl.is_down) else "UP (LIFTED)"
        init_z_fg = PREVIEW_GOLD if (hasattr(self.app, "z_ctrl") and self.app.z_ctrl and self.app.z_ctrl.is_down) else INK_ACCENT
        self.lbl_z_status = tk.Label(z_inner, text=init_z_text, bg=CARD_BG, fg=init_z_fg, font=("Consolas", 8, "bold"))
        self.lbl_z_status.pack(side="left", padx=8)

        tk.Button(
            z_inner, text="▼ PEN DOWN", command=self._pen_down_manual,
            bg="#362511", fg=PREVIEW_GOLD, font=("Segoe UI", 8, "bold"), relief="flat",
            activebackground=CARD_BORDER, cursor="hand2", padx=8, pady=2
        ).pack(side="right", padx=2)

        tk.Button(
            z_inner, text="▲ PEN UP", command=self._pen_up_manual,
            bg="#162e3b", fg=INK_ACCENT, font=("Segoe UI", 8, "bold"), relief="flat",
            activebackground=CARD_BORDER, cursor="hand2", padx=8, pady=2
        ).pack(side="right", padx=2)

        # 4. Action Buttons Bar
        btn_bar = tk.Frame(main, bg=BG_ROOT)
        btn_bar.pack(fill="x", pady=4)

        # 1. Update Preview Button
        tk.Button(
            btn_bar, text="👁️ PREVIEW", command=self._on_update_preview,
            bg="#162e3b", fg=INK_ACCENT, font=("Segoe UI", 9, "bold"), relief="flat",
            activebackground=CARD_BORDER, cursor="hand2", padx=10, pady=4
        ).pack(side="left", fill="x", expand=True, padx=(0, 2))

        # 2. Simulate Writing In Panel Button (NEW FEATURE)
        self.btn_sim = tk.Button(
            btn_bar, text="🎬 SIMULATE IN PANEL", command=self._start_simulation,
            bg="#1f3d32", fg=STATUS_GREEN, font=("Segoe UI", 9, "bold"), relief="flat",
            activebackground=CARD_BORDER, cursor="hand2", padx=10, pady=4
        )
        self.btn_sim.pack(side="left", fill="x", expand=True, padx=2)

        # 3. Write on Robot Execution Button
        self.btn_write = tk.Button(
            btn_bar, text="▶ WRITE ON ROBOT", command=self._start_robot_writing,
            bg=STATUS_GREEN, fg="#031b12", font=("Segoe UI", 10, "bold"), relief="flat",
            activebackground="#059669", cursor="hand2", padx=12, pady=4
        )
        self.btn_write.pack(side="left", fill="x", expand=True, padx=2)

        # 4. Stop Button
        self.btn_stop = tk.Button(
            btn_bar, text="◼ STOP", command=self._stop_action,
            bg="#2a3542", fg=INK_MAIN, font=("Segoe UI", 9, "bold"), relief="flat",
            state="disabled", cursor="hand2", padx=10, pady=4
        )
        self.btn_stop.pack(side="left", fill="x", expand=True, padx=(2, 0))

        # E-STOP
        tk.Button(
            main, text="🛑 EMERGENCY STOP (E-STOP)", command=self._estop,
            bg=STATUS_RED, fg="white", font=("Segoe UI", 9, "bold"), relief="flat",
            activebackground="#dc2626", cursor="hand2", pady=3
        ).pack(fill="x", pady=(2, 4))

        # 5. Status Strip
        st_frame = tk.Frame(main, bg=CARD_BG, highlightthickness=1, highlightbackground=CARD_BORDER)
        st_frame.pack(fill="x", pady=2)
        s_inner = tk.Frame(st_frame, bg=CARD_BG)
        s_inner.pack(fill="x", padx=10, pady=4)
        tk.Label(s_inner, text="STATE:", bg=CARD_BG, fg=INK_MUTED, font=("Segoe UI", 8, "bold")).pack(side="left")
        self.lbl_state = tk.Label(s_inner, text="IDLE", bg=CARD_BG, fg=INK_ACCENT, font=("Consolas", 9, "bold"))
        self.lbl_state.pack(side="left", padx=8)

        self.lbl_progress = tk.Label(s_inner, text="Progress: 0%", bg=CARD_BG, fg=INK_MAIN, font=("Consolas", 8))
        self.lbl_progress.pack(side="right")

        # 6. Event Log Box
        self.log_box = tk.Listbox(
            main, bg=INPUT_BG, fg=INK_MAIN, font=("Consolas", 8),
            relief="flat", highlightthickness=1, highlightbackground=CARD_BORDER, height=4
        )
        self.log_box.pack(fill="x", pady=(2, 0))
        self._log("Pen Writer initialized. Ready for simulation writing.")

    # ---------------- Geometry & Projection Helpers ----------------
    def _parse_inputs(self):
        txt = self.entry_text.get().strip()
        try:
            ox = float(self.entry_ox.get())
            oy = float(self.entry_oy.get())
            h = float(self.entry_height.get())
            sp = float(self.entry_spacing.get())
            spd = float(self.entry_speed.get())
        except ValueError:
            return None
        if h <= 2 or spd <= 0:
            return None
        return txt, (ox, oy), h, sp, spd

    def _world_to_pad(self, x: float, y: float, W: int, H: int) -> Tuple[float, float]:
        """Maps world coordinates (mm) to virtual writing pad pixel coordinates."""
        if not hasattr(self, "_pad_bounds"):
            self._pad_bounds = (-150.0, 150.0, 200.0, 400.0)
        min_x, max_x, min_y, max_y = self._pad_bounds
        dx = max(40.0, max_x - min_x)
        dy = max(30.0, max_y - min_y)
        sc = min((W - 40) / dx, (H - 30) / dy)
        cx = (min_x + max_x) / 2.0
        cy = (min_y + max_y) / 2.0
        px = W / 2.0 + (x - cx) * sc
        py = H / 2.0 - (y - cy) * sc
        return px, py

    # ---------------- Preview & Path Preparation ----------------
    def _on_update_preview(self):
        parsed = self._parse_inputs()
        if parsed is None:
            return

        txt, origin, h, sp, _ = parsed
        raw_strokes = text_to_strokes(txt, origin, h, sp)
        self.active_strokes = raw_strokes

        # Connect strokes with smooth ligatures if continuous mode is selected
        if self.var_continuous.get() and len(raw_strokes) > 1:
            connected = []
            for stroke in raw_strokes:
                if not stroke:
                    continue
                connected.extend(stroke)
            self.active_strokes = [connected]

        all_pts = [pt for s in self.active_strokes for pt in s]
        if not all_pts:
            return

        min_x = min(pt[0] for pt in all_pts)
        max_x = max(pt[0] for pt in all_pts)
        min_y = min(pt[1] for pt in all_pts)
        max_y = max(pt[1] for pt in all_pts)
        pad_m = 15.0
        self._pad_bounds = (min_x - pad_m, max_x + pad_m, min_y - pad_m, max_y + pad_m)

        # Build dense points list
        dense_list = []
        for s in self.active_strokes:
            dense_list.extend(interpolate_stroke_dense(s, max_step_mm=0.8))
        self._dense_points = dense_list

        self._render_pad_ghost()
        self._render_canvas_preview()

    def _render_pad_ghost(self):
        """Draws the paper background grid and faint text ghost outline on the pad."""
        cp = self.canvas_pad
        cp.delete("all")
        W = max(50, cp.winfo_width())
        H = max(50, cp.winfo_height())

        # Draw subtle virtual paper sheet
        cp.create_rectangle(8, 8, W - 8, H - 8, fill="#080d14", outline="#1c2b3a", width=1)

        # Baseline reference line
        parsed = self._parse_inputs()
        if parsed:
            _, (_, oy), _, _, _ = parsed
            bx1, by1 = self._world_to_pad(-200, oy, W, H)
            bx2, by2 = self._world_to_pad(+200, oy, W, H)
            cp.create_line(bx1, by1, bx2, by2, fill="#15212d", dash=(3, 3))

        # Ghost text outline
        for stroke in self.active_strokes:
            if len(stroke) < 2:
                continue
            pad_pts = []
            for pt in stroke:
                px, py = self._world_to_pad(pt[0], pt[1], W, H)
                pad_pts.extend([px, py])
            cp.create_line(*pad_pts, fill="#1c2d3d", width=2, capstyle="round", tags="ghost")

        self.lbl_pad_info.config(text=f"PAD: {len(self._dense_points)} Trajectory Points Loaded")

    def _render_canvas_preview(self):
        """Draws the text path preview in gold on the main robot twin canvas."""
        c = self.app.canvas
        c.delete("text_preview")
        for stroke in self.active_strokes:
            if len(stroke) < 2:
                continue
            screen_coords = []
            for pt in stroke:
                sx, sy = self.app.w2s(*pt)
                screen_coords.extend([sx, sy])
            c.create_line(*screen_coords, fill=PREVIEW_GOLD, width=2, capstyle="round", tags="text_preview")

    # ---------------- Live Simulation Writing In Panel ----------------
    def _start_simulation(self):
        self._on_update_preview()
        if not self._dense_points:
            messagebox.showinfo("Simulation", "Please enter text to simulate.")
            return

        self._render_pad_ghost()
        self.app.canvas.delete("ink_trail")
        self._sim_index = 0
        self.state = "SIMULATING"
        self.btn_sim.config(state="disabled")
        self.btn_write.config(state="disabled")
        self.btn_stop.config(state="normal")
        self.lbl_state.config(text="SIMULATION IN PROGRESS", fg=STATUS_GREEN)
        self._log(f"Started live simulation writing of {len(self._dense_points)} points on panel pad.")

    def _start_robot_writing(self):
        self._on_update_preview()
        if not self._dense_points:
            messagebox.showinfo("Execution", "Please enter text to write.")
            return

        self._render_pad_ghost()
        self.app.canvas.delete("ink_trail")
        self._sim_index = 0
        self.state = "PLOTTING"
        self.btn_sim.config(state="disabled")
        self.btn_write.config(state="disabled")
        self.btn_stop.config(state="normal")
        self.lbl_state.config(text="ROBOT PLOTTING ACTIVE", fg=STATUS_GREEN)

        # Set robot velocity
        parsed = self._parse_inputs()
        if parsed:
            spd = parsed[4]
            self.app.cfg.max_vel = spd
            if hasattr(self.app, "g_speed"):
                self.app.g_speed.set(str(spd))

        # 1. Lift pen UP before moving across the workspace to start point
        if hasattr(self.app, "z_ctrl") and self.app.z_ctrl:
            self.app.z_ctrl.pen_up()

        # 2. Move robot end effector to start coordinate
        first_pt = self._dense_points[0]
        try:
            self.app.cmd.move_to(first_pt[0], first_pt[1])
            self._log(f"Robot moved to start position ({first_pt[0]}, {first_pt[1]}).")
            # 3. Lower pen DOWN to contact writing surface
            if hasattr(self.app, "z_ctrl") and self.app.z_ctrl:
                self.app.z_ctrl.pen_down()
                self._log("Pneumatic cylinder lowered (PEN DOWN).")
        except Rejection as e:
            self._log(f"Start move blocked: {e}")
            self._stop_action()

    # ---------------- Real-time Execution & Simulation Tick Loop ----------------
    def _tick(self):
        try:
            W = max(50, self.canvas_pad.winfo_width())
            H = max(50, self.canvas_pad.winfo_height())

            if self.state == "SIMULATING":
                # Advance simulated pen on the pad by 2 points per tick for lively animation
                step_batch = 3
                for _ in range(step_batch):
                    if self._sim_index < len(self._dense_points):
                        cur_pt = self._dense_points[self._sim_index]

                        # Draw ink segment on the virtual pad
                        if self._sim_index > 0:
                            prev_pt = self._dense_points[self._sim_index - 1]
                            p1 = self._world_to_pad(prev_pt[0], prev_pt[1], W, H)
                            p2 = self._world_to_pad(cur_pt[0], cur_pt[1], W, H)
                            self.canvas_pad.create_line(*p1, *p2, fill=INK_ACCENT, width=2, capstyle="round", tags="ink")

                            # Also draw ink trail on the main robot twin canvas
                            s1 = self.app.w2s(*prev_pt)
                            s2 = self.app.w2s(*cur_pt)
                            self.app.canvas.create_line(*s1, *s2, fill=INK_ACCENT, width=2, capstyle="round", tags="ink_trail")

                        # Move pen tip cursor on the pad
                        px, py = self._world_to_pad(cur_pt[0], cur_pt[1], W, H)
                        self.canvas_pad.delete("pen_tip")
                        self.canvas_pad.create_oval(px - 4, py - 4, px + 4, py + 4, fill=STATUS_RED, outline="white", width=1, tags="pen_tip")
                        self.canvas_pad.create_line(px - 7, py, px + 7, py, fill=STATUS_AMBER, tags="pen_tip")
                        self.canvas_pad.create_line(px, py - 7, px, py + 7, fill=STATUS_AMBER, tags="pen_tip")

                        # Update Digital Twin in simulation mode so twin arms move with pen!
                        sol = kin.ik(self.app.cfg, cur_pt[0], cur_pt[1], self.app.cmd.assembly)
                        if sol and hasattr(self.app.backend, "send_angles"):
                            self.app.backend.send_angles(*sol)

                        self.lbl_pen_cursor.config(text=f"PEN: DOWN | ({cur_pt[0]:.1f}, {cur_pt[1]:.1f}) mm")
                        self._sim_index += 1
                    else:
                        # Simulation complete
                        self.state = "IDLE"
                        self.lbl_state.config(text="SIMULATION COMPLETED", fg=STATUS_GREEN)
                        self.btn_sim.config(state="normal")
                        self.btn_write.config(state="normal")
                        self.btn_stop.config(state="disabled")
                        self._log("Simulation writing on panel completed!")
                        break

                pct = min(100.0, (self._sim_index / max(1, len(self._dense_points))) * 100.0)
                self.lbl_progress.config(text=f"Sim Progress: {pct:.0f}% ({self._sim_index}/{len(self._dense_points)})")

            elif self.state == "PLOTTING":
                # Real robot execution with live feedback on the pad — 1 point per tick for steady, smooth writing
                if self._sim_index < len(self._dense_points):
                    cur_pt = self._dense_points[self._sim_index]
                    sol = kin.ik(self.app.cfg, cur_pt[0], cur_pt[1], self.app.cmd.assembly)
                    if sol:
                        self.app.backend.send_angles(*sol)

                    if self._sim_index > 0:
                        prev_pt = self._dense_points[self._sim_index - 1]
                        p1 = self._world_to_pad(prev_pt[0], prev_pt[1], W, H)
                        p2 = self._world_to_pad(cur_pt[0], cur_pt[1], W, H)
                        self.canvas_pad.create_line(*p1, *p2, fill=STATUS_GREEN, width=2, capstyle="round", tags="ink")

                        s1 = self.app.w2s(*prev_pt)
                        s2 = self.app.w2s(*cur_pt)
                        self.app.canvas.create_line(*s1, *s2, fill=STATUS_GREEN, width=2, capstyle="round", tags="ink_trail")

                    px, py = self._world_to_pad(cur_pt[0], cur_pt[1], W, H)
                    self.canvas_pad.delete("pen_tip")
                    self.canvas_pad.create_oval(px - 4, py - 4, px + 4, py + 4, fill=STATUS_GREEN, outline="white", tags="pen_tip")
                    self.lbl_pen_cursor.config(text=f"PEN: WRITING | ({cur_pt[0]:.1f}, {cur_pt[1]:.1f}) mm")

                    self._sim_index += 1
                    pct = min(100.0, (self._sim_index / max(1, len(self._dense_points))) * 100.0)
                    self.lbl_progress.config(text=f"Plot Progress: {pct:.0f}%")
                else:
                    self.state = "IDLE"
                    self.lbl_state.config(text="PLOTTING COMPLETED", fg=STATUS_GREEN)
                    self.btn_sim.config(state="normal")
                    self.btn_write.config(state="normal")
                    self.btn_stop.config(state="disabled")
                    # Lift pen up after completing plot
                    if hasattr(self.app, "z_ctrl") and self.app.z_ctrl:
                        self.app.z_ctrl.pen_up()
                    self._log("Robot writing trajectory finished! Pen lifted UP.")

        except Exception as e:
            print(f"Error in PenWriter tick: {e}")
        finally:
            if self.winfo_exists():
                self._scheduled_tick = self.after(30, self._tick)

    def _set_origin_to_current(self):
        """Sets the starting origin (X, Y) to the robot's current end-effector position."""
        t1, t2 = self.app.backend.read_angles()
        ee = kin.fk(self.app.cfg, t1, t2, self.app.cmd.assembly)
        if ee is not None:
            self.entry_ox.delete(0, tk.END)
            self.entry_ox.insert(0, str(round(ee[0], 1)))
            self.entry_oy.delete(0, tk.END)
            self.entry_oy.insert(0, str(round(ee[1], 1)))
            self._on_update_preview()
            self._log(f"Set starting origin to current position: ({ee[0]:.1f}, {ee[1]:.1f}) mm")
        else:
            self._log("Failed to get current position: Kinematics solution unavailable.")

    def _pen_up_manual(self):
        if hasattr(self.app, "z_ctrl") and self.app.z_ctrl:
            self.app.z_ctrl.pen_up()
            self._log("Manual command: Cylinder UP (Pen Lifted).")

    def _pen_down_manual(self):
        if hasattr(self.app, "z_ctrl") and self.app.z_ctrl:
            self.app.z_ctrl.pen_down()
            self._log("Manual command: Cylinder DOWN (Pen Contact).")

    def _on_z_state_change(self, is_down: bool, state_str: str):
        if self.winfo_exists():
            self._update_z_label(is_down, state_str)

    def _update_z_label(self, is_down: bool, state_str: str):
        if hasattr(self, "lbl_z_status") and self.lbl_z_status.winfo_exists():
            if is_down:
                self.lbl_z_status.config(text="DOWN (WRITING)", fg=PREVIEW_GOLD)
            else:
                self.lbl_z_status.config(text="UP (LIFTED)", fg=INK_ACCENT)

    def _stop_action(self):
        self.state = "STOPPED"
        self.lbl_state.config(text="STOPPED", fg=STATUS_RED)
        self.btn_sim.config(state="normal")
        self.btn_write.config(state="normal")
        self.btn_stop.config(state="disabled")
        # Ensure pen is lifted UP on stop
        if hasattr(self.app, "z_ctrl") and self.app.z_ctrl:
            self.app.z_ctrl.pen_up()
        self._log("Action stopped. Pen lifted UP.")

    _stop_writing = _stop_action  # Backward-compatible alias for app.py

    def _estop(self):
        self._stop_action()
        self.app._estop()

    def _log(self, msg: str):
        ts = time.strftime("[%H:%M:%S] ")
        self.log_box.insert(0, ts + msg)
        if self.log_box.size() > 100:
            self.log_box.delete(100, tk.END)

    def _on_close(self):
        if self._scheduled_tick is not None:
            self.after_cancel(self._scheduled_tick)
        if hasattr(self.app, "z_ctrl") and self.app.z_ctrl:
            self.app.z_ctrl.remove_listener(self._on_z_state_change)
        self.app.canvas.delete("text_preview")
        self.app.canvas.delete("ink_trail")
        self.destroy()
