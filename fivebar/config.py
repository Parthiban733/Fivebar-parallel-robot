"""
Robot configuration — all tunable parameters in one place.
Edit these to match your physical robot, or load from a JSON file.
"""
from dataclasses import dataclass, field, asdict
from typing import List, Optional
import json, math


@dataclass
class Obstacle:
    """A static workcell obstacle, modelled as a vertical cylinder (top-down circle)."""
    x: float
    y: float
    radius: float
    z_lo: float = -50.0
    z_hi: float = 10.0
    name: str = "obstacle"


@dataclass
class RobotConfig:
    # ---- link lengths (mm, pivot-to-pivot) --------------------------------
    L1a: float = 210.0     # left  proximal (upper) link
    L1b: float = 235.0     # right proximal (upper) link
    L2a: float = 375.0     # left  distal  (lower) link
    L2b: float = 395.0     # right distal  (lower) link
    d:   float = 325.0     # base motor separation (shaft-to-shaft, along X)

    # ---- out-of-plane geometry (mm) --------------------------------------
    dh:  float = 45.0      # vertical offset between the two proximal-link planes
                           # (left plane z=0, right plane z=dh). This is why the
                           # arm can cross itself; collision uses the real z.

    # ---- physical radii for collision (mm) -------------------------------
    link_radius: float = 9.5     # half-thickness of every link (capsule radius)
    hub_radius:  float = 15   # RS01 body is 78.5 mm square -> ~39 mm radius
    hub_height:  float = 40.0    # motor body height below its link plane
    ee_radius:   float = 12.0    # end-effector joint hardware radius

    # ---- safety / limits --------------------------------------------------
    margin: float = 3.0                      # collision safety margin (mm)
    theta_min: Optional[float] = None        # extra hard-stop limits (rad), or None
    theta_max: Optional[float] = None        # for full 0..360 leave as None

    # ---- motion limits (for the planner / animation) ---------------------
    max_vel: float = 0.35       # rad/s per motor (calm, smooth, controlled speed)
    max_acc: float = 1.5        # rad/s^2 per motor
    path_check_steps: int = 40  # collision samples along a joint-space move

    # ---- static obstacles -------------------------------------------------
    obstacles: List[Obstacle] = field(default_factory=list)

    # ---- CAN & RobStride Motor Parameters ---------------------------------
    motor_model:   str = "rs-01"   # RobStride motor model: rs-01, rs-02, rs-03, etc.
    run_mode:      int = 1         # 0 = MIT Mode (Smooth velocity-clamped streaming), 1 = PP Mode, 5 = CSP Mode
    kp:            float = 35.0    # Proportional gain for MIT position control (positive tracking torque)
    kd:            float = 1.0     # Derivative gain for MIT position control (damping)
    can_interface: str = "slcan"   # python-can interface: slcan/pcan/kvaser/socketcan...
    can_channel:   str = "COM18"    # Windows: COM port for CANable/slcan; Linux: can0
    can_bitrate:   int = 1000000
    can_id_left:   int = 2
    can_id_right:  int = 1
    dir_left:      float = -1.0     # +1.0 or -1.0 to invert left motor rotation direction
    dir_right:     float = -1.0     # +1.0 or -1.0 to invert right motor rotation direction

    # ---- Pneumatic Cylinder (Z-Axis) & Teensy 4.1 Parameters -------------
    teensy_port:   str   = "AUTO"   # COM port for Teensy 4.1 (or "AUTO", "COM20", etc.)
    teensy_baud:   int   = 115200   # USB serial baudrate
    z_down_delay:  float = 0.25     # Delay (s) after lowering cylinder to contact surface
    z_up_delay:    float = 0.20     # Delay (s) after raising cylinder

    # ---- convenience ------------------------------------------------------
    def bases(self):
        """Motor pivot XY positions (both on the base axis, y=0)."""
        return (-self.d / 2.0, 0.0), (self.d / 2.0, 0.0)

    def save(self, path):
        data = asdict(self)
        with open(path, "w") as f:
            json.dump(data, f, indent=2)

    @classmethod
    def load(cls, path):
        with open(path) as f:
            data = json.load(f)
        obs = [Obstacle(**o) for o in data.pop("obstacles", [])]
        cfg = cls(**data)
        cfg.obstacles = obs
        return cfg


def default_config() -> RobotConfig:
    """The locked geometry from the build."""
    cfg = RobotConfig()
    cfg.obstacles = []
    return cfg
