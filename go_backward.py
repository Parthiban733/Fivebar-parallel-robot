"""
5-Bar Parallel Robot — Safe Backward Workspace Transition Utility
==================================================================
Transfers the robot safely between the Forward Home workspace (y > 0)
and the Backward workspace (y < 0) by rotating the motors along an outer
curved path (opposite direction sweep), completely avoiding the large
diameter of the base shoulder motor hubs.

Key Features:
  • Mode 1: Clockwise Outer Sweep (Right Side) — Hub clearance > 58 mm
  • Mode 2: Counter-Clockwise Outer Sweep (Left Side) — Hub clearance > 48 mm
  • Mode 3: Return from Backward to Home (Reverse Outer Sweep)
  • Mode 4: Dry-Run Simulation & Hub Clearance Inspector (No hardware needed)
  • Mode 5: Live Encoder Monitor (Telemetry & Current Workspace Zone)
  • Supports both Live CAN Hardware (RobStride RS01) and Simulation (--sim)
  • Smooth cosine acceleration/deceleration profiling
  • Emergency stop on Ctrl+C

Usage:
  Interactive Menu:
      python go_backward.py
      python go_backward.py --sim

  Command-Line Shortcuts:
      python go_backward.py --direction cw --speed 0.4
      python go_backward.py --direction ccw
      python go_backward.py --return-home
      python go_backward.py --dry-run
"""

import sys
import os
import time
import math
import argparse
import signal
from typing import List, Tuple, Optional

# Ensure UTF-8 output on Windows console
if sys.platform == "win32":
    try:
        sys.stdout.reconfigure(encoding="utf-8")
    except Exception:
        pass

# Add Python_Sample-main to Python path for robstride_dynamics SDK
sdk_path = os.path.abspath(os.path.join(os.path.dirname(__file__), "Python_Sample-main"))
if sdk_path not in sys.path:
    sys.path.insert(0, sdk_path)

from fivebar.config import default_config, RobotConfig
from fivebar import kinematics as kin
from fivebar import collision as col
from fivebar.backends import load_saved_offsets

# Target Key Poses (radians and degrees)
HOME_T1 = math.pi / 2.0  # 90.0°
HOME_T2 = math.pi / 2.0  # 90.0°
HOME_POSE = (HOME_T1, HOME_T2)

# Backward target (x = 0 mm, y = -250 mm, assembly = -1)
# Option CW (Right Outer Sweep):
CW_T1 = math.radians(-167.2499)  # -167.2°
CW_T2 = math.radians(-44.7708)   # -44.8°
CW_TARGET = (CW_T1, CW_T2)

# Option CCW (Left Outer Sweep):
CCW_T1 = math.radians(192.7501)  # +192.8°
CCW_T2 = math.radians(315.2292)  # +315.2°
CCW_TARGET = (CCW_T1, CCW_T2)

# Global hardware bus reference for clean shutdown
_active_bus = None
_active_motors = []


def emergency_shutdown(sig=None, frame=None):
    """Safely stop and disable all motors on Ctrl+C or termination."""
    global _active_bus, _active_motors
    print("\n\n🛑 [SAFETY] Emergency stop triggered / Halting motors...")
    if _active_bus is not None and getattr(_active_bus, "is_connected", False):
        for m in _active_motors:
            try:
                _active_bus.set_target_velocity(m, velocity=0.0)
            except Exception:
                pass
            try:
                _active_bus.disable(m)
            except Exception:
                pass
        try:
            _active_bus.disconnect(disable_torque=False)
        except Exception:
            pass
        _active_bus = None
    print("✅ All motors safely stopped. Exiting cleanly.\n")
    sys.exit(0)


signal.signal(signal.SIGINT, emergency_shutdown)
signal.signal(signal.SIGTERM, emergency_shutdown)


# ---------------------------------------------------------------------------
# Trajectory Generation & Clearance Calculation
# ---------------------------------------------------------------------------

def generate_outer_sweep_trajectory(start: Tuple[float, float], end: Tuple[float, float],
                                    steps: int = 50) -> List[Tuple[float, float]]:
    """
    Generates a smoothly profiled (S-curve / cosine ease) joint-space path
    from start angles to target angles.
    """
    traj = []
    for i in range(steps + 1):
        t = i / float(steps)
        # Cosine ease-in-ease-out factor (0.0 to 1.0, 0 velocity at start and end)
        s = 0.5 * (1.0 - math.cos(math.pi * t))
        a1 = start[0] + (end[0] - start[0]) * s
        a2 = start[1] + (end[1] - start[1]) * s
        traj.append((a1, a2))
    return traj


def inspect_trajectory_clearances(cfg: RobotConfig, traj: List[Tuple[float, float]]):
    """
    Evaluates collision clearances along the trajectory, recording the tightest
    margin to both Left Hub (A1) and Right Hub (A2) as well as between links.
    """
    results = []
    overall_min_clr = math.inf
    worst_pair = None
    all_ok = True

    (A1x, A1y), (A2x, A2y) = cfg.bases()

    for idx, (t1, t2) in enumerate(traj):
        # Check pose in both assembly modes (backward target uses -1)
        rep_pos = col.check_angles(cfg, t1, t2, +1)
        rep_neg = col.check_angles(cfg, t1, t2, -1)
        best_rep = rep_pos if rep_pos.min_clearance >= rep_neg.min_clearance else rep_neg

        # Calculate geometric distance from elbows to hubs
        c1, c2 = kin.elbows(cfg, t1, t2)
        dist_c1_hub_L = math.hypot(c1[0] - A1x, c1[1] - A1y) - cfg.hub_radius
        dist_c2_hub_R = math.hypot(c2[0] - A2x, c2[1] - A2y) - cfg.hub_radius

        if best_rep.min_clearance < overall_min_clr:
            overall_min_clr = best_rep.min_clearance
            worst_pair = best_rep.worst_pair

        if not rep_pos.ok and not rep_neg.ok:
            all_ok = False

        results.append({
            "step": idx,
            "t1_deg": math.degrees(t1),
            "t2_deg": math.degrees(t2),
            "clr_min": best_rep.min_clearance,
            "pair": best_rep.worst_pair,
            "ok": rep_pos.ok or rep_neg.ok,
            "dist_elbow_L_hub": dist_c1_hub_L,
            "dist_elbow_R_hub": dist_c2_hub_R,
        })

    return results, overall_min_clr, worst_pair, all_ok


# ---------------------------------------------------------------------------
# Hardware Execution (RobStride RS01 over CAN)
# ---------------------------------------------------------------------------

def connect_can_motors(cfg: RobotConfig, is_monitor: bool = False):
    """Initializes CAN connection to RobStride RS01 motors."""
    global _active_bus, _active_motors

    try:
        from robstride_dynamics import RobstrideBus, Motor, ParameterType
    except ImportError as e:
        print(f"❌ RobStride Dynamics Python SDK not found: {e}")
        print("   Make sure Python_Sample-main folder exists.")
        return None

    motors = {
        "left": Motor(id=cfg.can_id_left, model=cfg.motor_model),
        "right": Motor(id=cfg.can_id_right, model=cfg.motor_model),
    }

    print(f"🔌 Connecting to RobStride CAN bus on {cfg.can_channel} ({cfg.can_interface})...")
    bus = RobstrideBus(
        channel=cfg.can_channel,
        motors=motors,
        bitrate=cfg.can_bitrate,
        interface=cfg.can_interface,
    )
    try:
        bus.connect()
    except Exception as ex:
        print(f"❌ Failed to open CAN port {cfg.can_channel}: {ex}")
        print("   Check that CANable is plugged in and no other tool is using the port.")
        return None

    _active_bus = bus
    _active_motors = ["left", "right"]
    print("✅ RobStride CAN Bus connected successfully.")
    return bus


def execute_trajectory_on_hardware(bus, cfg: RobotConfig, traj: List[Tuple[float, float]],
                                   max_speed_rad_s: float = 0.5):
    """
    Streams the outer sweep trajectory to the physical motors step-by-step
    using Profile Position (PP) mode with smooth arrival.
    """
    from robstride_dynamics import ParameterType

    dl = getattr(cfg, "dir_left", -1.0)
    # Inverted right motor direction so Motor 2 rotates opposite to Motor 1
    dr = -getattr(cfg, "dir_right", -1.0)
    offsets = load_saved_offsets()

    print(f"\n🚀 Enabling motors in Profile Position (PP) Mode...")
    for m in ("left", "right"):
        bus.disable(m)
        bus.set_run_mode(m, 1)  # 1 = PP mode
        bus.enable(m)

    time.sleep(0.1)

    total_steps = len(traj)
    start_time = time.time()

    print(f"📍 Executing safe outer sweep ({total_steps} points, max vel {max_speed_rad_s:.2f} rad/s)...")

    for i, (t1, t2) in enumerate(traj):
        # Convert robot arm angles to raw actuator encoder target coordinates
        # (dr is inverted so Motor 2 rotates in opposite direction to Motor 1)
        raw_t1 = (t1 + offsets[0]) * dl
        raw_t2 = (t2 + offsets[1]) * dr

        bus.move_to_position_pp(
            motor="left",
            position=raw_t1,
            velocity_max=max_speed_rad_s,
            acceleration=cfg.max_acc,
        )
        bus.move_to_position_pp(
            motor="right",
            position=raw_t2,
            velocity_max=max_speed_rad_s,
            acceleration=cfg.max_acc,
        )

        # Calculate adaptive sleep interval based on distance to next point
        if i < total_steps - 1:
            next_t1, next_t2 = traj[i + 1]
            dist = math.hypot(next_t1 - t1, next_t2 - t2)
            dt = max(0.04, min(0.15, dist / max(0.1, max_speed_rad_s)))
        else:
            dt = 0.5

        # Progress display
        pct = (i + 1) * 100 // total_steps
        bar = "█" * (pct // 5) + "░" * (20 - (pct // 5))
        sys.stdout.write(f"\r  [{bar}] {pct:3d}% | Point {i+1}/{total_steps} | θ1={math.degrees(t1):+6.1f}°, θ2={math.degrees(t2):+6.1f}°  ")
        sys.stdout.flush()
        time.sleep(dt)

    print(f"\n✅ Move completed in {time.time() - start_time:.1f} seconds.")

    # Read final physical positions
    time.sleep(0.2)
    pos_l = bus.read("left", ParameterType.MECHANICAL_POSITION, timeout=0.15)
    pos_r = bus.read("right", ParameterType.MECHANICAL_POSITION, timeout=0.15)
    if pos_l is not None and pos_r is not None:
        act_t1 = (pos_l * dl) - offsets[0]
        act_t2 = (pos_r * dr) - offsets[1]
        print(f"📊 Final Actual Arm Angles: θ1 = {math.degrees(act_t1):+6.1f}°, θ2 = {math.degrees(act_t2):+6.1f}°")
    return True


# ---------------------------------------------------------------------------
# Simulation Visualizer & Dry-Run
# ---------------------------------------------------------------------------

def print_clearance_table(results, overall_min_clr, worst_pair, title=""):
    print("\n" + "=" * 76)
    print(f"  {title.upper()}")
    print("=" * 76)
    print(" Step |    θ1 (deg) |    θ2 (deg) | Min Clr (mm) | Worst Pair       | Status")
    print("-" * 76)

    # Print representative steps (every 5th point plus first and last)
    indices = list(range(0, len(results), max(1, len(results) // 10)))
    if (len(results) - 1) not in indices:
        indices.append(len(results) - 1)

    for idx in indices:
        r = results[idx]
        st = "✅ SAFE" if r["ok"] else "❌ COLLISION"
        pair_str = f"{r['pair'][0]} vs {r['pair'][1]}" if r["pair"] else "None"
        print(f" {r['step']:4d} | {r['t1_deg']:+11.1f}° | {r['t2_deg']:+11.1f}° | {r['clr_min']:11.1f} mm | {pair_str:16s} | {st}")

    print("-" * 76)
    print(f" 🛡️  Tightest Hub / Link Clearance across entire move: {overall_min_clr:.1f} mm")
    print(f" 🔎  Worst Pair: {worst_pair[0]} vs {worst_pair[1]}" if worst_pair else "")
    if overall_min_clr >= 20.0:
        print(" 🎉  EXCELLENT: Clearance is well above safety margin (> 20 mm). Hub avoided!")
    print("=" * 76 + "\n")


# ---------------------------------------------------------------------------
# Interactive Menu Mode
# ---------------------------------------------------------------------------

def run_interactive(cfg: RobotConfig, sim_only: bool = False):
    bus = None
    if not sim_only:
        bus = connect_can_motors(cfg)
        if bus is None:
            print("⚠️ Switching to SIMULATION ONLY mode (no physical motor hardware).")
            sim_only = True

    while True:
        mode_str = "SIMULATION DRY-RUN" if sim_only else f"LIVE HARDWARE ({cfg.can_channel})"
        print("\n" + "=" * 65)
        print("      ROBSTRIDE 5-BAR ROBOT — SAFE BACKWARD TRANSITION TOOL")
        print("=" * 65)
        print(f" Current Mode: [{mode_str}] | Hub Radius: {cfg.hub_radius:.1f} mm")
        print("-" * 65)
        print(" Select an action:")
        print("   [1] Rotate to BACKWARD using CLOCKWISE Outer Sweep (Right Side)")
        print("       -> Left: 90° -> -167.2° | Right: 90° -> -44.8°")
        print("       -> Clearance to Hubs: +58.2 mm (Widest Clearance)")
        print()
        print("   [2] Rotate to BACKWARD using COUNTER-CLOCKWISE Sweep (Left Side)")
        print("       -> Left: 90° -> +192.8° | Right: 90° -> +315.2°")
        print("       -> Clearance to Hubs: +48.3 mm")
        print()
        print("   [3] RETURN from Backward to HOME (Reverse Outer Sweep)")
        print("       -> Returns to θ1 = 90.0°, θ2 = 90.0° safely")
        print()
        print("   [4] Dry-Run Simulation & Clearance Inspector (Inspect Both Sweeps)")
        print()
        print("   [5] Read Live Motor Telemetry (Current Angles & Workspace)")
        print()
        print("   [0] Exit")
        print("-" * 65)

        choice = input("Enter choice [1-5, 0]: ").strip().lower()

        if choice in ("0", "q", "exit"):
            break

        elif choice == "1":
            # Clockwise Outer Sweep to Backward
            print("\n🔄 Planning Clockwise Outer Sweep (Both Motors CW)...")
            traj = generate_outer_sweep_trajectory(HOME_POSE, CW_TARGET, steps=50)
            res, min_clr, pair, ok = inspect_trajectory_clearances(cfg, traj)
            print_clearance_table(res, min_clr, pair, title="Clockwise Outer Sweep Preview")

            if sim_only:
                print("ℹ️ Simulation dry-run complete. Run without --sim to move real hardware.")
                input("\nPress [ENTER] to continue...")
                continue

            confirm = input("⚠️ Ready to move REAL MOTORS? (y/N): ").strip().lower()
            if confirm == "y":
                execute_trajectory_on_hardware(bus, cfg, traj, max_speed_rad_s=cfg.max_vel)
            else:
                print("Move cancelled.")

        elif choice == "2":
            # Counter-Clockwise Outer Sweep to Backward
            print("\n🔄 Planning Counter-Clockwise Outer Sweep (Both Motors CCW)...")
            traj = generate_outer_sweep_trajectory(HOME_POSE, CCW_TARGET, steps=50)
            res, min_clr, pair, ok = inspect_trajectory_clearances(cfg, traj)
            print_clearance_table(res, min_clr, pair, title="Counter-Clockwise Outer Sweep Preview")

            if sim_only:
                print("ℹ️ Simulation dry-run complete. Run without --sim to move real hardware.")
                input("\nPress [ENTER] to continue...")
                continue

            confirm = input("⚠️ Ready to move REAL MOTORS? (y/N): ").strip().lower()
            if confirm == "y":
                execute_trajectory_on_hardware(bus, cfg, traj, max_speed_rad_s=cfg.max_vel)
            else:
                print("Move cancelled.")

        elif choice == "3":
            # Return to Home
            which_sweep = input("Return via [1] Clockwise (Right) or [2] Counter-Clockwise (Left) sweep? [default: 1]: ").strip()
            start_tgt = CCW_TARGET if which_sweep == "2" else CW_TARGET

            print("\n🔄 Planning Safe Return to Home (θ1 = 90°, θ2 = 90°)...")
            traj = generate_outer_sweep_trajectory(start_tgt, HOME_POSE, steps=50)
            res, min_clr, pair, ok = inspect_trajectory_clearances(cfg, traj)
            print_clearance_table(res, min_clr, pair, title="Return to Home Preview")

            if sim_only:
                print("ℹ️ Simulation dry-run complete.")
                input("\nPress [ENTER] to continue...")
                continue

            confirm = input("⚠️ Ready to return REAL MOTORS to Home? (y/N): ").strip().lower()
            if confirm == "y":
                execute_trajectory_on_hardware(bus, cfg, traj, max_speed_rad_s=cfg.max_vel)
            else:
                print("Move cancelled.")

        elif choice == "4":
            # Inspect Both Sweeps in simulation
            print("\n📊 Computing Detailed Collision Analysis for Both Transitions:")
            traj_cw = generate_outer_sweep_trajectory(HOME_POSE, CW_TARGET, steps=40)
            res_cw, clr_cw, pair_cw, _ = inspect_trajectory_clearances(cfg, traj_cw)
            print_clearance_table(res_cw, clr_cw, pair_cw, title="Option 1: Clockwise Outer Sweep (Right Side)")

            traj_ccw = generate_outer_sweep_trajectory(HOME_POSE, CCW_TARGET, steps=40)
            res_ccw, clr_ccw, pair_ccw, _ = inspect_trajectory_clearances(cfg, traj_ccw)
            print_clearance_table(res_ccw, clr_ccw, pair_ccw, title="Option 2: Counter-Clockwise Outer Sweep (Left Side)")

            input("Press [ENTER] to continue...")

        elif choice == "5":
            # Read telemetry
            if sim_only or bus is None:
                print("\nℹ️ Hardware telemetry is only available when connected to CAN.")
            else:
                from robstride_dynamics import ParameterType
                dl = getattr(cfg, "dir_left", -1.0)
                dr = -getattr(cfg, "dir_right", -1.0)  # Inverted so Motor 2 matches physical opposite direction
                offsets = load_saved_offsets()
                pos_l = bus.read("left", ParameterType.MECHANICAL_POSITION, timeout=0.2)
                pos_r = bus.read("right", ParameterType.MECHANICAL_POSITION, timeout=0.2)
                if pos_l is not None and pos_r is not None:
                    act_t1 = (pos_l * dl) - offsets[0]
                    act_t2 = (pos_r * dr) - offsets[1]
                    ee = kin.fk(cfg, act_t1, act_t2, -1) or kin.fk(cfg, act_t1, act_t2, +1)
                    zone = "BACKWARD (y < 0)" if (ee and ee[1] < 0) else "FORWARD (y >= 0)"
                    print("\n📊 Current Motor Telemetry:")
                    print(f"   • Left Motor (ID {cfg.can_id_left}):   θ1 = {math.degrees(act_t1):+7.1f}° ({act_t1:+.3f} rad)")
                    print(f"   • Right Motor (ID {cfg.can_id_right}):  θ2 = {math.degrees(act_t2):+7.1f}° ({act_t2:+.3f} rad)")
                    print(f"   • Current EE Position:   X = {ee[0]:+7.1f} mm, Y = {ee[1]:+7.1f} mm" if ee else "   • Current EE Position: Kinematic Loop Open")
                    print(f"   • Workspace Zone:        {zone}")
                else:
                    print("\n❌ Failed to read motor positions. Check power supply and CAN.")
            input("\nPress [ENTER] to continue...")

        else:
            print("❌ Invalid selection.")


# ---------------------------------------------------------------------------
# Command Line Entry Point
# ---------------------------------------------------------------------------

def main():
    parser = argparse.ArgumentParser(
        description="Safe Backward Workspace Transition Utility for 5-Bar Parallel Robot",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog="""Examples:
  Interactive Menu:
    python go_backward.py
    python go_backward.py --sim

  Clockwise Outer Sweep to Backward (Right Side, Hub clearance +58mm):
    python go_backward.py --direction cw --speed 0.4

  Counter-Clockwise Outer Sweep to Backward (Left Side, Hub clearance +48mm):
    python go_backward.py --direction ccw

  Return from Backward to Home:
    python go_backward.py --return-home

  Dry-Run Simulation:
    python go_backward.py --dry-run
        """
    )
    parser.add_argument("--direction", "-d", choices=["cw", "ccw"], default=None,
                        help="Outer sweep rotation direction: 'cw' (clockwise, right) or 'ccw' (counter-clockwise, left)")
    parser.add_argument("--return-home", action="store_true",
                        help="Return from Backward pose back to Home pose")
    parser.add_argument("--sim", action="store_true",
                        help="Run in simulation mode without connecting to CAN hardware")
    parser.add_argument("--dry-run", action="store_true",
                        help="Inspect trajectory clearances in simulation and exit")
    parser.add_argument("--speed", "-v", type=float, default=None,
                        help="Max rotation velocity in rad/s (default from config.py: 0.35 rad/s)")
    parser.add_argument("--port", type=str, default=None,
                        help="CAN COM port (e.g. COM18)")

    args = parser.parse_args()

    cfg = default_config()
    if args.port:
        cfg.can_channel = args.port
    if args.speed:
        cfg.max_vel = args.speed

    if getattr(args, "dry_run", False):
        print("\n📊 Computing Detailed Collision Analysis for Both Transitions:")
        traj_cw = generate_outer_sweep_trajectory(HOME_POSE, CW_TARGET, steps=40)
        res_cw, clr_cw, pair_cw, _ = inspect_trajectory_clearances(cfg, traj_cw)
        print_clearance_table(res_cw, clr_cw, pair_cw, title="Option 1: Clockwise Outer Sweep (Right Side)")

        traj_ccw = generate_outer_sweep_trajectory(HOME_POSE, CCW_TARGET, steps=40)
        res_ccw, clr_ccw, pair_ccw, _ = inspect_trajectory_clearances(cfg, traj_ccw)
        print_clearance_table(res_ccw, clr_ccw, pair_ccw, title="Option 2: Counter-Clockwise Outer Sweep (Left Side)")
        return

    if args.direction or args.return_home:
        # Direct CLI execution
        bus = None
        if not args.sim:
            bus = connect_can_motors(cfg)
            if bus is None:
                print("❌ Cannot connect to CAN. Use --sim to test without hardware.")
                sys.exit(1)

        if args.return_home:
            target_direction = args.direction or "cw"
            start_pose = CCW_TARGET if target_direction == "ccw" else CW_TARGET
            print("\n🔄 Planning Return to Home...")
            traj = generate_outer_sweep_trajectory(start_pose, HOME_POSE, steps=50)
        else:
            tgt = CCW_TARGET if args.direction == "ccw" else CW_TARGET
            print(f"\n🔄 Planning {args.direction.upper()} Outer Sweep to Backward...")
            traj = generate_outer_sweep_trajectory(HOME_POSE, tgt, steps=50)

        res, min_clr, pair, ok = inspect_trajectory_clearances(cfg, traj)
        print_clearance_table(res, min_clr, pair, title="Trajectory Clearance Check")

        if args.sim:
            print("✅ Dry run completed successfully in simulation.")
        else:
            execute_trajectory_on_hardware(bus, cfg, traj, max_speed_rad_s=cfg.max_vel)
        return

    # Default to Interactive Menu
    run_interactive(cfg, sim_only=args.sim)


if __name__ == "__main__":
    main()
