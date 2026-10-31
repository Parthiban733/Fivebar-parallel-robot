"""
RobStride RS01 CAN Motor Rotation & Motion Test Utility
======================================================
Interactive and command-line tool to test, rotate, and jog RobStride RS01 motors
individually or simultaneously over the CAN bus (CANable / slcan / COM port).

Supports:
  • Relative angle rotation (e.g. jog +45°, -90°, +360°)
  • Absolute angle positioning (e.g. move to 0°, 90°, 180°)
  • Continuous velocity rotation / spin (speed control at target rad/s or RPM)
  • Back-and-forth sweep / oscillation test (±angle for N cycles)
  • Live telemetry & encoder monitor (position, speed, current, temperature)
  • Emergency stop & graceful shutdown on Ctrl+C

Usage:
  Interactive Menu:
      python rotate_motor.py

  Command-Line Shortcuts:
      python rotate_motor.py --motor left --angle 45
      python rotate_motor.py --motor right --angle -30 --speed 1.0
      python rotate_motor.py --motor both --angle 90
      python rotate_motor.py --motor 1 --spin --speed 1.5 --duration 3
      python rotate_motor.py --motor 2 --sweep 30 --cycles 3
      python rotate_motor.py --monitor
"""

import sys
import os
import time
import math
import argparse
import signal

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

try:
    from robstride_dynamics import RobstrideBus, Motor, ParameterType
except ImportError as e:
    print(f"❌ Error importing Robstride Dynamics SDK: {e}")
    print(f"   Make sure '{sdk_path}' exists and dependencies are installed.")
    sys.exit(1)

from fivebar.config import default_config
from fivebar.backends import load_saved_offsets


# Global bus reference for emergency shutdown handler
_active_bus = None
_active_motors = []


def emergency_shutdown(sig=None, frame=None):
    """Safely stop and disable all motors on exit or Ctrl+C."""
    global _active_bus, _active_motors
    print("\n\n🛑 [SAFETY] Emergency stop triggered / Shutting down motors...")
    if _active_bus is not None and _active_bus.is_connected:
        for m in _active_motors:
            try:
                # Command 0 velocity first if in velocity mode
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
    print("✅ All motors safely stopped and disabled. Goodbye.\n")
    sys.exit(0)


signal.signal(signal.SIGINT, emergency_shutdown)
signal.signal(signal.SIGTERM, emergency_shutdown)


# ---------------------------------------------------------------------------
# Helper Telemetry Functions
# ---------------------------------------------------------------------------

def read_telemetry(bus: RobstrideBus, motor_name: str):
    """Read position (rad), velocity (rad/s), current (A), and temperature (°C)."""
    pos = None
    vel = None
    iq = None
    temp = None
    try:
        pos = bus.read(motor_name, ParameterType.MECHANICAL_POSITION, timeout=0.08)
    except Exception:
        pass
    try:
        vel = bus.read(motor_name, ParameterType.MECHANICAL_VELOCITY, timeout=0.05)
    except Exception:
        pass
    try:
        iq = bus.read(motor_name, ParameterType.IQ_FILTERED, timeout=0.05)
    except Exception:
        pass
    try:
        temp = bus.read(motor_name, ParameterType.TEMPERATURE, timeout=0.05)
    except Exception:
        pass
    return pos, vel, iq, temp


def wait_for_pp_arrival(bus: RobstrideBus, motor_names: list, target_positions: dict,
                        timeout: float = 10.0, tolerance_rad: float = 0.035):
    """Poll position until motor(s) reach their target or timeout expires."""
    start_time = time.time()
    last_print = 0.0

    while time.time() - start_time < timeout:
        all_arrived = True
        status_strs = []

        for m in motor_names:
            target = target_positions[m]
            try:
                pos = bus.read(m, ParameterType.MECHANICAL_POSITION, timeout=0.05)
            except Exception:
                pos = None

            if pos is None:
                all_arrived = False
                status_strs.append(f"{m}: [Read Fail]")
                continue

            err = abs(pos - target)
            err_deg = math.degrees(err)
            status_strs.append(f"{m}: {math.degrees(pos):+6.1f}° (tgt {math.degrees(target):+6.1f}°, err {err_deg:4.1f}°)")

            if err > tolerance_rad:
                all_arrived = False

        now = time.time()
        if now - last_print > 0.1:
            sys.stdout.write(f"\r  ⏳ Moving: " + " | ".join(status_strs) + "    ")
            sys.stdout.flush()
            last_print = now

        if all_arrived:
            time.sleep(0.05)
            sys.stdout.write(f"\r  ✅ Target reached: " + " | ".join(status_strs) + "\n")
            sys.stdout.flush()
            return True

        time.sleep(0.03)

    sys.stdout.write("\n  ⚠️ Motion timeout reached (or target held within bounds).\n")
    return False


# ---------------------------------------------------------------------------
# Core Motor Motion Commands
# ---------------------------------------------------------------------------

def rotate_relative_degrees(bus: RobstrideBus, motor_names: list, delta_degrees: float,
                            velocity_rad_s: float = 0.8, accel_rad_s2: float = 4.0):
    """
    Rotate motor(s) by delta_degrees relative to their current positions using Profile Position (PP) mode.
    """
    delta_rad = math.radians(delta_degrees)
    print(f"\n🔄 Rotating {', '.join(motor_names)} by {delta_degrees:+.1f}° ({delta_rad:+.3f} rad) at {velocity_rad_s:.2f} rad/s...")

    # Step 1: Switch to PP mode (must be disabled first)
    for m in motor_names:
        bus.disable(m)
        bus.set_run_mode(m, 1)  # 1 = PP mode
        bus.enable(m)

    time.sleep(0.05)

    # Step 2: Read current positions and calculate target
    targets = {}
    for m in motor_names:
        cur_pos = bus.read(m, ParameterType.MECHANICAL_POSITION, timeout=0.2)
        if cur_pos is None:
            print(f"❌ Failed to read initial position from motor '{m}'. Aborting move.")
            return False
        targets[m] = cur_pos + delta_rad
        print(f"   • Motor '{m}' (ID {bus.motors[m].id}): Current = {math.degrees(cur_pos):.1f}°, Target = {math.degrees(targets[m]):.1f}°")

    # Step 3: Issue PP move command
    for m in motor_names:
        bus.move_to_position_pp(
            motor=m,
            position=targets[m],
            velocity_max=velocity_rad_s,
            acceleration=accel_rad_s2,
        )

    # Step 4: Wait for motion to complete
    expected_duration = abs(delta_rad) / max(0.05, velocity_rad_s) + 1.5
    wait_for_pp_arrival(bus, motor_names, targets, timeout=expected_duration + 3.0)
    return True


def rotate_absolute_degrees(bus: RobstrideBus, motor_names: list, target_degrees: float,
                            velocity_rad_s: float = 0.8, accel_rad_s2: float = 4.0):
    """
    Rotate motor(s) to absolute target_degrees using Profile Position (PP) mode.
    """
    target_rad = math.radians(target_degrees)
    print(f"\n🎯 Moving {', '.join(motor_names)} to absolute {target_degrees:.1f}° ({target_rad:+.3f} rad) at {velocity_rad_s:.2f} rad/s...")

    for m in motor_names:
        bus.disable(m)
        bus.set_run_mode(m, 1)  # 1 = PP mode
        bus.enable(m)

    time.sleep(0.05)

    targets = {m: target_rad for m in motor_names}
    for m in motor_names:
        cur_pos = bus.read(m, ParameterType.MECHANICAL_POSITION, timeout=0.2)
        cur_str = f"{math.degrees(cur_pos):.1f}°" if cur_pos is not None else "Unknown"
        print(f"   • Motor '{m}' (ID {bus.motors[m].id}): Current = {cur_str}, Target = {target_degrees:.1f}°")
        bus.move_to_position_pp(
            motor=m,
            position=target_rad,
            velocity_max=velocity_rad_s,
            acceleration=accel_rad_s2,
        )

    wait_for_pp_arrival(bus, motor_names, targets, timeout=12.0)
    return True


def rotate_continuous_velocity(bus: RobstrideBus, motor_names: list, velocity_rad_s: float,
                               duration_seconds: float = 0.0, current_limit_a: float = 5.0,
                               accel_rad_s2: float = 6.0):
    """
    Spin motor(s) at continuous target velocity (rad/s) using Velocity mode (run_mode = 2).
    If duration_seconds <= 0, runs until user presses Enter.
    """
    rpm = velocity_rad_s * 60.0 / (2.0 * math.pi)
    deg_s = math.degrees(velocity_rad_s)
    print(f"\n⚡ Spinning {', '.join(motor_names)} at {velocity_rad_s:+.2f} rad/s ({rpm:+.1f} RPM, {deg_s:+.1f}°/s)...")
    if duration_seconds > 0:
        print(f"   Duration: {duration_seconds:.1f} seconds. (Press Ctrl+C to stop early)")
    else:
        print(f"   Running continuously. Press [ENTER] or Ctrl+C to stop.")

    for m in motor_names:
        bus.disable(m)
        bus.set_run_mode(m, 2)  # 2 = Velocity mode
        bus.enable(m)
        bus.set_target_velocity(
            motor=m,
            velocity=velocity_rad_s,
            acceleration=accel_rad_s2,
            current_limit=current_limit_a,
        )

    start_time = time.perf_counter()
    try:
        if duration_seconds > 0:
            while time.perf_counter() - start_time < duration_seconds:
                line_parts = []
                for m in motor_names:
                    _, vel, iq, _ = read_telemetry(bus, m)
                    v_str = f"{vel:+.2f}" if vel is not None else "--"
                    i_str = f"{iq:+.2f}" if iq is not None else "--"
                    line_parts.append(f"{m}: v={v_str} rad/s, Iq={i_str} A")
                sys.stdout.write(f"\r  ⏱️ [{time.perf_counter() - start_time:4.1f}s / {duration_seconds:4.1f}s] " + " | ".join(line_parts) + "    ")
                sys.stdout.flush()
                time.sleep(0.15)
            print()
        else:
            # Non-blocking wait for Enter while displaying telemetry
            import threading
            stop_event = threading.Event()

            def wait_enter():
                try:
                    input()
                except Exception:
                    pass
                stop_event.set()

            t = threading.Thread(target=wait_enter, daemon=True)
            t.start()

            while not stop_event.is_set():
                elapsed = time.perf_counter() - start_time
                line_parts = []
                for m in motor_names:
                    _, vel, iq, _ = read_telemetry(bus, m)
                    v_str = f"{vel:+.2f}" if vel is not None else "--"
                    i_str = f"{iq:+.2f}" if iq is not None else "--"
                    line_parts.append(f"{m}: v={v_str} rad/s, Iq={i_str} A")
                sys.stdout.write(f"\r  ⏱️ [{elapsed:5.1f}s] " + " | ".join(line_parts) + " | Press ENTER to stop...    ")
                sys.stdout.flush()
                time.sleep(0.15)
            print()
    finally:
        # Smooth deceleration to stop
        print("  🛑 Decelerating motor(s) to 0...")
        for m in motor_names:
            try:
                bus.set_target_velocity(m, velocity=0.0, acceleration=accel_rad_s2)
            except Exception:
                pass
        time.sleep(0.4)
        for m in motor_names:
            try:
                bus.disable(m)
            except Exception:
                pass
        print("  ✅ Motor(s) stopped safely.")


def run_sweep_test(bus: RobstrideBus, motor_names: list, amplitude_degrees: float = 30.0,
                   cycles: int = 3, speed_rad_s: float = 0.8):
    """
    Oscillate motor(s) back and forth (+amp, then -amp, then back to center) for N cycles.
    """
    print(f"\n🌊 Running Sweep Test on {', '.join(motor_names)}:")
    print(f"   Amplitude = ±{amplitude_degrees:.1f}°, Cycles = {cycles}, Speed = {speed_rad_s:.2f} rad/s")

    # Read center starting positions
    centers = {}
    for m in motor_names:
        pos = bus.read(m, ParameterType.MECHANICAL_POSITION, timeout=0.25)
        if pos is None:
            print(f"❌ Cannot read initial position for '{m}'. Sweep aborted.")
            return
        centers[m] = pos

    amp_rad = math.radians(amplitude_degrees)

    for cycle in range(1, cycles + 1):
        print(f"\n--- Cycle {cycle} / {cycles} ---")
        # Step A: Forward to +amp
        print(f"  ➡️ Forward to +{amplitude_degrees:.1f}°")
        targets_fwd = {m: centers[m] + amp_rad for m in motor_names}
        for m in motor_names:
            bus.move_to_position_pp(m, targets_fwd[m], velocity_max=speed_rad_s)
        wait_for_pp_arrival(bus, motor_names, targets_fwd, timeout=6.0)
        time.sleep(0.3)

        # Step B: Reverse to -amp
        print(f"  ⬅️ Reverse to -{amplitude_degrees:.1f}°")
        targets_rev = {m: centers[m] - amp_rad for m in motor_names}
        for m in motor_names:
            bus.move_to_position_pp(m, targets_rev[m], velocity_max=speed_rad_s)
        wait_for_pp_arrival(bus, motor_names, targets_rev, timeout=8.0)
        time.sleep(0.3)

    # Return to original center
    print("\n  🔄 Returning to start position...")
    for m in motor_names:
        bus.move_to_position_pp(m, centers[m], velocity_max=speed_rad_s)
    wait_for_pp_arrival(bus, motor_names, centers, timeout=6.0)
    print("✅ Sweep test completed successfully!")


def monitor_telemetry_loop(bus: RobstrideBus, motor_names: list):
    """Continuously read and display encoder telemetry without moving motors."""
    print("\n📊 Motor Telemetry Monitor (Unpowered / Free-wheeling readouts)")
    print("   Turn the motor shafts by hand to observe angle readings.")
    print("   Press [Ctrl+C] to exit monitor.\n")

    # Disable motors so they are free to rotate by hand
    for m in motor_names:
        try:
            bus.disable(m)
        except Exception:
            pass

    header = " | ".join([f"Motor '{m}' (ID {bus.motors[m].id}): Pos (deg / rad) | Vel | Iq | Temp" for m in motor_names])
    print(header)
    print("-" * len(header))

    try:
        while True:
            parts = []
            for m in motor_names:
                pos, vel, iq, temp = read_telemetry(bus, m)
                p_str = f"{math.degrees(pos):+6.1f}° ({pos:+.2f}r)" if pos is not None else "  --  "
                v_str = f"{vel:+5.2f}r/s" if vel is not None else "--"
                i_str = f"{iq:+4.2f}A" if iq is not None else "--"
                t_str = f"{temp:3.0f}°C" if temp is not None else "--"
                parts.append(f"{p_str} | {v_str} | {i_str} | {t_str}")
            sys.stdout.write("\r" + " | ".join(parts) + "   ")
            sys.stdout.flush()
            time.sleep(0.08)
    except KeyboardInterrupt:
        print("\n\nExiting monitor mode.")


# ---------------------------------------------------------------------------
# Connection & Setup
# ---------------------------------------------------------------------------

def initialize_bus(port: str, bitrate: int, interface: str, motors_config: dict) -> RobstrideBus:
    """Connect to CANable and initialize Robstride bus."""
    global _active_bus, _active_motors
    print(f"🔌 Connecting to CAN on {port} ({interface}) at {bitrate // 1000} kbps...")

    bus = RobstrideBus(
        channel=port,
        motors=motors_config,
        bitrate=bitrate,
        interface=interface
    )
    try:
        bus.connect()
    except Exception as e:
        print(f"\n❌ FAILED TO OPEN CAN PORT {port}: {e}")
        print("   Troubleshooting Checklist:")
        print(f"   1. Is CANable plugged into USB? (Check Windows Device Manager for correct COM port)")
        print(f"   2. Is another program currently using {port}? (e.g. close app.py, scan_motors.py)")
        print(f"   3. Use --port COMxx to specify a different COM port.")
        sys.exit(1)

    _active_bus = bus
    _active_motors = list(motors_config.keys())
    print("✅ CAN Bus connected successfully.")
    return bus


def check_motor_ping(bus: RobstrideBus, motor_names: list) -> dict:
    """Ping motors to verify they are powered and communicating on the bus."""
    print("🔍 Checking motor communication on CAN bus...")
    status = {}
    for m in motor_names:
        dev_id = bus.motors[m].id
        try:
            resp = bus.ping_by_id(dev_id, timeout=0.1)
            if resp is not None:
                status[m] = True
                print(f"  • Motor '{m}' (ID {dev_id}): ✅ Online (UUID: {resp[1].hex() if hasattr(resp[1], 'hex') else resp[1]})")
            else:
                status[m] = False
                print(f"  • Motor '{m}' (ID {dev_id}): ❌ No response!")
        except Exception:
            status[m] = False
            print(f"  • Motor '{m}' (ID {dev_id}): ❌ Communication error!")
    return status


# ---------------------------------------------------------------------------
# Interactive Menu Mode
# ---------------------------------------------------------------------------

def interactive_menu(bus: RobstrideBus, cfg):
    """Full-featured interactive menu for rotating motors."""
    while True:
        print("\n" + "=" * 60)
        print("           ROBSTRIDE RS01 MOTOR ROTATION UTILITY")
        print("=" * 60)
        print(f" Port: {bus.channel} | Bitrate: {bus.bitrate // 1000}k | Left: ID {cfg.can_id_left} | Right: ID {cfg.can_id_right}")
        print("-" * 60)
        print(" Choose Target Motor:")
        print("   [1] Left Motor  (ID %d)" % cfg.can_id_left)
        print("   [2] Right Motor (ID %d)" % cfg.can_id_right)
        print("   [3] BOTH Motors (Synchronized)")
        print("   [4] Custom Motor ID")
        print("   [B] Safe Backward Transition (Hub Bypass Outer Sweep)")
        print("   [M] Live Telemetry & Encoder Monitor (Free-wheel read)")
        print("   [0] Exit")
        print("-" * 60)

        choice = input("Select an option [1-4, B, M, 0]: ").strip().lower()
        if choice in ("0", "exit", "q"):
            break

        if choice == "b":
            try:
                import go_backward
                go_backward.run_interactive(cfg, sim_only=False)
            except Exception as be:
                print(f"Error launching backward transition: {be}")
            continue

        if choice == "m":
            monitor_telemetry_loop(bus, ["left", "right"])
            continue

        selected_motors = []
        if choice == "1":
            selected_motors = ["left"]
        elif choice == "2":
            selected_motors = ["right"]
        elif choice == "3":
            selected_motors = ["left", "right"]
        elif choice == "4":
            try:
                cid = int(input("Enter custom motor CAN ID (1-32): ").strip())
                mname = f"motor_{cid}"
                if mname not in bus.motors:
                    bus.motors[mname] = Motor(id=cid, model=cfg.motor_model)
                selected_motors = [mname]
            except Exception as e:
                print(f"❌ Invalid ID: {e}")
                continue
        else:
            print("❌ Invalid selection.")
            continue

        # Submenu for motion type
        print("\n" + "-" * 45)
        print(f" Target: {', '.join(selected_motors)}")
        print("-" * 45)
        print(" Motion Modes:")
        print("   [1] Rotate by Relative Angle (deg)  e.g. +45°, -90°, +360°")
        print("   [2] Move to Absolute Angle (deg)    e.g. 0°, 90°, 180°")
        print("   [3] Continuous Velocity Spin        (Target RPM / rad/s)")
        print("   [4] Back-and-Forth Sweep Test       (±angle oscillation)")
        print("   [5] Read Current Position Only")
        print("   [B] Back to Main Menu")
        print("-" * 45)

        m_choice = input("Choose motion mode [1-5, B]: ").strip().lower()
        if m_choice in ("b", "back"):
            continue

        if m_choice == "1":
            angle_str = input("Enter rotation angle in degrees (+/-): ").strip()
            try:
                angle_deg = float(angle_str)
            except ValueError:
                print("❌ Invalid angle value.")
                continue

            speed_str = input("Enter max velocity in rad/s [default: 0.8 rad/s ~ 45°/s]: ").strip()
            speed = float(speed_str) if speed_str else 0.8

            rotate_relative_degrees(bus, selected_motors, angle_deg, velocity_rad_s=speed)

        elif m_choice == "2":
            angle_str = input("Enter target absolute angle in degrees: ").strip()
            try:
                angle_deg = float(angle_str)
            except ValueError:
                print("❌ Invalid angle value.")
                continue

            speed_str = input("Enter max velocity in rad/s [default: 0.8 rad/s]: ").strip()
            speed = float(speed_str) if speed_str else 0.8

            rotate_absolute_degrees(bus, selected_motors, angle_deg, velocity_rad_s=speed)

        elif m_choice == "3":
            spd_str = input("Enter spin speed in rad/s (e.g. 1.5, -2.0, or +3.14): ").strip()
            try:
                speed = float(spd_str)
            except ValueError:
                print("❌ Invalid speed value.")
                continue

            dur_str = input("Enter duration in seconds (or 0 to spin until ENTER): ").strip()
            duration = float(dur_str) if dur_str else 0.0

            rotate_continuous_velocity(bus, selected_motors, velocity_rad_s=speed, duration_seconds=duration)

        elif m_choice == "4":
            amp_str = input("Enter sweep amplitude in degrees [default: 30°]: ").strip()
            amp = float(amp_str) if amp_str else 30.0

            cyc_str = input("Enter number of cycles [default: 3]: ").strip()
            cycles = int(cyc_str) if cyc_str else 3

            spd_str = input("Enter sweep speed in rad/s [default: 0.8 rad/s]: ").strip()
            speed = float(spd_str) if spd_str else 0.8

            run_sweep_test(bus, selected_motors, amplitude_degrees=amp, cycles=cycles, speed_rad_s=speed)

        elif m_choice == "5":
            offsets = load_saved_offsets()
            dl = getattr(cfg, "dir_left", 1.0)
            dr = getattr(cfg, "dir_right", 1.0)
            for m in selected_motors:
                pos, vel, iq, temp = read_telemetry(bus, m)
                if pos is not None:
                    print(f"\n Motor '{m}' (ID {bus.motors[m].id}):")
                    print(f"   • Raw Actuator Angle:  {math.degrees(pos):+8.2f}° ({pos:+.4f} rad)")
                    if m == "left":
                        arm_rad = (pos * dl) - offsets[0]
                        print(f"   • Robot Arm Angle:     {math.degrees(arm_rad):+8.2f}° ({arm_rad:+.4f} rad)")
                    elif m == "right":
                        arm_rad = (pos * dr) - offsets[1]
                        print(f"   • Robot Arm Angle:     {math.degrees(arm_rad):+8.2f}° ({arm_rad:+.4f} rad)")
                    if vel is not None:
                        print(f"   • Velocity:            {vel:+.3f} rad/s")
                    if iq is not None:
                        print(f"   • Iq Current:          {iq:+.3f} A")
                    if temp is not None:
                        print(f"   • Temperature:         {temp:.1f} °C")
                else:
                    print(f"\n Motor '{m}' (ID {bus.motors[m].id}): ❌ No response.")
            input("\nPress [ENTER] to continue...")

        else:
            print("❌ Invalid option.")


# ---------------------------------------------------------------------------
# Command Line Entry Point
# ---------------------------------------------------------------------------

def main():
    parser = argparse.ArgumentParser(
        description="RobStride RS01 CAN Motor Rotation & Diagnostic Utility",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog="""Examples:
  Interactive Menu:
    python rotate_motor.py

  Rotate Left Motor by +45 degrees:
    python rotate_motor.py --motor left --angle 45

  Rotate Right Motor by -90 degrees at 1.2 rad/s:
    python rotate_motor.py --motor right --angle -90 --speed 1.2

  Rotate Both Motors simultaneously:
    python rotate_motor.py --motor both --angle 60

  Spin Motor 1 at 2.0 rad/s for 4 seconds:
    python rotate_motor.py --motor 1 --spin --speed 2.0 --duration 4

  Run a ±30° sweep test for 3 cycles:
    python rotate_motor.py --motor left --sweep 30 --cycles 3

  Monitor live encoder readings:
    python rotate_motor.py --monitor
        """
    )
    parser.add_argument("--motor", "-m", type=str, default=None,
                        help="Target motor: 'left', 'right', 'both', or specific CAN ID integer (e.g. 1, 2)")
    parser.add_argument("--angle", "-a", type=float, default=None,
                        help="Angle to rotate in degrees (positive or negative)")
    parser.add_argument("--absolute", action="store_true",
                        help="Treat --angle as an absolute position rather than a relative delta")
    parser.add_argument("--speed", "-v", "--velocity", type=float, default=0.8,
                        help="Rotation velocity in rad/s (default: 0.8 rad/s ~ 45°/s)")
    parser.add_argument("--accel", type=float, default=4.0,
                        help="Acceleration in rad/s^2 (default: 4.0)")
    parser.add_argument("--spin", action="store_true",
                        help="Spin continuously in velocity mode")
    parser.add_argument("--duration", "-t", type=float, default=0.0,
                        help="Duration in seconds for --spin mode (0 = until Enter/Ctrl+C)")
    parser.add_argument("--sweep", type=float, default=None,
                        help="Run sweep test with specified amplitude in degrees (e.g. --sweep 30)")
    parser.add_argument("--cycles", type=int, default=3,
                        help="Number of sweep cycles (default: 3)")
    parser.add_argument("--monitor", action="store_true",
                        help="Monitor encoder angles and telemetry without commanding motion")
    parser.add_argument("--port", type=str, default=None,
                        help="CAN COM port / interface channel (default from config.py, e.g. COM18)")
    parser.add_argument("--bitrate", type=int, default=None,
                        help="CAN bitrate in bps (default: 1000000)")
    parser.add_argument("--model", type=str, default=None,
                        help="RobStride motor model (default: rs-01)")

    args = parser.parse_args()

    cfg = default_config()
    port = args.port or cfg.can_channel
    bitrate = args.bitrate or cfg.can_bitrate
    interface = cfg.can_interface
    model = args.model or cfg.motor_model

    # Configure motor dictionary with Left and Right motors from config
    motors_dict = {
        "left": Motor(id=cfg.can_id_left, model=model),
        "right": Motor(id=cfg.can_id_right, model=model),
    }

    # Handle custom numeric motor ID
    if args.motor and args.motor not in ("left", "right", "both"):
        try:
            cid = int(args.motor)
            motors_dict[f"motor_{cid}"] = Motor(id=cid, model=model)
        except ValueError:
            pass

    bus = initialize_bus(port, bitrate, interface, motors_dict)

    try:
        # Check motor connectivity
        check_motor_ping(bus, ["left", "right"])

        # Determine target motor list
        selected_motors = []
        if args.motor == "left":
            selected_motors = ["left"]
        elif args.motor == "right":
            selected_motors = ["right"]
        elif args.motor == "both":
            selected_motors = ["left", "right"]
        elif args.motor is not None:
            try:
                cid = int(args.motor)
                selected_motors = [f"motor_{cid}"]
            except ValueError:
                selected_motors = [args.motor]

        # 1. Telemetry Monitor Mode
        if args.monitor:
            m_list = selected_motors if selected_motors else ["left", "right"]
            monitor_telemetry_loop(bus, m_list)
            return

        # 2. Continuous Velocity Spin Mode
        if args.spin:
            if not selected_motors:
                selected_motors = ["left"]
            rotate_continuous_velocity(
                bus, selected_motors,
                velocity_rad_s=args.speed,
                duration_seconds=args.duration,
                accel_rad_s2=args.accel
            )
            return

        # 3. Sweep Mode
        if args.sweep is not None:
            if not selected_motors:
                selected_motors = ["left"]
            run_sweep_test(
                bus, selected_motors,
                amplitude_degrees=args.sweep,
                cycles=args.cycles,
                speed_rad_s=args.speed
            )
            return

        # 4. Angle Rotation (Relative or Absolute)
        if args.angle is not None:
            if not selected_motors:
                selected_motors = ["left"]

            if args.absolute:
                rotate_absolute_degrees(
                    bus, selected_motors,
                    target_degrees=args.angle,
                    velocity_rad_s=args.speed,
                    accel_rad_s2=args.accel
                )
            else:
                rotate_relative_degrees(
                    bus, selected_motors,
                    delta_degrees=args.angle,
                    velocity_rad_s=args.speed,
                    accel_rad_s2=args.accel
                )
            return

        # If no action arguments were provided, launch interactive menu!
        interactive_menu(bus, cfg)

    except KeyboardInterrupt:
        pass
    finally:
        emergency_shutdown()


if __name__ == "__main__":
    main()
