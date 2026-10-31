"""
Interactive Single-Motor Motion Utility with Active Holding Torque
===================================================================
Commands ONE motor to rotate in position mode while the OTHER motor is
actively HELD in place with TORQUE (locks position and resists movement).

Usage:
    python rotate_single_motor.py
"""

import sys
import os
import time
import math

# Add Robstride SDK path
sdk_path = os.path.abspath(os.path.join(os.path.dirname(__file__), "Python_Sample-main"))
if sdk_path not in sys.path:
    sys.path.insert(0, sdk_path)

from robstride_dynamics import RobstrideBus, Motor, ParameterType
from fivebar.config import default_config

def setup_motor_pp(bus, motor_name: str):
    """Configures a motor for Profile Position (PP) mode with active holding torque."""
    bus.disable(motor_name)
    bus.set_run_mode(motor_name, 1)  # 1 = PP mode (active position & torque hold)
    bus.enable(motor_name)

def main():
    cfg = default_config()
    motors = {
        "left": Motor(id=cfg.can_id_left, model=cfg.motor_model),
        "right": Motor(id=cfg.can_id_right, model=cfg.motor_model),
    }

    print("=" * 68)
    print(" ROBSTRIDE 5-BAR — SINGLE MOTOR DRIVE WITH ACTIVE HOLDING TORQUE")
    print("=" * 68)
    print(f" Port: {cfg.can_channel} | Left ID: {cfg.can_id_left} | Right ID: {cfg.can_id_right}")
    print(" Selected motor rotates; the other motor actively HOLDS with torque.")
    print("-" * 68)

    print(f"🔌 Connecting to CAN bus on {cfg.can_channel}...")
    bus = RobstrideBus(
        channel=cfg.can_channel,
        motors=motors,
        bitrate=cfg.can_bitrate,
        interface=cfg.can_interface,
    )
    bus.connect()

    speed_rad_s = 0.25   # Slow & safe: ~14 deg/s
    accel_rad_s2 = 1.0  # Smooth acceleration

    # Pre-enable both motors into PP mode
    for m in ("left", "right"):
        setup_motor_pp(bus, m)

    try:
        while True:
            # Read current positions
            pos_left = bus.read("left", ParameterType.MECHANICAL_POSITION, timeout=0.25)
            pos_right = bus.read("right", ParameterType.MECHANICAL_POSITION, timeout=0.25)

            p_l_str = f"{math.degrees(pos_left):+7.1f}°" if pos_left is not None else " [Read Fail] "
            p_r_str = f"{math.degrees(pos_right):+7.1f}°" if pos_right is not None else " [Read Fail] "

            print("\n" + "=" * 68)
            print(f" 📍 CURRENT POSITIONS: Left = {p_l_str} | Right = {p_r_str}")
            print("=" * 68)
            print(" Which motor do you want to move?")
            print("   [1] LEFT Motor moves   (RIGHT Motor actively HOLDS with torque)")
            print("   [2] RIGHT Motor moves  (LEFT Motor actively HOLDS with torque)")
            print("   [3] BOTH Motors move   (Synchronized in opposite directions)")
            print("   [Q] Quit & Disable all motors")
            print("-" * 68)

            choice = input("Select an option [1, 2, 3, Q]: ").strip().lower()
            if choice in ("q", "quit", "exit", "0"):
                break

            if choice not in ("1", "2", "3"):
                print("❌ Invalid choice. Please enter 1, 2, 3, or Q.")
                continue

            # Prompt for rotation angle
            angle_input = input("Enter angle in degrees (+ or -) [default: 45°]: ").strip()
            try:
                angle_deg = float(angle_input) if angle_input else 45.0
            except ValueError:
                print("❌ Invalid angle value.")
                continue

            delta_rad = math.radians(angle_deg)

            # Read fresh positions before commanding
            pos_l = bus.read("left", ParameterType.MECHANICAL_POSITION, timeout=0.2) or pos_left
            pos_r = bus.read("right", ParameterType.MECHANICAL_POSITION, timeout=0.2) or pos_right

            if choice == "1":
                # LEFT moves, RIGHT HOLDS position with active torque
                target_l = pos_l + delta_rad
                target_r = pos_r  # Firmly lock at current angle with holding torque!

                print(f"\n🔒 RIGHT Motor: Actively HOLDING at {math.degrees(target_r):+.1f}° with torque")
                print(f"🚀 LEFT Motor:  Rotating by {angle_deg:+.1f}° ({math.degrees(pos_l):.1f}° -> {math.degrees(target_l):.1f}°)...")

                # Command Right to hold position with torque, Left to move
                bus.move_to_position_pp("right", position=target_r, velocity_max=speed_rad_s, acceleration=accel_rad_s2)
                bus.move_to_position_pp("left", position=target_l, velocity_max=speed_rad_s, acceleration=accel_rad_s2)

                t0 = time.time()
                duration = (abs(delta_rad) / speed_rad_s) + 1.5
                while time.time() - t0 < duration:
                    cur_l = bus.read("left", ParameterType.MECHANICAL_POSITION, timeout=0.08)
                    cur_r = bus.read("right", ParameterType.MECHANICAL_POSITION, timeout=0.08)
                    cl_str = f"{math.degrees(cur_l):+6.1f}°" if cur_l is not None else "--"
                    cr_str = f"{math.degrees(cur_r):+6.1f}°" if cur_r is not None else "--"
                    sys.stdout.write(f"\r  Status: Left {cl_str} (Rotating) | Right {cr_str} (HOLDING with Torque)  ")
                    sys.stdout.flush()
                    time.sleep(0.1)
                print("\n✅ Move completed. Right motor held firmly.")

            elif choice == "2":
                # RIGHT moves, LEFT HOLDS position with active torque
                target_l = pos_l  # Firmly lock at current angle with holding torque!
                target_r = pos_r + delta_rad

                print(f"\n🔒 LEFT Motor:  Actively HOLDING at {math.degrees(target_l):+.1f}° with torque")
                print(f"🚀 RIGHT Motor: Rotating by {angle_deg:+.1f}° ({math.degrees(pos_r):.1f}° -> {math.degrees(target_r):.1f}°)...")

                # Command Left to hold position with torque, Right to move
                bus.move_to_position_pp("left", position=target_l, velocity_max=speed_rad_s, acceleration=accel_rad_s2)
                bus.move_to_position_pp("right", position=target_r, velocity_max=speed_rad_s, acceleration=accel_rad_s2)

                t0 = time.time()
                duration = (abs(delta_rad) / speed_rad_s) + 1.5
                while time.time() - t0 < duration:
                    cur_l = bus.read("left", ParameterType.MECHANICAL_POSITION, timeout=0.08)
                    cur_r = bus.read("right", ParameterType.MECHANICAL_POSITION, timeout=0.08)
                    cl_str = f"{math.degrees(cur_l):+6.1f}°" if cur_l is not None else "--"
                    cr_str = f"{math.degrees(cur_r):+6.1f}°" if cur_r is not None else "--"
                    sys.stdout.write(f"\r  Status: Left {cl_str} (HOLDING with Torque) | Right {cr_str} (Rotating)  ")
                    sys.stdout.flush()
                    time.sleep(0.1)
                print("\n✅ Move completed. Left motor held firmly.")

            elif choice == "3":
                # BOTH motors move in opposite directions (Left +, Right -)
                target_l = pos_l + delta_rad
                target_r = pos_r - delta_rad
                print(f"\n🚀 Moving BOTH Motors by {angle_deg:.1f}° (Left: {math.degrees(target_l):+.1f}°, Right: {math.degrees(target_r):+.1f}°)...")

                bus.move_to_position_pp("left", position=target_l, velocity_max=speed_rad_s, acceleration=accel_rad_s2)
                bus.move_to_position_pp("right", position=target_r, velocity_max=speed_rad_s, acceleration=accel_rad_s2)

                t0 = time.time()
                duration = (abs(delta_rad) / speed_rad_s) + 1.5
                while time.time() - t0 < duration:
                    cur_l = bus.read("left", ParameterType.MECHANICAL_POSITION, timeout=0.08)
                    cur_r = bus.read("right", ParameterType.MECHANICAL_POSITION, timeout=0.08)
                    cl_str = f"{math.degrees(cur_l):+6.1f}°" if cur_l is not None else "--"
                    cr_str = f"{math.degrees(cur_r):+6.1f}°" if cur_r is not None else "--"
                    sys.stdout.write(f"\r  Status: Left {cl_str} (Moving) | Right {cr_str} (Moving)  ")
                    sys.stdout.flush()
                    time.sleep(0.1)
                print("\n✅ Both motors move completed.")

    finally:
        print("\n🛑 Disabling motors and disconnecting CAN bus...")
        for m in ("left", "right"):
            try:
                bus.disable(m)
            except Exception:
                pass
        try:
            bus.disconnect(disable_torque=False)
        except Exception:
            pass
        print("✅ Done. Motors safely powered down.")


if __name__ == "__main__":
    main()
