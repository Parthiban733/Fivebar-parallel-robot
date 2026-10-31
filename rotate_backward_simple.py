"""
Simple script to rotate the two RobStride RS01 motors backwards slowly
from whatever current position the robot is physically in.
Verified direction: Left (+) and Right (-)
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

def main():
    cfg = default_config()
    motors = {
        "left": Motor(id=cfg.can_id_left, model=cfg.motor_model),
        "right": Motor(id=cfg.can_id_right, model=cfg.motor_model),
    }

    # Increased angle: default 90.0° (can be customized via input or command line)
    default_angle = 90.0
    if len(sys.argv) > 1:
        try:
            angle_deg = float(sys.argv[1])
        except ValueError:
            angle_deg = default_angle
    else:
        try:
            val = input(f"Enter backward angle in degrees [default: {default_angle:.0f}° - press Enter]: ").strip()
            angle_deg = float(val) if val else default_angle
        except (EOFError, KeyboardInterrupt):
            angle_deg = default_angle

    speed_rad_s = 0.25   # slow velocity: ~14 deg/s (safe and smooth)
    accel_rad_s2 = 1.0  # gentle acceleration

    print("=" * 65)
    print(" 5-BAR ROBOT — SLOW BACKWARD ROTATION (MODE 3)")
    print("=" * 65)
    print(f"Port: {cfg.can_channel} | Angle: {angle_deg:.1f}° | Speed: {speed_rad_s:.2f} rad/s")
    print(f"Direction: Left (+) and Right (-) [VERIFIED BACKWARD]")
    print("-" * 65)

    print(f"🔌 Connecting to CAN bus on {cfg.can_channel}...")
    bus = RobstrideBus(
        channel=cfg.can_channel,
        motors=motors,
        bitrate=cfg.can_bitrate,
        interface=cfg.can_interface,
    )
    bus.connect()

    try:
        # Step 1: Switch both motors to Profile Position (PP) mode
        print("Enabling motors in Profile Position (PP) mode...")
        for m in ("left", "right"):
            bus.disable(m)
            bus.set_run_mode(m, 1)  # 1 = PP mode
            bus.enable(m)
        time.sleep(0.1)

        # Step 2: Read current physical positions from whatever angle they are at
        pos_left = bus.read("left", ParameterType.MECHANICAL_POSITION, timeout=0.3)
        pos_right = bus.read("right", ParameterType.MECHANICAL_POSITION, timeout=0.3)

        if pos_left is None or pos_right is None:
            print("❌ Failed to read current motor positions. Check power supply and CAN.")
            return

        print(f"Current Position -> Left: {math.degrees(pos_left):+7.1f}°, Right: {math.degrees(pos_right):+7.1f}°")

        # Step 3: Calculate target in Mode 3 (Left +, Right -)
        delta_rad = math.radians(angle_deg)
        target_left = pos_left + delta_rad     # Left (+)
        target_right = pos_right - delta_rad   # Right (-)

        print(f"\n🚀 Rotating backwards by {angle_deg:.1f}° at {speed_rad_s:.2f} rad/s...")
        print(f"Target Position  -> Left: {math.degrees(target_left):+7.1f}°, Right: {math.degrees(target_right):+7.1f}°")

        # Step 4: Command motion
        bus.move_to_position_pp("left", position=target_left, velocity_max=speed_rad_s, acceleration=accel_rad_s2)
        bus.move_to_position_pp("right", position=target_right, velocity_max=speed_rad_s, acceleration=accel_rad_s2)

        # Step 5: Wait until arrival
        duration = (abs(delta_rad) / speed_rad_s) + 1.5
        t0 = time.time()
        while time.time() - t0 < duration:
            cur_l = bus.read("left", ParameterType.MECHANICAL_POSITION, timeout=0.08)
            cur_r = bus.read("right", ParameterType.MECHANICAL_POSITION, timeout=0.08)
            l_str = f"{math.degrees(cur_l):+6.1f}°" if cur_l is not None else "--"
            r_str = f"{math.degrees(cur_r):+6.1f}°" if cur_r is not None else "--"
            sys.stdout.write(f"\r  Moving: Left {l_str} | Right {r_str}  ")
            sys.stdout.flush()
            time.sleep(0.1)

        print("\n✅ Move completed successfully.")

    finally:
        print("Disabling motors and closing bus...")
        for m in ("left", "right"):
            try:
                bus.disable(m)
            except Exception:
                pass
        try:
            bus.disconnect(disable_torque=False)
        except Exception:
            pass


if __name__ == "__main__":
    main()
