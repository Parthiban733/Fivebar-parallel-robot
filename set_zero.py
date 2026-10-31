"""
Simple Zero Calibration Script for 5-Bar Parallel Robot.
Run this script while both proximal motor arms are physically aligned straight UP (90°).

Usage:
    python set_zero.py
"""
import sys, time, math

if sys.platform == "win32":
    try:
        sys.stdout.reconfigure(encoding="utf-8")
    except Exception:
        pass

from fivebar.config import default_config
from fivebar.backends import CanBackend

def main():
    print("=" * 55)
    print(" 5-Bar Robot — Zero Calibration")
    print("=" * 55)
    print(" Make sure both proximal motor arms are physically")
    print(" pointing straight UP (90° reference pose) on your table.")
    print("-" * 55)
    
    cfg = default_config()
    print(f" Connecting to CAN bus on {cfg.can_channel} ({cfg.can_interface})...")
    
    backend = None
    try:
        backend = CanBackend(cfg, is_monitor=True)
        backend.connect()
        time.sleep(0.5)
        
        # Tare software zero to Home pose (90°, 90°)
        ok_tare = backend.tare_software_zero(math.pi/2, math.pi/2)
        
        # Send RS01 CAN Hardware zero command (Type 6)
        ok_zero = backend.set_zero(math.pi/2, math.pi/2)
        
        if ok_tare or ok_zero:
            print("\n ✅ ZERO CALIBRATION SUCCESSFUL!")
            print("    Current physical pose is now calibrated as Home (θ1 = 90.0°, θ2 = 90.0°).")
            print("    You can now run python app.py to control the robot.")
        else:
            print("\n ❌ ZERO CALIBRATION FAILED: Neither motor responded over CAN.")
            print("    ---------------------------------------------------------")
            print("    Troubleshooting Checklist:")
            print("    1. Is the 24V / 48V main DC power supply turned ON for the RS01 motors?")
            print("       (CANable only provides USB logic; motors need main DC power to communicate!)")
            print("    2. Are CAN_H and CAN_L wired correctly to both motors (not reversed)?")
            print("    3. Is CAN Ground connected to the motor power supply Ground?")
            print("    4. Is the 120-ohm termination switch enabled on your CANable 2?")
            print(f"    5. Are the motor CAN IDs set to {cfg.can_id_left} (left) and {cfg.can_id_right} (right)?")
            print("       (Run python scan_motors.py to check which IDs are responding.)")
    except Exception as e:
        print(f"\n ❌ Error during zeroing: {e}")
        print("    Check CAN adapter connection, COM port in config.py, and motor power.")
    finally:
        if backend is not None:
            backend.close()

if __name__ == "__main__":
    main()
