"""
CAN Motor Scanner & Bus Diagnostic Tool for RobStride RS01
Tests COM port connection, scans for responding motor IDs, and checks baud rate.

Usage:
    python scan_motors.py
"""
import sys, os, time

# Ensure UTF-8 output on Windows console
if sys.platform == "win32":
    try:
        sys.stdout.reconfigure(encoding="utf-8")
    except Exception:
        pass

# Add Python_Sample-main to path
sdk_path = os.path.abspath(os.path.join(os.path.dirname(__file__), "Python_Sample-main"))
if sdk_path not in sys.path:
    sys.path.insert(0, sdk_path)

from fivebar.config import default_config

def main():
    cfg = default_config()
    print("=" * 60)
    print(" ROBSTRIDE CAN MOTOR BUS DIAGNOSTIC & SCANNER")
    print("=" * 60)
    print(f"Target Port:    {cfg.can_channel} ({cfg.can_interface})")
    print(f"Expected IDs:   Left = {cfg.can_id_left}, Right = {cfg.can_id_right}")
    print(f"Target Bitrate: {cfg.can_bitrate} bps")
    print("-" * 60)

    try:
        from robstride_dynamics import RobstrideBus, Motor, ParameterType
    except ImportError as e:
        print(f"❌ Failed to import Robstride SDK: {e}")
        return

    # Check 1M and 500k
    bitrates_to_test = [cfg.can_bitrate]
    if 500000 not in bitrates_to_test:
        bitrates_to_test.append(500000)

    found_motors = {}

    for br in bitrates_to_test:
        print(f"\nScanning at {br // 1000} kbps on {cfg.can_channel}...")
        bus = None
        try:
            bus = RobstrideBus(channel=cfg.can_channel, motors={}, bitrate=br, interface=cfg.can_interface)
            bus.connect(handshake=False)
            time.sleep(0.1)

            for dev_id in range(1, 33):
                sys.stdout.write(f"\r  Pinging ID {dev_id:2d}/32...")
                sys.stdout.flush()
                try:
                    resp = bus.ping_by_id(dev_id, timeout=0.05)
                    if resp is not None:
                        print(f"\n  🎉 FOUND MOTOR AT ID {dev_id}!")
                        found_motors[dev_id] = br
                except Exception:
                    pass
            sys.stdout.write("\r" + " " * 35 + "\r")
        except Exception as e:
            print(f"  ❌ Port error on {cfg.can_channel} at {br} bps: {e}")
        finally:
            if bus is not None and bus.is_connected:
                try:
                    bus.disconnect(disable_torque=False)
                except Exception:
                    pass

        if found_motors:
            break

    print("\n" + "=" * 60)
    print(" SCAN RESULTS")
    print("=" * 60)

    if found_motors:
        print(f"✅ Found {len(found_motors)} responding motor(s):")
        for dev_id, br in found_motors.items():
            role = ""
            if dev_id == cfg.can_id_left:
                role = " (Matches Left Motor in config.py)"
            elif dev_id == cfg.can_id_right:
                role = " (Matches Right Motor in config.py)"
            else:
                role = " (⚠️ Not in config.py!)"
            print(f"  • Motor ID {dev_id}: Active at {br // 1000} kbps{role}")

        if len(found_motors) < 2:
            print("\n⚠️ WARNING: Only 1 motor was found on the bus!")
            print("   The robot requires BOTH Left (ID 1) and Right (ID 2) motors.")
            print("   Check if both motors share the same ID (factory default is often ID 1 for both),")
            print("   or check wiring to the missing motor.")
    else:
        print("❌ NO MOTORS RESPONDED ON THE CAN BUS!")
        print("\nPhysical Checklist to Fix This:")
        print(" 1. ⚡ MOTOR MAIN POWER (24V / 48V DC):")
        print("    Are your RS01 motors connected to a powered DC supply?")
        print("    CANable only gets 5V USB to communicate with your PC.")
        print("    The RS01 internal logic & CAN transceiver require main 24V/48V power.")
        print("    Check if the motor LED is lit.")
        print()
        print(" 2. 🔌 CAN_H and CAN_L WIRING:")
        print("    Ensure CAN_H and CAN_L are not swapped between the adapter and the motors.")
        print("    Ensure CAN Ground (GND) is connected to power supply Ground.")
        print()
        print(" 3. 🛑 120-OHM TERMINATION RESISTOR:")
        print("    Ensure the 120R / Termination switch on your CANable 2 adapter is ON.")
        print("    Without termination, high-speed 1 Mbps signals reflect and cause bus errors.")
        print()
        print(" 4. 🏷️ MOTOR CAN IDs:")
        print("    If both motors are new from the factory, both might have default ID 1.")
        print("    Disconnect one motor, scan again, and assign unique IDs.")

if __name__ == "__main__":
    main()
