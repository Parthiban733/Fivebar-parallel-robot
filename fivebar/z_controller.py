"""
Pneumatic Cylinder (Z-Axis / Pen Actuator) Controller via Teensy 4.1 USB Serial.

Communicates with Teensy 4.1 running the `teensy_pneumatic_relay.ino` sketch to actuate
the relay-driven pneumatic cylinder (UP / DOWN) for pen writing and teach pendant sequences.
If no hardware Teensy 4.1 is connected, smoothly runs in Simulation Twin mode without blocking.
"""
import time
import threading
from typing import Optional, Callable, List

try:
    import serial
    import serial.tools.list_ports as list_ports
except ImportError:
    serial = None
    list_ports = None


class ZController:
    """
    Controller for Pneumatic Cylinder (Z-Axis / Pen Actuator) via Teensy 4.1.
    """
    def __init__(self, port: Optional[str] = "AUTO", baudrate: int = 115200, timeout: float = 0.2):
        self.desired_port = port or "AUTO"
        self.baudrate = baudrate
        self.timeout = timeout

        self.ser: Optional[serial.Serial] = None if serial else None
        self.connected = False
        self.active_port: Optional[str] = None
        self.is_down = False  # False = UP (safe/lifted), True = DOWN (contact/writing)
        self._valve_open = False  # False = OFF/Closed (130 deg), True = OPEN (70 deg)

        self._lock = threading.Lock()
        self._listeners: List[Callable[[bool, str], None]] = []

        # Attempt initial connection
        self.connect(self.desired_port)

    @property
    def is_up(self) -> bool:
        return not self.is_down

    @property
    def state_str(self) -> str:
        return "DOWN" if self.is_down else "UP"

    def add_listener(self, callback: Callable[[bool, str], None]):
        """Register a callback when Z state changes: callback(is_down, state_str)."""
        if callback not in self._listeners:
            self._listeners.append(callback)

    def remove_listener(self, callback: Callable[[bool, str], None]):
        if callback in self._listeners:
            self._listeners.remove(callback)

    def _notify(self):
        for cb in list(self._listeners):
            try:
                cb(self.is_down, self.state_str)
            except Exception as e:
                print(f"[ZController] Listener error: {e}")

    def find_teensy_port(self) -> Optional[str]:
        """Scans system serial ports to find Teensy 4.1 or compatible USB serial device."""
        if list_ports is None:
            return None
        ports = list(list_ports.comports())
        # First check by description or manufacturer
        for p in ports:
            desc = (p.description or "").lower()
            mfg = (p.manufacturer or "").lower()
            hwid = (p.hwid or "").lower()
            if "teensy" in desc or "teensy" in mfg or "16c0:0483" in hwid or "16c0:0488" in hwid:
                return p.device

        # If desired_port is specified (e.g. COM20) and present, return it
        if self.desired_port and self.desired_port.upper() != "AUTO":
            for p in ports:
                if p.device.upper() == self.desired_port.upper():
                    return p.device

        # Otherwise if there is only 1 non-CAN COM port, could return None to avoid hijacking CAN bus
        return None

    def connect(self, port: Optional[str] = None) -> bool:
        """Connects to Teensy 4.1. If unavailable, falls back to Simulated mode."""
        if serial is None:
            self.connected = False
            self.active_port = None
            return False

        target_port = port or self.desired_port

        if target_port and isinstance(target_port, str) and target_port.upper() == "AUTO":
            target_port = self.find_teensy_port()

        if not target_port or not isinstance(target_port, str):
            self.connected = False
            self.active_port = None
            return False

        with self._lock:
            try:
                if self.ser and self.ser.is_open:
                    try:
                        self.ser.close()
                    except Exception:
                        pass
                self.ser = serial.Serial(target_port, self.baudrate, timeout=self.timeout)
                time.sleep(0.05)
                # Flush initial boot greetings
                self.ser.reset_input_buffer()
                self.connected = True
                self.active_port = target_port
                print(f"[ZController] Connected to Teensy 4.1 on {target_port}")
                # Ensure cylinder starts in UP position
                self._send_cmd_locked("Z UP")
                return True
            except Exception as e:
                print(f"[ZController] Could not connect to {target_port}: {e}. Running in SIM mode.")
                self.ser = None
                self.connected = False
                self.active_port = None
                return False

    def disconnect(self):
        with self._lock:
            if self.ser and self.ser.is_open:
                try:
                    self._send_cmd_locked("Z UP")
                    self.ser.close()
                except Exception:
                    pass
            self.ser = None
            self.connected = False
            self.active_port = None

    def close(self):
        self.disconnect()

    def _send_cmd_locked(self, cmd_str: str) -> Optional[str]:
        if not self.ser or not self.ser.is_open:
            return None
        try:
            line = (cmd_str.strip() + "\n").encode("ascii")
            self.ser.write(line)
            self.ser.flush()
            # Non-blocking quick read of response
            resp = self.ser.readline().decode("ascii", errors="ignore").strip()
            return resp
        except Exception as e:
            print(f"[ZController] Serial write error: {e}")
            self.connected = False
            return None

    @property
    def valve_is_open(self) -> bool:
        """True if valve is open (70 deg), False if off/closed (130 deg)."""
        return self._valve_open

    def pen_up(self) -> bool:
        """Actuate pneumatic cylinder UP (pen lifted)."""
        self.is_down = False
        with self._lock:
            if self.connected:
                self._send_cmd_locked("Z UP")
        self._notify()
        return True

    def pen_down(self) -> bool:
        """Actuate pneumatic cylinder DOWN (pen dropped)."""
        self.is_down = True
        with self._lock:
            if self.connected:
                self._send_cmd_locked("Z DOWN")
        self._notify()
        return True

    def open_valve(self) -> bool:
        """Explicitly open pneumatic valve / gripper via servo (70 deg)."""
        self._valve_open = True
        with self._lock:
            if self.connected:
                self._send_cmd_locked("VALVE OPEN")
        self._notify()
        return True

    def close_valve(self) -> bool:
        """Explicitly close pneumatic valve / gripper via servo (130 deg)."""
        self._valve_open = False
        with self._lock:
            if self.connected:
                self._send_cmd_locked("VALVE CLOSE")
        self._notify()
        return True

    def set_valve_angle(self, angle: int) -> bool:
        """Set valve / gripper servo to specific angle in degrees (0-180)."""
        clamped = max(0, min(180, int(angle)))
        self._valve_open = (clamped == 70)
        with self._lock:
            if self.connected:
                self._send_cmd_locked(f"VALVE {clamped}")
        self._notify()
        return True

    # Convenience aliases for Gripper terminology
    open_gripper = open_valve
    close_gripper = close_valve
    gripper_is_open = valve_is_open

    @property
    def gripper_state_str(self) -> str:
        return "OPEN" if self._valve_open else "CLOSED"

    def set_z(self, state) -> bool:
        """
        Accepts "UP", "DOWN", 1, 0, True, False, etc.
        UP = lift cylinder
        DOWN = lower cylinder
        """
        if isinstance(state, bool):
            return self.pen_down() if state else self.pen_up()
        elif isinstance(state, str):
            s = state.strip().upper()
            if s in ("UP", "Z_UP", "LIFT"):
                return self.pen_up()
            elif s in ("DOWN", "Z_DOWN", "LOWER"):
                return self.pen_down()
            elif s == "1" or s == "TRUE":
                return self.pen_up()
            elif s == "0" or s == "FALSE":
                return self.pen_down()
            else:
                try:
                    v = float(s)
                    return self.pen_up() if v > 0.0 else self.pen_down()
                except ValueError:
                    return self.pen_up()
        elif isinstance(state, (int, float)):
            return self.pen_up() if state > 0 else self.pen_down()
        return self.pen_up()

    def toggle(self) -> bool:
        """Toggle cylinder between UP and DOWN."""
        if self.is_down:
            return self.pen_up()
        else:
            return self.pen_down()

    def estop(self):
        """Emergency stop: immediately lift cylinder UP and close valve."""
        self.pen_up()
        with self._lock:
            if self.connected:
                self._send_cmd_locked("ESTOP")
