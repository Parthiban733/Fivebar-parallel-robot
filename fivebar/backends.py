import struct, time, math, os, json


OFFSETS_FILE = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "zero_offsets.json"))


def load_saved_offsets():
    try:
        if os.path.exists(OFFSETS_FILE):
            with open(OFFSETS_FILE, "r") as f:
                data = json.load(f)
                return [float(data.get("offset_left", -math.pi/2)), float(data.get("offset_right", -math.pi/2))]
    except Exception as e:
        print(f"Warning loading zero_offsets.json: {e}")
    return [-math.pi/2, -math.pi/2]


def save_saved_offsets(offsets):
    try:
        data = {"offset_left": float(offsets[0]), "offset_right": float(offsets[1])}
        with open(OFFSETS_FILE, "w") as f:
            json.dump(data, f, indent=2)
        print(f"Saved zero offsets to {OFFSETS_FILE}: {data}")
    except Exception as e:
        print(f"Error saving zero_offsets.json: {e}")


# ---------------- CAN message format (ADJUST to your motor drivers) ---------
# Command frame  (host -> motor):  8 bytes
#     float32 target_position_rad  (little-endian)
#     float32 target_velocity_rad_s
# Feedback frame (motor -> host):  8 bytes
#     float32 actual_position_rad
#     int16   status_bits
#     int16   temperature_c
def pack_command(pos_rad, vel_rad_s):
    return struct.pack("<ff", pos_rad, vel_rad_s)

def unpack_command(data):
    return struct.unpack("<ff", data[:8])

def pack_feedback(pos_rad, status, temp):
    return struct.pack("<fhh", pos_rad, status, temp)

def unpack_feedback(data):
    pos, status, temp = struct.unpack("<fhh", data[:8])
    return pos, status, temp


class SimBackend:
    """Pure-software twin. Integrates toward the last commanded angles."""
    def __init__(self, cfg, start=(math.pi/2, math.pi/2)):
        self.cfg = cfg
        self.cur = list(start)
        self.target = list(start)
        self.traj = []
        self.connected = True
        self.mode = "SIM"

    def send_angles(self, t1, t2):
        self.target = [t1, t2]
        self.traj = []

    def send_trajectory(self, traj):
        if traj:
            self.traj = list(traj)
            self.target = list(traj[-1])
        else:
            self.traj = []

    def step(self, dt):
        if self.traj:
            step_limit = self.cfg.max_vel * dt
            while self.traj:
                wp = self.traj[0]
                d1 = wp[0] - self.cur[0]
                d2 = wp[1] - self.cur[1]
                dist = math.hypot(d1, d2)
                if dist <= step_limit:
                    self.cur = list(wp)
                    self.traj.pop(0)
                    step_limit -= dist
                else:
                    self.cur[0] += (d1 / dist) * step_limit
                    self.cur[1] += (d2 / dist) * step_limit
                    break
        else:
            for i in range(2):
                err = self.target[i] - self.cur[i]
                step = self.cfg.max_vel * dt
                self.cur[i] += max(-step, min(step, err))
        return tuple(self.cur)

    def read_angles(self):
        return tuple(self.cur)

    def close(self):
        self.connected = False


class CanBackend:
    """Real hardware driver using RobStride Dynamics SDK for RobStride RS01 motors."""
    def __init__(self, cfg, is_monitor: bool = False, start_angles=None):
        self.cfg = cfg
        self.is_monitor = is_monitor
        self.mode = "MONITOR" if is_monitor else "LIVE"
        self.connected = False
        self._bus = None
        self._is_robstride = False
        init_pos = [float(start_angles[0]), float(start_angles[1])] if start_angles is not None else [math.pi/2, math.pi/2]
        self._last = tuple(init_pos)
        self._cur_angles = list(init_pos)
        self._target_angles = list(init_pos)
        # Load saved software zero offsets from zero_offsets.json (or default -pi/2)
        self.offsets = load_saved_offsets()
        self._stream_thread = None
        self._poll_thread = None
        self._stop_stream = False
        self._stop_poll = False

    def connect(self):
        import sys, os, threading
        # Ensure Python_Sample-main is in sys.path
        sdk_path = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "Python_Sample-main"))
        if sdk_path not in sys.path:
            sys.path.insert(0, sdk_path)

        try:
            from robstride_dynamics import RobstrideBus, Motor, ParameterType
            self._ParameterType = ParameterType
            
            motors = {
                "left": Motor(id=self.cfg.can_id_left, model=self.cfg.motor_model),
                "right": Motor(id=self.cfg.can_id_right, model=self.cfg.motor_model),
            }
            
            self._bus = RobstrideBus(
                channel=self.cfg.can_channel,
                motors=motors,
                bitrate=self.cfg.can_bitrate,
                interface=self.cfg.can_interface
            )
            self._bus.connect()
            self._is_robstride = True
            
            dl = getattr(self.cfg, "dir_left", 1.0)
            dr = getattr(self.cfg, "dir_right", 1.0)
            t_min = getattr(self.cfg, "theta_min", None)
            t_max = getattr(self.cfg, "theta_max", None)

            # Step 1: Ensure motors are disabled so parameters can be read cleanly
            for mname in ("left", "right"):
                try:
                    self._bus.disable(mname)
                except Exception:
                    pass

            # Step 2: Read physical rotor position while disabled so commanded setpoint matches physical pose
            init_angles_found = False
            try:
                r1 = self._bus.read("left", self._ParameterType.MECHANICAL_POSITION, timeout=0.25)
                r2 = self._bus.read("right", self._ParameterType.MECHANICAL_POSITION, timeout=0.25)
                if r1 is not None and r2 is not None:
                    init_t1 = (r1 * dl) - self.offsets[0]
                    init_t2 = (r2 * dr) - self.offsets[1]
                    if t_min is not None and t_max is not None:
                        init_t1 = max(t_min, min(t_max, init_t1))
                        init_t2 = max(t_min, min(t_max, init_t2))
                    self._cur_angles = [init_t1, init_t2]
                    self._target_angles = [init_t1, init_t2]
                    self._last = (init_t1, init_t2)
                    init_angles_found = True
            except Exception:
                pass

            # Step 3: Configure run mode and enable
            for mname in ("left", "right"):
                if not self.is_monitor:
                    run_mode = getattr(self.cfg, "run_mode", 0) # 0 = MIT, 1 = PP, 5 = CSP
                    try:
                        self._bus.set_run_mode(mname, run_mode)
                        if run_mode == 1:
                            self._bus.write(mname, self._ParameterType.PP_VELOCITY_MAX, float(self.cfg.max_vel))
                            self._bus.write(mname, self._ParameterType.PP_ACCELERATION_TARGET, float(self.cfg.max_acc))
                    except Exception as me:
                        print(f"Warning setting run mode for {mname}: {me}")
                    try:
                        self._bus.enable(mname)
                    except Exception as ee:
                        print(f"Warning enabling motor {mname}: {ee}")
                else:
                    # In MONITOR mode, set MIT mode so encoder is read without active torque
                    try:
                        self._bus.set_run_mode(mname, 0)
                        self._bus.enable(mname)
                    except Exception as me:
                        print(f"Warning setting MIT mode for monitor {mname}: {me}")

            self.connected = True
            self._start_polling()

            st = "MONITOR ONLY (Unpowered)" if self.is_monitor else f"ENABLED & POWERED (Mode {getattr(self.cfg, 'run_mode', 0)})"
            print(f"RobStride CAN Bus connected on {self.cfg.can_channel} ({self.cfg.can_interface}). Status: {st}.")

        except Exception as e:
            print(f"RobStride SDK connect failed/fallback ({e}). Falling back to raw python-can.")
            import can
            self._bus = can.interface.Bus(
                interface=self.cfg.can_interface,
                channel=self.cfg.can_channel,
                bitrate=self.cfg.can_bitrate)
            self._is_robstride = False
            self.connected = True
            self._start_polling()

    def _start_polling(self):
        import threading
        self._stop_poll = False
        def poll_loop():
            dl = getattr(self.cfg, "dir_left", 1.0)
            dr = getattr(self.cfg, "dir_right", 1.0)
            t_min = getattr(self.cfg, "theta_min", None)
            t_max = getattr(self.cfg, "theta_max", None)
            while self.connected and not self._stop_poll:
                if self._is_robstride:
                    if self.is_monitor:
                        # In MONITOR mode, read mechanical position while unpowered
                        raw_t1 = None
                        raw_t2 = None
                        try:
                            raw_t1 = self._bus.read("left", self._ParameterType.MECHANICAL_POSITION, timeout=0.03)
                        except Exception:
                            pass
                        try:
                            raw_t2 = self._bus.read("right", self._ParameterType.MECHANICAL_POSITION, timeout=0.03)
                        except Exception:
                            pass
                        cur_t1 = (raw_t1 * dl - self.offsets[0]) if raw_t1 is not None else self._last[0]
                        cur_t2 = (raw_t2 * dr - self.offsets[1]) if raw_t2 is not None else self._last[1]
                        self._last = (cur_t1, cur_t2)
                        self._cur_angles = [cur_t1, cur_t2]
                        self._target_angles = [cur_t1, cur_t2]
                        time.sleep(0.02)
                    else:
                        run_mode = getattr(self.cfg, "run_mode", 0)
                        if run_mode == 0:
                            # LIVE MIT MODE: Continuous smooth velocity-limited motion loop (50 Hz)
                            dt = 0.02
                            max_vel = max(0.02, float(getattr(self.cfg, "max_vel", 0.35)))
                            max_step = max_vel * dt
                            kp = getattr(self.cfg, "kp", 35.0)
                            kd = getattr(self.cfg, "kd", 1.0)

                            # Safety clamp if limits are configured
                            if t_min is not None and t_max is not None:
                                self._target_angles[0] = max(t_min, min(t_max, self._target_angles[0]))
                                self._target_angles[1] = max(t_min, min(t_max, self._target_angles[1]))

                            vel_cmd = [0.0, 0.0]
                            for i in (0, 1):
                                diff = self._target_angles[i] - self._cur_angles[i]
                                if abs(diff) <= max_step:
                                    vel_cmd[i] = diff / dt
                                    self._cur_angles[i] = self._target_angles[i]
                                else:
                                    step = math.copysign(max_step, diff)
                                    vel_cmd[i] = step / dt
                                    self._cur_angles[i] += step

                            # Safety clamp current angles if limits configured
                            if t_min is not None and t_max is not None:
                                self._cur_angles[0] = max(t_min, min(t_max, self._cur_angles[0]))
                                self._cur_angles[1] = max(t_min, min(t_max, self._cur_angles[1]))

                            raw1 = (self._cur_angles[0] + self.offsets[0]) * dl
                            raw2 = (self._cur_angles[1] + self.offsets[1]) * dr
                            raw_v1 = vel_cmd[0] * dl
                            raw_v2 = vel_cmd[1] * dr

                            try:
                                self._bus.write_operation_frame("left", position=raw1, kp=kp, kd=kd, velocity=raw_v1)
                                self._bus.write_operation_frame("right", position=raw2, kp=kp, kd=kd, velocity=raw_v2)
                                self._last = (self._cur_angles[0], self._cur_angles[1])

                                # Non-blockingly drain response status frames so serial buffer never overflows
                                if hasattr(self._bus, "channel_handler") and self._bus.channel_handler is not None:
                                    import struct
                                    while True:
                                        try:
                                            frame = self._bus.channel_handler.recv(timeout=0.0)
                                            if not frame:
                                                break
                                            if not frame.is_extended_id or len(frame.data) < 8:
                                                continue
                                            comm_type = (frame.arbitration_id >> 24) & 0x1F
                                            extra_data = (frame.arbitration_id >> 8) & 0xFFFF
                                            dev_id = extra_data & 0xFF
                                            if comm_type == 2:  # OPERATION_STATUS
                                                pos_u16, _, _, _ = struct.unpack(">HHHH", frame.data[:8])
                                                pos = (float(pos_u16) / 0x7FFF - 1.0) * 12.566370614359172
                                                if dev_id == self.cfg.can_id_left:
                                                    self._last = ((pos * dl) - self.offsets[0], self._last[1])
                                                elif dev_id == self.cfg.can_id_right:
                                                    self._last = (self._last[0], (pos * dr) - self.offsets[1])
                                        except Exception:
                                            break
                            except Exception as ex:
                                print(f"Error sending MIT frame: {ex}")
                            time.sleep(dt)
                        else:
                            # PP mode or CSP mode: poll position
                            try:
                                raw_t1 = self._bus.read("left", self._ParameterType.MECHANICAL_POSITION, timeout=0.03)
                                raw_t2 = self._bus.read("right", self._ParameterType.MECHANICAL_POSITION, timeout=0.03)
                                if raw_t1 is not None:
                                    self._last = ((raw_t1 * dl) - self.offsets[0], self._last[1])
                                if raw_t2 is not None:
                                    self._last = (self._last[0], (raw_t2 * dr) - self.offsets[1])
                            except Exception:
                                pass
                            time.sleep(0.02)
                else:
                    got = {}
                    try:
                        msg = self._bus.recv(timeout=0.01)
                        while msg is not None:
                            if msg.arbitration_id == self.cfg.can_id_left:
                                got[0] = unpack_feedback(msg.data)[0]
                            elif msg.arbitration_id == self.cfg.can_id_right:
                                got[1] = unpack_feedback(msg.data)[0]
                            msg = self._bus.recv(timeout=0.0)
                        if got:
                            raw1 = got.get(0, (self._last[0] + self.offsets[0]) * getattr(self.cfg, "dir_left", 1.0))
                            raw2 = got.get(1, (self._last[1] + self.offsets[1]) * getattr(self.cfg, "dir_right", 1.0))
                            t1 = (raw1 * getattr(self.cfg, "dir_left", 1.0)) - self.offsets[0]
                            t2 = (raw2 * getattr(self.cfg, "dir_right", 1.0)) - self.offsets[1]
                            self._last = (t1, t2)
                    except Exception:
                        pass
                    time.sleep(0.02)

        self._poll_thread = threading.Thread(target=poll_loop, daemon=True)
        self._poll_thread.start()

    def send_angles(self, t1, t2):
        if not self.connected or self._bus is None or self.is_monitor:
            return

        t_min = getattr(self.cfg, "theta_min", None)
        t_max = getattr(self.cfg, "theta_max", None)
        if t_min is not None and t_max is not None:
            t1 = max(t_min, min(t_max, float(t1)))
            t2 = max(t_min, min(t_max, float(t2)))
        else:
            t1 = float(t1)
            t2 = float(t2)

        run_mode = getattr(self.cfg, "run_mode", 0)

        if run_mode == 0 and self._is_robstride:
            # In MIT mode: update target setpoint (50 Hz motion loop ramps position at max_vel)
            self._target_angles = [float(t1), float(t2)]
        elif run_mode == 1 and self._is_robstride:
            dl = getattr(self.cfg, "dir_left", 1.0)
            dr = getattr(self.cfg, "dir_right", 1.0)
            raw_t1 = (t1 + self.offsets[0]) * dl
            raw_t2 = (t2 + self.offsets[1]) * dr
            try:
                self._bus.move_to_position_pp("left", position=raw_t1, velocity_max=float(self.cfg.max_vel), acceleration=float(self.cfg.max_acc))
                self._bus.move_to_position_pp("right", position=raw_t2, velocity_max=float(self.cfg.max_vel), acceleration=float(self.cfg.max_acc))
                self._last = (t1, t2)
            except Exception as e:
                print(f"Error sending PP move: {e}")
        elif run_mode == 5 and self._is_robstride:
            dl = getattr(self.cfg, "dir_left", 1.0)
            dr = getattr(self.cfg, "dir_right", 1.0)
            raw_t1 = (t1 + self.offsets[0]) * dl
            raw_t2 = (t2 + self.offsets[1]) * dr
            try:
                self._bus.move_to_position_csp("left", position=raw_t1, velocity_limit=self.cfg.max_vel)
                self._bus.move_to_position_csp("right", position=raw_t2, velocity_limit=self.cfg.max_vel)
                self._last = (t1, t2)
            except Exception as e:
                print(f"Error sending CSP move: {e}")
        else:
            import can
            dl = getattr(self.cfg, "dir_left", 1.0)
            dr = getattr(self.cfg, "dir_right", 1.0)
            raw_t1 = (t1 + self.offsets[0]) * dl
            raw_t2 = (t2 + self.offsets[1]) * dr
            for cid, ang in ((self.cfg.can_id_left, raw_t1), (self.cfg.can_id_right, raw_t2)):
                msg = can.Message(arbitration_id=cid,
                                  data=pack_command(ang, self.cfg.max_vel),
                                  is_extended_id=False)
                self._bus.send(msg)

    def send_trajectory(self, traj):
        if not self.connected or self._bus is None or self.is_monitor or not traj:
            return

        run_mode = getattr(self.cfg, "run_mode", 0)
        if run_mode == 1 or not self._is_robstride:
            t1, t2 = traj[-1]
            self.send_angles(t1, t2)
        elif run_mode in (0, 5):
            import threading
            self._stop_stream = True
            if hasattr(self, "_stream_thread") and self._stream_thread.is_alive():
                time.sleep(0.005)
            self._stop_stream = False
            
            def stream_loop():
                t_min = getattr(self.cfg, "theta_min", None)
                t_max = getattr(self.cfg, "theta_max", None)
                prev_w = None
                max_vel = max(0.02, float(getattr(self.cfg, "max_vel", 0.35)))
                for (w1, w2) in traj:
                    if self._stop_stream:
                        break
                    cw1 = float(w1)
                    cw2 = float(w2)
                    if t_min is not None and t_max is not None:
                        cw1 = max(t_min, min(t_max, cw1))
                        cw2 = max(t_min, min(t_max, cw2))
                    self._target_angles = [cw1, cw2]
                    if prev_w is not None:
                        step_dist = math.hypot(cw1 - prev_w[0], cw2 - prev_w[1])
                        dt_sleep = max(0.005, step_dist / max_vel)
                    else:
                        dt_sleep = 0.02
                    prev_w = (cw1, cw2)
                    time.sleep(dt_sleep)

            self._stream_thread = threading.Thread(target=stream_loop, daemon=True)
            self._stream_thread.start()

    def read_angles(self):
        """Returns last known actual mechanical angles (non-blocking)."""
        return self._last

    def tare_software_zero(self, target_t1=math.pi/2, target_t2=math.pi/2):
        """
        Tare current raw CAN encoder reading so whatever value hardware outputs right now
        is treated as the software Home reference (target_t1, target_t2).
        """
        dl = getattr(self.cfg, "dir_left", 1.0)
        dr = getattr(self.cfg, "dir_right", 1.0)
        
        # Pause background polling thread so it doesn't steal CAN frames
        was_polling = not self._stop_poll and (self._poll_thread is not None and self._poll_thread.is_alive())
        self._stop_poll = True
        time.sleep(0.06)
        
        raw_t1 = None
        raw_t2 = None
        if self._is_robstride and self._bus:
            try:
                raw_t1 = self._bus.read("left", self._ParameterType.MECHANICAL_POSITION, timeout=0.25)
            except Exception:
                pass
            try:
                raw_t2 = self._bus.read("right", self._ParameterType.MECHANICAL_POSITION, timeout=0.25)
            except Exception:
                pass
            if raw_t1 is None or raw_t2 is None:
                try:
                    if raw_t1 is None:
                        res = self._bus.read_operation_frame("left")
                        if res: raw_t1 = res[0]
                except Exception:
                    pass
                try:
                    if raw_t2 is None:
                        res = self._bus.read_operation_frame("right")
                        if res: raw_t2 = res[0]
                except Exception:
                    pass

        if was_polling and self.connected:
            self._start_polling()

        if raw_t1 is None or raw_t2 is None:
            print("❌ CAN Read Error: No encoder response from one or both motors. Calibration aborted.")
            return False

        self.offsets[0] = (raw_t1 * dl) - target_t1
        self.offsets[1] = (raw_t2 * dr) - target_t2
        self._last = (target_t1, target_t2)
        save_saved_offsets(self.offsets)
        return True

    def calibrate_offset_to_target(self, target_t1, target_t2):
        return self.tare_software_zero(target_t1, target_t2)

    def set_zero(self, target_t1=math.pi/2, target_t2=math.pi/2):
        """Zero both motors at current physical pose (RobStride SET_ZERO_POSITION, Type 6)."""
        if not self.connected or self._bus is None or not self._is_robstride:
            return False
        was_polling = not self._stop_poll and (self._poll_thread is not None and self._poll_thread.is_alive())
        self._stop_poll = True
        time.sleep(0.06)
        ok = True
        for mname in ("left", "right"):
            try:
                self._bus.disable(mname)
            except Exception:
                pass
            try:
                self._bus.set_zero_position(mname)
            except Exception as e:
                print(f"Error setting hardware zero for {mname}: {e}")
                ok = False
        if was_polling and self.connected:
            self._start_polling()
        if not ok:
            return False
        self.offsets[0] = -target_t1
        self.offsets[1] = -target_t2
        self._last = (target_t1, target_t2)
        save_saved_offsets(self.offsets)
        return True

    def close(self):
        self._stop_stream = True
        self._stop_poll = True
        self.connected = False
        if self._poll_thread is not None and self._poll_thread.is_alive():
            try:
                self._poll_thread.join(timeout=0.2)
            except Exception:
                pass
        if self._stream_thread is not None and self._stream_thread.is_alive():
            try:
                self._stream_thread.join(timeout=0.2)
            except Exception:
                pass
        if self._bus is not None:
            if getattr(self, "_is_robstride", False):
                try:
                    self._bus.disable("left")
                except Exception:
                    pass
                try:
                    self._bus.disable("right")
                except Exception:
                    pass
                try:
                    self._bus.disconnect(disable_torque=False)
                except Exception:
                    pass
            else:
                try:
                    self._bus.shutdown()
                except Exception:
                    pass
            self._bus = None

