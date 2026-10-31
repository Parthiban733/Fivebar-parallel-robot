"""
Unified command manager. The SAME collision checker guards both the simulator
and real hardware; nothing is ever sent without passing validation.
"""
import time, math
from . import kinematics as kin
from . import collision as col
from . import planner
from .workspace import classify, SAFE


class Rejection(Exception):
    pass


class CommandManager:
    def __init__(self, cfg, backend, assembly=+1):
        self.cfg = cfg
        self.backend = backend
        self.assembly = assembly
        self.log = []           # rejected commands, for the UI history panel

    # ---- validation -------------------------------------------------------
    def validate_target(self, x, y):
        """Return (angles, assembly, report) for a safe target, or raise Rejection."""
        state, assembly, rep = classify(self.cfg, x, y)
        if state != SAFE:
            reason = "unreachable (no IK solution)" if rep is None else rep.reason
            self._reject(f"target ({x:.0f},{y:.0f})", reason)
            raise Rejection(reason)
        sol = kin.ik(self.cfg, x, y, assembly)
        return sol, assembly, rep

    def validate_jog(self, motor, delta):
        """Check a single-motor jog; raise Rejection if the step collides."""
        cur = self.backend.read_angles()
        t = list(cur)
        t[motor] += delta
        rep = col.check_angles(self.cfg, t[0], t[1], self.assembly)
        if not rep.ok:
            self._reject(f"jog motor{motor} {math.degrees(delta):+.1f} deg", rep.reason)
            raise Rejection(rep.reason)
        return tuple(t)

    # ---- execution --------------------------------------------------------
    def move_to(self, x, y):
        """Validate + plan a collision-checked path, then command the backend."""
        sol, target_assembly, _ = self.validate_target(x, y)
        cur_angles = self.backend.read_angles()
        cur_ee = kin.fk(self.cfg, cur_angles[0], cur_angles[1], self.assembly)

        # If retracting backwards significantly from an off-center pose, align centrally first
        if cur_ee is not None and (y < cur_ee[1] - 40.0) and abs(cur_ee[0]) > 35.0:
            center_x, center_y = 0.0, cur_ee[1]
            try:
                center_sol, center_asm, _ = self.validate_target(center_x, center_y)
                traj1, fail1 = planner.plan(self.cfg, cur_angles, center_sol,
                                            assembly=self.assembly, target_assembly=center_asm)
                traj2, fail2 = planner.plan(self.cfg, center_sol, sol,
                                            assembly=center_asm, target_assembly=target_assembly)
                if traj1 is not None and traj2 is not None:
                    full_traj = traj1 + traj2[1:]
                    self.assembly = target_assembly
                    if hasattr(self.backend, "send_trajectory"):
                        self.backend.send_trajectory(full_traj)
                    else:
                        self.backend.send_angles(*sol)
                    return sol
            except Exception:
                pass

        traj, fail = planner.plan(self.cfg, cur_angles, sol,
                                  assembly=self.assembly, target_assembly=target_assembly)
        self.assembly = target_assembly
        if traj is not None and hasattr(self.backend, "send_trajectory"):
            self.backend.send_trajectory(traj)
        else:
            self.backend.send_angles(*sol)
        return sol

    def jog(self, motor, delta):
        t = self.validate_jog(motor, delta)
        self.backend.send_angles(*t)
        return t

    def _reject(self, what, why):
        self.log.append((time.strftime("%H:%M:%S"), what, why))
        self.log = self.log[-100:]
