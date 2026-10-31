import unittest
import math
import tkinter as tk
from fivebar.config import default_config
from fivebar import kinematics as kin
from fivebar.backends import SimBackend
from fivebar.command import CommandManager
from fivebar.teach_pendant import TeachPendantWindow


class MockApp:
    def __init__(self, root):
        self.root = root
        self.cfg = default_config()
        start = kin.ik(self.cfg, 0, 350, +1) or (math.pi/2, math.pi/2)
        self.backend = SimBackend(self.cfg, start=start)
        self.cmd = CommandManager(self.cfg, self.backend)
        self.mode_var = tk.StringVar(value="SIM")
        from fivebar.z_controller import ZController
        self.z_ctrl = ZController(port=None)

    def _estop(self):
        cur = self.backend.read_angles()
        self.backend.send_angles(*cur)


class TestTeachPendant(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.root = tk.Tk()
        cls.root.withdraw()  # Hide root window during headless test

    @classmethod
    def tearDownClass(cls):
        cls.root.destroy()

    def setUp(self):
        self.app = MockApp(self.root)
        self.tp = TeachPendantWindow(self.app)

    def tearDown(self):
        if self.tp.winfo_exists():
            self.tp._on_close()

    def test_initial_values(self):
        self.assertEqual(self.tp.state, "IDLE")
        self.assertEqual(len(self.tp.positions_data), 2)
        self.assertEqual(self.tp.target_a, (-100.0, 350.0))
        self.assertEqual(self.tp.target_b, (100.0, 350.0))
        self.assertEqual(self.tp.total_cycles, 5)

    def test_add_and_remove_position(self):
        # Click + Add position
        self.tp._on_add_click()
        self.assertEqual(len(self.tp.positions_data), 3)

        # Remove 3rd position
        self.tp._remove_position_item(self.tp.positions_data[2]["frame"])
        self.assertEqual(len(self.tp.positions_data), 2)

    def test_parse_params(self):
        self.tp.entry_a_x.delete(0, tk.END)
        self.tp.entry_a_x.insert(0, "-30.0")
        self.tp.entry_a_y.delete(0, tk.END)
        self.tp.entry_a_y.insert(0, "350.0")
        self.tp.entry_speed.delete(0, tk.END)
        self.tp.entry_speed.insert(0, "4.5")
        self.tp.entry_accel.delete(0, tk.END)
        self.tp.entry_accel.insert(0, "12.0")
        self.tp.entry_delay_a.delete(0, tk.END)
        self.tp.entry_delay_a.insert(0, "1.5")
        self.tp.entry_delay_b.delete(0, tk.END)
        self.tp.entry_delay_b.insert(0, "2.0")
        self.tp.entry_cycles.delete(0, tk.END)
        self.tp.entry_cycles.insert(0, "10")

        ok = self.tp._parse_params()
        self.assertTrue(ok)
        self.assertEqual(self.tp.target_a, (-30.0, 350.0))
        self.assertEqual(self.tp.speed_val, 4.5)
        self.assertEqual(self.tp.accel_val, 12.0)
        self.assertEqual(self.tp.delay_a, 1.5)
        self.assertEqual(self.tp.delay_b, 2.0)
        self.assertEqual(self.tp.total_cycles, 10)

    def test_start_and_pause_stop(self):
        self.tp._start_task()
        self.assertEqual(self.tp.state, "MOVING_TO_POS")
        self.assertEqual(self.tp.app.cfg.max_vel, self.tp.speed_val)
        self.assertEqual(self.tp.app.cfg.max_acc, self.tp.accel_val)

        # Toggle pause
        self.tp._toggle_pause()
        self.assertEqual(self.tp.state, "PAUSED")

        # Toggle resume
        self.tp._toggle_pause()
        self.assertEqual(self.tp.state, "MOVING_TO_POS")

        # Stop task
        self.tp._stop_task()
        self.assertEqual(self.tp.state, "STOPPED")

    def test_per_waypoint_speed_and_accel(self):
        # Set Position 1 speed and accel
        self.tp.positions_data[0]["entry_speed"].delete(0, tk.END)
        self.tp.positions_data[0]["entry_speed"].insert(0, "2.5")
        self.tp.positions_data[0]["entry_accel"].delete(0, tk.END)
        self.tp.positions_data[0]["entry_accel"].insert(0, "6.0")

        # Set Position 2 speed and accel
        self.tp.positions_data[1]["entry_speed"].delete(0, tk.END)
        self.tp.positions_data[1]["entry_speed"].insert(0, "5.0")
        self.tp.positions_data[1]["entry_accel"].delete(0, tk.END)
        self.tp.positions_data[1]["entry_accel"].insert(0, "15.0")

        ok = self.tp._parse_params()
        self.assertTrue(ok)

        # Test move to Pos 1 sets Pos 1 limits
        self.tp._test_move_position(self.tp.positions_data[0])
        self.assertEqual(self.tp.app.cfg.max_vel, 2.5)
        self.assertEqual(self.tp.app.cfg.max_acc, 6.0)

        # Test move to Pos 2 sets Pos 2 limits
        self.tp._test_move_position(self.tp.positions_data[1])
        self.assertEqual(self.tp.app.cfg.max_vel, 5.0)
        self.assertEqual(self.tp.app.cfg.max_acc, 15.0)

    def test_has_arrived_detection(self):
        # Position (0, 350)
        sol = kin.ik(self.app.cfg, 0, 350, +1)
        self.app.backend.send_angles(*sol)
        # Should detect arrival within tolerance
        arrived = self.tp._has_arrived((0.0, 350.0), tol_mm=3.0)
        self.assertTrue(arrived)

        # Position far away
        far_arrived = self.tp._has_arrived((150.0, 350.0), tol_mm=3.0)
        self.assertFalse(far_arrived)

    def test_can_backend_speed_propagation(self):
        from unittest.mock import MagicMock
        from fivebar.backends import CanBackend
        
        can_be = CanBackend(self.app.cfg, is_monitor=False)
        can_be.connected = True
        can_be._is_robstride = True
        mock_bus = MagicMock()
        can_be._bus = mock_bus

        # Change speed and send move via send_angles (PP mode)
        self.app.cfg.run_mode = 1
        self.app.cfg.max_vel = 8.5
        self.app.cfg.max_acc = 20.0
        can_be.send_angles(1.0, 1.0)

        # Verify velocity_max and acceleration were passed to move_to_position_pp
        calls = mock_bus.move_to_position_pp.call_args_list
        self.assertEqual(len(calls), 2)
        self.assertEqual(calls[0].kwargs["velocity_max"], 8.5)
        self.assertEqual(calls[0].kwargs["acceleration"], 20.0)
        self.assertEqual(calls[1].kwargs["velocity_max"], 8.5)
        self.assertEqual(calls[1].kwargs["acceleration"], 20.0)

    def test_teach_pendant_z_manual_controls(self):
        # Set DOWN
        self.tp._set_z_down()
        self.assertTrue(self.app.z_ctrl.is_down)
        self.assertIn("DOWN", self.tp.lbl_tp_z_state.cget("text"))

        # Set UP
        self.tp._set_z_up()
        self.assertFalse(self.app.z_ctrl.is_down)
        self.assertIn("UP", self.tp.lbl_tp_z_state.cget("text"))

    def test_teach_pendant_waypoint_z_settings(self):
        # Initial positions have Z set
        self.assertEqual(self.tp.positions_data[0]["z_var"].get(), "UP")
        self.assertEqual(self.tp.positions_data[1]["z_var"].get(), "DOWN")

        # Actuate waypoint 2 Z (DOWN)
        self.tp._actuate_waypoint_z(self.tp.positions_data[1])
        self.assertTrue(self.app.z_ctrl.is_down)

        # Actuate waypoint 1 Z (UP)
        self.tp._actuate_waypoint_z(self.tp.positions_data[0])
        self.assertFalse(self.app.z_ctrl.is_down)

        # Parse params includes Z
        ok = self.tp._parse_params()
        self.assertTrue(ok)
        self.assertEqual(self.tp.parsed_positions[0]["z"], "UP")
        self.assertEqual(self.tp.parsed_positions[1]["z"], "DOWN")


if __name__ == "__main__":
    unittest.main()

