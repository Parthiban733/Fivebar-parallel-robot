"""
Unit tests for the Pen Writer and Vector Text Plotting engine.
"""
import unittest
import math
from fivebar.config import default_config
from fivebar import kinematics as kin
from fivebar import collision as col
from fivebar.pen_writer import FONT, text_to_strokes, interpolate_stroke_dense


class TestPenWriter(unittest.TestCase):
    def test_font_definitions(self):
        """Verify all alphanumeric characters have valid stroke geometry."""
        chars_to_test = "ABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789 -+.!?:/"
        for ch in chars_to_test:
            self.assertIn(ch, FONT, f"Character '{ch}' missing from font dictionary.")
            w_factor, strokes = FONT[ch]
            self.assertGreater(w_factor, 0.0, f"Character '{ch}' width factor must be > 0.")
            if ch != ' ':
                self.assertGreater(len(strokes), 0, f"Character '{ch}' must have at least one stroke.")
                for stroke in strokes:
                    self.assertGreaterEqual(len(stroke), 2, f"Stroke in '{ch}' must have >= 2 points.")

    def test_text_to_strokes_transformation(self):
        """Verify text is correctly scaled and positioned at given origin."""
        origin = (0.0, 300.0)
        h = 20.0
        strokes = text_to_strokes("HELLO", origin, letter_height=h)
        self.assertGreater(len(strokes), 0)

        # Check that Y coordinates are bounded within [y0, y0 + h]
        all_y = [pt[1] for s in strokes for pt in s]
        self.assertAlmostEqual(min(all_y), 300.0, delta=1.0)
        self.assertAlmostEqual(max(all_y), 320.0, delta=1.0)

        # Check that X coordinates advance from x0 to the right
        all_x = [pt[0] for s in strokes for pt in s]
        self.assertGreaterEqual(min(all_x), 0.0)
        self.assertGreater(max(all_x), 50.0)

    def test_dense_interpolation(self):
        """Verify dense interpolation generates points with spacing <= max_step_mm."""
        stroke = [(0.0, 0.0), (10.0, 0.0), (10.0, 10.0)]
        dense = interpolate_stroke_dense(stroke, max_step_mm=1.0)
        self.assertGreater(len(dense), 20)
        for i in range(len(dense) - 1):
            d = math.hypot(dense[i+1][0] - dense[i][0], dense[i+1][1] - dense[i][1])
            self.assertLessEqual(d, 1.05)

    def test_sweet_spot_reachability_and_safety(self):
        """Verify that writing in the sweet spot (0, 300) mm has valid IK and zero collision."""
        cfg = default_config()
        strokes = text_to_strokes("ROBOT", (0.0, 300.0), letter_height=25.0)
        all_pts = [pt for s in strokes for pt in s]

        for pt in all_pts:
            sol = kin.ik(cfg, pt[0], pt[1], assembly=+1)
            self.assertIsNotNone(sol, f"Point {pt} should be kinematically reachable.")
            rep = col.check_angles(cfg, sol[0], sol[1], assembly=+1)
            self.assertTrue(rep.ok, f"Point {pt} should be collision free: {rep.reason}")


class TestPenWriterGUI(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        import tkinter as tk
        cls.root = tk.Tk()
        cls.root.withdraw()

    @classmethod
    def tearDownClass(cls):
        cls.root.destroy()

    def setUp(self):
        import tkinter as tk
        from fivebar.backends import SimBackend
        from fivebar.command import CommandManager
        from fivebar.pen_writer import PenWriterWindow
        from fivebar.z_controller import ZController

        class MockApp:
            def __init__(self, root):
                self.root = root
                self.cfg = default_config()
                start = kin.ik(self.cfg, 0, 350, +1) or (math.pi/2, math.pi/2)
                self.backend = SimBackend(self.cfg, start=start)
                self.cmd = CommandManager(self.cfg, self.backend)
                self.z_ctrl = ZController(port=None)
                self.canvas = tk.Canvas(root)
                self.mode_var = tk.StringVar(value="SIM")

            def w2s(self, x, y):
                return (x + 200, y + 200)

            def _estop(self):
                pass

        self.app = MockApp(self.root)
        self.win = PenWriterWindow(self.app)

    def tearDown(self):
        if self.win.winfo_exists():
            self.win._on_close()

    def test_set_origin_to_current_position(self):
        # Current robot end effector is (0, 350)
        self.win.entry_ox.delete(0, "end")
        self.win.entry_ox.insert(0, "999")
        self.win.entry_oy.delete(0, "end")
        self.win.entry_oy.insert(0, "999")

        # Click Set to Current Position button
        self.win._set_origin_to_current()

        # Origin entries should now match robot's current position (0.0, 350.0)
        self.assertAlmostEqual(float(self.win.entry_ox.get()), 0.0, delta=1.0)
        self.assertAlmostEqual(float(self.win.entry_oy.get()), 350.0, delta=1.0)

    def test_pen_writer_z_controls(self):
        # Manual down
        self.win._pen_down_manual()
        self.assertTrue(self.app.z_ctrl.is_down)
        self.assertIn("DOWN", self.win.lbl_z_status.cget("text"))

        # Manual up
        self.win._pen_up_manual()
        self.assertFalse(self.app.z_ctrl.is_down)
        self.assertIn("UP", self.win.lbl_z_status.cget("text"))


if __name__ == "__main__":
    unittest.main()
