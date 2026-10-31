"""
Unit tests for Teensy 4.1 Pneumatic Cylinder Z Controller.
"""
import unittest
from unittest.mock import MagicMock
from fivebar.z_controller import ZController


class TestZController(unittest.TestCase):
    def setUp(self):
        # Create ZController in simulation mode (port None)
        self.zc = ZController(port=None)

    def tearDown(self):
        self.zc.close()

    def test_initial_state(self):
        self.assertFalse(self.zc.is_down)
        self.assertTrue(self.zc.is_up)
        self.assertEqual(self.zc.state_str, "UP")

    def test_pen_up_and_down(self):
        # Test pen down
        self.zc.pen_down()
        self.assertTrue(self.zc.is_down)
        self.assertFalse(self.zc.is_up)
        self.assertEqual(self.zc.state_str, "DOWN")

        # Test pen up
        self.zc.pen_up()
        self.assertFalse(self.zc.is_down)
        self.assertTrue(self.zc.is_up)
        self.assertEqual(self.zc.state_str, "UP")

    def test_toggle(self):
        self.assertFalse(self.zc.is_down)
        self.zc.toggle()
        self.assertTrue(self.zc.is_down)
        self.zc.toggle()
        self.assertFalse(self.zc.is_down)

    def test_set_z_various_inputs(self):
        # String commands
        self.zc.set_z("DOWN")
        self.assertTrue(self.zc.is_down)
        self.zc.set_z("UP")
        self.assertFalse(self.zc.is_down)

        self.zc.set_z("0")  # 0 -> DOWN
        self.assertTrue(self.zc.is_down)
        self.zc.set_z("1")  # 1 -> UP
        self.assertFalse(self.zc.is_down)

        # Boolean
        self.zc.set_z(True)  # True -> DOWN
        self.assertTrue(self.zc.is_down)
        self.zc.set_z(False) # False -> UP
        self.assertFalse(self.zc.is_down)

        # Numbers: <= 0 is DOWN, > 0 is UP
        self.zc.set_z(-5.0)
        self.assertTrue(self.zc.is_down)
        self.zc.set_z(10.0)
        self.assertFalse(self.zc.is_down)

    def test_listeners(self):
        events = []
        callback = lambda is_down, state: events.append((is_down, state))
        self.zc.add_listener(callback)

        self.zc.pen_down()
        self.assertEqual(events[-1], (True, "DOWN"))

        self.zc.pen_up()
        self.assertEqual(events[-1], (False, "UP"))

        self.zc.remove_listener(callback)
        self.zc.pen_down()
        self.assertEqual(len(events), 2)  # No new event after removal

    def test_serial_mock_commands(self):
        mock_ser = MagicMock()
        mock_ser.is_open = True
        self.zc.ser = mock_ser
        self.zc.connected = True

        self.zc.pen_down()
        mock_ser.write.assert_called_with(b"Z DOWN\n")

        self.zc.pen_up()
        mock_ser.write.assert_called_with(b"Z UP\n")

        self.zc.estop()
        mock_ser.write.assert_called_with(b"ESTOP\n")

    def test_valve_commands(self):
        mock_ser = MagicMock()
        mock_ser.is_open = True
        self.zc.ser = mock_ser
        self.zc.connected = True

        self.assertFalse(self.zc.valve_is_open)

        # Explicit open valve
        self.zc.open_valve()
        self.assertTrue(self.zc.valve_is_open)
        mock_ser.write.assert_called_with(b"VALVE OPEN\n")

        # Explicit close valve
        self.zc.close_valve()
        self.assertFalse(self.zc.valve_is_open)
        mock_ser.write.assert_called_with(b"VALVE CLOSE\n")

        # Set specific angle
        self.zc.set_valve_angle(70)
        self.assertTrue(self.zc.valve_is_open)
        mock_ser.write.assert_called_with(b"VALVE 70\n")

        self.zc.set_valve_angle(130)
        self.assertFalse(self.zc.valve_is_open)
        mock_ser.write.assert_called_with(b"VALVE 130\n")


if __name__ == "__main__":
    unittest.main()
