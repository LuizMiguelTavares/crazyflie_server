"""Offline protocol/state tests. Run: python3 -m unittest discover -s tests -v."""
import ast
import math
from pathlib import Path
import threading
import unittest
from types import SimpleNamespace as NS
from unittest.mock import Mock

ROOT = Path(__file__).resolve().parents[1]


def response(success, message):
    return NS(success=success, message=message)


def twist(vz=0, roll=0, pitch=0, yaw=0):
    return NS(linear=NS(z=vz), angular=NS(x=roll, y=pitch, z=yaw))


def load_class(filename, name, extra=None):
    # Exercise the actual class bodies without requiring ROS or a radio driver.
    tree = ast.parse((ROOT / 'scripts' / filename).read_text())
    cls = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == name)
    env = dict(math=math, threading=threading, Twist=twist,
               TriggerResponse=response, SetBoolResponse=response, rospy=Mock())
    env.update(extra or {})
    exec(compile(ast.Module(body=[cls], type_ignores=[]), filename, 'exec'), env)
    return env[name], env


Server, SERVER_ENV = load_class('crazyflie_server.py', 'CrazyflieServer')


class ServerTests(unittest.TestCase):
    def setUp(self):
        self.s = Server.__new__(Server)
        self.s._hl_lock = threading.RLock()
        self.s._hl_generation = 0
        self.s._hl_timer = None
        self.s._hl_ready = True
        self.s.killed = False
        self.s.armed = True
        self.s.manual_z_velocity = True
        self.s.use_high_level = True
        self.s.use_body_rate = False
        self.s.hl_state = 'HOLD'
        self.s.cf_id = 7
        self.s.hl_land_height = 0
        self.s.hl_land_duration = 3
        self.s._cf = Mock()
        self.s._cf.param.values = {'flightmode': self.s._manual_flightmode()}
        self.s._send_emergency_stop = Mock()

    def test_no_manual_before_activation(self):
        for state in ('IDLE', 'TAKEOFF', 'HOLD', 'LAND'):
            self.s.hl_state = state
            self.s._hl_manual_cb(twist(1))
        self.s._cf.commander.send_setpoint.assert_not_called()
        self.s.hl_state = 'IDLE'
        self.assertFalse(self.s._hl_manual_srv(None).success)

    def test_manual_packet_mapping_and_clamp(self):
        self.assertTrue(self.s._hl_manual_srv(None).success)
        self.s._cf.commander.send_setpoint.assert_called_with(0, 0, 0, 32767)
        for vz, expected in [(-2, 0), (-1, 0), (0, 32767), (1, 65534), (2, 65534)]:
            self.s._hl_manual_cb(twist(vz, .1, -.2, .3))
            args = self.s._cf.commander.send_setpoint.call_args.args
            self.assertEqual(args[-1], expected)
            self.assertAlmostEqual(args[0], .1 * 57.2958)
            self.assertAlmostEqual(args[1], -.2 * 57.2958)
            self.assertAlmostEqual(args[2], -.3 * 57.2958)
        count = self.s._cf.commander.send_setpoint.call_count
        self.s._hl_manual_cb(twist(float('nan')))
        self.s._hl_manual_cb(twist(0, float('inf')))
        self.assertEqual(count, self.s._cf.commander.send_setpoint.call_count)

    def test_manual_button_is_idempotent(self):
        self.assertTrue(self.s._hl_manual_srv(None).success)
        self.s._cf.reset_mock()
        self.assertTrue(self.s._hl_manual_srv(None).success)
        self.s._cf.commander.send_setpoint.assert_not_called()

    def test_parameter_ack_required(self):
        self.s._cf.param.values['flightmode']['althold'] = 0
        self.assertFalse(self.s._hl_manual_srv(None).success)
        self.s._cf.commander.send_setpoint.assert_not_called()

    def test_land_blocks_commands_before_handoff(self):
        self.s._hl_manual_srv(None)
        self.s._cf.reset_mock()
        def release():
            self.assertEqual(self.s.hl_state, 'LAND')
            self.s._hl_manual_cb(twist(1))
        self.s._cf.commander.send_notify_setpoint_stop.side_effect = release
        self.assertTrue(self.s._hl_land_srv(None).success)
        calls = self.s._cf.mock_calls
        self.assertEqual(calls[0][0], 'commander.send_notify_setpoint_stop')
        self.assertEqual(calls[1][0], 'high_level_commander.land')
        self.s._hl_manual_cb(twist(1))
        self.s._cf.commander.send_setpoint.assert_not_called()
        self.assertFalse(self.s._hl_manual_srv(None).success)
        self.s._hl_finish_land()
        self.assertEqual(self.s.hl_state, 'IDLE')
        self.s._hl_manual_cb(twist(1))
        self.s._cf.commander.send_setpoint.assert_not_called()

    def test_land_failure_still_blocks_manual(self):
        self.s.hl_state = 'MANUAL'
        self.s._cf.high_level_commander.land.side_effect = RuntimeError('link error')
        self.assertFalse(self.s._hl_land_srv(None).success)
        self.assertEqual(self.s.hl_state, 'LAND')
        self.s._hl_manual_cb(twist(1))
        self.s._cf.commander.send_setpoint.assert_not_called()

    def test_kill_cancels_late_timer_and_manual(self):
        callback = Mock()
        self.s._hl_schedule(1, callback)
        timer_callback = SERVER_ENV['rospy'].Timer.call_args.args[1]
        self.s.kill()
        timer_callback(None)
        callback.assert_not_called()
        self.s._send_emergency_stop.assert_called_once_with(repeats=5)
        self.s._hl_manual_cb(twist(1))
        self.assertFalse(self.s._hl_manual_srv(None).success)
        self.assertFalse(self.s._hl_land_srv(None).success)
        self.s._cf.commander.send_setpoint.assert_not_called()

    def test_old_takeoff_timer_cannot_overwrite_land(self):
        self.s._hl_schedule(1, self.s._hl_hold)
        old_callback = SERVER_ENV['rospy'].Timer.call_args.args[1]
        self.s._hl_land_srv(None)
        old_callback(None)
        self.assertEqual(self.s.hl_state, 'LAND')


if __name__ == '__main__':
    unittest.main()
