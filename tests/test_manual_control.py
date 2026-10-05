"""Offline protocol/state tests. Run: python3 -m unittest discover -s tests -v."""
import ast
import math
from pathlib import Path
import threading
import time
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
    env = dict(math=math, threading=threading, time=time, Twist=twist,
               TriggerResponse=response, SetBoolResponse=response, rospy=Mock())
    env.update(extra or {})
    exec(compile(ast.Module(body=[cls], type_ignores=[]), filename, 'exec'), env)
    return env[name], env


Server, SERVER_ENV = load_class('crazyflie_server.py', 'CrazyflieServer')
Xbox, XBOX_ENV = load_class('crazyflie_xbox.py', 'CrazyflieXbox')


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
        self.s.hl_hold_duration = 2
        self.s._cf = Mock()
        self.s._cf.param.values = {'flightmode': self.s._manual_flightmode()}
        self.s._send_emergency_stop = Mock()
        self.s._diagnostics = Mock()
        self.s._failsafe_hold = False
        self.s._last_manual_cmd_at = None
        self.s._failsafe_started_at = None
        self.s.manual_cmd_timeout = .5
        self.s.failsafe_land_timeout = 5.0
        self.clock = NS(now=0.0)
        SERVER_ENV['time'] = NS(monotonic=lambda: self.clock.now)

    def tearDown(self):
        SERVER_ENV['time'] = time

    def test_disabled_thrust_base_override_never_writes_or_stores(self):
        self.s.thrust_base_override = None
        self.s._hl_ready = False
        self.s._setup_logs = Mock()
        self.s._init_hl('radio://test')
        self.assertTrue(self.s._hl_ready)
        written = [call.args[0] for call in self.s._cf.param.set_value.call_args_list]
        self.assertNotIn('posCtlPid.thrustBase', written)
        self.s._cf.param.persistent_store.assert_not_called()

    def test_thrust_base_is_stored_only_after_matching_value_and_verified(self):
        self.s.thrust_base_override = 28000
        self.s._hl_ready = False
        self.s._setup_logs = Mock()
        self.s._init_hl('radio://test')
        self.assertFalse(self.s._hl_ready)
        self.assertFalse(self.s._hl_takeoff_srv(None).success)
        self.s._cf.param.set_value.assert_any_call('posCtlPid.thrustBase', 28000)
        self.s._cf.param.persistent_store.assert_not_called()

        updated = self.s._cf.param.add_update_callback.call_args.kwargs['cb']
        updated('posCtlPid.thrustBase', '28000')
        stored = self.s._cf.param.persistent_store.call_args.args[1]
        self.assertFalse(self.s._hl_ready)
        stored('posCtlPid.thrustBase', True)
        readback = self.s._cf.param.persistent_get_state.call_args.args[1]
        readback('posCtlPid.thrustBase', NS(is_stored=True, stored_value=28000))
        self.assertTrue(self.s._hl_ready)
        self.s._cf.param.persistent_store.assert_called_once()
        self.s._cf.param.persistent_get_state.assert_called_once()

    def test_thrust_base_mismatch_or_store_failure_keeps_takeoff_blocked(self):
        self.s.thrust_base_override = 28000
        self.s._hl_ready = False
        self.s._persist_thrust_base_override()
        updated = self.s._cf.param.add_update_callback.call_args.kwargs['cb']
        updated('posCtlPid.thrustBase', '36000')
        self.s._cf.param.persistent_store.assert_not_called()
        self.assertFalse(self.s._hl_ready)

        self.s._cf.reset_mock()
        self.s._persist_thrust_base_override()
        updated = self.s._cf.param.add_update_callback.call_args.kwargs['cb']
        updated('posCtlPid.thrustBase', '28000')
        stored = self.s._cf.param.persistent_store.call_args.args[1]
        stored('posCtlPid.thrustBase', False)
        self.s._cf.param.persistent_get_state.assert_not_called()
        self.assertFalse(self.s._hl_ready)

    def test_thrust_base_persistent_readback_and_disconnect_guard(self):
        self.s.thrust_base_override = 28000
        self.s._hl_ready = False
        self.s._persist_thrust_base_override()
        updated = self.s._cf.param.add_update_callback.call_args.kwargs['cb']
        updated('posCtlPid.thrustBase', '28000')
        stored = self.s._cf.param.persistent_store.call_args.args[1]
        stored('posCtlPid.thrustBase', True)
        readback = self.s._cf.param.persistent_get_state.call_args.args[1]
        readback('posCtlPid.thrustBase', NS(is_stored=True, stored_value=36000))
        self.assertFalse(self.s._hl_ready)
        self.s._hl_generation += 1  # disconnect invalidates late replies
        readback('posCtlPid.thrustBase', NS(is_stored=True, stored_value=28000))
        self.assertFalse(self.s._hl_ready)

    def test_watchdog_accepts_zero_and_ignores_invalid_command(self):
        self.assertTrue(self.s._hl_manual_srv(None).success)
        self.clock.now = .4
        self.s._hl_manual_cb(twist(0))
        self.clock.now = .8
        self.s._hl_watchdog_cb(None)
        self.assertEqual(self.s.hl_state, 'MANUAL')
        self.s._hl_manual_cb(twist(float('nan')))
        self.clock.now = .91
        self.s._hl_watchdog_cb(None)
        self.assertEqual(self.s.hl_state, 'HOLD')
        self.assertTrue(self.s._failsafe_hold)
        self.s._cf.high_level_commander.go_to.assert_called_once()
        self.s._diagnostics.emit.assert_any_call('failsafe', action='hold',
                                                reason='cmd_vel_timeout', handoff_success=True, state='HOLD')

    def test_failsafe_recovers_using_existing_manual_handoff(self):
        self.s._hl_manual_srv(None)
        self.clock.now = .5
        self.s._hl_watchdog_cb(None)
        self.assertTrue(self.s._failsafe_hold)
        self.s._cf.commander.send_setpoint.reset_mock()
        self.clock.now = 1.0
        self.s._hl_manual_cb(twist(.3))
        self.assertEqual(self.s.hl_state, 'MANUAL')
        self.assertFalse(self.s._failsafe_hold)
        self.assertIsNone(self.s._failsafe_started_at)
        self.assertEqual(self.s._cf.commander.send_setpoint.call_count, 2)
        self.s._cf.commander.send_setpoint.assert_any_call(0, 0, 0, 32767)
        self.s._diagnostics.emit.assert_any_call('failsafe', action='recovered', state='MANUAL')
        self.clock.now = 5.6
        self.s._hl_watchdog_cb(None)
        self.assertEqual(self.s.hl_state, 'HOLD')  # a new cmd_vel timeout, not old LAND

    def test_failsafe_lands_and_blocks_late_commands(self):
        self.s._hl_manual_srv(None)
        self.clock.now = .5
        self.s._hl_watchdog_cb(None)
        self.s._cf.commander.send_setpoint.reset_mock()
        self.clock.now = 5.5
        self.s._hl_watchdog_cb(None)
        self.assertEqual(self.s.hl_state, 'LAND')
        self.assertFalse(self.s._failsafe_hold)
        self.s._cf.high_level_commander.land.assert_called_once()
        self.s._hl_manual_cb(twist(1))
        self.s._cf.commander.send_setpoint.assert_not_called()
        self.s._diagnostics.emit.assert_any_call('failsafe', action='land',
                                                reason='cmd_vel_timeout', state='HOLD')

    def test_cmd_at_land_deadline_cannot_recover_manual(self):
        self.s._hl_manual_srv(None)
        self.clock.now = .5
        self.s._hl_watchdog_cb(None)
        self.s._cf.commander.send_setpoint.reset_mock()
        self.clock.now = 5.5
        self.s._hl_manual_cb(twist(1))
        self.assertEqual(self.s.hl_state, 'LAND')
        self.s._cf.commander.send_setpoint.assert_not_called()
        self.s._cf.high_level_commander.land.assert_called_once()

    def test_failed_hold_handoff_still_starts_land_countdown(self):
        self.s._hl_manual_srv(None)
        self.s._cf.high_level_commander.go_to.side_effect = RuntimeError('link error')
        self.clock.now = .5
        self.s._hl_watchdog_cb(None)
        self.assertEqual(self.s.hl_state, 'HOLD')
        self.assertTrue(self.s._failsafe_hold)
        self.s._diagnostics.emit.assert_any_call('failsafe', action='hold',
                                                reason='cmd_vel_timeout', handoff_success=False, state='HOLD')
        self.clock.now = 5.5
        self.s._hl_watchdog_cb(None)
        self.s._cf.high_level_commander.land.assert_called_once()

    def test_manual_hold_does_not_recover_or_land_automatically(self):
        self.s._hl_manual_srv(None)
        self.assertTrue(self.s._hl_toggle_manual_srv(None).success)
        self.clock.now = 10.0
        self.s._hl_manual_cb(twist(1))
        self.s._hl_watchdog_cb(None)
        self.assertEqual(self.s.hl_state, 'HOLD')
        self.assertFalse(self.s._failsafe_hold)
        self.s._cf.high_level_commander.land.assert_not_called()

    def test_explicit_land_and_kill_preempt_failsafe(self):
        self.s._hl_manual_srv(None)
        self.clock.now = .5
        self.s._hl_watchdog_cb(None)
        self.assertTrue(self.s._hl_land_srv(None).success)
        self.clock.now = 10.0
        self.s._hl_watchdog_cb(None)
        self.s._hl_manual_cb(twist(1))
        self.s._cf.high_level_commander.land.assert_called_once()
        self.s._cf.commander.send_setpoint.assert_called_once_with(0, 0, 0, 32767)

        self.s.hl_state = 'HOLD'
        self.s._failsafe_hold = True
        self.s.kill()
        self.s._hl_watchdog_cb(None)
        self.s._hl_manual_cb(twist(1))
        self.s._cf.high_level_commander.land.assert_called_once()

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

    def test_toggle_repeats_and_handoff_blocks_manual_before_release(self):
        for _ in range(3):
            result = self.s._hl_toggle_manual_srv(None)
            self.assertTrue(result.success)
            self.assertEqual(result.message, 'MANUAL')
            self.s._cf.reset_mock()
            def release():
                self.assertEqual(self.s.hl_state, 'HOLD')
                self.s._hl_manual_cb(twist(1, .1))
            self.s._cf.commander.send_notify_setpoint_stop.side_effect = release
            result = self.s._hl_toggle_manual_srv(None)
            self.assertTrue(result.success)
            self.assertEqual(result.message, 'HOLD')
            self.s._cf.commander.send_setpoint.assert_not_called()
            self.s._cf.commander.send_stop_setpoint.assert_not_called()
            self.s._cf.high_level_commander.stop.assert_not_called()
            self.s._cf.high_level_commander.go_to.assert_called_once_with(
                0, 0, 0, 0, 2, relative=True, linear=False)
            calls = self.s._cf.mock_calls
            self.assertEqual(calls[0][0], 'commander.send_notify_setpoint_stop')
            self.assertEqual(calls[1][0], 'high_level_commander.go_to')
            self.s._cf.reset_mock()

    def test_toggle_ignored_outside_flight_modes(self):
        for state in ('IDLE', 'TAKEOFF', 'LAND', 'KILLED'):
            self.s.hl_state = state
            self.assertFalse(self.s._hl_toggle_manual_srv(None).success)
        self.s.hl_state = 'MANUAL'
        self.s.killed = True
        self.assertFalse(self.s._hl_toggle_manual_srv(None).success)
        self.s._cf.commander.send_setpoint.assert_not_called()
        self.s._cf.high_level_commander.go_to.assert_not_called()

    def test_land_and_kill_preempt_hlc_settling(self):
        self.s.hl_state = 'MANUAL'
        self.s._hl_toggle_manual_srv(None)
        self.assertTrue(self.s._hl_land_srv(None).success)
        self.assertFalse(self.s._hl_toggle_manual_srv(None).success)
        self.s.kill()
        self.assertFalse(self.s._hl_toggle_manual_srv(None).success)
        self.s._cf.high_level_commander.go_to.assert_called_once()

    def test_handoff_error_keeps_manual_blocked(self):
        self.s.hl_state = 'MANUAL'
        self.s._cf.high_level_commander.go_to.side_effect = RuntimeError('link error')
        self.assertFalse(self.s._hl_toggle_manual_srv(None).success)
        self.s._hl_manual_cb(twist(1))
        self.s._cf.commander.send_setpoint.assert_not_called()


class XboxTests(unittest.TestCase):
    def setUp(self):
        self.x = Xbox.__new__(Xbox)
        self.x.lock = threading.RLock()
        self.x.manual = False
        self.x.toggle_pending = False
        self.x.generation = 0
        self.x.previous_buttons = set()
        self.x.command = twist()
        self.x.deadzone = .1
        self.x.axes = {n: {'index': i, 'sign': 1} for i, n in enumerate(('roll', 'pitch', 'yaw', 'vz'))}
        self.x.buttons = {'toggle': 0, 'land': 1, 'kill': 2}
        self.x.limits = dict(roll=math.radians(10), pitch=math.radians(10), yaw=math.radians(30), vz=1)
        self.x.publisher = Mock()
        self.x.services = {n: Mock(return_value=response(True, 'MANUAL')) for n in self.x.buttons}

    def test_no_publish_until_successful_manual(self):
        self.x.publish(None)
        self.x.publisher.publish.assert_not_called()
        self.x.request('toggle', 0)
        self.x.publish(None)
        self.x.publisher.publish.assert_called_once()

    def test_late_manual_reply_does_not_reenable(self):
        def late_reply():
            self.x.generation += 1  # B/X arrived while the A service was running
            self.x.manual = False
            return response(True, 'MANUAL')
        self.x.services['toggle'].side_effect = late_reply
        self.x.request('toggle', 0)
        self.assertFalse(self.x.manual)

    def test_edges_priority_deadzone_and_limits(self):
        # Run button workers synchronously to make the test deterministic.
        fake_thread = Mock()
        fake_thread.Thread.side_effect = lambda target, args, daemon: NS(start=lambda: target(*args))
        original = XBOX_ENV['threading']
        XBOX_ENV['threading'] = fake_thread
        try:
            msg = NS(axes=[.05, 1, -1, 1], buttons=[1, 0, 0])
            self.x.on_joy(msg)
            self.x.on_joy(msg)
            self.x.services['toggle'].assert_called_once()
            self.assertEqual(self.x.command.angular.x, 0)
            self.assertAlmostEqual(self.x.command.angular.y, math.radians(10))
            self.assertAlmostEqual(self.x.command.angular.z, -math.radians(30))
            self.assertEqual(self.x.command.linear.z, 1)
            self.x.on_joy(NS(axes=msg.axes, buttons=[0, 0, 0]))
            self.x.on_joy(NS(axes=msg.axes, buttons=[1, 1, 1]))
            self.x.services['kill'].assert_called_once()
            self.x.services['land'].assert_not_called()
            self.assertFalse(self.x.manual)
        finally:
            XBOX_ENV['threading'] = original

    def test_hold_reply_stops_publication(self):
        self.x.services['toggle'].return_value = response(True, 'HOLD')
        self.x.manual = True
        self.x.request('toggle', 0)
        self.x.publish(None)
        self.assertFalse(self.x.manual)
        self.x.publisher.publish.assert_not_called()

    def test_pending_toggle_does_not_block_land_or_allow_duplicate_a(self):
        fake_thread = Mock()
        fake_thread.Thread.return_value.start = Mock()  # hold requests pending
        original = XBOX_ENV['threading']
        XBOX_ENV['threading'] = fake_thread
        try:
            self.x.manual = True
            self.x.on_joy(NS(axes=[0]*4, buttons=[1, 0, 0]))
            self.assertFalse(self.x.manual)
            self.assertTrue(self.x.toggle_pending)
            self.x.on_joy(NS(axes=[0]*4, buttons=[0, 0, 0]))
            self.x.on_joy(NS(axes=[0]*4, buttons=[1, 0, 0]))
            self.assertEqual(fake_thread.Thread.call_count, 1)
            self.x.on_joy(NS(axes=[0]*4, buttons=[1, 1, 0]))
            self.assertEqual(fake_thread.Thread.call_count, 2)
            self.assertEqual(fake_thread.Thread.call_args.kwargs['args'][0], 'land')
            self.x.request('toggle', 1)  # stale A worker after B
            self.x.services['toggle'].assert_not_called()
            self.assertFalse(self.x.toggle_pending)
        finally:
            XBOX_ENV['threading'] = original


if __name__ == '__main__':
    unittest.main()
