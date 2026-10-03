import importlib.util
import json
from pathlib import Path
import queue
import struct
import tempfile
from types import SimpleNamespace as NS
import unittest
from unittest.mock import Mock, patch

path = Path(__file__).resolve().parents[1] / 'scripts' / 'flight_diagnostics.py'
spec = importlib.util.spec_from_file_location('flight_diagnostics', path)
diag = importlib.util.module_from_spec(spec)
spec.loader.exec_module(diag)


class DiagnosticsTests(unittest.TestCase):
    def test_sessions_unique_and_drained(self):
        with tempfile.TemporaryDirectory() as root:
            first = diag.SessionWriter(root, 'cf7', {})
            second = diag.SessionWriter(root, 'cf7', {})
            self.assertNotEqual(first.path, second.path)
            for i in range(100):
                first.emit('sample', value=i)
            first.close()
            first.close()
            second.close()
            records = [json.loads(line) for line in (first.path/'events.jsonl').read_text().splitlines()]
            self.assertEqual([r['value'] for r in records], list(range(100)))
            self.assertEqual([r['seq'] for r in records], list(range(1, 101)))
            self.assertTrue(all('monotonic_ns' in r and 'unix_ns' in r for r in records))
            self.assertTrue(json.loads((first.path/'summary.json').read_text())['drained'])

    def test_overflow_drops_without_blocking(self):
        with tempfile.TemporaryDirectory() as root:
            writer = diag.SessionWriter(root, 'cf7', {})
            original = writer.queue.put_nowait
            writer.queue.put_nowait = Mock(side_effect=queue.Full)
            writer.emit('sample')
            writer.queue.put_nowait = original
            writer.close()
            self.assertEqual(json.loads((writer.path/'summary.json').read_text())['dropped'], 1)

    def test_observer_preserves_result_exception_and_state(self):
        owner = NS(hl_state='HOLD')
        result = NS(success=True, message='MANUAL')
        def handoff(value):
            owner.hl_state = value
            return result
        owner.handoff = handoff
        events = Mock()
        diag.observe(owner, ['handoff'], events)
        self.assertIs(owner.handoff('MANUAL'), result)
        self.assertEqual(events.call_args_list[0].kwargs['state']['hl_state'], 'HOLD')
        self.assertEqual(events.call_args_list[1].kwargs['state']['hl_state'], 'MANUAL')
        owner.fail = Mock(side_effect=ValueError('test'))
        diag.observe(owner, ['fail'], events)
        with self.assertRaises(ValueError):
            owner.fail()

    def test_wire_packet_decoding_is_observational(self):
        capture = diag.FlightDiagnostics.__new__(diag.FlightDiagnostics)
        capture.server = NS(hl_state='MANUAL')
        capture.writer = Mock()
        packet = NS(port=3, channel=0, data=struct.pack('<fffH', 1, -2, 3, 32767))
        original = packet.data
        capture.packet(packet)
        fields = capture.writer.emit.call_args.kwargs
        self.assertEqual(fields['rpyt_wire']['althold_vz'], 0)
        self.assertEqual(fields['hex'], original.hex())
        self.assertEqual(packet.data, original)
        capture.writer.emit.side_effect = OSError('disk')
        capture.packet(packet)  # diagnostics never raises into cflib send_lock

    def test_xy_log_budget_and_ack_configuration(self):
        configs = []
        class Log:
            def __init__(self, name, period):
                self.name, self.period, self.variables = name, period, []
                self.data_received_cb = Mock()
                self.error_cb = Mock()
                self.started_cb = Mock()
                self.start = Mock()
                configs.append(self)
            def add_variable(self, name, dtype):
                self.variables.append((name, dtype))
        capture = diag.FlightDiagnostics.__new__(diag.FlightDiagnostics)
        capture.writer = Mock()
        capture.started = False
        capture.period = 20
        capture.logs = []
        capture.server = NS(_cf=Mock())
        capture.server._cf.param.values = {}
        with patch.dict('sys.modules', {'rospy': Mock(), 'cflib.crazyflie.log': NS(LogConfig=Log)}):
            capture.start()
        self.assertEqual(len(configs), 9)
        self.assertTrue(all(len(c.variables) * 4 <= 26 for c in configs))
        self.assertEqual(sum(1000/c.period for c in configs), 210)
        periods = {c.name: c.period for c in configs}
        self.assertEqual(periods['diag_vertical'], 20)
        self.assertEqual(periods['diag_flow'], 50)
        self.assertEqual(periods['diag_xy_uncertainty'], 100)
        requested = [c for c in capture.writer.emit.call_args_list if c.args[0] == 'log_requested']
        self.assertEqual(len(requested), 9)
        self.assertTrue(all(c.kwargs['period_ms'] == periods[c.kwargs['block']] for c in requested))


if __name__ == '__main__':
    unittest.main()
