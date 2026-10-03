#!/usr/bin/env python3
"""Optional, observational flight capture. Never sends control or parameter writes."""
import functools
import json
import os
from pathlib import Path
import queue
import socket
import struct
import threading
import time
import uuid


def stamp():
    return dict(unix_ns=time.time_ns(), monotonic_ns=time.monotonic_ns())


class SessionWriter:
    def __init__(self, root, name, metadata):
        self.path = Path(root).expanduser() / (time.strftime('%Y%m%dT%H%M%S') + '_' + name + '_' + uuid.uuid4().hex[:12])
        self.path.mkdir(parents=True, exist_ok=False)
        self.queue = queue.Queue(maxsize=20000)
        self.dropped = 0
        self.error = None
        self.closed = False
        self.lock = threading.Lock()
        self.sequence = 0
        self.done = threading.Event()
        self.file = (self.path / 'events.jsonl').open('x', buffering=65536)
        metadata.update(host=socket.gethostname(), pid=os.getpid(), schema=1, **stamp())
        (self.path / 'metadata.json').write_text(json.dumps(metadata, indent=2))
        self.thread = threading.Thread(target=self._write, daemon=True)
        self.thread.start()

    def emit(self, kind, **data):
        # No disk access or waiting for queue capacity in callers.
        with self.lock:
            if self.closed or self.error:
                return
            self.sequence += 1
            event = dict(kind=kind, seq=self.sequence, **stamp(), **data)
            try:
                self.queue.put_nowait(event)
            except queue.Full:
                self.dropped += 1

    def _write(self):
        try:
            flushed = time.monotonic()
            while not self.done.is_set() or not self.queue.empty():
                try:
                    event = self.queue.get(timeout=.1)
                    self.file.write(json.dumps(event, allow_nan=True) + '\n')
                except queue.Empty:
                    pass
                if time.monotonic() - flushed >= 1:
                    self.file.flush()
                    flushed = time.monotonic()
        except Exception as exc:
            self.error = repr(exc)
            import rospy
            rospy.logerr('Flight diagnostic writer failed: %s', self.error)
        finally:
            self.file.close()

    def close(self):
        with self.lock:
            if self.closed:
                return
            self.closed = True
            self.done.set()
        self.thread.join(timeout=5)
        (self.path / 'summary.json').write_text(json.dumps(dict(
            dropped=self.dropped, error=self.error, last_seq=self.sequence,
            drained=not self.thread.is_alive(), queued=self.queue.qsize()), indent=2))


def state(owner):
    return {k: getattr(owner, k, None) for k in
            ('hl_state', 'killed', 'armed', '_hl_ready', '_hl_generation',
             'manual', 'generation', 'toggle_pending')}


def observe(owner, names, emit):
    """Record method boundaries without replacing any control decisions."""
    for name in names:
        original = getattr(owner, name)
        def wrapper(*args, _original=original, _name=name, **kwargs):
            detail = {}
            if args and hasattr(args[0], 'angular'):
                m = args[0]
                detail['twist'] = dict(vz=m.linear.z, roll=m.angular.x,
                                       pitch=m.angular.y, yaw=m.angular.z)
            elif args and isinstance(args[0], str):
                detail['argument'] = args[0]
            emit('call', method=_name, phase='enter', state=state(owner), **detail)
            try:
                result = _original(*args, **kwargs)
            except Exception as exc:
                emit('call', method=_name, phase='error', state=state(owner), error=repr(exc))
                raise
            response = dict(success=result.success, message=result.message) if hasattr(result, 'success') else None
            emit('call', method=_name, phase='exit', state=state(owner), response=response)
            return result
        setattr(owner, name, functools.wraps(original)(wrapper))


class FlightDiagnostics:
    def __init__(self, server):
        import rospy
        from std_msgs.msg import String
        self.server = server
        self.writer = None
        self.logs = []
        self.started = False
        if not server.use_high_level or not rospy.get_param('~diagnostics_enabled', True):
            return
        try:
            self.period = int(rospy.get_param('~diagnostics_period_ms', 20))
            if self.period < 10 or self.period % 10:
                raise ValueError('diagnostics_period_ms must be a positive multiple of 10')
            self.writer = SessionWriter(rospy.get_param('~diagnostics_directory', '~/.ros/crazyflie_sessions'),
                                        'cf%d' % server.cf_id, dict(cf_id=server.cf_id, ros_params=rospy.get_param('~', {})))
            observe(server, ('_hl_takeoff_srv', '_hl_start_takeoff', '_hl_hold', '_hl_manual_srv',
                             '_hl_toggle_manual_srv', '_hl_manual_cb', '_hl_land_srv', '_hl_finish_land',
                             'kill', '_reset_kill_srv', '_disconnected', '_conn_lost'), self.emit)
            server._cf.packet_sent.add_callback(self.packet)
            server._cf.param.add_update_callback(
                group="posCtlPid", name="thrustBase",
                cb=lambda name, value: self.emit("parameter_update", name=name, value=value))
            self.subscriber = rospy.Subscriber(server.ns + '/diagnostics/events', String,
                                                self.joystick, queue_size=200)
            rospy.loginfo('Flight diagnostics: %s', self.writer.path)
        except Exception as exc:
            rospy.logerr('Flight diagnostics unavailable: %s', exc)

    def emit(self, kind, **data):
        try:
            if self.writer:
                self.writer.emit(kind, **data)
        except Exception:
            # Instrumentation must never interrupt a flight command.
            pass

    def joystick(self, msg):
        try:
            self.emit('joystick', source=json.loads(msg.data))
        except Exception as exc:
            self.emit('diagnostic_error', error=repr(exc))

    def packet(self, packet):
        # Host-side handoff to cflib, NOT proof of firmware reception/execution.
        if packet.port not in (2, 3, 7, 8, 13):
            return
        try:
            self._packet(packet)
        except Exception:
            pass

    def _packet(self, packet):
        data = dict(port=int(packet.port), channel=int(packet.channel),
                    hex=bytes(packet.data).hex(), state=state(self.server))
        if packet.port == 3 and len(packet.data) == 14:
            roll, pitch, yaw, raw = struct.unpack('<fffH', packet.data)
            data['rpyt_wire'] = dict(roll_deg=roll, pitch_deg=pitch, yaw_rate_deg_s=yaw,
                                     raw_uint16=raw, althold_vz=(raw-32767)/32767)
        self.emit('crtp_sent', **data)

    def start(self):
        if not self.writer or self.started:
            return
        self.started = True
        import rospy
        from cflib.crazyflie.log import LogConfig
        cf = self.server._cf
        self.emit('parameters', values={g: dict(v) for g, v in cf.param.values.items()})
        blocks = {
            'vertical': ['stateEstimate.z', 'stateEstimate.vz', 'posCtl.targetVZ',
                         'posCtl.VZp', 'posCtl.VZi', 'controller.actuatorThrust'],
            'reference': ['ctrltarget.z', 'ctrltarget.vz', 'ctrltarget.az',
                          'ctrltarget.mode_z', 'posCtl.Zi', 'posCtl.VZd'],
            'context': ['stateEstimate.roll', 'stateEstimate.pitch', 'acc.z',
                        'pm.vbat', 'range.zrange', 'supervisor.info'],
            'motors': ['motor.m1', 'motor.m2', 'motor.m3', 'motor.m4',
                       'stabilizer.thrust', 'posCtl.VZff'],
            'xy_state': ['stateEstimate.x', 'stateEstimate.y', 'stateEstimate.vx',
                         'stateEstimate.vy', 'ctrltarget.mode_x', 'ctrltarget.mode_y'],
            'xy_control': ['ctrltarget.x', 'ctrltarget.y', 'posCtl.targetVX',
                           'posCtl.targetVY', 'controller.roll', 'controller.pitch'],
            'flow': ['motion.deltaX', 'motion.deltaY', 'motion.squal',
                     'motion.shutter', 'motion.motion', 'motion.outlierCount'],
            'xy_imu': ['stateEstimate.yaw', 'gyro.x', 'gyro.y',
                       'acc.x', 'acc.y', 'motion.std'],
            'xy_uncertainty': ['kalman.varPX', 'kalman.varPY', 'kalman.varX',
                               'kalman.varY', 'posCtl.VXi', 'posCtl.VYi'],
        }
        # Preserve 50 Hz vertical capture; 20 Hz resolves the observed ~0.8 Hz
        # horizontal oscillation. Slower auxiliary blocks keep radio load close
        # to the original capture (210 instead of 200 log packets/s by default).
        periods = {'context': 100, 'motors': 100, 'xy_state': 50,
                   'xy_control': 50, 'flow': 50, 'xy_imu': 50, 'xy_uncertainty': 100}
        for name, variables in blocks.items():
            try:
                period = max(self.period, periods.get(name, self.period))
                log = LogConfig('diag_' + name, period)
                available = []
                for variable in variables:
                    if cf.log.toc.get_element_by_complete_name(variable) is None:
                        self.emit('missing_variable', variable=variable)
                        rospy.logwarn('Diagnostic variable unavailable: %s', variable)
                    else:
                        log.add_variable(variable, 'float')
                        available.append(variable)
                if not available:
                    continue
                cf.log.add_config(log)
                log.data_received_cb.add_callback(lambda ts, data, lc: self.emit(
                    'telemetry', block=lc.name, cf_timestamp_ms=ts, values=dict(data), state=state(self.server)))
                log.error_cb.add_callback(lambda lc, msg: self.log_error(lc.name, msg))
                log.started_cb.add_callback(lambda lc, started: self.emit('log_started', block=lc.name, started=started))
                self.logs.append(log)
                log.start()
                self.emit('log_requested', block=log.name, period_ms=period, variables=available)
            except Exception as exc:
                self.log_error(name, repr(exc))

    def log_error(self, name, message):
        import rospy
        self.emit('log_error', block=name, error=message)
        rospy.logwarn('Diagnostic log %s: %s', name, message)

    def close(self):
        if self.writer:
            try:
                self.writer.close()
            except Exception as exc:
                import rospy
                rospy.logerr('Diagnostic close failed: %s', exc)


class JoyDiagnostics:
    def __init__(self, owner):
        import rospy
        from std_msgs.msg import String
        self.seq = 0
        self.lock = threading.Lock()
        self.owner = owner
        if not rospy.get_param('~diagnostics_enabled', True):
            return
        self.publisher = rospy.Publisher(rospy.get_param('~diagnostics_topic', 'diagnostics/events'),
                                         String, queue_size=200, latch=True)
        self.emit('configuration', params=rospy.get_param('~', {}), host=socket.gethostname())
        observe(owner, ('request',), self.emit)
        original = owner.on_joy
        def on_joy(msg):
            pressed = {i for i, value in enumerate(msg.buttons) if value}
            edges = pressed - owner.previous_buttons
            if edges:
                self.emit('button_edges', indices=sorted(edges), buttons=list(msg.buttons),
                          axes=list(msg.axes), joy_stamp=msg.header.stamp.to_sec(), state=state(owner))
            return original(msg)
        owner.on_joy = on_joy

    def emit(self, kind, **data):
        try:
            with self.lock:
                self.seq += 1
                self.publisher.publish(json.dumps(dict(kind=kind, source_seq=self.seq, **stamp(), **data)))
        except Exception:
            pass
