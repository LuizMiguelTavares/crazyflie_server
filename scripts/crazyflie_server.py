#!/usr/bin/env python3

import time
import sys
import signal
import math
import threading
from flight_diagnostics import FlightDiagnostics

import rospy
from geometry_msgs.msg import Twist, Vector3Stamped, PoseStamped
from std_msgs.msg import Bool, Float32
from std_srvs.srv import SetBool, SetBoolResponse, Trigger, TriggerResponse

import cflib
from cflib.crazyflie import Crazyflie
from cflib.crazyflie.log import LogConfig
from cflib.utils import uri_helper

def id_to_uri(cf_id: int) -> str:
    """Return a radio URI given a numeric Crazyflie ID (1…8)."""
    table = {
        1: "radio://0/10/2M/E7E7E7E701",
        2: "radio://0/10/2M/E7E7E7E702",
        3: "radio://0/10/2M/E7E7E7E703",
        4: "radio://0/10/2M/E7E7E7E704",
        5: "radio://0/20/2M/E7E7E7E705",
        6: "radio://0/20/2M/E7E7E7E706",
        7: "radio://0/20/2M/E7E7E7E707",
        8: "radio://0/50/2M/E7E7E7E708",
        9: "radio://0/80/2M/E7E7E7E709",
    }
    if cf_id not in table:
        raise ValueError(f"Invalid Crazyflie ID {cf_id}")
    return table[cf_id]

class CrazyflieServer:
    def __init__(self, cf_id: int):
        self.ns = f"/cf{cf_id}"
        self.cf_id = cf_id

        # ---- parameters ----
        self.use_body_rate          = rospy.get_param("~use_body_rate", True)
        self.pos_LOG                = rospy.get_param("~pos_LOG", False)
        self.vel_LOG                = rospy.get_param("~vel_LOG", False)
        self.ang_LOG                = rospy.get_param("~ang_LOG", False)
        self.thrust_LOG             = rospy.get_param("~thrust_LOG", False)
        self.acc_LOG                = rospy.get_param("~acc_LOG", False)
        self.gyro_raw_LOG           = rospy.get_param("~gyro_raw_LOG", False)
        self.gyro_LOG               = rospy.get_param("~gyro_LOG", False)
        self.stabilizer_controller  = rospy.get_param("~stabilizer_controller", 1) # 1 = PID, 2 = Mellinger, 3 = INDI, 4 = Brescianini
        self.stabilizer_estimator   = rospy.get_param("~stabilizer_estimator", 2)  # 1 = Complementary filter, 2 = EKF, 3 = unscented Kalman filter
        self.use_z_velocity         = rospy.get_param("~use_z_velocity", False)
        self.use_high_level = rospy.get_param("~use_high_level", False)
        # Separate from the legacy mocap/copilot use_z_velocity option.
        self.manual_z_velocity = rospy.get_param("~manual_z_velocity", False)
        if self.manual_z_velocity and not self.use_high_level:
            raise ValueError("manual_z_velocity requires use_high_level")
        self._hl_lock = threading.RLock()
        self._hl_timer = None
        self._hl_generation = 0
        self._hl_ready = False
        self.hl_state = "IDLE"
        self._failsafe_hold = False
        self._last_manual_cmd_at = None
        self._failsafe_started_at = None
        self._hl_watchdog_timer = None
        # A value is applied only for an explicitly enabled Crazyflie ID.
        overrides = rospy.get_param("~thrust_base_overrides", {})
        if not isinstance(overrides, dict):
            raise ValueError("thrust_base_overrides must be a mapping by Crazyflie ID")
        override = overrides.get(str(cf_id), {})
        if not isinstance(override, dict):
            raise ValueError(f"thrust_base_overrides[{cf_id}] must be a mapping")
        enabled = override.get("enabled", False)
        if not isinstance(enabled, bool):
            raise ValueError(f"thrust_base_overrides[{cf_id}].enabled must be boolean")
        self.thrust_base_override = None
        if enabled:
            value = override.get("value")
            if isinstance(value, bool) or not isinstance(value, int) or not 0 < value <= 65535:
                raise ValueError(f"thrust_base_overrides[{cf_id}].value must be uint16 > 0")
            self.thrust_base_override = value
        if self.use_high_level:
            # Onboard PID + EKF for the first Flow Deck test.
            self.stabilizer_controller = 1
            self.stabilizer_estimator = 2
            self.hl_takeoff_height = float(rospy.get_param("~hl_takeoff_height", 0.5))
            self.hl_takeoff_duration = float(rospy.get_param("~hl_takeoff_duration", 3.0))
            self.hl_land_height = float(rospy.get_param("~hl_land_height", 0.0))
            self.hl_land_duration = float(rospy.get_param("~hl_land_duration", 3.0))
            self.hl_hold_duration = float(rospy.get_param("~hl_hold_duration", 2.0))
            if self.manual_z_velocity:
                self.manual_cmd_timeout = float(rospy.get_param("~manual_cmd_timeout", 0.5))
                self.failsafe_land_timeout = float(rospy.get_param("~failsafe_land_timeout", 5.0))
                if (not math.isfinite(self.manual_cmd_timeout) or self.manual_cmd_timeout <= 0
                        or not math.isfinite(self.failsafe_land_timeout) or self.failsafe_land_timeout <= 0):
                    raise ValueError("Invalid manual cmd_vel failsafe timeouts")
            values = (self.hl_takeoff_height, self.hl_takeoff_duration,
                      self.hl_land_height, self.hl_land_duration, self.hl_hold_duration)
            if (not all(math.isfinite(v) for v in values)
                    or not 0 <= self.hl_land_height < self.hl_takeoff_height
                    or min(self.hl_takeoff_duration, self.hl_land_duration, self.hl_hold_duration) <= 0):
                raise ValueError("Invalid HLC heights or durations")
        default_command_topic       = "_server_cmd_vel" if self.use_z_velocity and not self.use_high_level else "cmd_vel"
        self.command_topic          = rospy.get_param("~command_topic", default_command_topic)
        self.arm_service_name       = "_arm" if self.use_z_velocity else "arm"
        self.armed                  = False
        self.killed                 = False
                
        # ---- Crazyflie link ----
        cflib.crtp.init_drivers(enable_debug_driver=False)
        self._cf = Crazyflie()
        self._diagnostics = FlightDiagnostics(self)

        # callbacks
        self._cf.connected        .add_callback(self._connected)
        self._cf.disconnected     .add_callback(self._disconnected)
        self._cf.connection_failed.add_callback(self._conn_failed)
        self._cf.connection_lost  .add_callback(self._conn_lost)

        if self.use_high_level:
            self._cf.fully_connected.add_callback(self._init_hl)

        uri = uri_helper.uri_from_env(default=id_to_uri(cf_id))

        # ---- ROS pubs/subs ----
        def topic(name): return f"{self.ns}/{name}"

        if self.use_high_level:
            self.takeoff_srv = rospy.Service(topic("takeoff"), Trigger, self._hl_takeoff_srv)
            self.land_srv = rospy.Service(topic("land"), Trigger, self._hl_land_srv)
            if self.manual_z_velocity:
                self.manual_srv = rospy.Service(topic("manual"), Trigger, self._hl_manual_srv)
                self.toggle_manual_srv = rospy.Service(
                    topic("toggle_manual"), Trigger, self._hl_toggle_manual_srv)
                rospy.Subscriber(topic(self.command_topic), Twist, self._hl_manual_cb, queue_size=1)
        else:
            rospy.Subscriber(topic(self.command_topic), Twist, self._twist_cb)
            self.arm_srv = rospy.Service(topic(self.arm_service_name), SetBool, self._arm_srv)
        if not self.use_z_velocity and not self.use_high_level:
            rospy.loginfo(f"[cf{self.cf_id}] listening for commands on {topic(self.command_topic)}")
            rospy.loginfo(f"[cf{self.cf_id}] arm service available on {topic(self.arm_service_name)}")
        self.kill_srv = rospy.Service(topic("kill"), Trigger, self._kill_srv)
        self.reset_kill_srv = rospy.Service(topic("reset_kill"), Trigger, self._reset_kill_srv)

        if self.vel_LOG:             self.pub_vel          = rospy.Publisher(topic("crazyflieVel"),           Vector3Stamped, queue_size=10)
        if self.ang_LOG:             self.pub_ang          = rospy.Publisher(topic("crazyflieAng"),           Vector3Stamped, queue_size=10)
        if self.thrust_LOG:          self.pub_thrust       = rospy.Publisher(topic("crazyflieThrust"),        Vector3Stamped, queue_size=10)
        if self.acc_LOG:             self.pub_acc          = rospy.Publisher(topic("crazyflieAcc"),           Vector3Stamped, queue_size=10)
        if self.gyro_raw_LOG:        self.pub_gyro_raw     = rospy.Publisher(topic("crazyflieRawAngRate"),    Vector3Stamped, queue_size=10)
        if self.gyro_LOG:            self.pub_gyro         = rospy.Publisher(topic("crazyflieAngRate"),       Vector3Stamped, queue_size=10)
        if self.pos_LOG:             self.pub_pos          = rospy.Publisher(topic("crazyfliePos"),           Vector3Stamped, queue_size=10)

        self.pub_is_flying       = rospy.Publisher(topic("crazyflieIsFlying"),       Bool,           queue_size=10)
        self.pub_can_fly         = rospy.Publisher(topic("crazyflieCanFly"),         Bool,           queue_size=10)
        self.pub_z_range         = rospy.Publisher(topic("crazyflieZRange"),         Vector3Stamped, queue_size=10)
        self.pub_battery_voltage = rospy.Publisher(topic("crazyflieBatteryVoltage"), Float32,        queue_size=10)
        self.pub_battery_level   = rospy.Publisher(topic("crazyflieBatteryLevel"),   Float32,        queue_size=10)
        

        # flags to print “log started” once
        self._flags = {}
        self._cf.open_link(uri)
        if self.use_high_level and self.manual_z_velocity:
            self._hl_watchdog_timer = rospy.Timer(rospy.Duration(0.1), self._hl_watchdog_cb)
        # Unlock startup thrust protection only for the legacy command flow.
        if not self.use_high_level:
            self._cf.commander.send_setpoint(0, 0, 0, 0)

    # ───── connection callbacks ────────────────────────────────────────────────
    def _connected(self, uri):
        rospy.loginfo(f"[cf{self.cf_id}] connected on {uri}")
        if not self.use_high_level:
            rospy.Timer(rospy.Duration(2.0), self._init_cf, oneshot=True)

    def _init_hl(self, uri):
        # fully_connected: all parameter values have been downloaded.
        with self._hl_lock:
            try:
                self._cf.param.set_value("stabilizer.controller", 1)
                self._cf.param.set_value("stabilizer.estimator", 2)
                self._cf.param.set_value("motion.adaptive", 1)
                self._cf.param.set_value("velCtlPid.vxKp", 20)
                self._cf.param.set_value("velCtlPid.vyKp", 20)
                if self.manual_z_velocity:
                    for name, value in self._manual_flightmode().items():
                        self._cf.param.set_value("flightmode." + name, value)
                self._cf.high_level_commander.stop()
                self._cf.commander.send_notify_setpoint_stop()
                if self.thrust_base_override is None:
                    self._hl_ready = True
                    rospy.loginfo(f"[cf{self.cf_id}] HLC IDLE; use {self.ns}/takeoff and {self.ns}/land")
                else:
                    self._persist_thrust_base_override()
            except Exception as e:
                rospy.logerr(f"[cf{self.cf_id}] HLC initialization failed: {e}")
        # Existing telemetry only; no logs are used by this flight flow.
        self._setup_logs()

    def _persist_thrust_base_override(self):
        # Called only when this drone's override is enabled. cflib set_value is
        # asynchronous, so store only after the requested value is acknowledged.
        param = "posCtlPid.thrustBase"
        target = self.thrust_base_override
        generation = self._hl_generation
        awaiting_update = True

        def stored_state(name, result):
            with self._hl_lock:
                if generation != self._hl_generation:
                    return
                if result is None or not result.is_stored or int(result.stored_value) != target:
                    rospy.logerr(f"[cf{self.cf_id}] {param} persistent readback failed")
                    return
                self._hl_ready = True
                rospy.loginfo(f"[cf{self.cf_id}] {param}={target} persisted; HLC IDLE")

        def stored(name, success):
            with self._hl_lock:
                if generation != self._hl_generation:
                    return
                if not success:
                    rospy.logerr(f"[cf{self.cf_id}] {param} persistent store failed")
                    return
                try:
                    self._cf.param.persistent_get_state(param, stored_state)
                except Exception as e:
                    rospy.logerr(f"[cf{self.cf_id}] {param} persistent readback failed: {e}")

        def updated(name, value):
            nonlocal awaiting_update
            if not awaiting_update:
                return
            awaiting_update = False
            self._cf.param.remove_update_callback("posCtlPid", "thrustBase", updated)
            with self._hl_lock:
                if generation != self._hl_generation:
                    return
                if int(value) != target:
                    rospy.logerr(f"[cf{self.cf_id}] {param} readback {value}, expected {target}")
                    return
                try:
                    self._cf.param.persistent_store(param, stored)
                except Exception as e:
                    rospy.logerr(f"[cf{self.cf_id}] {param} persistent store failed: {e}")

        self._cf.param.add_update_callback(group="posCtlPid", name="thrustBase", cb=updated)
        try:
            self._cf.param.set_value(param, target)
        except Exception:
            self._cf.param.remove_update_callback("posCtlPid", "thrustBase", updated)
            raise
        rospy.loginfo(f"[cf{self.cf_id}] persisting {param}={target}; takeoff waits for confirmation")

    def _hl_cancel_timer(self):
        self._hl_generation += 1
        if self._hl_timer is not None:
            self._hl_timer.shutdown()
            self._hl_timer = None

    def _hl_schedule(self, duration, callback):
        self._hl_cancel_timer()
        generation = self._hl_generation

        def complete(_):
            with self._hl_lock:
                if generation != self._hl_generation or self.killed or not self._hl_ready:
                    return
                try:
                    callback()
                except Exception as e:
                    rospy.logerr(f"[cf{self.cf_id}] HLC {self.hl_state} failed: {e}")

        self._hl_timer = rospy.Timer(rospy.Duration(duration), complete, oneshot=True)

    def _hl_takeoff_srv(self, _):
        with self._hl_lock:
            if not self._hl_ready or self.killed or self.hl_state != "IDLE":
                return TriggerResponse(False, "HLC must be ready, IDLE and not killed")
            try:
                params = self._cf.param.values
                deck = params.get("deck", {})
                if not any(int(deck.get(name, 0)) for name in ("bcFlow", "bcFlow2")):
                    return TriggerResponse(False, "Flow Deck not detected")
                if (int(params["stabilizer"]["estimator"]) != 2
                        or int(params["stabilizer"]["controller"]) != 1
                        or int(params["motion"]["disable"]) != 0):
                    return TriggerResponse(False, "HLC requires EKF, PID and enabled optical flow")
                self._cf.param.set_value("kalman.resetEstimation", "1")
                self.hl_state = "TAKEOFF"
                self._hl_schedule(0.1, self._hl_finish_estimator_reset)
                rospy.loginfo(f"[cf{self.cf_id}] HLC resetting Kalman before takeoff")
            except Exception as e:
                return TriggerResponse(False, f"HLC takeoff failed: {e}")
            return TriggerResponse(True, f"HLC takeoff to {self.hl_takeoff_height:.2f} m scheduled")

    def _hl_finish_estimator_reset(self):
        self._cf.param.set_value("kalman.resetEstimation", "0")
        # Fixed settling interval for this test; not a convergence measurement.
        self._hl_schedule(2.0, self._hl_arm_for_takeoff)
        rospy.loginfo(f"[cf{self.cf_id}] HLC waiting 2 s after Kalman reset")

    def _hl_arm_for_takeoff(self):
        ok, message = self._set_armed(True, "HLC takeoff")
        if not ok:
            self.hl_state = "IDLE"
            rospy.logerr(f"[cf{self.cf_id}] HLC takeoff cancelled: {message}")
            return
        # Preserve the existing delay between the arming request and takeoff.
        self._hl_schedule(1.0, self._hl_start_takeoff)

    def _hl_start_takeoff(self):
        self._cf.commander.send_notify_setpoint_stop()
        self._cf.high_level_commander.takeoff(
            self.hl_takeoff_height, self.hl_takeoff_duration, yaw=None)
        self._hl_schedule(self.hl_takeoff_duration, self._hl_hold)
        rospy.loginfo(f"[cf{self.cf_id}] HLC TAKEOFF")

    def _hl_hold(self):
        # planner.c stays FLYING; pptraj.c:piecewise_eval retains the endpoint.
        # Only label the phase: do not send a new setpoint or go_to here.
        self.hl_state = "HOLD"
        rospy.loginfo(f"[cf{self.cf_id}] HLC HOLD (planned takeoff duration elapsed)")

    def _manual_flightmode(self):
        return {"althold": 1, "poshold": 0, "posSet": 0,
                "stabModeRoll": 0 if self.use_body_rate else 1,
                "stabModePitch": 0 if self.use_body_rate else 1,
                "stabModeYaw": 0}

    def _hl_manual_srv(self, _):
        with self._hl_lock:
            if (not self.manual_z_velocity or not self._hl_ready or self.killed
                    or self.hl_state not in ("HOLD", "MANUAL")):
                return TriggerResponse(False, "MANUAL requires HLC HOLD and manual_z_velocity")
            # set_value is asynchronous: require the firmware's parameter replies.
            actual = self._cf.param.values.get("flightmode", {})
            if any(int(actual.get(k, -1)) != v for k, v in self._manual_flightmode().items()):
                return TriggerResponse(False, "Manual flightmode parameters not confirmed")
            if self.hl_state == "MANUAL":
                return TriggerResponse(True, "MANUAL already active")
            self._hl_cancel_timer()
            self.hl_state = "MANUAL"
            self._failsafe_hold = False
            self._failsafe_started_at = None
            self._last_manual_cmd_at = time.monotonic()
            # First legacy packet takes priority over HLC. No zero-thrust unlock
            # is needed in althold; 32767 requests exactly zero vertical velocity.
            self._cf.commander.send_setpoint(0, 0, 0, 32767)
            return TriggerResponse(True, "MANUAL: attitude and onboard vertical velocity")

    def _hl_toggle_manual_srv(self, _):
        # The server is the authority on the current mode, including transitions
        # requested by other clients. Successful replies are exactly MANUAL/HOLD.
        with self._hl_lock:
            if (not self.manual_z_velocity or not self._hl_ready or self.killed
                    or self.hl_state not in ("HOLD", "MANUAL")):
                return TriggerResponse(False, "Toggle requires HOLD or MANUAL")
            if self.hl_state == "HOLD":
                result = self._hl_manual_srv(None)
                return TriggerResponse(result.success, "MANUAL" if result.success else result.message)

            self.hl_state = "HOLD"
            self._failsafe_hold = False
            self._hl_cancel_timer()
            try:
                # commanderRelaxPriority tells HLC the estimated position,
                # velocity and yaw. A relative, non-linear go_to starts from
                # these values and ends at this position with zero velocity.
                # It may move past the target and return while decelerating.
                self._cf.commander.send_notify_setpoint_stop()
                self._cf.high_level_commander.go_to(
                    0, 0, 0, 0, self.hl_hold_duration, relative=True, linear=False)
                # HLC maintains the endpoint automatically; no timer/setpoint
                # stream is needed. HOLD denotes onboard position control,
                # including the initial settling trajectory.
            except Exception as exc:
                return TriggerResponse(False, f"HLC hold handoff failed: {exc}")
            rospy.loginfo(f"[cf{self.cf_id}] HLC HOLD (settling over {self.hl_hold_duration:.2f} s)")
            return TriggerResponse(True, "HOLD")

    def _hl_manual_cb(self, msg):
        generation = self._hl_generation
        with self._hl_lock:
            if (generation != self._hl_generation or not self._hl_ready
                    or self.killed or (self.hl_state != "MANUAL"
                                       and not (self.hl_state == "HOLD" and self._failsafe_hold))):
                return
            values = (msg.angular.x, msg.angular.y, msg.angular.z, msg.linear.z)
            if not all(math.isfinite(v) for v in values):
                rospy.logwarn_throttle(1.0, "Ignoring non-finite manual command")
                return
            if self._failsafe_hold:
                # A packet received at or after the LAND deadline cannot recover MANUAL.
                if time.monotonic() - self._failsafe_started_at >= self.failsafe_land_timeout:
                    self._hl_watchdog_cb(None)
                    return
                result = self._hl_manual_srv(None)
                if not result.success:
                    rospy.logwarn_throttle(1.0, f"[cf{self.cf_id}] failsafe recovery failed: {result.message}")
                    return
                rospy.logwarn(f"[cf{self.cf_id}] cmd_vel restored; MANUAL control recovered")
                self._diagnostics.emit("failsafe", action="recovered", state=self.hl_state)
            self._last_manual_cmd_at = time.monotonic()
            vz = max(-1.0, min(1.0, msg.linear.z))
            # Firmware 2026.08 crtp_commander_rpyt.c:
            # velocity.z = (rawThrust - 32767) / 32767 (raw uint16).
            vertical = int(round(32767 * (1.0 + vz)))
            # Preserve the validated Twist attitude units and signs.
            self._cf.commander.send_setpoint(
                msg.angular.x * 57.2958, msg.angular.y * 57.2958,
                -msg.angular.z * 57.2958, vertical)

    def _hl_watchdog_cb(self, _):
        with self._hl_lock:
            if not self._hl_ready or self.killed:
                return
            now = time.monotonic()
            if self.hl_state == "MANUAL" and self._last_manual_cmd_at is not None:
                if now - self._last_manual_cmd_at >= self.manual_cmd_timeout:
                    result = self._hl_toggle_manual_srv(None)
                    if self.hl_state == "HOLD":
                        self._failsafe_hold = True
                        self._failsafe_started_at = time.monotonic()
                        if result.success:
                            rospy.logwarn(f"[cf{self.cf_id}] FAILSAFE HOLD: cmd_vel timeout")
                        else:
                            rospy.logerr(f"[cf{self.cf_id}] FAILSAFE HOLD handoff failed: {result.message}")
                        self._diagnostics.emit("failsafe", action="hold", reason="cmd_vel_timeout",
                                               handoff_success=result.success, state=self.hl_state)
            elif self.hl_state == "HOLD" and self._failsafe_hold:
                if now - self._failsafe_started_at >= self.failsafe_land_timeout:
                    rospy.logerr(f"[cf{self.cf_id}] SAFETY LAND: prolonged cmd_vel loss")
                    self._diagnostics.emit("failsafe", action="land", reason="cmd_vel_timeout",
                                           state=self.hl_state)
                    self._hl_land_srv(None)

    def _hl_land_srv(self, _):
        with self._hl_lock:
            if not self._hl_ready or self.killed or self.hl_state not in ("HOLD", "MANUAL"):
                return TriggerResponse(False, "HLC land requires HOLD or MANUAL")
            # Block all manual traffic before releasing authority, including
            # callbacks already waiting on this lock. Failed land stays blocked.
            self.hl_state = "LAND"
            self._failsafe_hold = False
            self._hl_cancel_timer()
            try:
                self._cf.commander.send_notify_setpoint_stop()
                self._cf.high_level_commander.land(
                    self.hl_land_height, self.hl_land_duration, yaw=None)
                # Allow the onboard trajectory to finish before disarming.
                self._hl_schedule(self.hl_land_duration + 1.0, self._hl_finish_land)
            except Exception as e:
                return TriggerResponse(False, f"HLC land failed: {e}")
            rospy.loginfo(f"[cf{self.cf_id}] HLC LAND")
            return TriggerResponse(True, "HLC landing")

    def _hl_finish_land(self):
        self._cf.high_level_commander.stop()
        # Keep HLC authority: idle setpoints continue onboard after landing.
        self._cf.platform.send_arming_request(False)
        self.armed = False
        self.hl_state = "IDLE"
        rospy.loginfo(f"[cf{self.cf_id}] HLC IDLE, disarm sent")


    def _init_cf(self, _):
        # set params
        try:
            # Restore direct thrust if a previous HLC/manual session used althold.
            self._cf.param.set_value("flightmode.althold", 0)
            self._cf.param.set_value("stabilizer.controller", self.stabilizer_controller)
            self._cf.param.set_value("stabilizer.estimator",  self.stabilizer_estimator)
            if self.use_body_rate:
                self._cf.param.set_value("flightmode.stabModeRoll", 0)
                self._cf.param.set_value("flightmode.stabModePitch",0)
                self._cf.param.set_value("flightmode.stabModeYaw",  0)
            else:
                self._cf.param.set_value("flightmode.stabModeRoll", 1)
                self._cf.param.set_value("flightmode.stabModePitch",1)
                self._cf.param.set_value("flightmode.stabModeYaw",  0)
        except Exception as e:
            rospy.logwarn(f"[cf{self.cf_id}] param set failed: {e}")

        rospy.loginfo(f"[cf{self.cf_id}] waiting for {self.ns}/{self.arm_service_name} before accepting commands")
        
        # configure logs
        self._setup_logs()

    def _conn_failed(self, uri, msg): rospy.logerr(f"[cf{self.cf_id}] connection failed: {msg}")
    def _conn_lost(self, uri, msg):   rospy.logerr(f"[cf{self.cf_id}] connection lost: {msg}")
    def _disconnected(self, uri):
        if self.use_high_level:
            with self._hl_lock:
                self._hl_ready = False
                self._hl_cancel_timer()
        rospy.loginfo(f"[cf{self.cf_id}] disconnected")

    # ---- logs ----
    def _setup_logs(self):
        self._diagnostics.start()
        # small helper
        def start_log(logconf, data_cb):
            try:
                self._cf.log.add_config(logconf)
                logconf.data_received_cb.add_callback(data_cb)
                logconf.error_cb.add_callback(
                    lambda lc, m: rospy.logerr(f"[cf{self.cf_id}] log {lc.name}: {m}")
                )
                logconf.start()
            except KeyError as e:
                rospy.logwarn(f"[cf{self.cf_id}] log {logconf.name}: {e}")

        # supervisor / battery / range are always on
        lg_sup = LogConfig("Supervisor", 1000)
        lg_sup.add_variable("supervisor.info", "uint16_t")
        start_log(lg_sup, self._cb_supervisor)

        lg_bat = LogConfig("Battery", 1000)
        lg_bat.add_variable("pm.vbat", "float")
        lg_bat.add_variable("pm.batteryLevel", "int8_t")
        start_log(lg_bat, self._cb_battery)

        lg_range = LogConfig("Range", 33)
        lg_range.add_variable("range.zrange", "float")
        start_log(lg_range, self._cb_range)

        # optional logs
        if self.pos_LOG:
            lg = LogConfig("Position", 16)
            for p in ("stateEstimate.x", "stateEstimate.y", "stateEstimate.z"):
                lg.add_variable(p, "float")
            start_log(lg, self._cb_position)

        if self.vel_LOG:
            lg = LogConfig("Velocity", 16)
            for v in ("stateEstimate.vx", "stateEstimate.vy", "stateEstimate.vz"):
                lg.add_variable(v, "float")
            start_log(lg, self._cb_velocity)

        if self.ang_LOG:
            lg = LogConfig("Angle", 16)
            for a in ("stateEstimate.roll", "stateEstimate.pitch", "stateEstimate.yaw"):
                lg.add_variable(a, "float")
            start_log(lg, self._cb_angle)

        if self.thrust_LOG:
            lg = LogConfig("Thrust", 16)
            lg.add_variable("stabilizer.thrust", "float")
            start_log(lg, self._cb_thrust)

        if self.acc_LOG:
            lg = LogConfig("Accel", 16)
            for a in ("acc.x", "acc.y", "acc.z"):
                lg.add_variable(a, "float")
            start_log(lg, self._cb_accel)

        if self.gyro_raw_LOG:
            lg = LogConfig("GyroRaw", 16)
            for g in ("gyro.xRaw", "gyro.yRaw", "gyro.zRaw"):
                lg.add_variable(g, "int16_t")
            start_log(lg, self._cb_gyro_raw)

        if self.gyro_LOG:
            lg = LogConfig("Gyro", 16)
            for g in ("gyro.x", "gyro.y", "gyro.z"):
                lg.add_variable(g, "float")
            start_log(lg, self._cb_gyro)

    # ---- log callbacks (publish to ROS) ----
    def _once(self, key, txt):
        if not self._flags.get(key, False):
            rospy.loginfo(f"[cf{self.cf_id}] {txt}")
            self._flags[key] = True

    def _cb_supervisor(self, ts, data, _):
        self._once("sup", "Supervisor log started")
        info = data["supervisor.info"]
        self.pub_can_fly.publish(bool((info >> 3) & 1))
        self.pub_is_flying.publish(bool((info >> 4) & 1))

    def _cb_battery(self, ts, data, _):
        self._once("bat", "Battery log started")
        self.pub_battery_voltage.publish(Float32(data["pm.vbat"]))
        self.pub_battery_level.publish(Float32(float(data["pm.batteryLevel"])))

    def _cb_range(self, ts, data, _):
        self._once("range", "Range log started")
        z = data["range.zrange"] / 1000.0  # mm→m
        msg = Vector3Stamped()
        msg.header.stamp = rospy.Time.now()
        msg.vector.z = z
        self.pub_z_range.publish(msg)

    def _cb_position(self, ts, data, _):
        self._once("pos", "Position log started")
        # estimated position
        pos = Vector3Stamped()
        pos.header.stamp = rospy.Time.now()
        pos.vector.x = data["stateEstimate.x"]
        pos.vector.y = data["stateEstimate.y"]
        pos.vector.z = data["stateEstimate.z"]
        self.pub_pos.publish(pos)

    def _cb_velocity(self, ts, data, _):
        self._once("vel", "Velocity log started")
        msg = Vector3Stamped()
        msg.header.stamp = rospy.Time.now()
        msg.vector.x = data["stateEstimate.vx"]
        msg.vector.y = data["stateEstimate.vy"]
        msg.vector.z = data["stateEstimate.vz"]
        self.pub_vel.publish(msg)

    def _cb_angle(self, ts, data, _):
        self._once("ang", "Angle log started")
        deg2rad = 0.01745329252
        msg = Vector3Stamped()
        msg.header.stamp = rospy.Time.now()
        msg.vector.x = data["stateEstimate.roll"]  * deg2rad
        msg.vector.y = -data["stateEstimate.pitch"]* deg2rad
        msg.vector.z = data["stateEstimate.yaw"]   * deg2rad
        self.pub_ang.publish(msg)

    def _cb_thrust(self, ts, data, _):
        self._once("thr", "Thrust log started")
        msg = Vector3Stamped()
        msg.header.stamp = rospy.Time.now()
        msg.vector.z = data["stabilizer.thrust"]
        self.pub_thrust.publish(msg)

    def _cb_accel(self, ts, data, _):
        self._once("acc", "Acceleration log started")
        g = 9.81
        msg = Vector3Stamped()
        msg.header.stamp = rospy.Time.now()
        msg.vector.x = -data["acc.x"] * g
        msg.vector.y = -data["acc.y"] * g
        msg.vector.z = -data["acc.z"] * g
        self.pub_acc.publish(msg)

    def _cb_gyro_raw(self, ts, data, _):
        self._once("gyro_raw", "Raw Gyro log started")
        scale = 0.001065
        msg = Vector3Stamped()
        msg.header.stamp = rospy.Time.now()
        msg.vector.x = data["gyro.xRaw"] * scale
        msg.vector.y = data["gyro.yRaw"] * scale
        msg.vector.z = data["gyro.zRaw"] * scale
        self.pub_gyro_raw.publish(msg)

    def _cb_gyro(self, ts, data, _):
        self._once("gyro", "Gyro log started")
        deg2rad = 0.01745329252
        msg = Vector3Stamped()
        msg.header.stamp = rospy.Time.now()
        msg.vector.x = data["gyro.x"] * deg2rad
        msg.vector.y = data["gyro.y"] * deg2rad
        msg.vector.z = data["gyro.z"] * deg2rad
        self.pub_gyro.publish(msg)

    # ---- cmd_vel subscriber ----
    def _twist_cb(self, msg: Twist):
        if self.killed:
            rospy.logwarn_throttle(1.0, f"[cf{self.cf_id}] ignoring command: kill is active")
            self._send_emergency_stop(repeats=1)
            return
        if not self.armed:
            self._cf.commander.send_setpoint(0, 0, 0, 0)
            return

        if not math.isfinite(msg.linear.z):
            rospy.logwarn(f"[cf{self.cf_id}] received invalid thrust")
            self._cf.commander.send_setpoint(0, 0, 0, 0)
            return

        thrust = int(max(0, min(60000, msg.linear.z)))
        if self.use_body_rate:
            rollrate  =  msg.angular.x * 57.2958
            pitchrate =  msg.angular.y * 57.2958
            yawrate   = -msg.angular.z * 57.2958
            self._cf.commander.send_setpoint(rollrate, pitchrate, yawrate, thrust)
        else:
            roll   =  msg.angular.x * 57.2958
            pitch  =  msg.angular.y * 57.2958
            yawrate= -msg.angular.z * 57.2958
            self._cf.commander.send_setpoint(roll, pitch, yawrate, thrust)

    # ---- arm service ----
    def _arm_srv(self, req):
        ok, message = self._set_armed(req.data, "service")
        return SetBoolResponse(ok, message)

    def _set_armed(self, armed, reason):
        if armed and self.killed:
            return False, f"[cf{self.cf_id}] cannot arm while kill is active"

        try:
            if not armed:
                self._cf.commander.send_setpoint(0, 0, 0, 0)
                try:
                    self._cf.commander.send_stop_setpoint()
                except Exception:
                    pass

            self._cf.platform.send_arming_request(bool(armed))
            self.armed = bool(armed)
            state = "armed" if self.armed else "disarmed"
            rospy.logwarn(f"[cf{self.cf_id}] {state} by {reason}")
            return True, f"[cf{self.cf_id}] {state}"
        except Exception as e:
            return False, f"[cf{self.cf_id}] arm request failed: {e}"

    # ---- emergency services ----
    def _kill_srv(self, _):
        self.kill("service")
        return TriggerResponse(True, f"[cf{self.cf_id}] kill active")

    def _reset_kill_srv(self, _):
        if self.use_high_level:
            with self._hl_lock:
                try:
                    self._hl_cancel_timer()
                    self._hl_finish_land()
                    self._cf.commander.send_notify_setpoint_stop()
                    self.killed = False
                except Exception as e:
                    return TriggerResponse(False, f"HLC reset_kill failed: {e}")
                return TriggerResponse(True, "kill reset; HLC IDLE, call takeoff")
        self.killed = False
        self.armed = False
        try:
            self._cf.commander.send_setpoint(0, 0, 0, 0)
        except Exception as e:
            return TriggerResponse(False, f"[cf{self.cf_id}] reset_kill failed: {e}")
        rospy.logwarn(
            f"[cf{self.cf_id}] kill reset; call /cf{self.cf_id}/{self.arm_service_name} before commands"
        )
        return TriggerResponse(True, f"[cf{self.cf_id}] kill reset")

    def kill(self, reason="kill"):
        with self._hl_lock:
            if self.use_high_level:
                self._hl_cancel_timer()
                self._failsafe_hold = False
            self.killed = True
            self.armed = False
            rospy.logerr(f"[cf{self.cf_id}] KILL triggered by {reason}")
            self._send_emergency_stop(repeats=5)

    def _send_emergency_stop(self, repeats=3):
        for _ in range(repeats):
            try:
                self._cf.commander.send_setpoint(0, 0, 0, 0)
            except Exception:
                pass
            try:
                self._cf.commander.send_stop_setpoint()
            except Exception:
                pass
            try:
                self._cf.platform.send_arming_request(False)
            except Exception:
                pass
            self.armed = False
            time.sleep(0.02)

    # ---- cleanup ----
    def close(self):
        if self.use_high_level:
            with self._hl_lock:
                self._hl_ready = False
                self._hl_cancel_timer()
                if self._hl_watchdog_timer is not None:
                    self._hl_watchdog_timer.shutdown()
        try:
            self._send_emergency_stop(repeats=2)
            self._cf.close_link()
        except Exception:
            pass
        self._diagnostics.close()

def main():
    rospy.init_node("multi_crazyflie_server")

    raw = rospy.get_param("~ids", [1])
    if isinstance(raw, str):
        raw = raw.strip("[]")
        ids = [int(x) for x in raw.replace(',', ' ').split()]
    else:
        ids = list(raw)
    if not ids:
        rospy.logfatal("~ids is empty")
        sys.exit(1)

    servers = [CrazyflieServer(cf_id=i) for i in ids]

    def _kill_all_srv(_):
        for s in servers:
            s.kill("kill_all")
        return TriggerResponse(True, "kill active for all Crazyflies")

    kill_all_srv = rospy.Service("kill_all", Trigger, _kill_all_srv)

    # ---------- graceful shutdown ------------------------------------------
    def _close_everything():
        rospy.loginfo("Shutting down links...")
        for s in servers:
            s.close()           # closes USB / radio, signals cflib threads
        time.sleep(0.2)          # give cflib worker threads time to exit

    rospy.on_shutdown(_close_everything)

    # Catch Ctrl-C ourselves and forward it to rospy
    signal.signal(signal.SIGINT, lambda *_: rospy.signal_shutdown("SIGINT"))

    # -----------------------------------------------------------------------
    rospy.spin()                 # returns when signal_shutdown() called
    _close_everything()          # second call is harmless
    sys.exit(0)

if __name__ == "__main__":
    main()
