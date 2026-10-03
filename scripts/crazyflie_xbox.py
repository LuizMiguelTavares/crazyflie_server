#!/usr/bin/env python3
"""Translate Joy to the server's manual Twist and flight services."""
import math
import threading
from flight_diagnostics import JoyDiagnostics

import rospy
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Joy
from std_srvs.srv import Trigger


class CrazyflieXbox:
    def __init__(self):
        self.lock = threading.RLock()
        self.manual = False
        self.toggle_pending = False
        self.generation = 0
        self.previous_buttons = set()
        self.command = Twist()
        self.deadzone = float(rospy.get_param("~deadzone"))
        self.axes = rospy.get_param("~axes")
        self.buttons = rospy.get_param("~buttons")
        self.limits = {
            "roll": math.radians(float(rospy.get_param("~max_roll_deg"))),
            "pitch": math.radians(float(rospy.get_param("~max_pitch_deg"))),
            "yaw": math.radians(float(rospy.get_param("~max_yaw_rate_deg_s"))),
            "vz": float(rospy.get_param("~max_vz_m_s")),
        }
        rate = float(rospy.get_param("~publish_rate"))
        if (not 0 <= self.deadzone < 1 or not math.isfinite(rate) or rate <= 0
                or any(not math.isfinite(v) or v <= 0 for v in self.limits.values())
                or self.limits["vz"] > 1):
            raise ValueError("Invalid joystick deadzone, rate or limits (vz must be <= 1 m/s)")
        for name in self.limits:
            axis = self.axes[name]
            if int(axis["index"]) < 0 or float(axis["sign"]) not in (-1, 1):
                raise ValueError("Axis index must be nonnegative and sign must be -1 or 1")
        if any(int(self.buttons[k]) < 0 for k in ("toggle", "land", "kill")):
            raise ValueError("Button indices must be nonnegative")
        self.services = {name: rospy.ServiceProxy(rospy.get_param("~" + name + "_service"), Trigger)
                         for name in ("toggle", "land", "kill")}
        self.publisher = rospy.Publisher(rospy.get_param("~command_topic"), Twist, queue_size=1)
        self._diagnostics = JoyDiagnostics(self)
        self.subscriber = rospy.Subscriber(rospy.get_param("~joy_topic"), Joy, self.on_joy, queue_size=1)
        self.timer = rospy.Timer(rospy.Duration(1.0 / rate), self.publish)

    def axis_value(self, msg, name):
        spec = self.axes[name]
        index = int(spec["index"])
        if index >= len(msg.axes):
            raise ValueError("Joystick axis mapping does not match /joy")
        value = float(msg.axes[index])
        if not math.isfinite(value):
            raise ValueError("Non-finite joystick axis")
        value = max(-1.0, min(1.0, value))
        if abs(value) <= self.deadzone:
            value = 0.0
        return value * float(spec["sign"]) * self.limits[name]

    def on_joy(self, msg):
        with self.lock:
            pressed = {i for i, value in enumerate(msg.buttons) if value}
            edges = pressed - self.previous_buttons
            self.previous_buttons = pressed
            # Priority applies even when multiple buttons rise in one Joy packet.
            action = next((name for name in ("kill", "land", "toggle")
                           if int(self.buttons[name]) in edges), None)
            try:
                command = Twist()
                command.angular.x = self.axis_value(msg, "roll")
                command.angular.y = self.axis_value(msg, "pitch")
                command.angular.z = self.axis_value(msg, "yaw")
                command.linear.z = self.axis_value(msg, "vz")
                self.command = command
            except ValueError as exc:
                self.command = Twist()
                rospy.logwarn_throttle(1.0, str(exc))
                if action == "toggle":
                    action = None
            if action == "toggle" and self.toggle_pending:
                action = None
            if action:
                if action == "toggle":
                    self.toggle_pending = True
                self.generation += 1
                generation = self.generation
                self.manual = False
                # Do not block Joy reception (especially X) on a service reply.
                threading.Thread(target=self.request, args=(action, generation), daemon=True).start()

    def request(self, action, generation):
        try:
            with self.lock:
                if action == "toggle" and generation != self.generation:
                    return
            result = self.services[action]()
            with self.lock:
                if generation == self.generation and action == "toggle":
                    self.manual = result.success and result.message == "MANUAL"
            if not result.success:
                rospy.logwarn("%s rejected: %s", action, result.message)
        except rospy.ServiceException as exc:
            rospy.logerr("%s service failed: %s", action, exc)
        finally:
            if action == "toggle":
                with self.lock:
                    self.toggle_pending = False

    def publish(self, _):
        with self.lock:
            if self.manual:
                self.publisher.publish(self.command)


if __name__ == "__main__":
    rospy.init_node("crazyflie_xbox")
    node = CrazyflieXbox()
    rospy.spin()
