"""Switches the arm between manual (joystick) and autonomous (MoveIt) control, and sets the home zero.

  manual:      arm_velocity_controller active, arm_controller inactive: the sticks drive the joints, MoveIt cannot.
  autonomous:  arm_controller active, arm_velocity_controller inactive: MoveIt drives, the sticks do nothing.
Only one controller ever claims the motors, and the hardware plugin starts each mode from rest / from where the arm is.
The e-stop button works in both modes (it goes straight to the hardware through /arm/estop).

Joystick (hold the button, so a brush does not switch):
  mode_button  (X, 1 s):  toggle manual <-> autonomous
  zero_button  (Y, 2 s):  manual mode only: the current pose becomes the URDF zero (put the arm in its home pose first)
Topics:  /arm/mode (std_msgs/String, latched): 'manual' or 'autonomous';  /arm/mode_request: send 'manual' or
'autonomous' to switch without the joystick.
"""
from __future__ import annotations

import time

import rclpy
from controller_manager_msgs.srv import ListControllers, SwitchController
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Joy
from std_msgs.msg import String
from std_srvs.srv import Trigger

MANUAL, AUTONOMOUS = 'manual', 'autonomous'
LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)


class HeldButton:
    """True once per press, after the button has been held for `hold_s`."""

    def __init__(self, index: int, hold_s: float) -> None:
        self.index, self.hold_s = index, hold_s
        self.since: float | None = None
        self.fired = False

    def update(self, buttons: list[int], now: float) -> bool:
        pressed = 0 <= self.index < len(buttons) and bool(buttons[self.index])
        if not pressed:
            self.since, self.fired = None, False
            return False
        if self.since is None:
            self.since = now
        if not self.fired and now - self.since >= self.hold_s:
            self.fired = True
            return True
        return False


class ArmModeManager(Node):
    def __init__(self) -> None:
        super().__init__('arm_mode_manager')
        param = self.declare_parameter
        self.position_controller = param('position_controller', 'arm_controller').value
        self.velocity_controller = param('velocity_controller', 'arm_velocity_controller').value
        self.mode_button = HeldButton(param('mode_button', 3).value, param('mode_hold_s', 1.0).value)
        self.zero_button = HeldButton(param('zero_button', 4).value, param('zero_hold_s', 2.0).value)
        self.mode: str | None = None
        self.wanted = param('start_mode', MANUAL).value
        self.busy = False
        self.switch = self.create_client(SwitchController, param('switch_service', '/controller_manager/switch_controller').value)
        self.list = self.create_client(ListControllers, '/controller_manager/list_controllers')
        self.set_zero = self.create_client(Trigger, '/arm/set_zero')
        self.last_warning, self.last_warning_time = '', 0.0
        self.mode_pub = self.create_publisher(String, '/arm/mode', LATCHED)
        self.create_subscription(Joy, param('joy_topic', '/joy').value, self.on_joy, 10)
        self.create_subscription(String, '/arm/mode_request', self.on_request, 10)
        self.create_timer(0.5, self.apply)
        self.get_logger().info(f'arm modes: hold button {self.mode_button.index} to switch manual/autonomous, '
                               f'button {self.zero_button.index} ({self.zero_button.hold_s:.0f} s, manual mode) to set zero')

    def on_request(self, msg: String) -> None:
        if msg.data in (MANUAL, AUTONOMOUS):
            self.wanted = msg.data
        else:
            self.get_logger().warn(f"ignoring mode request '{msg.data}' (manual or autonomous)")

    def on_joy(self, msg: Joy) -> None:
        now = time.monotonic()
        if self.mode_button.update(list(msg.buttons), now):
            self.wanted = AUTONOMOUS if (self.mode or MANUAL) == MANUAL else MANUAL
            self.get_logger().info(f'switching to {self.wanted} mode')
        if self.zero_button.update(list(msg.buttons), now):
            if self.mode != MANUAL:
                self.get_logger().warn('zero refused: switch to manual mode first')
            elif self.set_zero.service_is_ready():
                self.set_zero.call_async(Trigger.Request()).add_done_callback(self.on_zero)
            else:
                self.get_logger().warn('zero refused: /arm/set_zero not available (is the arm hardware running?)')

    def on_zero(self, future) -> None:
        result = future.result()
        if result is not None and result.success:
            self.get_logger().info(f'zero set: {result.message}')
        else:
            self.get_logger().error(f'zero refused: {result.message if result else "no answer"}')

    def apply(self) -> None:
        if self.busy or self.wanted == self.mode or not (self.switch.service_is_ready() and self.list.service_is_ready()):
            return
        self.busy = True
        wanted = self.wanted
        self.list.call_async(ListControllers.Request()).add_done_callback(lambda future: self.switch_to(wanted, future))

    def switch_to(self, wanted: str, future) -> None:
        result = future.result()
        states = {c.name: c.state for c in result.controller} if result is not None else {}
        missing = [name for name in (self.position_controller, self.velocity_controller) if name not in states]
        if missing:
            self.busy = False
            self.warn_throttled(f'controllers not loaded yet: {", ".join(missing)} (spawner failed?). The arm stays still.')
            return
        on, off = ((self.velocity_controller, self.position_controller) if wanted == MANUAL
                   else (self.position_controller, self.velocity_controller))
        request = SwitchController.Request()
        request.activate_controllers = [on] if states[on] != 'active' else []
        request.deactivate_controllers = [off] if states[off] == 'active' else []
        if not request.activate_controllers and not request.deactivate_controllers:
            self.done_switch(wanted, True)
            return
        request.strictness = SwitchController.Request.STRICT
        request.activate_asap = True
        request.timeout.sec = 2
        self.switch.call_async(request).add_done_callback(
            lambda f: self.done_switch(wanted, f.result() is not None and f.result().ok))

    def done_switch(self, wanted: str, ok: bool) -> None:
        self.busy = False
        if not ok:
            self.warn_throttled(f'controller switch to {wanted} failed; retrying')
            return
        self.mode = wanted
        self.mode_pub.publish(String(data=wanted))
        self.get_logger().info(f'{wanted.upper()} mode: ' + ('the sticks drive the arm, MoveIt cannot'
                                                           if wanted == MANUAL else 'MoveIt drives the arm, the sticks do nothing'))

    def warn_throttled(self, text: str) -> None:
        now = time.monotonic()
        if text != self.last_warning or now - self.last_warning_time > 5.0:
            self.get_logger().error(text)
            self.last_warning, self.last_warning_time = text, now

def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = ArmModeManager()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
