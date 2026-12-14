"""Base station drive node: /cmd_vel + the e-stop heartbeat -> DRIVE_COMMAND to both drive ESP32s at 50 Hz.

The rover has no computer of its own: two ESP32s, one per side, sit on the rover's network switch, and this node
reaches them over the radio (udp_link.py, LINK.md). Both get the same command with all four wheel targets; each
drives its own side. The node keeps sending at a fixed rate (each firmware stops its motors 300 ms after the last
command), sends the e-stop flag whenever the e-stop is latched or its heartbeat is missing, and stops both sides when
either one goes quiet or is not driving (drive_logic.SideGuard).
"""
from __future__ import annotations

import errno
import signal
import time

import rclpy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geometry_msgs.msg import Twist
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool

from rover_pilot_remastered import protocol
from rover_pilot_remastered.drive_logic import SIDES, DriveGate, SideGuard
from rover_pilot_remastered.kinematics import DriveGeometry, twist_to_wheel_rpm
from rover_pilot_remastered.udp_link import DEFAULT_LEFT, DEFAULT_RIGHT, UdpLink

LATEST_ONLY = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1, reliability=ReliabilityPolicy.RELIABLE)
LOST_AFTER_S = 1.0  # no DRIVE_STATUS (10 Hz) for this long: logged as "lost" (the SideGuard stops earlier)
SIDE_WHEELS = {'left': (0, 2), 'right': (1, 3)}  # FL RL, FR RR


class Side:
    """One drive ESP32 and what has been heard from it."""

    def __init__(self, name: str, link: UdpLink) -> None:
        self.name, self.link = name, link
        self.target = f'{link.master_host}:{link.master_port}'
        self.next_open_attempt = 0.0
        self.link_error: str | None = None
        self.status: protocol.DriveStatus | None = None
        self.status_time: float | None = None
        self.last_state: int | None = None
        self.lost_reported = False
        self.warned_silent = False
        self.warned_rpm_mismatch = False


class DriveNode(Node):
    def __init__(self) -> None:
        super().__init__('drive_node')
        param = self.declare_parameter
        port, interface = param('master_port', DEFAULT_LEFT[1]).value, param('interface', '').value
        self.sides = {
            'left': Side('left', UdpLink(param('left_host', DEFAULT_LEFT[0]).value, port,
                                         param('left_local_port', 47701).value, interface)),
            'right': Side('right', UdpLink(param('right_host', DEFAULT_RIGHT[0]).value, port,
                                           param('right_local_port', 47702).value, interface)),
        }
        rate_hz = param('rate_hz', 50.0).value
        self.gate = DriveGate(param('cmd_timeout_s', 0.3).value, param('estop_timeout_s', 0.5).value,
                              param('require_estop_heartbeat', True).value)
        self.side_guard = SideGuard(param('side_lost_s', 0.5).value)
        self.geometry = DriveGeometry(param('wheel_diameter_m', 0.28).value, param('track_width_m', 0.84).value,
                                      param('max_wheel_rpm', 94.7).value, param('turn_track_factor', 1.0).value)
        param('wheel_width_m', 0.14)  # informational: recorded with the wheel profile
        self.swap_sides = param('swap_sides', False).value
        self.create_subscription(Twist, param('cmd_vel_topic', '/cmd_vel').value, self.on_cmd_vel, LATEST_ONLY)
        self.create_subscription(Bool, param('estop_topic', '/rover/estop').value, self.on_estop, LATEST_ONLY)
        self.diagnostics = self.create_publisher(DiagnosticArray, '/diagnostics', 10)
        self.started = time.monotonic()
        self.seq = 0
        self.last_reason: str | None = None
        self.sent = 0
        self.create_timer(1.0 / rate_hz, self.tick)
        self.create_timer(1.0, self.publish_diagnostics)
        via = f', only through {interface}' if interface else ''
        targets = ', '.join(f'{side.name} {side.target} (status on {side.link.local_port})' for side in self.sides.values())
        self.get_logger().info(
            f'drive node: ESP32s {targets} over UDP{via}, wheel {self.geometry.wheel_diameter_m} m, track '
            f'{self.geometry.track_width_m} m, max {self.geometry.max_linear_speed:.2f} m/s '
            f'({self.geometry.max_wheel_rpm} wheel rpm at full PWM)')

    def on_cmd_vel(self, msg: Twist) -> None:
        self.gate.on_cmd_vel(msg.linear.x, msg.angular.z, time.monotonic())

    def on_estop(self, msg: Bool) -> None:
        self.gate.on_estop(msg.data, time.monotonic())

    def decide(self, now: float):
        return self.side_guard.guard(self.gate.decide(now), now)

    def tick(self) -> None:
        now = time.monotonic()
        decision = self.decide(now)
        if decision.reason != self.last_reason:
            if decision.reason:
                self.get_logger().warn(f'stopped: {decision.reason}')
            else:
                self.get_logger().info('driving enabled')
            self.last_reason = decision.reason
        targets = twist_to_wheel_rpm(decision.linear_x, decision.angular_z, self.geometry)
        if self.swap_sides:
            targets = (targets[1], targets[0], targets[3], targets[2])
        self.send(protocol.drive_command_payload(decision.estop, targets))
        for side in self.sides.values():
            self.receive(side)
            self.watch_link(side, now)

    def ensure_link(self, side: Side) -> bool:
        if side.link.is_open:
            return True
        now = time.monotonic()
        if now < side.next_open_attempt:
            return False
        side.next_open_attempt = now + 1.0
        try:
            side.link.open()
        except OSError as error:
            text = (f'UDP port {side.link.local_port} is in use: another drive_node or a bench tool has it, and only one '
                    'program may drive') if error.errno == errno.EADDRINUSE else f'cannot open the UDP link: {error}'
            if text != side.link_error:
                self.get_logger().error(f'{side.name}: {text} (retrying every second)')
                side.link_error = text
            return False
        side.link_error = None
        self.get_logger().info(f'{side.name} UDP link open: sending to {side.target}, receiving on port {side.link.address[1]}')
        return True

    def send(self, payload: bytes) -> None:
        """The same packet (same seq) to both ESP32s."""
        wire = protocol.encode_packet(protocol.TYPE_DRIVE_COMMAND, self.seq, payload)
        delivered = [self.ensure_link(side) and side.link.send(wire) for side in self.sides.values()]
        if any(delivered):
            self.seq = (self.seq + 1) & 0xFF
            self.sent += 1

    def watch_link(self, side: Side, now: float) -> None:
        """Log when an ESP32 goes silent and when it is back; name the usual causes if it was never heard."""
        if side.status_time is not None:
            silent = now - side.status_time > LOST_AFTER_S
            if silent and not side.lost_reported:
                cable = ' (this laptop\'s port has no carrier: radio cable out?)' if side.link.carrier() is False else ''
                self.get_logger().error(f'{side.name} ESP32 lost: no DRIVE_STATUS from {side.target} for '
                                        f'{LOST_AFTER_S:.0f} s{cable}')
                side.lost_reported = True
            elif not silent and side.lost_reported:
                self.get_logger().info(f'{side.name} ESP32 back')
                side.lost_reported = False
        elif not side.warned_silent and now - self.started > 5.0 and side.link.is_open:
            self.get_logger().warn(f'nothing heard from the {side.name} ESP32 at {side.target} yet: check the radio link, '
                                   f'`ping {side.link.master_host}`, that this laptop has the address the firmware '
                                   'expects (LINK.md), and that the ESP32 runs this side\'s firmware (pio run -e '
                                   f'{side.name})')
            side.warned_silent = True

    def receive(self, side: Side) -> None:
        for packet in side.link.receive():
            status = protocol.parse_drive_status(packet.payload) if packet.type == protocol.TYPE_DRIVE_STATUS else None
            if status is None:
                continue
            if status.state != side.last_state:
                self.get_logger().info(f'{side.name} ESP32 state: {status.state_name}')
                side.last_state = status.state
            if not side.warned_rpm_mismatch and abs(status.max_wheel_rpm - self.geometry.max_wheel_rpm) > 0.05:
                self.get_logger().warn(f'{side.name} firmware MAX_WHEEL_RPM is {status.max_wheel_rpm} but max_wheel_rpm '
                                       f'parameter is {self.geometry.max_wheel_rpm}: speeds will be scaled wrongly')
                side.warned_rpm_mismatch = True
            side.status, side.status_time = status, time.monotonic()
            self.side_guard.on_status(side.name, status.state, side.status_time)

    def side_diagnostics(self, side: Side, now: float, decision) -> DiagnosticStatus:
        status = side.status
        entry = DiagnosticStatus(name=f'rover drive {side.name}', hardware_id=side.target)
        if not side.link.is_open:
            entry.level, entry.message = DiagnosticStatus.ERROR, f'UDP link not open: {side.link_error or "opening"}'
        elif status is None or side.status_time is None or now - side.status_time > 0.5:
            cable = ' (radio cable out?)' if side.link.carrier() is False else ''
            entry.level, entry.message = DiagnosticStatus.ERROR, f'no status from the {side.name} ESP32{cable}'
        elif status.state_name == 'DRIVING' and not decision.reason:
            entry.level, entry.message = DiagnosticStatus.OK, 'driving'
        else:
            entry.level, entry.message = DiagnosticStatus.WARN, decision.reason or status.state_name.lower()
        link = side.link
        values = {'gate': decision.reason or 'driving', 'commands_sent': self.sent, 'link': f'udp {side.target}',
                  'link_rx_good': link.decoder.good, 'link_rx_bad': link.bad, 'link_from_others': link.foreign,
                  'link_send_errors': link.send_errors, 'link_receive_errors': link.receive_errors}
        if link.interface:
            carrier = link.carrier()
            values['interface'] = (f'{link.interface}: ' + ('up' if carrier else 'no carrier') +
                                   ('' if link.pinned else f', NOT pinned ({link.pin_error or "missing"})'))
        if status is not None:
            front, rear = SIDE_WHEELS[side.name]
            values.update({'esp_state': status.state_name, 'command_age_ms': status.command_age_ms,
                           'pwm_front_rear': f'{status.pwm[front]} {status.pwm[rear]}', 'esp_rx_good': status.rx_good,
                           'esp_rx_bad': status.rx_bad, 'esp_uptime_s': round(status.uptime_ms / 1000, 1),
                           'esp_reset_reason': status.reset_reason, 'firmware': '.'.join(map(str, status.firmware_version))})
        entry.values = [KeyValue(key=key, value=str(value)) for key, value in values.items()]
        return entry

    def publish_diagnostics(self) -> None:
        now = time.monotonic()
        decision = self.decide(now)
        message = DiagnosticArray(status=[self.side_diagnostics(self.sides[name], now, decision) for name in SIDES])
        message.header.stamp = self.get_clock().now().to_msg()
        self.diagnostics.publish(message)

    def stop_motors(self) -> None:
        """Best effort on shutdown: e-stop right away instead of waiting for the firmware's 300 ms timeout."""
        for _ in range(3):
            self.send(protocol.drive_command_payload(True, (0.0, 0.0, 0.0, 0.0)))
            time.sleep(0.01)
        for side in self.sides.values():
            side.link.close()


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = DriveNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        # One Ctrl-C on `ros2 launch` delivers SIGINT twice: from the terminal, then forwarded by launch. The second
        # one must not cut the final e-stop short (or end the node with a traceback).
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        node.stop_motors()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
