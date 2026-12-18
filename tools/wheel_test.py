#!/usr/bin/env python3
"""Wheel identification test for the two drive ESP32s, without ROS. WHEELS OFF THE GROUND.

Spins each wheel forward on its own, then all forward, then a right turn, printing what the ESP32s report. Use it after
flashing to check that FL/FR/RL/RR are the wheels you think they are and that "forward" really is forward. FL and RL
are the left ESP32's front and rear motor, FR and RR the right one's.

Run it on the base station laptop. Needs only the Python standard library. Stop the drive node first: only one
program may use the laptop's UDP ports.

    python3 tools/wheel_test.py                             # left 192.168.1.71, right 192.168.1.72, 30 % of full speed
    python3 tools/wheel_test.py --percent 50 --interface enp3s0
"""
import argparse
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'ros2_ws' / 'src' / 'rover_pilot_remastered'))

from rover_pilot_remastered import protocol  # noqa: E402
from rover_pilot_remastered.udp_link import DEFAULT_LEFT, DEFAULT_RIGHT, UdpLink  # noqa: E402

ZERO = (0.0, 0.0, 0.0, 0.0)
SIDE_WHEELS = {'left': (0, 2), 'right': (1, 3)}


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--left', default=DEFAULT_LEFT[0], help="the left ESP32's address (default: LINK.md's)")
    parser.add_argument('--right', default=DEFAULT_RIGHT[0], help="the right ESP32's address (default: LINK.md's)")
    parser.add_argument('--port', type=int, default=DEFAULT_LEFT[1], help="both ESP32s' UDP port")
    parser.add_argument('--left-local-port', type=int, default=47701, help="this laptop's port for the left ESP32's status")
    parser.add_argument('--right-local-port', type=int, default=47702, help="this laptop's port for the right ESP32's status")
    parser.add_argument('--interface', default='', help="this laptop's port to the radio: send only through it (Linux)")
    parser.add_argument('--percent', type=float, default=30.0, help='speed as a percentage of full PWM')
    parser.add_argument('--seconds', type=float, default=2.0, help='duration of each step')
    args = parser.parse_args()

    links = {'left': UdpLink(args.left, args.port, args.left_local_port, args.interface),
             'right': UdpLink(args.right, args.port, args.right_local_port, args.interface)}
    for name, link in links.items():
        try:
            link.open()
        except OSError as error:
            print(f'cannot open UDP port {link.local_port} ({name}): {error} (stop drive_node first: only one program '
                  'may use it)')
            for other in links.values():
                other.close()
            return 1

    seq = 0
    status: dict[str, protocol.DriveStatus] = {}

    def send(estop: bool, targets: tuple) -> None:
        nonlocal seq
        wire = protocol.encode_packet(protocol.TYPE_DRIVE_COMMAND, seq, protocol.drive_command_payload(estop, targets))
        for link in links.values():
            link.send(wire)
        seq = (seq + 1) & 0xFF

    def run(label: str, estop: bool, targets: tuple, seconds: float, until=None) -> bool:
        """Send `targets` at 50 Hz for `seconds`, or until `until(status)` holds (then returns True)."""
        print(f'\n>>> {label}')
        # First report 0.3 s in, so it shows this step's effect rather than the previous step's (status is 10 Hz).
        end, next_print = time.monotonic() + seconds, time.monotonic() + 0.3
        while time.monotonic() < end:
            send(estop, targets)
            for name, link in links.items():
                for packet in link.receive():
                    if packet.type == protocol.TYPE_DRIVE_STATUS:
                        parsed = protocol.parse_drive_status(packet.payload)
                        if parsed is not None:
                            status[name] = parsed
            if len(status) == 2 and time.monotonic() >= next_print:
                next_print = time.monotonic() + 0.5
                left, right = status['left'], status['right']
                fl, rl = left.pwm[0], left.pwm[2]
                fr, rr = right.pwm[1], right.pwm[3]
                print(f'    left {left.state_name:<12} right {right.state_name:<12} PWM  FL {fl:4}  FR {fr:4}  RL {rl:4}  '
                      f'RR {rr:4}   (fw {".".join(map(str, left.firmware_version))} / '
                      f'{".".join(map(str, right.firmware_version))}, bad packets {left.rx_bad} / {right.rx_bad})')
            if until is not None and len(status) == 2 and until(status):
                return True
            time.sleep(0.02)
        return until is None

    try:
        # Any non-neutral command before an ESP32 has seen neutral leaves it waiting, and its Ethernet link may still
        # be coming up after a reset (1-3 s). So send neutral until both are actually ready to drive.
        if not run('neutral until both ESP32s are ready', False, ZERO, 5.0,
                   until=lambda s: all(side.state_name == 'DRIVING' for side in s.values())):
            for name, link in links.items():
                state = status[name].state_name if name in status else 'no answer'
                print(f'\nThe {name} ESP32 at {link.master_host}:{link.master_port}: {state}.', end='')
            print('\nBoth ESP32s did not reach DRIVING within 5 s. For one that does not answer: check its power and '
                  'link LEDs, `ping` it, that this laptop has the base station address the firmware expects (LINK.md), '
                  'and that it runs this side\'s firmware (pio run -e left / -e right).')
            return 1
        max_rpm = status['left'].max_wheel_rpm  # the firmware's own calibration
        rpm = max_rpm * max(0.0, min(100.0, args.percent)) / 100.0
        steps = []
        for index, wheel in enumerate(protocol.WHEELS):
            targets = [0.0] * 4
            targets[index] = rpm
            steps += [(f'{wheel} forward only', False, tuple(targets), args.seconds), ('stop', False, ZERO, 0.7)]
        steps += [('all forward', False, (rpm,) * 4, args.seconds), ('stop', False, ZERO, 0.7),
                  ('turn right in place (left wheels forward, right wheels backward)', False, (rpm, -rpm, rpm, -rpm), args.seconds),
                  ('e-stop', True, ZERO, 1.0)]
        for step in steps:
            run(*step)
    except KeyboardInterrupt:
        pass
    finally:
        for _ in range(3):
            send(True, ZERO)
        for link in links.values():
            link.close()
    print('\nDone. If a wheel turned backward, flip its forward_level in firmware/include/config.h and reflash that '
          'side. If the left wheels moved for FR/RR, the boards are swapped: flash -e left on the other one.')
    return 0


if __name__ == '__main__':
    sys.exit(main())
