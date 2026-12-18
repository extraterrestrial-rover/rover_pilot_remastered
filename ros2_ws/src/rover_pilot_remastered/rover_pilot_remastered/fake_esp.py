"""Simulated drive ESP32s for bench tests without hardware.

It speaks the real protocol over UDP, like the Ethernet firmware (LINK.md), and mirrors the firmware's safety state
machine (firmware/lib/drive_core): neutral command required after boot / timeout / e-stop, 300 ms command timeout,
open-loop rpm -> PWM, DRIVE_STATUS at 10 Hz. It accepts datagrams only from the base station's address, as the
firmware does. With a side ('left' or 'right') it drives only that side's wheels and reports PWM 0 for the others,
as each of the rover's two ESP32s does.
One thing it leaves out: the firmware restarts itself 2 s after commands stop (its link watchdog, for a W5500 that
dropped out) and is then in BOOT, where this simulator stays in NO_COMMAND. Both mean: motors off until a neutral
command.

    ros2 run rover_pilot_remastered fake_esp                        # both sides: left 127.0.0.1, right 127.0.0.2
    ros2 launch rover_pilot_remastered base_station.launch.py left:=127.0.0.1 right:=127.0.0.2

Simulator wraps it for tests and tools/rehearsal.py: the same calls on every branch, whatever the link is (LINK.md).
"""
from __future__ import annotations

import argparse
import select
import socket
import sys
import threading
import time

from rover_pilot_remastered import protocol

BOOT, NO_COMMAND, ESTOP, WAIT_NEUTRAL, DRIVING = 0, 1, 2, 3, 4
FIRMWARE_VERSION = (3, 1, 0)  # firmware/include/config.h FIRMWARE_VERSION_*: the version this simulator mirrors


SIDE_WHEELS = {'left': (0, 2), 'right': (1, 3), None: (0, 1, 2, 3)}  # FL RL / FR RR / all four


class FakeController:
    """Python twin of drive::DriveController (no slew limit)."""

    def __init__(self, max_wheel_rpm: float = 94.7, command_timeout_ms: int = 300, side: str | None = None) -> None:
        self.max_wheel_rpm = max_wheel_rpm
        self.side = side
        self.command_timeout_ms = command_timeout_ms
        self.state = BOOT
        self.targets = [0.0, 0.0, 0.0, 0.0]
        self.last_command_ms: int | None = None

    def on_command(self, estop: bool, targets: tuple[float, ...], now_ms: int) -> None:
        self.last_command_ms = now_ms
        if estop:
            self.state, self.targets = ESTOP, [0.0] * 4
            return
        neutral = all(round(target * 10) == 0 for target in targets)
        if self.state != DRIVING:
            if not neutral:
                self.state, self.targets = WAIT_NEUTRAL, [0.0] * 4
                return
            self.state = DRIVING
        self.targets = list(targets)

    def update(self, now_ms: int) -> None:
        if self.state in (DRIVING, WAIT_NEUTRAL) and self.last_command_ms is not None \
                and now_ms - self.last_command_ms > self.command_timeout_ms:
            self.state, self.targets = NO_COMMAND, [0.0] * 4

    def pwm(self) -> tuple[int, int, int, int]:
        if self.state != DRIVING:
            return (0, 0, 0, 0)
        wheels = SIDE_WHEELS[self.side]
        return tuple(max(-255, min(255, round(target / self.max_wheel_rpm * 255))) if wheel in wheels else 0  # type: ignore[return-value]
                     for wheel, target in enumerate(self.targets))


class FakeEsp:
    """Runs a FakeController on a UDP socket: commands from `pc` only, DRIVE_STATUS to `pc` at 10 Hz."""

    def __init__(self, sock: socket.socket, pc: tuple[str, int], max_wheel_rpm: float = 94.7, verbose: bool = False,
                 side: str | None = None) -> None:
        self.sock, self.pc = sock, pc
        self.controller = FakeController(max_wheel_rpm, side=side)
        self.decoder = protocol.PacketDecoder()
        self.foreign = self.tails = 0
        self.connected = True  # False: the Ethernet cable is out (the ESP32 keeps running on its USB power)
        self.verbose = verbose
        self.stop_event = threading.Event()
        self.started = time.monotonic()
        self.seq = 0
        self.lock = threading.Lock()

    def now_ms(self) -> int:
        return int((time.monotonic() - self.started) * 1000)

    def run(self) -> None:
        next_status = 0.0
        last_report = None
        while not self.stop_event.is_set():
            ready, _, _ = select.select([self.sock], [], [], 0.005)
            if ready:
                self._receive()
            with self.lock:
                self.controller.update(self.now_ms())
                pwm = self.controller.pwm()
                state = self.controller.state
            now = time.monotonic()
            if now >= next_status:
                next_status = now + 0.1
                self._send_status()
            report = (state, pwm)
            if self.verbose and report != last_report:
                print(f'{self.controller.side or "":<5} {protocol.STATE_NAMES[state]:<12} PWM FL {pwm[0]:4} FR {pwm[1]:4} RL {pwm[2]:4} RR {pwm[3]:4}', flush=True)
                last_report = report

    def _receive(self) -> None:
        while True:
            try:
                data, (host, _port) = self.sock.recvfrom(2048)
            except (BlockingIOError, InterruptedError, OSError):
                return
            if not self.connected:
                continue  # cable out: nothing arrives
            if host != self.pc[0]:
                self.foreign += 1
                continue
            end = data.rfind(b'\x00') + 1  # complete packets end at the datagram's last 0x00
            if end < len(data):
                self.tails += 1
            for packet in self.decoder.feed(data[:end]):
                command = protocol.parse_drive_command(packet.payload) if packet.type == protocol.TYPE_DRIVE_COMMAND else None
                if command is not None:
                    with self.lock:
                        self.controller.on_command(command[0], command[1], self.now_ms())

    def _send_status(self) -> None:
        if not self.connected:
            return
        with self.lock:
            age = 0xFFFF if self.controller.last_command_ms is None else min(0xFFFF, self.now_ms() - self.controller.last_command_ms)
            bad = min(0xFFFF, self.decoder.bad + self.foreign + self.tails)
            status = protocol.DriveStatus(self.controller.state, age, self.controller.pwm(), self.decoder.good, bad,
                                          self.now_ms(), 1, self.controller.max_wheel_rpm, FIRMWARE_VERSION)
        wire = protocol.encode_packet(protocol.TYPE_DRIVE_STATUS, self.seq, protocol.drive_status_payload(status))
        self.seq = (self.seq + 1) & 0xFF
        try:
            self.sock.sendto(wire, self.pc)
        except OSError:
            pass  # nobody listening is fine for UDP; anything else is the PC's problem, as on the real link


def open_socket(host: str = '127.0.0.1', port: int = 0) -> socket.socket:
    """The ESP32's UDP socket; port 0 picks a free one (see getsockname())."""
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setblocking(False)
    sock.bind((host, port))
    return sock


def start_in_background(max_wheel_rpm: float = 94.7, pc: tuple[str, int] = ('127.0.0.1', 47701),
                        port: int = 0) -> tuple[FakeEsp, tuple[str, int]]:
    """A FakeEsp on 127.0.0.1 (a free port unless given), sending status to `pc`; returns it and its address."""
    sock = open_socket('127.0.0.1', port)
    fake = FakeEsp(sock, pc, max_wheel_rpm)
    threading.Thread(target=fake.run, name='fake-esp', daemon=True).start()
    return fake, sock.getsockname()


class Simulator:
    """The rover's two simulated ESP32s on this branch's link, for tests and tools/rehearsal.py: the left one on
    127.0.0.1 and the right one on 127.0.0.2, both on port 47700, sending status to the base station (127.0.0.1) on
    ports 47701 and 47702, the addresses of LINK.md moved to the loopback.
    The other branch has a Simulator with the same methods, so the rehearsal does not depend on the link.
    """

    HOSTS = {'left': '127.0.0.1', 'right': '127.0.0.2'}

    def __init__(self, port: int = 47700, pc_ports: tuple[int, int] = (47701, 47702), pc_host: str = '127.0.0.1') -> None:
        self.port, self.pc_host = port, pc_host
        self.pc_ports = dict(zip(('left', 'right'), pc_ports))
        self.fakes: dict[str, FakeEsp] = {}
        self._threads: dict[str, threading.Thread] = {}
        for side in ('left', 'right'):
            self._start(side)

    @property
    def launch_arguments(self) -> list[str]:
        """What the drive launch needs to reach these ESP32s."""
        return [f'left:={self.HOSTS["left"]}', f'right:={self.HOSTS["right"]}']

    @property
    def node_parameters(self) -> list[str]:
        """The drive_node --ros-args that reach them (ports included)."""
        return ['-p', f'left_host:={self.HOSTS["left"]}', '-p', f'right_host:={self.HOSTS["right"]}',
                '-p', f'master_port:={self.port}', '-p', f'left_local_port:={self.pc_ports["left"]}',
                '-p', f'right_local_port:={self.pc_ports["right"]}']

    @property
    def tool_arguments(self) -> list[str]:
        """What tools/wheel_test.py needs to reach them."""
        return ['--left', self.HOSTS['left'], '--right', self.HOSTS['right'], '--port', str(self.port),
                '--left-local-port', str(self.pc_ports['left']), '--right-local-port', str(self.pc_ports['right'])]

    def side_state(self, side: str) -> tuple[int, tuple[int, int, int, int]] | None:
        fake = self.fakes.get(side)
        if fake is None:
            return None
        with fake.lock:
            return fake.controller.state, fake.controller.pwm()

    def state(self) -> tuple[int, tuple[int, int, int, int]] | None:
        """(state, PWM per wheel) of the whole rover: each wheel's PWM from its side's ESP32, and the state both share,
        or else the one that is not DRIVING (left first). They keep running while their link is out."""
        left, right = self.side_state('left'), self.side_state('right')
        if left is None or right is None:
            return None
        if left[0] == right[0] or left[0] != DRIVING:
            state = left[0]
        else:
            state = right[0]
        return state, (left[1][0], right[1][1], left[1][2], right[1][3])

    def _sides(self, side: str | None) -> list[FakeEsp]:
        return [fake for name, fake in self.fakes.items() if side in (None, name)]

    def reset(self, side: str | None = None) -> None:
        """The EN button (of one side, or both): the ESP32 reboots, the cable stays."""
        for fake in self._sides(side):
            with fake.lock:
                fake.controller = FakeController(fake.controller.max_wheel_rpm, side=fake.controller.side)

    def unplug(self, side: str | None = None) -> None:
        """The link is cut (an ESP32's cable, or the radio for both): nothing gets through; the ESP32 times out."""
        for fake in self._sides(side):
            fake.connected = False

    def plug(self, side: str | None = None) -> None:
        """The link is back; the ESP32 still waits for a neutral command after its timeout."""
        for fake in self._sides(side):
            fake.connected = True

    def close(self) -> None:
        for side, fake in list(self.fakes.items()):
            fake.stop_event.set()
            self._threads[side].join(2)
            fake.sock.close()
        self.fakes.clear()

    def _start(self, side: str) -> None:
        fake = FakeEsp(open_socket(self.HOSTS[side], self.port), (self.pc_host, self.pc_ports[side]), side=side)
        self.fakes[side] = fake
        self._threads[side] = threading.Thread(target=fake.run, name=f'fake-esp-{side}', daemon=True)
        self._threads[side].start()


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description='The two simulated drive ESP32s (left and right) on UDP.')
    parser.add_argument('--left-host', default=Simulator.HOSTS['left'], help="the left ESP32's address")
    parser.add_argument('--right-host', default=Simulator.HOSTS['right'], help="the right ESP32's address")
    parser.add_argument('--port', type=int, default=47700, help="both ESP32s' UDP port")
    parser.add_argument('--pc-host', default='127.0.0.1', help='the only address they take commands from, and send status to')
    parser.add_argument('--left-pc-port', type=int, default=47701)
    parser.add_argument('--right-pc-port', type=int, default=47702)
    parser.add_argument('--max-wheel-rpm', type=float, default=94.7)
    args = parser.parse_args(argv)
    sides = {'left': (args.left_host, args.left_pc_port), 'right': (args.right_host, args.right_pc_port)}
    fakes = []
    try:
        for side, (host, pc_port) in sides.items():
            try:
                sock = open_socket(host, args.port)
            except OSError as error:
                print(f'cannot bind {host}:{args.port}: {error}', file=sys.stderr)
                return 1
            fakes.append(FakeEsp(sock, (args.pc_host, pc_port), args.max_wheel_rpm, verbose=True, side=side))
            print(f'fake {side} drive ESP32 on udp {host}:{args.port}, status to {args.pc_host}:{pc_port}', flush=True)
        print('Ctrl-C to stop', flush=True)
        threads = [threading.Thread(target=fake.run, daemon=True) for fake in fakes]
        for thread in threads:
            thread.start()
        while all(thread.is_alive() for thread in threads):
            time.sleep(0.2)
    except KeyboardInterrupt:
        pass
    finally:
        for fake in fakes:
            fake.stop_event.set()
            fake.sock.close()
    return 0


if __name__ == '__main__':
    sys.exit(main())
