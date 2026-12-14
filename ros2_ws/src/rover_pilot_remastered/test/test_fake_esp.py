"""The two simulated ESP32s on UDP (fake_esp.Simulator): what the rehearsals and tests plug and unplug."""
import os
import socket

from rover_pilot_remastered import fake_esp


def free_port() -> int:
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as probe:
        probe.bind(('127.0.0.1', 0))
        return probe.getsockname()[1]


def open_descriptors() -> int:
    return len(os.listdir('/dev/fd'))


def test_plugging_and_unplugging_leaks_no_file_descriptors():
    simulator = fake_esp.Simulator(port=free_port(), pc_ports=(free_port(), free_port()))
    try:
        before = open_descriptors()
        for _ in range(10):
            simulator.unplug()
            simulator.plug()
        assert open_descriptors() == before
        assert simulator.state() is not None  # the ESP32s keep running while their link is out
    finally:
        simulator.close()


def test_close_frees_the_port_for_the_next_simulator():
    port, pc_ports = free_port(), (free_port(), free_port())
    before = open_descriptors()
    fake_esp.Simulator(port=port, pc_ports=pc_ports).close()
    second = fake_esp.Simulator(port=port, pc_ports=pc_ports)  # binds the same port again
    try:
        assert second.launch_arguments == ['left:=127.0.0.1', 'right:=127.0.0.2']
        assert second.tool_arguments == ['--left', '127.0.0.1', '--right', '127.0.0.2', '--port', str(port),
                                         '--left-local-port', str(pc_ports[0]), '--right-local-port', str(pc_ports[1])]
    finally:
        second.close()
    assert open_descriptors() == before
