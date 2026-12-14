# The link to the drive ESP32s: Ethernet through W5500s, over the radio (`ethernet-udp`)

On this branch the rover has **no computer**. Two ESP32s drive it, one per side, each with a W5500 Ethernet module on
its SPI bus. Both W5500s plug into a network switch on the rover, together with the MikroTik radio. The base station
laptop runs everything ROS (`joy`, `base_teleop`, `drive_node`) and sends the drive packets (README, "Protocol") to
both ESP32s in UDP datagrams over the radio, one or more complete packets per datagram, each ending in `0x00`.

```text
BASE STATION LAPTOP (192.168.1.50)                    RADIO          ROVER SWITCH
PS5 ─▶ joy ─▶ base_teleop ─▶ /cmd_vel, /rover/estop                 ┌─▶ left ESP32  (192.168.1.71) ─▶ FL, RL motors
                 └─▶ drive_node ── DRIVE_COMMAND 50 Hz ── MikroTik ─┤
                       ◀── DRIVE_STATUS 10 Hz from each ──          └─▶ right ESP32 (192.168.1.72) ─▶ FR, RR motors
```

Both ESP32s get the same DRIVE_COMMAND with all four wheel targets; each applies its own side's two and reports PWM 0
for the other side's wheels. ROS traffic no longer crosses the radio: all nodes run on the base station.

## On this branch

- Link: Ethernet (W5500, UDP) through the rover's switch and the radio. Left ESP32 192.168.1.71:47700, right ESP32
  192.168.1.72:47700; the base station 192.168.1.50 receives their status on ports 47701 (left) and 47702 (right)
- Firmware: fw 3.1.0 (Arduino-ESP32 core 3.x), one build per side. Flash over USB:
  `cd firmware && pio run -e left -t upload` on the left board, `pio run -e right -t upload` on the right one
- Base station: `ros2 launch rover_pilot_remastered base_station.launch.py` (starts the drive node too)

## Addresses

All three are static, on the radio network (192.168.1.0/24). They are set in `firmware/include/config.h`
(`BASE_IP_OCTETS`, `LEFT_ESP_IP_OCTETS`, `RIGHT_ESP_IP_OCTETS`) and the launch arguments `left:=` / `right:=`.

| Device | Address | Notes |
|---|---|---|
| Base station laptop | 192.168.1.50 | **Must be static**: each ESP32 takes commands only from this address |
| Left ESP32 | 192.168.1.71 | listens on UDP 47700, sends status to the base station's port 47701 |
| Right ESP32 | 192.168.1.72 | listens on UDP 47700, sends status to the base station's port 47702 |
| Rover laptop (old) | 192.168.1.68 | not used any more; don't reuse this address for an ESP32 while it may still come up |

Check that nothing else on the radio network uses these addresses (`ping` them before the ESP32s are on). Each W5500
gets its MAC address from its ESP32's factory ID, so the two never clash.

Give the base station's port to the radio the static address once (no gateway needed: everything is on the same
subnet; keep the gateway if this port is also your internet route):

```bash
sudo nmcli connection add type ethernet ifname <port> con-name rover-radio ipv4.method manual \
  ipv4.addresses 192.168.1.50/24 ipv6.method disabled connection.autoconnect yes
sudo nmcli connection up rover-radio
ping -c 3 192.168.1.71 && ping -c 3 192.168.1.72   # the ESP32s answer once their firmware is running
```

To use other addresses, change `config.h`, reflash both boards, and launch with `left:=` / `right:=`.

## Wiring

Each ESP32 has a generic W5500 board (RJ45 jack with magnetics, a 2×5 or 2×6 header) and two motor drivers. The two
boards' W5500s are wired differently (as built); `config.h` picks the pins by the firmware build (`-e left` / `-e right`).

| W5500 board | ESP32 | Notes |
|---|---|---|
| 3.3V (or V, 3V3) | 3V3 | About 130 mA peak, from the DevKit's regulator. Leave a 5V pin unconnected. Put a 100 µF and a 100 nF capacitor across 3.3V and GND at the W5500 board ("If the link drops out" below) |
| GND | GND | |
| SCLK (SCK) | left GPIO 18, right GPIO 16 | 8 MHz SPI (`W5500_SPI_MHZ`); keep the wires short (under about 10 cm) |
| MOSI (MO) | left GPIO 23, right GPIO 17 | |
| MISO (MI) | left GPIO 19, right GPIO 34 | GPIO 34 is input-only, fine for MISO |
| SCS (CS, SS) | GPIO 5 (both) | a strapping pin, but its boot level (high) is the idle level of a chip select: no pull-down on it |
| INT | left not wired (`-1`, polled every 10 ms), right GPIO 35 | input-only |
| RST | GPIO 4 | the driver resets the W5500 at start-up |

| Motor driver | DIR | PWM |
|---|---|---|
| Left front (FL) | GPIO 32 | GPIO 33 |
| Left rear (RL) | GPIO 12 | GPIO 13 |
| Right front (FR) | GPIO 25 | GPIO 26 |
| Right rear (RR) | GPIO 22 | GPIO 23 |
| Right middle (not driven; `DRIVE_MIDDLE_WHEEL`) | GPIO 32 | GPIO 33 |

GPIO 12 (left rear DIR) is a strapping pin: if the left board fails to boot with its motor driver connected (the
driver pulls it high at power-up), move that wire to a free non-strapping GPIO and update `config.h`. GPIO 21 stays free for the profiling build's loop marker.

**Power, and the kill switch.** Each ESP32 runs from the rover battery through a 5 V buck converter into its 5V (VIN)
pin, after the kill switch. The kill switch therefore turns the ESP32s off with the motors, and they boot with the
motors off and wait for centred sticks. Don't power a board from USB and the buck at the same time; unplug the buck
(or switch the kill switch off) while flashing over USB. The Ethernet magnetics keep the Ethernet cables from adding
a ground path.

## Safety with two ESP32s

Each ESP32 stops its own side 300 ms after its last valid command, as before. Neither can see the other, so the base
station's drive node (`drive_logic.SideGuard`) stops both when one is in trouble:

| Situation | What happens | Time to stop |
|---|---|---|
| Radio link lost | No commands reach either ESP32; each one's timeout | ≤ 0.3 s after the last command arrived |
| One ESP32 loses power, its cable or reboots | Its side stops at once (or after 0.3 s). Its status stops; the drive node e-stops the other side | the other side: about 0.5 s (`side_lost_s`) plus the radio's delay |
| One ESP32 reports it is not driving (rebooted, timed out) while the other is | The drive node e-stops both | the next status (≤ 0.1 s) plus the radio's delay |
| The failed side comes back with a stick pushed | Both stay e-stopped until the sticks are centred | — |

So for up to about half a second one side can still drive while the other has stopped, and the rover swerves toward
the stopped side. The physical kill switch is the hard stop.

## Base station

- **Interface pinning.** `interface:=<port>` (the base station's port to the radio) makes the drive node send only
  through that port (Linux `IP_UNICAST_IF`), so with the radio cable out the commands cannot leave through Wi-Fi, and
  `/diagnostics` shows the port's carrier. Optional when the laptop has only that one network.
- **One program at a time.** `drive_node`, `tools/wheel_test.py` and `tools/profile.py` all use UDP ports 47701 and
  47702; the second one to start gets "port in use".
- **ROS 2.** All nodes run on the base station, so ROS needs no network at all. The README's CycloneDDS file still does
  no harm and keeps other ROS traffic (cameras, Nav2) off multicast over the radio.

## Launch arguments

| Argument | Default | Meaning |
|---|---|---|
| `left:=` | `192.168.1.71` | the left ESP32's address |
| `right:=` | `192.168.1.72` | the right ESP32's address |
| `interface:=` | (none) | the base station's port to the radio (above) |
| `drive:=` | `true` | `base_station.launch.py` only: also start the drive node. `false` to run `drive.launch.py` on its own |

`master_port` (47700), `left_local_port` (47701) and `right_local_port` (47702) are in `config/drive.yaml` and must equal
`ESP_UDP_PORT`, `LEFT_BASE_UDP_PORT` and `RIGHT_BASE_UDP_PORT` in `firmware/include/config.h`.

The bench tools take the same settings as options: `python3 tools/wheel_test.py` (`--left`, `--right`, `--port`,
`--left-local-port`, `--right-local-port`, `--interface`), and `tools/profile.py --side left|right`. They need nothing
beyond the Python standard library.

## Firmware

- Arduino-ESP32 core **3.x** only: the W5500 goes through its `ETH` library (ESP-IDF's W5500 driver and lwIP), and
  core 2.x has no SPI Ethernet. `firmware/platformio.ini` pins the platform to pioarduino 55.03.311 (core 3.3.11), so
  every computer builds the same firmware.
- `-e left` and `-e right` set `DRIVE_SIDE`, which picks the board's address, its status port and which two wheel
  targets of the command it applies. A plain build without a side stops with an `#error`.
- After a reset, the Ethernet link takes 1–3 s to come up; the motors stay off until a neutral command anyway.
- The network never blocks the control loop. With the link out, no commands arrive and the 300 ms timeout stops the
  motors.
- **Link watchdog.** Once commands have been heard, 2 s without one restarts the ESP32 (`LINK_RESTART_SILENCE_MS` in
  `config.h`; 0 turns it off). That initialises the W5500 again if it had dropped out ("If the link drops out" below).
  A radio dropout longer than 2 s also restarts both ESP32s; that costs nothing, their motors are already off. The
  base station log shows `left ESP32 lost` and, about 3 s later, `left ESP32 back`, and `/diagnostics` shows
  `esp_reset_reason` 3 (software reset) and a small `esp_uptime_s`.
- Each ESP32 takes commands only from the base station's address. Datagrams from any other address, and a packet cut
  off at the end of a datagram, are dropped and counted in `esp_rx_bad`.
- The USB port is not part of the link. It prints a few lines at 115200 baud: the side, the firmware version and
  whether the W5500 started at boot, then "Ethernet link up/down". `pio device monitor` shows them.

## Bench checks (wheels off the ground)

1. **Link:** after flashing, each jack's LEDs light, the USB text says `W5500 started`, and from the base station
   `ping -c 3 192.168.1.71` and `ping -c 3 192.168.1.72` answer.
2. **Wheels:** `python3 tools/wheel_test.py` (README, "First test on the bench"): every line says **fw 3.1.0 / 3.1.0**,
   and FL/RL move only wheels on the left, FR/RR only wheels on the right. If they are the other way round, the boards
   are swapped: flash `-e left` on the other one.
3. **One side lost:** while driving, pull one ESP32's Ethernet cable at the switch. Its side stops within 0.3 s, the
   other within about 0.5 s more; the base station log says `stopped: right ESP32 not answering`. Plug it back with a
   stick pushed: nothing moves until the sticks are centred.
4. **Radio lost:** while driving, pull the radio's cable at the switch (or at the base station). Both sides stop
   within 0.3 s.
5. **`/diagnostics`:** one entry per side (`rover drive left`, `rover drive right`). `link_send_errors` and
   `esp_rx_bad` stay at 0 while the links are up.

## If the link drops out while driving

What it looks like: one side stops after some seconds of driving (and the drive node then stops the other); the base
station cannot even `ping` that ESP32 although its jack's LEDs are on; pressing EN on the ESP32 brings it back.

What happens: the W5500 resets or loses its registers while the ESP32 keeps running. Its LEDs come back on by
themselves, but its MAC address and socket setup are gone, and nothing gets through until it is initialised again.
The usual causes are on the board, not in the code: a dip on the W5500's 3.3 V supply, or noise on the SPI wires,
when the motors start.

The link watchdog (above) restarts the ESP32 two seconds after the commands stop, so the rover is drivable again
after about 5 s. That hides the fault; it does not remove it. To find and remove it, wheels off the ground:

1. **Is it the motors?** Unplug the motor power, keep the ESP32 on, and "drive" for five minutes. `esp_uptime_s` in
   `/diagnostics` keeps counting up and `esp_reset_reason` stays what it was: the W5500 is fine without motor
   current, so the cause is supply or noise from the motors. If it still restarts, it is the wiring or the board.
2. **Supply.** Solder or plug a 100 µF electrolytic and a 100 nF ceramic capacitor across 3.3V and GND right at the
   W5500 board. If that helps but not fully, give the W5500 its own 3.3 V regulator from the 5 V buck instead of the
   DevKit's 3V3 pin. Measure 3.3V at the W5500 while a motor starts: it must stay above 3.1 V.
3. **SPI wires.** Keep them under 10 cm, away from the motor wires, with GND next to SCLK. Try `W5500_SPI_MHZ 4`.
   Add a 10 kΩ resistor from the W5500's RST pin to 3.3V, so a glitch on that wire cannot reset the chip.
4. **Grounds.** One thick ground from the motor drivers to the battery; each ESP32's ground joins it at one point,
   not through the W5500 board.

## Simulator

`fake_esp` runs both ESP32s over UDP on the loopback: the left one on 127.0.0.1 and the right one on 127.0.0.2, both
on port 47700, with status to ports 47701 and 47702.

```bash
ros2 run rover_pilot_remastered fake_esp
ros2 launch rover_pilot_remastered base_station.launch.py left:=127.0.0.1 right:=127.0.0.2
```

## Troubleshooting

| What you see | Usual cause |
|---|---|
| `UDP port 47701 is in use` (or 47702) | Another `drive_node` or a bench tool is running: stop it |
| `nothing heard from the left ESP32` | Its power (buck, kill switch), its cable to the switch, the radio; the base station is not 192.168.1.50 (`ip -br addr`); the board runs the other side's firmware or fw 3.0.x |
| Both sides never heard, but `ping` works | A firewall drops UDP 47701/47702 (`sudo ufw status`), or the base station's address differs from `BASE_IP_OCTETS` |
| USB text: `W5500 NOT answering` | SPI wiring (SCLK/MOSI/MISO/CS swapped or loose), the W5500's 3.3 V or GND, or RST. Try `W5500_SPI_MHZ 4` with long wires |
| One side stops after some seconds of driving and is back about 5 s later; `esp_reset_reason` 3 | The W5500 dropped out and the firmware restarted itself: "If the link drops out while driving" above |
| `stopped: ... centre the sticks` | A side was lost or stopped: centre the sticks, then drive again |
| The rover stops now and then on a weak radio link | Commands lost for 300 ms, or a status for 0.5 s: improve the link; raising `COMMAND_TIMEOUT_MS` / `side_lost_s` trades stopping distance for fewer stops |
| `interface: ... NOT pinned` in `/diagnostics` | The `interface:=` name is wrong: compare with `ip -br link` |
| `esp_rx_bad` rising | Datagrams from another device to port 47700, or corrupted packets |
| After `git switch main`, nothing works | `main` is the single-ESP32 USB edition with a rover laptop: flash `main`'s firmware (2.x) |

## Files

The link-specific code on this branch; `main` has its own versions of these, everything else is shared.

| File | What it does here |
|---|---|
| `firmware/src/net_link.cpp/.h` | the W5500 (ETH), the static address, the UDP socket |
| `firmware/lib/udp_frames/` | datagram rules, the source check and the link watchdog (unit-tested: `test/test_udp/`) |
| `firmware/src/main.cpp`, `firmware/include/config.h`, `firmware/platformio.ini` | the side, the link glue, the W5500 and motor pins, the addresses, core 3.x |
| `ros2_ws/.../udp_link.py` | the base station side of one ESP32's link: datagrams, source check, interface pin, carrier |
| `ros2_ws/.../drive_node.py`, `drive_logic.py` (`SideGuard`) | drives both ESP32s; stops both when one is lost; per-side `/diagnostics` |
| `ros2_ws/.../fake_esp.py` | the two simulated ESP32s on UDP (`Simulator` for the tests and the rehearsal) |
| `ros2_ws/.../launch/base_station.launch.py`, `drive.launch.py`, `config/drive.yaml` | `left:=`, `right:=`, `interface:=`, the ports |
| `tools/wheel_test.py`, `tools/profile.py` | talk UDP to both ESP32s (the profiler to one) |
| `ros2_ws/.../test/test_udp_link.py`, `test_end_to_end.py`, `test_ros_integration.py` | run over UDP |
| `udev/99-rover-drive.rules` | not used here; kept, so an installed rule keeps working after `git switch main` |
