# rover_pilot_remastered

Safe drive control for the current rover, a PS5 controller at the base station and ROS 2 Humble. It replaces the old `rover_pilot` drive path (`drive_node` + `ctrl.py` + the single-ESP32 firmware).

**On this branch (`ethernet-udp`) the rover has no computer**: two ESP32s, one per side (two wheel motors each), sit on
the rover's network switch with W5500 Ethernet modules, and the base station laptop drives them over the MikroTik
radio. Everything ROS runs on the base station.

```text
BASE STATION LAPTOP                                                          RADIO + ROVER SWITCH
PS5 ─▶ joy_node ─/joy─▶ base_teleop ─┬─ /cmd_vel (20 Hz) ──────▶ drive_node ──UDP──┬─▶ left ESP32  ─▶ FL, RL motors
                                      └─ /rover/estop (10 Hz) ──▶  DRIVE_COMMAND 50 Hz └─▶ right ESP32 ─▶ FR, RR motors
                                                                   ◀── DRIVE_STATUS 10 Hz from each
```

`/cmd_vel` is the standard ROS velocity topic (m/s, rad/s), so Nav2 can drive the rover through the same path later.
The link to the ESP32s depends on the branch (below); [LINK.md](LINK.md) describes this branch's: addresses, wiring,
power and what happens when one side is lost.

## Branches

| Branch | Link to the drive ESP32 | Firmware |
|---|---|---|
| `main` | the ESP32's USB port, serial at 115200 baud | 2.0.x |
| `ethernet-udp` | **two** ESP32s (left and right side), each with a W5500 on the rover's switch, UDP over the radio from the base station; no rover computer; battery power through a 5 V buck after the kill switch | 3.1.x |

The controls, the safety rules, `base_teleop`, `/cmd_vel` and the configuration are the same on both. On `main` the
drive node runs on the rover laptop (`rover.launch.py`); here it runs on the base station (`base_station.launch.py`
starts it), with one more safety rule: when one ESP32 is lost or stops, the other is stopped too (LINK.md, "Safety with
two ESP32s").

**Switching.** Run `tools/install_hooks.sh` once in each clone (base station, your computer). From then
on every `git switch main` / `git switch ethernet-udp`, and every `git pull`, rebuilds `ros2_ws` by itself and prints
what the branch needs (LINK.md, "On this branch"). Then flash the matching firmware (Setup, step 1) and launch as
usual. On `ethernet-udp` the base station runs the drive node too, so it must be on this branch as well.

**Changing code.** Anything that is not about the link goes on `main` first and is then merged into `ethernet-udp`
(`git switch ethernet-udp && git merge main`). Link code lives in its own files (LINK.md, "Files"), so these merges
stay clean.

## What was wrong before, and what this fixes

| Old behaviour | Now |
|---|---|
| The ESP32 kept the last command forever: if `drive_node` died or the radio link dropped, the rover kept driving at the last PWM | The firmware stops the motors when no valid command has arrived for **300 ms**. `drive_node` sends 50 times a second whether or not the joystick moves |
| The firmware read 2 bytes after seeing 1; a missing byte read as −1 → **255 (full speed)**, and one lost byte swapped command and speed forever | Commands are framed (COBS + CRC-16); anything incomplete or corrupted is dropped and can never become a speed |
| `find_port()` opened every USB serial port to look for the text "drive", which can reset ESP32s | The ESP32 has a fixed address (a udev name, or a static IP on `ethernet-udp`); nothing scans ports |
| 5 discrete commands, and turning overrode driving (no arcs), no deadzone | Proportional arcade drive: speed and turn combine; deadzone; slow mode |
| No software stop | Latched joystick e-stop with a heartbeat; see below. The physical kill switch is still the hard stop |
| The firmware printed text on the same serial line; its control loop never yielded (watchdog warnings) | Only protocol packets on the line; non-blocking loop with a watchdog |

## Controls (PS5)

| Control | Action |
|---|---|
| Left stick up / down | Forward / backward (proportional) |
| Right stick left / right | Turn left / right (proportional; combines with the left stick for arcs; alone it spins in place) |
| **L1** (hold) | Slow mode: 35 % of normal speed |
| **Circle** | **E-stop**: latches immediately, the rover stops |
| **Options** | Release the e-stop: only works with **both sticks centred** |

The e-stop starts **latched**. After launching, centre the sticks and press Options to start driving.

**Connect the PS5 by USB cable at the base station.** The "controller lost" stop below relies on `joy` noticing the disconnect, which a USB unplug triggers at once. Over Bluetooth, a controller whose battery dies or that goes out of range can stay "connected" for several seconds while `joy` keeps repeating the last stick position, so the rover keeps moving until Linux gives up on it. If you must use Bluetooth, keep the controller charged and close to the base station, and remember Circle and the kill switch.

## Safety behaviour

| Situation | What happens | Time to stop | To drive again |
|---|---|---|---|
| Circle pressed | E-stop latched at the base station, sent to the rover | next command (≤ 20 ms) | Options with sticks centred |
| PS5 unplugged (USB) / `joy` node dies | `base_teleop` latches the e-stop | ≤ 0.6 s (0.5 s joystick timeout + one tick) | reconnect, Options with sticks centred |
| `base_teleop` stopped with Ctrl-C | It sends a final e-stop before exiting | next command (≤ 20 ms) | restart, Options with sticks centred |
| Base station laptop dies or **radio link lost** | No commands reach the ESP32s; firmware timeout | ≤ 0.3 s | link back, Options with sticks centred |
| `drive_node` killed / crashes, base station laptop sleeps | Same as above | ≤ 0.3 s | restart `drive_node`; the ESP32s wait for centred sticks |
| **One** ESP32 lost (power, its cable, a reboot) or stopped | Its side stops; `drive_node` e-stops the other side | the other side about 0.5 s (LINK.md) | centre the sticks |
| ESP32 resets or powers up | Motors off at boot | immediate | the ESP32 waits for centred sticks |
| ESP32 firmware hangs | The loop watchdog resets it; motors off at boot | ≤ 1 s | the ESP32 waits for centred sticks |
| Commands resume while a stick is pushed | The ESP32 stays stopped (`WAIT_NEUTRAL`) | — | centre the sticks |
| Kill switch | Battery cut | immediate | switch on, then as above |

The rule behind "centred sticks": after any stop, the ESP32 will not move again until it has received an all-zero command. This prevents a lurch when the link comes back with a stick still pushed. The status LED shows the state: **solid** = driving, **fast blink** = e-stop, **slow blink** = waiting for commands or centred sticks.

Kill-switch note: on this branch the ESP32s are powered from the battery through a 5 V buck after the kill switch, so they power off with the motors and the boot interlock covers switching back on. (On `main`, powered from the laptop's USB, the ESP32 stays on: centre the sticks or press Circle before switching back on.)

## Layout

```text
firmware/                      PlatformIO project for the drive ESP32 (DOIT ESP32 DevKit V1, Arduino)
  include/config.h             pins, directions, timeout, speed calibration, slew rate
  lib/drive_core/              protocol + safety state machine (plain C++, unit-tested on the PC)
  src/main.cpp                 ESP32 glue: link, PWM, LED, watchdog
  src/profiler.cpp             CPU, loop-time, heap and stack measurement (profiling build only: pio run -e profile-left)
  test/test_native/            unit tests: pio test -e native
ros2_ws/src/rover_pilot_remastered/   ROS 2 Humble package (Python)
  rover_pilot_remastered/      base_teleop, drive_node, fake_esp (simulator), protocol, kinematics, logic
  config/drive.yaml            parameters of base_teleop and drive_node
  config/wheels/*.yaml         one file per wheel type
  launch/                      base_station.launch.py (includes drive.launch.py)
  test/                        pytest (protocol, kinematics, e-stop logic, end-to-end, ROS integration)
tools/gen_test_vectors.py      generates byte-exact test vectors shared by the C++ and Python tests
tools/wheel_test.py            ROS-free wheel identification test for the bench
tools/rehearsal.py             dress rehearsal of the bench test against the simulated ESP32 and PS5
tools/profile.py               measures the ESP32's CPU load and memory under worst-case commands (profiling build)
tools/install_hooks.sh         once per clone: rebuild ros2_ws after every branch switch and pull (tools/git-hooks/)
LINK.md                        this branch's link: addresses, wiring, two-ESP32 safety, launch arguments, simulator, its files
```

## Setup

### 1. Flash the firmware

With PlatformIO (VS Code extension or CLI), from `firmware/`:

```bash
pio test -e native                          # optional: unit tests on your computer
pio run -e left -t upload                   # build and flash the LEFT side's ESP32 over USB
pio run -e right -t upload                  # and the RIGHT side's (plug that board in instead)
```

Settings are in `include/config.h`: the side's address, pins and directions, and the defaults are a 300 ms timeout, `MAX_WHEEL_RPM` 94.7, a 250 ms ramp to full speed and a 1 s loop watchdog. Which Arduino-ESP32 cores it builds on, and the link's own settings, are in LINK.md.

Both boards use the same pins (LINK.md, "Wiring"); none of the motor pins is a strapping pin.

### 2. Rover

On this branch the rover has no computer: wire the two ESP32s, their W5500s and the radio to the switch, flash `-e left`
and `-e right` (step 1), and check the addresses: LINK.md, "Addresses" and "Wiring".

### 3. Base station laptop (Ubuntu 22.04 + ROS 2 Humble)

```bash
sudo apt install ros-humble-joy ros-humble-rmw-cyclonedds-cpp ros-humble-diagnostic-msgs
# copy or clone the folder, then build the same package:
cd ~/rover_pilot_remastered/ros2_ws && source /opt/ros/humble/setup.bash && colcon build --symlink-install
```

Connect the PS5 controller (USB, or Bluetooth pairing in Ubuntu settings). Check the mapping once:

```bash
ros2 run joy joy_node &          # then: ros2 topic echo /joy
```

- Push the left stick **up**: the `axes` index that goes to **+1.0** is `axis_linear`.
- Push the right stick **left**: the `axes` index that goes to **+1.0** is `axis_angular`.
- Press the buttons you want for e-stop, release and slow mode: their `buttons` indices are `estop_button`, `release_button`, `slow_button`.

Put them in `config/drive.yaml` (base_teleop section; `invert_*` if a direction is reversed), commit and push, then pull on the base station (with the hooks installed, the pull rebuilds; otherwise rebuild by hand).

### 4. Every terminal on the base station

On the base station, once: a CycloneDDS config that keeps ROS data off multicast. With no rover computer the drive needs no ROS traffic over the radio, but other ROS machines on the rover network (cameras, Nav2) still do.

```bash
cat > ~/cyclonedds.xml <<'EOF'
<?xml version="1.0" encoding="UTF-8"?>
<CycloneDDS xmlns="https://cdds.io/config">
  <Domain Id="any">
    <General>
      <AllowMulticast>spdp</AllowMulticast>
    </General>
  </Domain>
</CycloneDDS>
EOF
```

Why: both laptops reach the radio through a cable, so CycloneDDS takes the network for a wired one and sends a topic
as multicast once two or more processes read it. The MikroTik relays multicast over the air at its slowest rate and
without retries. Heartbeats then get lost, and large data (the ZED's point cloud, on `visual-odom-serial`, is about
150 Mbit/s that way) fills the link until the two radios lose each other. With `spdp`, multicast is used only to
find the other machine; all data goes unicast, and data between nodes on the same laptop never leaves it. Both launch
files print a warning when this is missing.

Then add to `~/.bashrc` on the base station (and on any other ROS machine, with the same values):

```bash
source /opt/ros/humble/setup.bash
source ~/rover_pilot_remastered/ros2_ws/install/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI=file://$HOME/cyclonedds.xml
export ROS_DOMAIN_ID=<your team's domain id>
```

Check the link: run `ros2 topic list` on one machine while a node runs on the other.

**Rebuild after every change.** `ros2 launch` runs the installed copy of the package. With some setuptools versions `--symlink-install` still copies the files, so an edited `config/drive.yaml`, a wheel profile or updated code takes effect only after `cd ~/rover_pilot_remastered/ros2_ws && colcon build --symlink-install` (about a second) and a relaunch. The git hooks (`tools/install_hooks.sh`) do this after every branch switch and pull, but not after your own edits. `python3 tools/rehearsal.py` checks it first.

## Daily workflow

1. Kill switch on; the ESP32s boot (motors off).
2. Base station: `ros2 launch rover_pilot_remastered base_station.launch.py` (the PS5, the teleop and the drive node)
3. Centre both sticks and press **Options**. Drive.
4. Stop with **Circle**; in an emergency, the kill switch.

Launch arguments:
- `wheels:=wheel_28cm` (default) or `wheels:=wheel_other`;
- the link's own arguments (LINK.md, "Launch arguments"), for example `left:=` / `right:=` to reach the ESP32s at other addresses;
- `device_id:=1` at the base station if several controllers are connected.

The drive node's log shows every state change (`stopped: e-stop`, `driving enabled`, `left ESP32 state: DRIVING`). `ros2 topic echo /diagnostics` shows each ESP32's status, PWM per wheel and link counters.

## First test on the bench (wheels off the ground!)

1. **Wheel identity and direction**, without ROS (stop `drive_node` first):
   ```bash
   python3 ~/rover_pilot_remastered/tools/wheel_test.py
   ```
   Run it on the base station. It reaches both ESP32s at this branch's addresses (LINK.md) and sends neutral until both are ready, then spins FL, FR, RL and RR forward one at a time, then all forward, then a right turn in place. Each line shows both firmware versions: they must be **this branch's** (LINK.md, "On this branch"). Check that each named wheel turns **forward**. If one turns backward, flip its `forward_level` in `firmware/include/config.h` (front or rear, for that side) and reflash that board.

   If "FL forward only" spins a right-side wheel, the boards are swapped: flash `-e left` on the board that is on the left, and `-e right` on the other, rather than using `swap_sides`, so FL/FR/RL/RR mean the same everywhere. If FL and RL are swapped with each other, swap the front and rear motor drivers' wires on that board.
2. **Joystick:**
   - Left stick up = forward.
   - Right stick right = rover turns **right**. If it turns left while forward is correct, set `swap_sides: true` in `config/drive.yaml` (left/right motors wired the other way round). Don't invert the joystick axis: `/cmd_vel` must stay correct for Nav2.
   - L1 = slower.
3. **Stops**; each must stop the wheels within the time in the safety table:
   - Circle (the rover stops within about 0.1 s);
   - pressing Options with a stick pushed (must be refused);
   - unplugging the PS5;
   - `Ctrl-C` on the base station launch;
   - unplugging the radio's cable;
   - unplugging **one** ESP32's Ethernet cable at the switch (both sides must stop; LINK.md, "Bench checks");
   - pressing one ESP32's EN (reset) button while a stick is pushed (both sides stop; nothing moves until centred).
4. Watch `/diagnostics`: `esp_rx_bad` should stay at 0.

## Configuration

`config/drive.yaml` and `config/wheels/*.yaml`. Use decimal points for numbers: ROS 2 parameters are typed. After editing, rebuild (`colcon build --symlink-install`) on that machine and relaunch.

| Parameter | Default | Meaning |
|---|---|---|
| `track_width_m` | 0.84 | Distance between left and right wheel centres |
| `max_wheel_rpm` | 94.7 | Wheel rpm at full PWM. **Must equal `MAX_WHEEL_RPM` in the firmware**; the drive node warns if not. 94.7 rpm on a 0.28 m wheel is 5 km/h |
| `turn_track_factor` | 1.0 | Raise above 1 if the rover turns less than commanded (skid-steer slip). Only matters for Nav2 accuracy |
| `wheel_diameter_m` / `wheel_width_m` | 0.28 / 0.14 | Per wheel type, in `config/wheels/` |
| `max_linear_speed` / `max_angular_speed` | auto | Full-stick speed; auto = rover top speed / spin in place at full PWM |
| `deadzone`, `slow_scale` | 0.08, 0.35 | Stick deadzone; slow-mode factor |
| `estop_button`, `release_button`, `slow_button` | 3, 1, 4 | Circle, Options, L1, as `joy_node` numbers this PS5 |
| `cmd_timeout_s` / `estop_timeout_s` | 0.3 / 0.5 | Drive node: stale `/cmd_vel` → zero; stale e-stop heartbeat → e-stop |
| `side_lost_s` | 0.5 | Drive node: one ESP32's status missing this long → e-stop to both sides |
| `require_estop_heartbeat` | true | Set false only for autonomous runs that must continue without the base station link |
| `swap_sides` | false | Swap left and right (wiring fix) |
| link settings | | LINK.md, "Launch arguments" |

**Second wheel type:** measure its diameter, put it in `config/wheels/wheel_other.yaml`, and launch both sides with `wheels:=wheel_other`. The firmware doesn't change: max wheel rpm is a motor property. The top speed follows from the new diameter.

## Testing without hardware

The simulated ESP32s (`fake_esp`) run on this branch's link; LINK.md, "Simulator", shows how to start them and point
the base station launch at them.

```bash
# Dress rehearsal of the whole bench test: real launch files, simulated ESP32 and PS5, every stop timed (about 1 min)
python3 tools/rehearsal.py                                          # ROS sourced and the workspace built; exit 1 on any FAIL

# Test suites
cd ros2_ws/src/rover_pilot_remastered && python3 -m pytest test   # protocol, kinematics, e-stop logic, end-to-end, ROS integration
cd firmware && pio test -e native                                  # firmware state machine and protocol
python3 tools/gen_test_vectors.py --check                          # C++ and Python vectors agree
```

On a machine with ROS sourced, add `-p no:launch_testing -p no:launch_ros` to pytest if ROS's own pytest plugins complain.

The rehearsal and the ROS tests release the e-stop and drive at full speed. So they never use the `ROS_DOMAIN_ID` of
your shell: they run in ROS domains of their own (63 and 87; `--domain`, `ROVER_TEST_DOMAIN`), and refuse to start if
another node is already in that domain, also one on another computer. A rover that is switched on cannot hear them.

## Measuring CPU and memory

The profiling build is the same firmware plus a measurement module (`src/profiler.cpp`) that reports once a second in a `PROFILE` packet. The normal builds (`left`, `right`) compile none of it, so its machine code is unchanged.

- **CPU load per core**: FreeRTOS counts how long each core's idle task runs; load = 1 − idle time / elapsed time, per 100 ms window. It counts everything the chip does (this firmware, the serial and PWM drivers, the watchdog, task switches), not only the drive code. **Peak** is the busiest 100 ms window. The firmware runs on core 1; core 0 runs only system tasks.
- **Loop passes**: how long each pass of `loop()` is busy, from its start to `delay(1)`. A pass starts every 1000 µs, so the longest pass shows the headroom.
- **Memory**: free heap and its lowest value since boot; the most of the loop task's 8 KB stack ever used.
- **The profiler's own time**, so it can be subtracted: the normal firmware is that much lighter.
- **GPIO 21** is high while `loop()` is busy, for a logic analyser or scope (`-DPROFILE_MARKER_PIN=-1` turns it off).

Wheels off the ground, `drive_node` stopped (only one program may talk to the ESP32s). One board at a time:

```bash
cd firmware && pio run -e profile-left -t upload               # 1. flash the profiling build (or profile-right)
python3 tools/profile.py --side left                            # 2. 120 s of worst-case load, one line a second, then a summary
python3 tools/profile.py --side left --load idle                #    neutral commands only, for comparison
cd firmware && pio run -e left -t upload                        # 3. flash the normal firmware back
```

The worst-case load is what `drive_node` sends (`DRIVE_COMMAND` at 50 Hz) with wheel targets that change on every command (`--percent`, default 30 % of full speed), so the ramp works on every wheel on every control tick; plus 3 back-to-back commands every 2 s and garbage bytes every 5 s (the decoder's error path). `--seconds` sets the length. The summary ends with the reminder to flash the normal firmware back; `tools/wheel_test.py` then shows this branch's normal firmware version. Flash and static RAM use come from the normal build's `pio run -e left` output.

## Protocol

The same packets as the rover's planned CAN-master link: `version | type | seq | payload | CRC-16/CCITT-FALSE`, COBS-encoded, `0x00`-terminated. Multi-byte fields are little-endian. How they travel (a serial byte stream, or UDP datagrams) is in LINK.md.

| Type | Direction | Rate | Payload |
|---|---|---|---|
| `0x82` DRIVE_COMMAND | PC → ESP32 | 50 Hz | `flags` u8 (bit 0 = e-stop) + 4 × int16 wheel targets FL, FR, RL, RR in 0.1 rpm (positive = forward) |
| `0x04` DRIVE_STATUS | ESP32 → PC | 10 Hz | state, command age ms, 4 × int16 applied PWM, rx good/bad, uptime ms, reset reason, `MAX_WHEEL_RPM`×10, firmware version |
| `0x05` PROFILE | ESP32 → PC | 1 Hz | profiling build only: CPU load, loop time, heap, stack (layout in `firmware/src/profiler.cpp`); `drive_node` ignores it |

States: `BOOT`, `NO_COMMAND`, `ESTOP`, `WAIT_NEUTRAL`, `DRIVING`. The firmware is open-loop: it maps target rpm to PWM using `MAX_WHEEL_RPM`, because there are no encoders yet. When the CAN master/slave firmware arrives, the same `/cmd_vel` and e-stop topics will feed the onboard bridge (`telemetry_dashboard/bridge`, `drive:` section of its config) instead of `drive_node`, and the slaves will close the loop on their encoders. The bridge sends the same `DRIVE_COMMAND` (`0x82`) bytes to the CAN master, which applies the same rules (300 ms timeout, neutral interlock, e-stop latch); the firmware contract is `telemetry_dashboard/docs/FIRMWARE_INTERFACE_SPEC.md` (v2.1 on its `ethernet-udp` branch, v1.2 on `usb-serial`). Stop `drive_node` before the bridge drives: only one of them should follow `/cmd_vel`.

## Known limits and warnings

- **`arm_node` still scans every USB serial port** (`ctrl.SerialPortChecker`). Opening the drive ESP32's port that way can reset it or disturb the link while driving: the rover stops, by design, but it is disruptive. Give the arm ESP32 its own udev name and open that directly before running `arm_node` alongside this.
- No encoders, so no `/odom`: Nav2 will need visual odometry (ZED / rtabmap) until the CAN slaves report wheel speeds.
- Open-loop speed: actual speed varies with battery voltage and terrain.
- The software e-stop depends on the radio link and the laptops; it is not a replacement for the physical kill switch.
