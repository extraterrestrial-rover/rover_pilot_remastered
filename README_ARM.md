# arm_pilot_redemption

Control of the rover's robotic arm, in two modes:

- **Manual:** drive each joint with a gamepad.
- **Autonomous:** pick a goal in RViz; **MoveIt 2** plans the motion and the arm follows it in closed loop.

Everything for the arm lives in this repository:
- `firmware_arm/`: the ESP32 firmware.
- `ros2_ws/src/arm_pilot_redemption/`: one ROS 2 Humble package with the ros2_control hardware plugin, the URDF, the MoveIt config and the joystick nodes.

```text
GameSir / PS5 pad ─▶ joy_node ─▶ arm_teleop ─┬─ /arm/estop heartbeat (10 Hz) ───────────────┐
                                             └─ velocities ─▶ arm_velocity_controller ─┐    │   manual mode
RViz / MoveIt goal ─▶ move_group ─▶ arm_controller (JointTrajectoryController) ───────┤    │   autonomous mode
                                                                                       ▼    ▼
                                          ros2_control_node + ArmSystem plugin (C++) ── USB serial 115200 ──▶ MASTER ESP32
                                                ▲  /joint_states ─▶ robot_state_publisher ─▶ RViz          │ I2C 100 kHz, 50 Hz
                                                └──────────── encoder counts, states, faults ◀──────────────┤
                                                                                       4 × SLAVE ESP32: position + speed loop
                                                                                       on its own goBILDA encoder ─▶ motor driver
```

---

## 1. The arm

| Motor | goBILDA part | Gearbox | No-load speed | Encoder counts per output turn | Joint |
|---|---|---|---|---|---|
| shoulder | 5303-2402-0139 Saturn | 139:1 | 130 rpm @ 24 V | 3895.9 | shoulder pitch, then a **50:1 worm gearbox** |
| elbow | 5303-2402-0100 Saturn | 99.5:1 | 180 rpm @ 24 V | 2786.2 | elbow pitch, then a **50:1 worm gearbox** |
| wrist_a | 5203-2402-0188 Yellow Jacket | 188:1 | 30 rpm @ 12 V (~60 @ 24 V) | 5281.1 | bevel-gear wrist, side A |
| wrist_b | 5203-2402-0188 Yellow Jacket | 188:1 | 30 rpm @ 12 V (~60 @ 24 V) | 5281.1 | bevel-gear wrist, side B |

**The wrist is a bevel-gear differential.** Turning both motors the same way pitches the wrist. Turning them opposite ways rolls it, which spins the auger now and will drive a gripper later.

**All motor drivers get 24 V, including the 12 V wrist motors.** That's why every motor is capped at **35 % PWM**. The firmware refuses any setting above 50 %.

The worm gearboxes hold the shoulder and elbow in place when the motors are off.

### Electronics
- **1 master ESP32:** a DOIT ESP32 DevKit V1 on USB to the laptop. It drives no motor and is the I2C bus master.
- **4 slave ESP32s:** one per motor, each on an `ESP32_INFERNO` PCB with a motor driver (DIR + PWM) and the motor's encoder.

**Board pins**, from the PCB schematic:

| Signal | GPIO | Notes |
|---|---|---|
| I2C SDA / SCL | 21 / 22 | every board, plus a **common GND**. One pair of 2.2–4.7 kΩ pull-ups for the whole bus |
| Motor driver **MD_0**: DIR / PWM | 33 / 25 | **plug the driver here** |
| Motor driver MD_1: DIR / PWM | 12 / 13 | **leave empty**. GPIO 12 is a strapping pin: a driver on it can stop the ESP32 booting |
| Encoder **ENCODER_1**: A / B | 18 / 5 | **plug the encoder here**. Encoders run on 3.3 V |
| Encoder ENCODER_0: A / B | 34 / 35 | unused (input-only pins, no pull-ups) |
| Status LED | 2 | the blue on-board LED |

I2C addresses: shoulder `0x10`, elbow `0x11`, wrist_a `0x12`, wrist_b `0x13`. The address is built into each slave's firmware; see step 3.

---

## 2. One-time setup of the laptop (Ubuntu 22.04)

```bash
# ROS 2 Humble, ros2_control, MoveIt 2, joystick, CycloneDDS
sudo apt install ros-humble-desktop ros-humble-ros2-control ros-humble-ros2-controllers \
                 ros-humble-moveit ros-humble-joy ros-humble-xacro ros-humble-rmw-cyclonedds-cpp python3-serial
pip install platformio                         # or the PlatformIO extension in VS Code
sudo usermod -aG dialout $USER                 # serial port access; log out and back in

git clone https://github.com/extraterrestrial-rover/rover_pilot_remastered.git ~/rover_pilot_remastered
cd ~/rover_pilot_remastered && git checkout arm_pilot_redemption
```

Add these lines to `~/.bashrc`:

```bash
source /opt/ros/humble/setup.bash
source ~/rover_pilot_remastered/ros2_ws/install/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export ROS_DOMAIN_ID=0
# Keep ROS on this laptop. MaxAutoParticipantIndex: the MoveIt launch starts ~12 ROS processes, more than the default allows.
export CYCLONEDDS_URI='<CycloneDDS><Domain><General><Interfaces><NetworkInterface name="lo"/></Interfaces></General><Discovery><ParticipantIndex>auto</ParticipantIndex><MaxAutoParticipantIndex>60</MaxAutoParticipantIndex></Discovery></Domain></CycloneDDS>'
```

If you also run the rover over its Ethernet link, use the rover's CycloneDDS file whenever that adapter is plugged in. One way is an `if ip link show <adapter>` check around the last line. Every terminal you use for the arm needs the same setting, so open new terminals after editing `~/.bashrc`.

---

## 3. Flash the firmware

Plug in **one board at a time**, then:

```bash
cd ~/rover_pilot_remastered/firmware_arm
pio run -e master          -t upload     # the master
pio run -e slave_shoulder  -t upload     # each slave: its own environment = its joint + I2C address
pio run -e slave_elbow     -t upload
pio run -e slave_wrist_a   -t upload
pio run -e slave_wrist_b   -t upload
```

- **Run these from `firmware_arm/`.** That's where `platformio.ini` is. In VS Code, open `arm_pilot_redemption.code-workspace` and pick the environment in the PlatformIO status bar.
- **There's one slave program for all four boards.** Each environment builds it with a different `-DSLAVE_JOINT=0..3`, which picks that joint's row in `include/config.h` (address, pins, motor values). **Label each board.** If a board is flashed for the wrong joint, the master refuses to enable and names it.
- **Check a slave** on its own USB with `pio device monitor -e slave_shoulder`. It should print a line like:
  ```
  shoulder 0x10 fw 1.4.0  ESTOP  pwm 0  0.0 rpm  pos 0  bad 0
  ```
  If it prints only `try 0x400…` lines, the upload didn't complete; flash it again.
- **Unit tests** for the firmware logic, run on the laptop: `pio test -e native`.

---

## 4. Build the ROS package

```bash
cd ~/rover_pilot_remastered/ros2_ws
colcon build --symlink-install --packages-select arm_pilot_redemption
source install/setup.bash
```

**Rebuild after every change**, including YAML edits.

---

## 5. Run it

### Before powering anything
- Only the **master** connects to the laptop's USB. Check its port with `ls /dev/ttyUSB*`; this guide uses `/dev/ttyUSB0`.
- Plug the gamepad into the laptop by USB.
- The arm is clear of people, and someone has a hand on the battery disconnect.

### Launch
```bash
ros2 launch arm_pilot_redemption arm_moveit.launch.py port:=/dev/ttyUSB0
```

This starts robot_state_publisher, ros2_control with the ArmSystem plugin, the controllers, MoveIt, RViz, joy_node, arm_teleop and arm_mode_manager. **Check the log for:**

```
[ArmSystem]: arm master answering (state ESTOP)
Configured and activated arm_velocity_controller
[arm_mode_manager]: MANUAL mode: the sticks drive the arm, MoveIt cannot
```

Look at the blue LEDs: **every slave should blink fast (5 Hz).** A slave blinking slowly isn't on the bus; press its **EN** button.

### Controls (GameSir-T3 / CosmicByte pad)

| Control | Action |
|---|---|
| **Start** | Release the e-stop. Only works with every stick and the D-pad centred |
| **B** | **E-stop**: every motor stops at once. Works in both modes |
| Left stick up/down | Shoulder (manual mode) |
| Right stick up/down | Elbow (manual mode) |
| D-pad up/down | Wrist pitch (manual mode) |
| D-pad left/right | Wrist roll / auger (manual mode) |
| Hold **LB** | Slow mode |
| Hold **X** for 1 s | Toggle **manual ↔ autonomous** |
| Hold **Y** for 2 s | Manual mode only: **the current pose becomes the zero** |

### Every session
1. Connect the battery. Press **Start**: the slaves' LEDs go solid.
2. **Manual:** drive gently with the sticks. RViz follows the real arm, using the encoders.
3. **Set the zero, every time you launch.** The encoders start counting from wherever the arm is at power-up. Drive the arm to its **home pose**, the pose RViz shows with every joint at 0, then **hold Y for 2 s**. The log says `zero set`.
4. **Autonomous:** hold **X for 1 s**. The log says `AUTONOMOUS mode`. In RViz, drag the interactive marker or choose a goal state, then click **Plan & Execute**. The sticks do nothing in this mode.
5. **Stop:** press **B**, disconnect the battery, then press Ctrl-C in the launch terminal.

`move_group` printing a segmentation fault when you press Ctrl-C is a known MoveIt Humble bug on shutdown. It's harmless.

### Other ways to run
```bash
ros2 launch arm_pilot_redemption arm_moveit.launch.py sim:=true      # no hardware: simulated master + 4 slaves
ros2 launch arm_pilot_redemption arm_moveit.launch.py mock:=true     # planning only (ros2_control mock hardware)
ros2 launch arm_pilot_redemption arm.launch.py port:=/dev/ttyUSB0    # simple manual driver, no MoveIt
ros2 launch arm_pilot_redemption base_station.launch.py              #   ...with this for the pad
python3 ~/rover_pilot_remastered/tools/arm_joint_test.py /dev/ttyUSB0 --percent 15   # bench test: each motor, no ROS
```

Only one program can use the master's serial port at a time. Never run `arm_moveit.launch.py` and `arm.launch.py` together.

---

## 6. Safety

| Situation | What happens |
|---|---|
| **B** pressed | E-stop latched: every motor stops within one command cycle. Release with **Start**, sticks centred |
| Gamepad unplugged, `arm_teleop` stopped, or ROS stalls | The plugin loses the e-stop heartbeat and sends e-stop within 0.5 s |
| Laptop / ros2_control dies, USB unplugged | The master gets no commands and stops everything after 300 ms |
| Master hangs or resets | Each slave stops its own motor after 100 ms without frames |
| A slave stops answering, is flashed for the wrong joint, or faults | **Every** motor stops: one wrist motor running alone would twist the wrist. Clear with **B**, then **Start** |
| A motor turns against its PWM (reversed encoder or motor wiring) | That slave latches FAULT after 0.3 s, so the closed loop can't run away |
| Release or mode switch | The arm restarts from where it is: speeds from zero, positions from the current pose. It never jumps |
| MoveIt before the zero is set | The plugin refuses to move in autonomous mode until the zero is set |
| PWM | Capped at 35 % in the slaves, whatever is sent |

The software e-stop depends on the laptop. **The battery disconnect is the real emergency stop.**

**Blue LED on every board:**
- solid: enabled
- fast blink (5 Hz): e-stop
- very fast blink (10 Hz): fault
- slow blink (1 Hz): waiting (no commands, a stick not centred, or the master missing a slave)

The red LED is power only.

---

## 7. Configuration

| What | File | Notes |
|---|---|---|
| Joint ↔ motor mapping, gear ratios, directions, encoder counts, PWM limit, e-stop timeout | `ros2_ws/src/arm_pilot_redemption/config/arm.ros2_control.xacro` | **When the final URDF arrives, change the joint names here** and in the two files below |
| Controllers | `config/arm_controllers.yaml` | Trajectory tolerances: a joint that lags the plan by more than `trajectory` rad aborts the move |
| MoveIt groups, joint limits, controllers | `moveit/urdf_version_2.srdf`, `moveit/joint_limits.yaml`, `moveit/moveit_controllers.yaml` | The arm group is joints 2–4. Joint 1 (base yaw) has no motor yet |
| Gamepad buttons and axes, teleop speeds, mode and zero buttons | `config/arm.yaml` | Check the indices with `ros2 topic echo /joy` |
| Pins, I2C addresses, motor values, loop gains, timeouts, PWM limit | `firmware_arm/include/config.h` | Re-flash after changing |

**How the URDF maps to the motors:**
- `2` = shoulder ÷ 50
- `3` = elbow ÷ 50
- `4` = wrist roll = (wrist_a − wrist_b) / 2
- Wrist pitch = (wrist_a + wrist_b) / 2. It isn't in the current URDF, so it's held in autonomous mode and driven by the D-pad in manual mode.
- `1` (base yaw) and `5`/`5.1` (gripper) are simulated until they get motors.

**If a joint moves opposite to RViz,** flip its `*_sign` in `arm.ros2_control.xacro`. If a slave latches "turning against its PWM", fix that joint's `forward_level` or `encoder_reversed` in `config.h`.

---

## 8. Troubleshooting

| Symptom | Cause / fix |
|---|---|
| A slave's blue LED blinks slowly | It isn't on the I2C bus. Press its **EN**. If it persists, check its SDA, SCL and GND, and its printout (`pio device monitor -e slave_<joint>`) |
| `Failed to find a free participant index` in the launch log; then nothing moves | The `CYCLONEDDS_URI` in step 2 is missing from this terminal. Open a new terminal |
| `controllers not loaded yet … The arm stays still` | The same cause, or a spawner crashed. Read the lines above it |
| `does not match an available interface` | `CYCLONEDDS_URI` names a network adapter that isn't plugged in. Use the `lo` setting from step 2 |
| `stopped: position mode needs the zero` | Switch to manual, drive to the home pose, hold Y, then hold X |
| `stopped: waiting for the e-stop heartbeat` | `arm_teleop` isn't running, or the pad isn't connected (`ls /dev/input/js0`) |
| MoveIt: `PATH_TOLERANCE_VIOLATED` | A joint lagged the plan, usually the shoulder under load. Plan slower (lower the velocity scaling in RViz), or raise the `trajectory` tolerance in `arm_controllers.yaml` |
| `cannot open /dev/ttyUSB0 … in use` | Another program has the port: `arm.launch.py`, a serial monitor or `arm_joint_test.py` |
| `pio run` says "Not a PlatformIO project" | Run it from `firmware_arm/` |
| The gamepad disappears from `lsusb` | Replug it into a USB port on the other side of the laptop from the master |

---

## 9. Layout

```text
firmware_arm/
  include/config.h            pins, addresses, joint table (motors, directions, deadbands), gains, timeouts, PWM limit
  lib/arm_core/               protocols + master / joint state machines + position and speed loops (plain C++, unit-tested)
  src/master/main.cpp         master: USB serial <-> I2C bus
  src/slave/main.cpp          slave: I2C, encoder, motor PWM, LED
  test/test_native/           pio test -e native
ros2_ws/src/arm_pilot_redemption/       (ament_cmake)
  hardware/                   ros2_control plugin arm_pilot_redemption/ArmSystem (C++, uses firmware_arm's arm_core)
  description/                URDF (urdf_version_2) + meshes
  moveit/                     SRDF, joint limits, kinematics, MoveIt controllers, RViz config
  config/                     robot xacro, ros2_control xacro, controllers, arm.yaml (pad + teleop + modes)
  launch/arm_moveit.launch.py everything: ros2_control + MoveIt + RViz + pad   (sim:=true / mock:=true)
  launch/arm.launch.py, base_station.launch.py   simple manual driver without MoveIt
  arm_pilot_redemption/       arm_teleop, arm_mode_manager, arm_driver, fake_arm (simulator), protocol, kinematics
  test/                       pytest
tools/arm_joint_test.py       bench test of each motor without ROS
tools/arm_gen_test_vectors.py shared C++/Python protocol test vectors (--check)
udev/99-arm-master.rules      optional stable name /dev/arm-master for the master
ARM_OPEN_QUESTIONS.md         decisions made and still open
```

## 10. Tests

```bash
cd ~/rover_pilot_remastered/firmware_arm && pio test -e native                    # firmware: 34 tests
cd ~/rover_pilot_remastered/ros2_ws/src/arm_pilot_redemption && python3 -m pytest test -p no:launch_testing
python3 ~/rover_pilot_remastered/tools/arm_gen_test_vectors.py --check            # C++ and Python protocols agree
ros2 launch arm_pilot_redemption arm_moveit.launch.py sim:=true                    # whole stack without hardware
```

## Known limits

- **The zero has to be set after every launch**, because there are no limit switches yet.
- **The bevel-gear ratio is assumed to be 1:1.** Measure the tooth counts and set `wrist_*_ratio` in `arm.ros2_control.xacro` and `arm.yaml`.
- **The loop gains are untuned.** They're `POSITION_KP`, `SPEED_KP` and `SPEED_KI` in `config.h`.
- **Joint 1 (base yaw) and the gripper have no motors yet.**
