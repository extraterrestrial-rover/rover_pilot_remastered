# Arm Pilot Redemption — Complete Walkthrough (Simulation & Physical Arm)

This guide walks through setting up your laptop, testing in simulation with RViz2, flashing the ESP32s, verifying the motors, and running `arm_pilot_redemption` on the physical arm.

> **One launch runs everything:** `arm_moveit.launch.py` starts `ros2_control` (`ArmSystem`), `robot_state_publisher`, **MoveIt 2** (`move_group`), **RViz2**, and **gamepad teleop** together. You do **not** launch RViz2 separately.

---

## 1. Laptop Setup & Build

### Install dependencies (Ubuntu 22.04 / ROS 2 Humble)
If ROS 2 Humble is already installed and only MoveIt 2 is missing:
```bash
sudo apt update && sudo apt install -y ros-humble-moveit
```

For a fresh Ubuntu 22.04 laptop, install the full ROS 2 Humble dependencies + PlatformIO:
```bash
sudo apt update && sudo apt install -y \
  ros-humble-desktop ros-humble-ros2-control ros-humble-ros2-controllers \
  ros-humble-moveit ros-humble-joy ros-humble-xacro \
  ros-humble-rmw-cyclonedds-cpp python3-serial
pip install platformio
sudo usermod -aG dialout $USER   # log out and back in after this
```

### Build the ROS 2 package
```bash
source /opt/ros/humble/setup.bash
cd ~/rover_pilot_remastered/ros2_ws
colcon build --symlink-install --packages-select arm_pilot_redemption
source install/setup.bash
```
Rebuild with the `colcon build` command above whenever you edit URDF/xacro, YAML, C++, or launch files.

### CycloneDDS setting (required for MoveIt launch)
`arm_moveit.launch.py` starts ~12 ROS processes, which exceeds CycloneDDS's default participant index limit unless `MaxAutoParticipantIndex` is raised. Add or export:
```bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export ROS_DOMAIN_ID=0
export CYCLONEDDS_URI='<CycloneDDS><Domain><General><Interfaces><NetworkInterface name="lo"/></Interfaces></General><Discovery><ParticipantIndex>auto</ParticipantIndex><MaxAutoParticipantIndex>60</MaxAutoParticipantIndex></Discovery></Domain></CycloneDDS>'
```

---

## 2. Test Without Hardware First (`sim:=true`)

Run the full stack against the built-in Python simulator (`fake_arm`, which simulates the master ESP32 + 4 I2C slaves):
```bash
ros2 launch arm_pilot_redemption arm_moveit.launch.py sim:=true
```

- **Gamepad required:** Even in `sim:=true`, plug in a USB gamepad (or publish `/joy` messages) because `arm_teleop` provides the `/arm/estop` safety heartbeat and **Start** releases the e-stop.
- It boots in **Manual mode** (`arm_velocity_controller` active). Press **Start** (with all sticks/D-pad centered) and move the sticks — the simulated arm moves live in **RViz2**.
- Note on joints in RViz2:
  - **Left stick** (`2`, shoulder pitch), **Right stick** (`3`, elbow pitch), and **D-pad left/right** (`4`, wrist roll) move in RViz2.
  - **D-pad up/down** (`wrist_pitch`) drives the simulated/real wrist motors, but is not in `urdf_version_2.urdf` yet, so RViz2 does not animate wrist pitch.

---

## 3. Physical Hardware Wiring Check

Before powering the arm:
- **Master ESP32 (1× DOIT ESP32 DevKit V1):** Connects to the laptop over USB. Drives no motors.
- **Slave ESP32s (4× `ESP32_INFERNO` PCBs):**
  - `shoulder` (`0x10`), `elbow` (`0x11`), `wrist_a` (`0x12`), `wrist_b` (`0x13`).
  - **I2C bus:** **SDA = GPIO 21**, **SCL = GPIO 22** across the master and all 4 slaves, with a **common GND** and one pair of **2.2–4.7 kΩ pull-ups to 3.3 V**.
  - **Motor driver:** Plug into **MD_0** (`DIR = GPIO 33`, `PWM = GPIO 25`). **Leave MD_1 (`GPIO 12/13`) empty** (GPIO 12 is a strapping pin).
  - **Encoder:** Plug into **ENCODER_1** (`A = GPIO 18`, `B = GPIO 5`, 3.3 V).
- **USB connections on laptop:** Only the **master ESP32** and the **gamepad** plug into the laptop (ideally on opposite-side USB ports).
- **Safety:** Keep everyone clear of the arm and keep a hand on the **battery disconnect** (the real emergency stop).

Check the master's serial port:
```bash
ls -l /dev/arm-master /dev/ttyUSB*
```
*(To create the `/dev/arm-master` symlink, see `udev/99-arm-master.rules`.)*

---

## 4. Flash Firmware (If Not Already Flashed)

Plug in **one ESP32 at a time** over USB and flash from `firmware_arm/`:
```bash
cd ~/rover_pilot_remastered/firmware_arm
pio run -e master          -t upload
pio run -e slave_shoulder  -t upload
pio run -e slave_elbow     -t upload
pio run -e slave_wrist_a   -t upload
pio run -e slave_wrist_b   -t upload
```

- Label each slave board with its joint name (`shoulder`, `elbow`, `wrist_a`, `wrist_b`).
- Verify a slave individually over its USB port:
  ```bash
  pio device monitor -e slave_shoulder
  ```
  Expected output: `shoulder 0x10 fw 1.4.0  ESTOP  pwm 0  0.0 rpm  pos 0  bad 0`.

---

## 5. Bench-Test Motors & Encoders (Before ROS)

Make sure no ROS arm node is running (only one program can use the master's serial port at a time). With the motor battery connected and the arm clear, run:
```bash
python3 ~/rover_pilot_remastered/tools/arm_joint_test.py /dev/ttyUSB0 --percent 15 --seconds 0.5
```
This spins each motor briefly in both directions, then tests wrist pitch and wrist roll, and verifies encoder feedback.
- If a slave latches `turning against its PWM`, fix `forward_level` or `encoder_reversed` for that joint in `firmware_arm/include/config.h` and re-flash that slave.

---

## 6. Launch & Operate on the Physical Arm

### Launch
```bash
source /opt/ros/humble/setup.bash
source ~/rover_pilot_remastered/ros2_ws/install/setup.bash
export CYCLONEDDS_URI='<CycloneDDS><Domain><General><Interfaces><NetworkInterface name="lo"/></Interfaces></General><Discovery><ParticipantIndex>auto</ParticipantIndex><MaxAutoParticipantIndex>60</MaxAutoParticipantIndex></Discovery></Domain></CycloneDDS>'

ros2 launch arm_pilot_redemption arm_moveit.launch.py port:=/dev/ttyUSB0
```
*(Omit `port:=...` if `/dev/arm-master` is configured.)*

**Expected startup logs:**
```text
[ArmSystem]: arm master answering (state ESTOP)
Configured and activated arm_velocity_controller
[arm_mode_manager]: MANUAL mode: the sticks drive the arm, MoveIt cannot
```

**ESP32 blue LED (`GPIO 2`) meanings:**
- **Fast blink (5 Hz):** E-stop (normal right after launch)
- **Solid:** Enabled
- **Slow blink (1 Hz):** Missing a slave on I2C or waiting for commands/neutral (press **EN** on a slow-blinking slave; check SDA/SCL/GND if it persists)
- **Very fast blink (10 Hz):** Fault latched (clear with **B**, then **Start**)

### Controls (GameSir-T3 / CosmicByte pad)
| Control | Action |
|---|---|
| **Start** | Release e-stop (all sticks & D-pad must be centered) |
| **B** | **E-stop** (stops all motors immediately in both modes) |
| **Left stick up/down** | Shoulder pitch (`2`) — Manual mode |
| **Right stick up/down** | Elbow pitch (`3`) — Manual mode |
| **D-pad up/down** | Wrist pitch — Manual mode |
| **D-pad left/right** | Wrist roll / auger (`4`) — Manual mode |
| **Hold LB** | Slow mode (35% scale) |
| **Hold Y (2 s)** | Manual mode only: set current pose as **zero** |
| **Hold X (1 s)** | Toggle **Manual ↔ Autonomous (MoveIt)** |

### Step-by-step session flow
1. **Power on & release e-stop:** Connect the motor battery, center all sticks/D-pad, and press **Start**. All 5 blue LEDs turn **solid**.
2. **Drive manually & verify RViz2:** Gently move the sticks. RViz2 should follow the real arm via encoder feedback.
   - If a joint moves opposite to RViz2, flip its `*_sign` in `ros2_ws/src/arm_pilot_redemption/config/arm.ros2_control.xacro` and rebuild.
3. **Set the home zero (required every launch):** Drive the arm in Manual mode to its **home pose** (matching RViz2 with all joints at `0`), then **hold Y for 2 s** until the log prints `zero set`. MoveIt will refuse to move until zero is set.
4. **Switch to Autonomous (MoveIt 2):** **Hold X for 1 s** until the log prints `AUTONOMOUS mode: MoveIt drives the arm, the sticks do nothing`.
   - In RViz2's **MotionPlanning** panel, keep **Velocity Scaling** and **Accel. Scaling** low (e.g. `0.10`) at first, drag the interactive marker or choose a goal state, and click **Plan & Execute**.
   - Hold **X for 1 s** again anytime to switch back to Manual mode.
5. **Safe shutdown:** Press **B** (e-stop), disconnect the battery, then press `Ctrl-C` in the launch terminal. *(A `move_group` segfault on `Ctrl-C` is a known MoveIt Humble shutdown bug and harmless.)*

---

## 7. Quick Troubleshooting

| Issue | Fix |
|---|---|
| `Failed to find a free participant index` | Export the `CYCLONEDDS_URI` with `MaxAutoParticipantIndex>60` before launching |
| `cannot open /dev/ttyUSB0 … in use` | Close any other process using the port (`arm.launch.py`, `pio device monitor`, `arm_joint_test.py`) |
| `stopped: position mode needs the zero` | Switch to Manual, drive to home pose, **hold Y for 2 s**, then **hold X for 1 s** |
| `stopped: waiting for the e-stop heartbeat` | Check the gamepad is connected (`ls /dev/input/js0`) and `arm_teleop` is running |
| MoveIt aborts with `PATH_TOLERANCE_VIOLATED` | Lower velocity scaling in RViz2 or raise `trajectory` tolerance in `config/arm_controllers.yaml` and rebuild |

---

## 8. Automated Verification Commands

```bash
# Firmware unit tests (34 tests)
cd ~/rover_pilot_remastered/firmware_arm && pio test -e native

# Shared C++/Python protocol vector check
python3 ~/rover_pilot_remastered/tools/arm_gen_test_vectors.py --check

# ROS package unit & integration tests (35 tests)
source /opt/ros/humble/setup.bash
source ~/rover_pilot_remastered/ros2_ws/install/setup.bash
cd ~/rover_pilot_remastered/ros2_ws/src/arm_pilot_redemption
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest test
```

