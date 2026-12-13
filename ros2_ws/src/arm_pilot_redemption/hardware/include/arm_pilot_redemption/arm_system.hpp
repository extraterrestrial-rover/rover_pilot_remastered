// ros2_control hardware interface for the arm: one master ESP32 on USB serial, four motor slaves behind it on I2C.
//
// Joints (names come from the URDF, mapped by the <hardware> parameters in config/arm.ros2_control.xacro):
//   shoulder_joint  <- shoulder motor  / shoulder_ratio        (50:1 worm gearbox)
//   elbow_joint     <- elbow motor     / elbow_ratio           (50:1 worm gearbox)
//   wrist_roll_joint<- (wrist_a - wrist_b) / (2 wrist_roll_ratio)  bevel-gear differential
//   gpio wrist_pitch<- (wrist_a + wrist_b) / (2 wrist_pitch_ratio) (not in the URDF yet: held where it is in position
//                      mode, driven by the joystick in velocity mode)
//   every other joint (no motor: base yaw, gripper fingers) is simulated: its state follows its command.
//
// Command modes (chosen by which controller claims which interface, see prepare_command_mode_switch):
//   position: JointTrajectoryController (MoveIt). Sends ARM_POSITION_COMMAND: encoder count targets plus a speed
//             feedforward; each slave closes the loop on its own encoder.
//   velocity: JointGroupVelocityController (joystick). Sends ARM_COMMAND speeds, as the manual arm driver does.
//
// Safety (on top of the firmware's: 300 ms timeout, neutral interlock, e-stop latch, lost-slave stop, PWM cap):
//   - the operator's e-stop heartbeat (/arm/estop, std_msgs/Bool at 10 Hz from arm_teleop) must be fresh and released,
//     or the plugin sends the e-stop flag;
//   - position targets are only sent after /arm/set_zero, and never more than the neutral window away from the arm
//     right after a release or a mode switch (the controller must re-hold where the arm is).
#pragma once

#include <array>
#include <atomic>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "arm_core.h"
#include "hardware_interface/system_interface.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/state.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_srvs/srv/trigger.hpp"

namespace arm_pilot_redemption {

class ArmSystem : public hardware_interface::SystemInterface {
 public:
  RCLCPP_SHARED_PTR_DEFINITIONS(ArmSystem)
  ~ArmSystem() override;

  hardware_interface::CallbackReturn on_init(const hardware_interface::HardwareInfo& info) override;
  hardware_interface::CallbackReturn on_configure(const rclcpp_lifecycle::State& previous_state) override;
  hardware_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State& previous_state) override;
  hardware_interface::CallbackReturn on_deactivate(const rclcpp_lifecycle::State& previous_state) override;
  hardware_interface::CallbackReturn on_cleanup(const rclcpp_lifecycle::State& previous_state) override;
  std::vector<hardware_interface::StateInterface> export_state_interfaces() override;
  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;
  hardware_interface::return_type prepare_command_mode_switch(const std::vector<std::string>& start_interfaces,
                                                              const std::vector<std::string>& stop_interfaces) override;
  hardware_interface::return_type perform_command_mode_switch(const std::vector<std::string>& start_interfaces,
                                                              const std::vector<std::string>& stop_interfaces) override;
  hardware_interface::return_type read(const rclcpp::Time& time, const rclcpp::Duration& period) override;
  hardware_interface::return_type write(const rclcpp::Time& time, const rclcpp::Duration& period) override;

 private:
  enum class Mode { None, Position, Velocity };
  enum Axis { kShoulder = 0, kElbow = 1, kWristRoll = 2, kWristPitch = 3, kAxes = 4 };

  struct Interfaces {  // one per joint or gpio exported by this plugin
    std::string name;
    int axis = -1;  // kShoulder..kWristPitch, or -1 for a simulated joint
    double position = 0, velocity = 0;
    double position_command = 0, velocity_command = 0;
  };

  bool open_port();
  void close_port();
  void send(uint8_t type, const uint8_t* payload, size_t length);
  void handle_status(const uint8_t* payload, size_t length);
  void handle_info(const uint8_t* payload, size_t length);
  bool estop_active(double now_s, std::string& reason);
  // motor rpm/revolutions <-> axis rad/s / rad
  void motors_to_axes(const std::array<double, arm::kMotors>& motor, std::array<double, kAxes>& axes) const;
  void axes_to_motors(const std::array<double, kAxes>& axes, std::array<double, arm::kMotors>& motor) const;
  double counts_per_rev(int motor) const;
  void send_estop();
  void send_speeds(const std::array<double, arm::kMotors>& rpm);
  void send_positions(const std::array<double, arm::kMotors>& counts, const std::array<double, arm::kMotors>& ff_rpm);
  bool position_targets_near_arm(const std::array<double, arm::kMotors>& counts) const;
  void hold_here();
  static Mode mode_for(const std::vector<std::string>& interfaces, const std::vector<Interfaces>& all, bool& mixed);

  // Parameters.
  std::string port_;
  int baud_ = 115200;
  std::array<double, kAxes> ratio_{};   // gearmotor output revolutions per axis revolution
  std::array<double, kAxes> sign_{};    // +1 / -1: axis direction relative to the firmware's positive direction
  std::array<double, arm::kMotors> default_cpr_{};
  std::array<double, arm::kMotors> max_rpm_{};  // at the PWM limit (the firmware caps PWM anyway)
  double estop_timeout_s_ = 0.5;
  bool require_estop_heartbeat_ = true;
  double status_timeout_s_ = 0.5;
  double max_ff_rpm_fraction_ = 1.0;

  // Interfaces exported to ros2_control.
  std::vector<Interfaces> joints_;
  std::vector<Interfaces> gpios_;

  // Serial link.
  int fd_ = -1;
  arm::PacketDecoder decoder_;
  uint8_t seq_ = 0;
  double last_open_attempt_s_ = -10;
  double last_status_s_ = -1;
  bool have_status_ = false;
  uint8_t master_state_ = 0;
  std::array<uint8_t, arm::kMotors> link_faults_{}, slave_faults_{}, slave_state_{};
  std::array<int32_t, arm::kMotors> motor_counts_{};
  std::array<double, arm::kMotors> motor_rpm_{};
  std::array<double, arm::kMotors> firmware_cpr_{};  // 0 until ARM_INFO arrives

  // Zero (home pose) and command state.
  bool zeroed_ = false;
  std::array<int32_t, arm::kMotors> zero_counts_{};
  Mode mode_ = Mode::None;
  Mode pending_mode_ = Mode::None;
  bool rehold_ = true;        // after a release / mode switch: wait until the position command is where the arm is
  bool was_estopped_ = true;
  double wrist_pitch_hold_ = 0;  // rad: the wrist pitch kept in position mode
  std::array<double, arm::kMotors> last_target_counts_{};
  bool have_last_target_ = false;
  std::string last_reason_;

  // ROS side: e-stop heartbeat, zero service, mode / reason topic. Spun on its own thread.
  rclcpp::Node::SharedPtr node_;
  std::shared_ptr<rclcpp::executors::SingleThreadedExecutor> executor_;
  std::thread spin_thread_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr estop_sub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr zero_srv_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr state_pub_;
  std::mutex mutex_;  // guards the heartbeat and the zero request
  bool estop_msg_ = true;
  double estop_msg_s_ = -1;
  std::atomic<bool> zero_requested_{false};
  double last_state_pub_s_ = 0;
};

}  // namespace arm_pilot_redemption
