#include "arm_pilot_redemption/arm_system.hpp"

#include <fcntl.h>
#include <sys/file.h>
#include <sys/ioctl.h>
#include <termios.h>
#include <unistd.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>
#include <sstream>
#include <unordered_map>

#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace arm_pilot_redemption {

namespace {

using hardware_interface::CallbackReturn;
using hardware_interface::return_type;
constexpr double kTwoPi = 2.0 * M_PI;
const char* const kStateNames[] = {"BOOT", "NO_COMMAND", "ESTOP", "WAIT_NEUTRAL", "ENABLED", "FAULT", "WAIT_SLAVES"};
const char* const kMotorNames[arm::kMotors] = {"shoulder", "elbow", "wrist_a", "wrist_b"};

rclcpp::Logger logger() { return rclcpp::get_logger("ArmSystem"); }

double now_s() {
  return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

double param(const hardware_interface::HardwareInfo& info, const std::string& name, double fallback) {
  const auto it = info.hardware_parameters.find(name);
  return it == info.hardware_parameters.end() ? fallback : std::stod(it->second);
}

std::string param(const hardware_interface::HardwareInfo& info, const std::string& name, const std::string& fallback) {
  const auto it = info.hardware_parameters.find(name);
  return it == info.hardware_parameters.end() ? fallback : it->second;
}

int axis_from(const std::unordered_map<std::string, std::string>& parameters) {
  const auto it = parameters.find("axis");
  if (it == parameters.end()) return -1;
  if (it->second == "shoulder") return 0;
  if (it->second == "elbow") return 1;
  if (it->second == "wrist_roll") return 2;
  if (it->second == "wrist_pitch") return 3;
  throw std::runtime_error("unknown axis '" + it->second + "' (shoulder, elbow, wrist_roll, wrist_pitch)");
}

void put_u16(uint8_t* out, uint16_t v) { out[0] = v & 0xFF; out[1] = v >> 8; }
void put_u32(uint8_t* out, uint32_t v) { put_u16(out, v & 0xFFFF); put_u16(out + 2, v >> 16); }
uint16_t get_u16(const uint8_t* in) { return static_cast<uint16_t>(in[0] | (in[1] << 8)); }
uint32_t get_u32(const uint8_t* in) { return get_u16(in) | (static_cast<uint32_t>(get_u16(in + 2)) << 16); }

int16_t decirpm(double rpm) {
  if (!std::isfinite(rpm)) return 0;
  return static_cast<int16_t>(std::lround(std::clamp(rpm * 10.0, -32767.0, 32767.0)));
}

speed_t baud_constant(int baud) {
  switch (baud) {
    case 57600: return B57600;
    case 230400: return B230400;
    case 460800: return B460800;
    default: return B115200;
  }
}

}  // namespace

ArmSystem::~ArmSystem() {
  close_port();
  if (executor_) executor_->cancel();
  if (spin_thread_.joinable()) spin_thread_.join();
}

CallbackReturn ArmSystem::on_init(const hardware_interface::HardwareInfo& info) {
  if (SystemInterface::on_init(info) != CallbackReturn::SUCCESS) return CallbackReturn::ERROR;
  try {
    port_ = param(info, "serial_port", std::string("/dev/arm-master"));
    baud_ = static_cast<int>(param(info, "baud_rate", 115200.0));
    ratio_ = {param(info, "shoulder_ratio", 50.0), param(info, "elbow_ratio", 50.0),
              param(info, "wrist_roll_ratio", 1.0), param(info, "wrist_pitch_ratio", 1.0)};
    sign_ = {param(info, "shoulder_sign", 1.0), param(info, "elbow_sign", 1.0), param(info, "wrist_roll_sign", 1.0),
             param(info, "wrist_pitch_sign", 1.0)};
    default_cpr_ = {param(info, "shoulder_counts_per_rev", 3895.9), param(info, "elbow_counts_per_rev", 2786.2),
                    param(info, "wrist_a_counts_per_rev", 5281.1), param(info, "wrist_b_counts_per_rev", 5281.1)};
    const double pwm_limit = param(info, "pwm_limit", 0.35);
    max_rpm_ = {param(info, "shoulder_max_rpm", 130.0) * pwm_limit, param(info, "elbow_max_rpm", 180.0) * pwm_limit,
                param(info, "wrist_a_max_rpm", 60.0) * pwm_limit, param(info, "wrist_b_max_rpm", 60.0) * pwm_limit};
    estop_timeout_s_ = param(info, "estop_timeout_s", 0.5);
    require_estop_heartbeat_ = param(info, "require_estop_heartbeat", 1.0) != 0.0;
    for (int axis = 0; axis < kAxes; axis++) {
      if (!(ratio_[axis] > 0) || std::abs(std::abs(sign_[axis]) - 1.0) > 1e-9) {
        RCLCPP_FATAL(logger(), "ratios must be positive and signs +1 or -1");
        return CallbackReturn::ERROR;
      }
    }
    for (const auto& joint : info.joints) joints_.push_back({joint.name, axis_from(joint.parameters)});
    for (const auto& gpio : info.gpios) gpios_.push_back({gpio.name, axis_from(gpio.parameters)});
  } catch (const std::exception& error) {
    RCLCPP_FATAL(logger(), "bad <hardware> / joint parameters: %s", error.what());
    return CallbackReturn::ERROR;
  }
  std::array<int, kAxes> seen{};
  for (const auto* list : {&joints_, &gpios_}) {
    for (const auto& item : *list) {
      if (item.axis >= 0) seen[item.axis]++;
    }
  }
  for (int axis = 0; axis < kAxes; axis++) {
    if (seen[axis] > 1) {
      RCLCPP_FATAL(logger(), "axis %d is mapped to more than one joint / gpio", axis);
      return CallbackReturn::ERROR;
    }
  }
  for (const auto& joint : joints_) {
    RCLCPP_INFO(logger(), "joint '%s': %s", joint.name.c_str(),
                joint.axis < 0 ? "simulated (no motor)" : (std::string("axis ") + std::to_string(joint.axis)).c_str());
  }
  return CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::StateInterface> ArmSystem::export_state_interfaces() {
  std::vector<hardware_interface::StateInterface> interfaces;
  for (auto* list : {&joints_, &gpios_}) {
    for (auto& item : *list) {
      interfaces.emplace_back(item.name, hardware_interface::HW_IF_POSITION, &item.position);
      interfaces.emplace_back(item.name, hardware_interface::HW_IF_VELOCITY, &item.velocity);
    }
  }
  return interfaces;
}

std::vector<hardware_interface::CommandInterface> ArmSystem::export_command_interfaces() {
  std::vector<hardware_interface::CommandInterface> interfaces;
  for (auto* list : {&joints_, &gpios_}) {
    for (auto& item : *list) {
      interfaces.emplace_back(item.name, hardware_interface::HW_IF_POSITION, &item.position_command);
      interfaces.emplace_back(item.name, hardware_interface::HW_IF_VELOCITY, &item.velocity_command);
    }
  }
  return interfaces;
}

CallbackReturn ArmSystem::on_configure(const rclcpp_lifecycle::State&) {
  node_ = std::make_shared<rclcpp::Node>("arm_hardware");
  estop_sub_ = node_->create_subscription<std_msgs::msg::Bool>(
      "/arm/estop", rclcpp::QoS(1).reliable(), [this](const std_msgs::msg::Bool::SharedPtr msg) {
        std::lock_guard<std::mutex> lock(mutex_);
        estop_msg_ = msg->data;
        estop_msg_s_ = now_s();
      });
  zero_srv_ = node_->create_service<std_srvs::srv::Trigger>(
      "/arm/set_zero", [this](const std_srvs::srv::Trigger::Request::SharedPtr,
                              std_srvs::srv::Trigger::Response::SharedPtr response) {
        if (mode_ == Mode::Position) {
          response->success = false;
          response->message = "switch to manual mode first: zeroing under the trajectory controller would make it jump";
          return;
        }
        if (!have_status_) {
          response->success = false;
          response->message = "no status from the arm master yet";
          return;
        }
        zero_requested_ = true;
        response->success = true;
        response->message = "current pose is now the URDF zero";
      });
  state_pub_ = node_->create_publisher<std_msgs::msg::String>("/arm/hardware_state", 10);
  executor_ = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
  executor_->add_node(node_);
  spin_thread_ = std::thread([this] { executor_->spin(); });
  return CallbackReturn::SUCCESS;
}

CallbackReturn ArmSystem::on_cleanup(const rclcpp_lifecycle::State&) {
  close_port();
  return CallbackReturn::SUCCESS;
}

CallbackReturn ArmSystem::on_activate(const rclcpp_lifecycle::State&) {
  for (auto* list : {&joints_, &gpios_}) {
    for (auto& item : *list) {
      item.position_command = item.position;
      item.velocity_command = 0;
    }
  }
  mode_ = Mode::None;
  rehold_ = true;
  open_port();
  RCLCPP_INFO(logger(), "arm hardware active on %s. Put the arm in its home pose and call /arm/set_zero "
                        "(or press Back in manual mode) before using MoveIt.", port_.c_str());
  return CallbackReturn::SUCCESS;
}

CallbackReturn ArmSystem::on_deactivate(const rclcpp_lifecycle::State&) {
  for (int i = 0; i < 3; i++) send_estop();
  return CallbackReturn::SUCCESS;
}

// ---------------------------------------------------------------------------------------------------- serial

bool ArmSystem::open_port() {
  if (fd_ >= 0) return true;
  const double now = now_s();
  if (now - last_open_attempt_s_ < 1.0) return false;
  last_open_attempt_s_ = now;
  fd_ = ::open(port_.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
  if (fd_ < 0) {
    RCLCPP_ERROR_THROTTLE(logger(), *node_->get_clock(), 5000, "cannot open %s: %s (retrying every second)",
                          port_.c_str(), std::strerror(errno));
    return false;
  }
  if (::flock(fd_, LOCK_EX | LOCK_NB) != 0) {  // like pyserial's exclusive: refuse a second user (arm_driver, monitor)
    RCLCPP_ERROR(logger(), "%s is in use by another program (stop arm_driver / serial monitors)", port_.c_str());
    ::close(fd_);
    fd_ = -1;
    return false;
  }
  termios tty{};
  tcgetattr(fd_, &tty);
  cfmakeraw(&tty);
  cfsetispeed(&tty, baud_constant(baud_));
  cfsetospeed(&tty, baud_constant(baud_));
  tty.c_cflag |= CLOCAL | CREAD;
  tty.c_cflag &= ~HUPCL;
  tty.c_cc[VMIN] = 0;
  tty.c_cc[VTIME] = 0;
  tcsetattr(fd_, TCSANOW, &tty);
  int lines = TIOCM_DTR | TIOCM_RTS;
  ioctl(fd_, TIOCMBIC, &lines);  // DTR/RTS low: do not hold the DevKit in reset
  decoder_ = arm::PacketDecoder();
  RCLCPP_INFO(logger(), "serial port %s open", port_.c_str());
  return true;
}

void ArmSystem::close_port() {
  if (fd_ >= 0) {
    ::close(fd_);
    fd_ = -1;
  }
  have_status_ = false;
}

void ArmSystem::send(uint8_t type, const uint8_t* payload, size_t length) {
  if (!open_port()) return;
  uint8_t wire[arm::kMaxWire];
  const size_t n = arm::encode_packet(type, seq_++, payload, length, wire);
  if (::write(fd_, wire, n) < 0 && errno != EAGAIN) {
    RCLCPP_ERROR(logger(), "serial port %s lost: %s", port_.c_str(), std::strerror(errno));
    close_port();
  }
}

void ArmSystem::send_estop() {
  uint8_t payload[arm::kCommandPayload] = {arm::kFlagEstop};
  send(arm::kTypeArmCommand, payload, sizeof(payload));
}

void ArmSystem::send_speeds(const std::array<double, arm::kMotors>& rpm) {
  uint8_t payload[arm::kCommandPayload] = {0};
  for (int m = 0; m < arm::kMotors; m++) {
    put_u16(payload + 1 + 2 * m, static_cast<uint16_t>(decirpm(std::clamp(rpm[m], -max_rpm_[m], max_rpm_[m]))));
  }
  send(arm::kTypeArmCommand, payload, sizeof(payload));
}

void ArmSystem::send_positions(const std::array<double, arm::kMotors>& counts,
                               const std::array<double, arm::kMotors>& ff_rpm) {
  uint8_t payload[arm::kPositionCommandPayload] = {0};
  for (int m = 0; m < arm::kMotors; m++) {
    const double target = std::isfinite(counts[m]) ? std::clamp(counts[m], -2.0e9, 2.0e9) : motor_counts_[m];
    put_u32(payload + 1 + 6 * m, static_cast<uint32_t>(static_cast<int32_t>(std::llround(target))));
    put_u16(payload + 5 + 6 * m, static_cast<uint16_t>(decirpm(std::clamp(ff_rpm[m], -max_rpm_[m], max_rpm_[m]))));
  }
  send(arm::kTypeArmPositionCommand, payload, sizeof(payload));
}

void ArmSystem::handle_status(const uint8_t* p, size_t length) {
  if (length != arm::kStatusPayload) return;
  master_state_ = p[0];
  for (int m = 0; m < arm::kMotors; m++) {
    const uint8_t* at = p + 16 + m * arm::kMotorStatusSize;
    slave_state_[m] = at[0];
    slave_faults_[m] = at[1];
    link_faults_[m] = at[2];
    motor_rpm_[m] = static_cast<int16_t>(get_u16(at + 5)) / 10.0;
    motor_counts_[m] = static_cast<int32_t>(get_u32(at + 7));
  }
  if (!have_status_) {
    RCLCPP_INFO(logger(), "arm master answering (state %s)", master_state_ <= 6 ? kStateNames[master_state_] : "?");
    if (!zeroed_) zero_counts_ = motor_counts_;  // positions read 0 until the operator sets the real zero
  }
  have_status_ = true;
  last_status_s_ = now_s();
}

void ArmSystem::handle_info(const uint8_t* p, size_t length) {
  if (length != arm::kInfoPayload) return;
  for (int m = 0; m < arm::kMotors; m++) {
    const double cpr = get_u32(p + m * arm::kMotorInfoSize + 2) / 100.0;
    if (cpr > 0 && std::abs(cpr - firmware_cpr_[m]) > 0.01) {
      if (std::abs(cpr - default_cpr_[m]) > 0.05) {
        RCLCPP_WARN(logger(), "%s slave reports %.1f counts per rev, the plugin parameter says %.1f: using the slave's",
                    kMotorNames[m], cpr, default_cpr_[m]);
      }
      firmware_cpr_[m] = cpr;
    }
  }
}

double ArmSystem::counts_per_rev(int motor) const {
  return firmware_cpr_[motor] > 0 ? firmware_cpr_[motor] : default_cpr_[motor];
}

// ---------------------------------------------------------------------------------------------------- kinematics

void ArmSystem::motors_to_axes(const std::array<double, arm::kMotors>& motor, std::array<double, kAxes>& axes) const {
  // motor values in output revolutions (or rpm) -> axis radians (or rad/s, scaled by 60 by the caller)
  axes[kShoulder] = sign_[kShoulder] * motor[0] / ratio_[kShoulder] * kTwoPi;
  axes[kElbow] = sign_[kElbow] * motor[1] / ratio_[kElbow] * kTwoPi;
  axes[kWristRoll] = sign_[kWristRoll] * (motor[2] - motor[3]) / (2.0 * ratio_[kWristRoll]) * kTwoPi;
  axes[kWristPitch] = sign_[kWristPitch] * (motor[2] + motor[3]) / (2.0 * ratio_[kWristPitch]) * kTwoPi;
}

void ArmSystem::axes_to_motors(const std::array<double, kAxes>& axes, std::array<double, arm::kMotors>& motor) const {
  const double roll = sign_[kWristRoll] * axes[kWristRoll] / kTwoPi * ratio_[kWristRoll];
  const double pitch = sign_[kWristPitch] * axes[kWristPitch] / kTwoPi * ratio_[kWristPitch];
  motor[0] = sign_[kShoulder] * axes[kShoulder] / kTwoPi * ratio_[kShoulder];
  motor[1] = sign_[kElbow] * axes[kElbow] / kTwoPi * ratio_[kElbow];
  motor[2] = pitch + roll;
  motor[3] = pitch - roll;
}

// ---------------------------------------------------------------------------------------------------- read

return_type ArmSystem::read(const rclcpp::Time&, const rclcpp::Duration& period) {
  if (open_port()) {
    uint8_t buffer[512];
    for (;;) {
      const ssize_t n = ::read(fd_, buffer, sizeof(buffer));
      if (n > 0) {
        arm::Packet packet;
        for (ssize_t i = 0; i < n; i++) {
          if (!decoder_.feed(buffer[i], packet)) continue;
          if (packet.type == arm::kTypeArmStatus) handle_status(packet.payload, packet.length);
          if (packet.type == arm::kTypeArmInfo) handle_info(packet.payload, packet.length);
        }
        continue;
      }
      if (n < 0 && errno != EAGAIN && errno != EWOULDBLOCK) {
        RCLCPP_ERROR(logger(), "serial port %s lost: %s", port_.c_str(), std::strerror(errno));
        close_port();
      }
      break;
    }
  }
  if (zero_requested_.exchange(false)) {
    zero_counts_ = motor_counts_;
    zeroed_ = true;
    for (auto* list : {&joints_, &gpios_}) {
      for (auto& item : *list) {
        if (item.axis >= 0) item.position_command = 0;
      }
    }
    RCLCPP_INFO(logger(), "zero set: the current pose is the URDF zero");
  }

  std::array<double, arm::kMotors> revolutions{}, rpm{};
  for (int m = 0; m < arm::kMotors; m++) {
    revolutions[m] = (motor_counts_[m] - zero_counts_[m]) / counts_per_rev(m);
    rpm[m] = motor_rpm_[m];
  }
  std::array<double, kAxes> position{}, velocity{};
  motors_to_axes(revolutions, position);
  motors_to_axes(rpm, velocity);
  const double dt = period.seconds();
  for (auto* list : {&joints_, &gpios_}) {
    for (auto& item : *list) {
      if (item.axis >= 0) {
        item.position = position[item.axis];
        item.velocity = velocity[item.axis] / 60.0;
      } else if (mode_ == Mode::Velocity && std::isfinite(item.velocity_command)) {  // simulated joint
        item.velocity = item.velocity_command;
        item.position += item.velocity * dt;
      } else {
        item.velocity = 0;
        if (std::isfinite(item.position_command)) item.position = item.position_command;
      }
    }
  }
  return return_type::OK;
}

// ---------------------------------------------------------------------------------------------------- write

bool ArmSystem::estop_active(double now, std::string& reason) {
  std::lock_guard<std::mutex> lock(mutex_);
  if (require_estop_heartbeat_) {
    if (estop_msg_s_ < 0) { reason = "waiting for the e-stop heartbeat (/arm/estop from arm_teleop)"; return true; }
    if (now - estop_msg_s_ > estop_timeout_s_) { reason = "e-stop heartbeat lost"; return true; }
  }
  if (estop_msg_s_ >= 0 && estop_msg_) { reason = "e-stop"; return true; }
  return false;
}

bool ArmSystem::position_targets_near_arm(const std::array<double, arm::kMotors>& counts) const {
  // The firmware accepts a position command as a start point only within 4 x the slave deadband of the motor
  // (config.h position_deadband_counts: 135, 97, 7, 7). Use half of that here, so the firmware never refuses one the
  // plugin accepted (the reported count can be a bus cycle old).
  static const double kWindowCounts[arm::kMotors] = {2.0 * 135, 2.0 * 97, 2.0 * 7, 2.0 * 7};
  for (int m = 0; m < arm::kMotors; m++) {
    if (std::abs(counts[m] - motor_counts_[m]) > kWindowCounts[m]) return false;
  }
  return true;
}

return_type ArmSystem::write(const rclcpp::Time&, const rclcpp::Duration& period) {
  const double now = now_s();
  std::string reason;
  const bool stale = !have_status_ || now - last_status_s_ > 0.5;
  if (stale) reason = "no status from the arm master";
  const bool stopped = estop_active(now, reason) || stale;

  if (stopped) {
    send_estop();
    was_estopped_ = true;
  } else {
    if (was_estopped_) {
      rehold_ = true;  // released: start from where the arm is
      was_estopped_ = false;
    }
    std::array<double, kAxes> axes{};
    std::array<bool, kAxes> commanded{};
    for (const auto* list : {&joints_, &gpios_}) {
      for (const auto& item : *list) {
        if (item.axis < 0) continue;
        axes[item.axis] = mode_ == Mode::Velocity ? item.velocity_command : item.position_command;
        commanded[item.axis] = true;
      }
    }
    if (mode_ == Mode::Velocity) {
      for (int a = 0; a < kAxes; a++) {
        if (!commanded[a] || !std::isfinite(axes[a])) axes[a] = 0;
      }
      std::array<double, arm::kMotors> rpm{};
      axes_to_motors(axes, rpm);
      for (double& value : rpm) value *= 60.0;  // rev/s -> rpm
      // The wrist motors share the bevel gear: scale both together so the pitch / roll mix is kept.
      const double peak = std::max(std::abs(rpm[2]) / max_rpm_[2], std::abs(rpm[3]) / max_rpm_[3]);
      if (peak > 1.0) { rpm[2] /= peak; rpm[3] /= peak; }
      send_speeds(rpm);
      have_last_target_ = false;
    } else if (mode_ == Mode::Position && !zeroed_) {
      reason = "position mode needs the zero: switch to manual, put the arm home, press Back (or call /arm/set_zero)";
      send_speeds({0, 0, 0, 0});
    } else if (mode_ == Mode::Position) {
      if (!commanded[kWristPitch]) axes[kWristPitch] = wrist_pitch_hold_;
      for (int a = 0; a < kAxes; a++) {
        if (!std::isfinite(axes[a])) axes[a] = 0;
      }
      std::array<double, arm::kMotors> revolutions{}, counts{}, ff{};
      axes_to_motors(axes, revolutions);
      for (int m = 0; m < arm::kMotors; m++) counts[m] = zero_counts_[m] + revolutions[m] * counts_per_rev(m);
      if (rehold_ && !position_targets_near_arm(counts)) {
        reason = "waiting for the trajectory controller to hold where the arm is";
        hold_here();
      } else {
        rehold_ = false;
        const double dt = std::max(period.seconds(), 1e-3);
        for (int m = 0; m < arm::kMotors; m++) {
          ff[m] = have_last_target_ ? (counts[m] - last_target_counts_[m]) / counts_per_rev(m) / dt * 60.0 : 0.0;
        }
        send_positions(counts, ff);
        last_target_counts_ = counts;
        have_last_target_ = true;
      }
    } else {
      send_speeds({0, 0, 0, 0});  // no controller claims the motors: keep the link alive, motors still
    }
  }

  if (reason != last_reason_) {
    if (reason.empty()) RCLCPP_INFO(logger(), "arm enabled (%s mode)", mode_ == Mode::Position ? "position" : "velocity");
    else RCLCPP_WARN(logger(), "stopped: %s", reason.c_str());
    last_reason_ = reason;
  }
  if (now - last_state_pub_s_ >= 0.5 && state_pub_) {
    last_state_pub_s_ = now;
    std::ostringstream text;
    text << "mode=" << (mode_ == Mode::Position ? "position" : mode_ == Mode::Velocity ? "velocity" : "none")
         << " zeroed=" << (zeroed_ ? "yes" : "no")
         << " master=" << (have_status_ && master_state_ <= 6 ? kStateNames[master_state_] : "?")
         << " stopped=" << (reason.empty() ? "no" : reason);
    for (int m = 0; m < arm::kMotors; m++) {
      if (link_faults_[m] || slave_faults_[m]) {
        text << " " << kMotorNames[m] << "_fault=link" << int(link_faults_[m]) << "/slave" << int(slave_faults_[m]);
      }
    }
    std_msgs::msg::String message;
    message.data = text.str();
    state_pub_->publish(message);
  }
  return return_type::OK;
}

void ArmSystem::hold_here() {
  std::array<double, arm::kMotors> counts{}, ff{};
  for (int m = 0; m < arm::kMotors; m++) counts[m] = motor_counts_[m];
  send_positions(counts, ff);
  have_last_target_ = false;
}

// ---------------------------------------------------------------------------------------------------- mode switch

ArmSystem::Mode ArmSystem::mode_for(const std::vector<std::string>& interfaces, const std::vector<Interfaces>& all,
                                    bool& mixed) {
  Mode mode = Mode::None;
  mixed = false;
  for (const auto& name : interfaces) {
    for (const auto& item : all) {
      if (item.axis < 0 || name.rfind(item.name + "/", 0) != 0) continue;
      const Mode wanted = name == item.name + "/" + hardware_interface::HW_IF_POSITION ? Mode::Position : Mode::Velocity;
      if (mode != Mode::None && mode != wanted) mixed = true;
      mode = wanted;
    }
  }
  return mode;
}

return_type ArmSystem::prepare_command_mode_switch(const std::vector<std::string>& start,
                                                   const std::vector<std::string>& stop) {
  std::vector<Interfaces> all = joints_;
  all.insert(all.end(), gpios_.begin(), gpios_.end());
  bool mixed = false;
  const Mode starting = mode_for(start, all, mixed);
  if (mixed) {
    RCLCPP_ERROR(logger(), "refusing a controller switch that claims position and velocity on the motors at once");
    return return_type::ERROR;
  }
  bool stop_mixed = false;
  const Mode stopping = mode_for(stop, all, stop_mixed);
  if (starting != Mode::None && mode_ != Mode::None && starting != mode_ && stopping != mode_) {
    RCLCPP_ERROR(logger(), "stop the %s controller before starting a %s one",
                 mode_ == Mode::Position ? "position" : "velocity", starting == Mode::Position ? "position" : "velocity");
    return return_type::ERROR;
  }
  pending_mode_ = starting != Mode::None ? starting : (stopping == mode_ ? Mode::None : mode_);
  return return_type::OK;
}

return_type ArmSystem::perform_command_mode_switch(const std::vector<std::string>&, const std::vector<std::string>&) {
  mode_ = pending_mode_;
  rehold_ = true;
  have_last_target_ = false;
  for (auto* list : {&joints_, &gpios_}) {
    for (auto& item : *list) {
      item.position_command = item.position;
      item.velocity_command = 0;
      if (item.axis == kWristPitch) wrist_pitch_hold_ = item.position;
    }
  }
  bool has_pitch_interface = false;
  for (const auto& item : gpios_) has_pitch_interface = has_pitch_interface || item.axis == kWristPitch;
  if (!has_pitch_interface) {
    std::array<double, arm::kMotors> revolutions{};
    for (int m = 0; m < arm::kMotors; m++) revolutions[m] = (motor_counts_[m] - zero_counts_[m]) / counts_per_rev(m);
    std::array<double, kAxes> axes{};
    motors_to_axes(revolutions, axes);
    wrist_pitch_hold_ = axes[kWristPitch];
  }
  RCLCPP_INFO(logger(), "command mode: %s", mode_ == Mode::Position ? "position (MoveIt)"
                                            : mode_ == Mode::Velocity ? "velocity (joystick)" : "none");
  return return_type::OK;
}

}  // namespace arm_pilot_redemption

PLUGINLIB_EXPORT_CLASS(arm_pilot_redemption::ArmSystem, hardware_interface::SystemInterface)
