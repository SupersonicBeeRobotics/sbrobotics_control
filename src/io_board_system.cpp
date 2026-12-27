#include "sbrobotics_control/io_board_system.hpp"

#include <chrono>
#include <cmath>
#include <exception>
#include <hardware_interface/types/hardware_interface_type_values.hpp>
#include <pluginlib/class_list_macros.hpp>

namespace sbrobotics_control {
namespace {

int64_t SteadyNanoseconds() {
  return std::chrono::steady_clock::now().time_since_epoch().count();
}

}  // namespace

IoBoardSystem::CallbackReturn IoBoardSystem::on_init(
    const hardware_interface::HardwareComponentInterfaceParams& params) {
  if (SystemInterface::on_init(params) != CallbackReturn::SUCCESS) {
    return CallbackReturn::ERROR;
  }
  const auto parameter = [this](const std::string& name,
                                const std::string& fallback) {
    const auto found = info_.hardware_parameters.find(name);
    return found == info_.hardware_parameters.end() ? fallback : found->second;
  };

  try {
    can_interface_ = parameter("can_interface", "can0");
    const int node_id = std::stoi(parameter("node_id", "10"));
    const double edges_per_turn = std::stod(parameter("edges_per_turn", "90"));
    if (node_id < 1 || node_id > 127 || edges_per_turn <= 0.0) {
      RCLCPP_ERROR(get_logger(), "node_id or edges_per_turn is out of range");
      return CallbackReturn::ERROR;
    }

    std::array<bool, kMotorCount> used{};
    for (const auto& joint : info_.joints) {
      const int motor = std::stoi(joint.parameters.at("motor"));
      if (motor < 1 || motor > static_cast<int>(kMotorCount) ||
          used[motor - 1]) {
        RCLCPP_ERROR(get_logger(), "%s: motor must be 1 to 4 and unique",
                     joint.name.c_str());
        return CallbackReturn::ERROR;
      }
      used[motor - 1] = true;
      wheels_.push_back(
          {static_cast<std::size_t>(motor - 1),
           joint.name + "/" + hardware_interface::HW_IF_POSITION,
           joint.name + "/" + hardware_interface::HW_IF_VELOCITY});
    }
    client_ = std::make_unique<IoBoardClient>(
        static_cast<uint8_t>(node_id), edges_per_turn,
        [this](const can_frame& frame) {
          if (!can_.Send(frame)) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                                 "Cannot send on %s", can_interface_.c_str());
          }
        },
        [this](const std::string& text) {
          RCLCPP_INFO(get_logger(), "%s", text.c_str());
        });
  } catch (const std::exception& error) {
    RCLCPP_ERROR(get_logger(), "Wrong or missing parameter: %s", error.what());
    return CallbackReturn::ERROR;
  }
  if (wheels_.size() != kMotorCount) {
    RCLCPP_ERROR(get_logger(), "The IO board needs exactly 4 joints");
    return CallbackReturn::ERROR;
  }
  return CallbackReturn::SUCCESS;
}

IoBoardSystem::CallbackReturn IoBoardSystem::on_configure(
    const State& /*previous*/) {
  if (!can_.Open(can_interface_)) {
    RCLCPP_ERROR(get_logger(), "Cannot open the CAN interface %s",
                 can_interface_.c_str());
    return CallbackReturn::ERROR;
  }
  Subscribe("/horn", horn_);
  Subscribe("/lights", lights_);
  for (const Wheel& wheel : wheels_) {
    set_state(wheel.position, 0.0);
    set_state(wheel.velocity, 0.0);
  }
  return CallbackReturn::SUCCESS;
}

IoBoardSystem::CallbackReturn IoBoardSystem::on_cleanup(
    const State& /*previous*/) {
  horn_.subscription.reset();
  lights_.subscription.reset();
  can_.Close();
  return CallbackReturn::SUCCESS;
}

IoBoardSystem::CallbackReturn IoBoardSystem::on_activate(
    const State& /*previous*/) {
  // Old messages would look like a connected board.
  can_frame frame{};
  while (can_.Receive(frame)) {
  }
  client_->Reset();
  for (const Wheel& wheel : wheels_) set_command(wheel.velocity, 0.0);
  RCLCPP_INFO(get_logger(), "Waiting for the IO board on %s",
              can_interface_.c_str());
  return CallbackReturn::SUCCESS;
}

IoBoardSystem::CallbackReturn IoBoardSystem::on_deactivate(
    const State& /*previous*/) {
  client_->Stop();
  return CallbackReturn::SUCCESS;
}

hardware_interface::return_type IoBoardSystem::read(
    const rclcpp::Time& time, const rclcpp::Duration& /*period*/) {
  can_frame frame{};
  while (can_.Receive(frame)) client_->OnMessage(frame, time.seconds());
  for (const Wheel& wheel : wheels_) {
    const MotorState& motor = client_->motors()[wheel.motor];
    set_state(wheel.position, motor.position);
    set_state(wheel.velocity, motor.velocity);
  }
  return hardware_interface::return_type::OK;
}

hardware_interface::return_type IoBoardSystem::write(
    const rclcpp::Time& time, const rclcpp::Duration& /*period*/) {
  IoBoardCommand command;
  for (const Wheel& wheel : wheels_) {
    const double velocity = get_command(wheel.velocity);
    command.velocities[wheel.motor] = std::isfinite(velocity) ? velocity : 0.0;
  }
  command.horn = IsOn(horn_);
  command.lights = lights_.on;  // stay on without messages, unlike the horn
  client_->Update(command, time.seconds());
  return hardware_interface::return_type::OK;
}

void IoBoardSystem::Subscribe(const std::string& topic, Switch& output) {
  output.subscription = get_node()->create_subscription<std_msgs::msg::Bool>(
      topic, 1, [&output](const std_msgs::msg::Bool& message) {
        output.on = message.data;
        output.last_message_ns = SteadyNanoseconds();
      });
}

bool IoBoardSystem::IsOn(const Switch& output) {
  constexpr int64_t kTimeoutNs = 500'000'000;
  return output.on && SteadyNanoseconds() - output.last_message_ns < kTimeoutNs;
}

}  // namespace sbrobotics_control

PLUGINLIB_EXPORT_CLASS(sbrobotics_control::IoBoardSystem,
                       hardware_interface::SystemInterface)
