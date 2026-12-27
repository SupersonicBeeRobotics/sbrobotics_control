#pragma once

#include <array>
#include <atomic>
#include <cstddef>
#include <hardware_interface/system_interface.hpp>
#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/state.hpp>
#include <std_msgs/msg/bool.hpp>
#include <string>
#include <vector>

#include "sbrobotics_control/can_socket.hpp"
#include "sbrobotics_control/io_board_client.hpp"

namespace sbrobotics_control {

// ros2_control plugin for the SB Robotics IO board: four wheels, horn and
// lights over CANopen.
//
// Hardware parameters: can_interface (default can0), node_id (10) and
// edges_per_turn (90). Every joint has a parameter motor, 1 to 4.
class IoBoardSystem : public hardware_interface::SystemInterface {
 public:
  using CallbackReturn = hardware_interface::CallbackReturn;
  using State = rclcpp_lifecycle::State;

  CallbackReturn on_init(
      const hardware_interface::HardwareComponentInterfaceParams& params)
      override;
  CallbackReturn on_configure(const State& previous) override;
  CallbackReturn on_cleanup(const State& previous) override;
  CallbackReturn on_activate(const State& previous) override;
  CallbackReturn on_deactivate(const State& previous) override;

  hardware_interface::return_type read(const rclcpp::Time& time,
                                       const rclcpp::Duration& period) override;
  hardware_interface::return_type write(
      const rclcpp::Time& time, const rclcpp::Duration& period) override;

 private:
  struct Wheel {
    std::size_t motor;
    std::string position;
    std::string velocity;
  };
  // A topic that says on or off.
  struct Switch {
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr subscription;
    std::atomic<bool> on{false};
    std::atomic<int64_t> last_message_ns{0};
  };

  void Subscribe(const std::string& topic, Switch& output);
  // Off again when the messages stop, so the horn cannot get stuck.
  static bool IsOn(const Switch& output);

  std::string can_interface_;
  std::vector<Wheel> wheels_;
  CanSocket can_;
  std::unique_ptr<IoBoardClient> client_;
  Switch horn_;
  Switch lights_;
};

}  // namespace sbrobotics_control
