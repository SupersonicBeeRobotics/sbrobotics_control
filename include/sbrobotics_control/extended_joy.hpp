/**
 * @file extended_joy.hpp
 * @author Mergim Halimi (m.halimi123@gmail.com)
 * @brief Class for the extended JOY node. Added more custom features for custom
 * robot comb
 * @version 0.1
 * @date 2021-05-15
 *
 * @copyright Copyright (c) 2021
 *
 */
#ifndef COMB_TELEOP_TWIST_JOY_TELEOP_TWIST_JOY_EXTENDED_H
#define COMB_TELEOP_TWIST_JOY_TELEOP_TWIST_JOY_EXTENDED_H

#include <sbrobotics_interfaces/msg/extn_data.hpp>
#include <sbrobotics_interfaces/msg/extn_data_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joy.hpp>
#include <std_msgs/msg/float64.hpp>

#include <map>
#include <string>

/**
 * @brief namespace sbrobotics_control
 *
 */
namespace sbrobotics_control {
/**
 * @brief Deffinition of the TeleopTwistJoyExtended class
 *
 */
class TeleopTwistJoyExtended {
 public:
  /**
   * @brief Construct a new Teleop Twist Joy Extended object
   *
  * @param options rclcpp node options
   */
  explicit TeleopTwistJoyExtended(rclcpp::Node* node);

 private:
  struct Impl;
  Impl* pimpl_;
};
}  // end namespace sbrobotics_control
#endif  // end COMB_TELEOP_TWIST_JOY_TELEOP_TWIST_JOY_EXTENDED_H
