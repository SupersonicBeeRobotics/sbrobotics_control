#pragma once

#include <linux/can.h>

#include <array>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <limits>
#include <string>

namespace sbrobotics_control {

inline constexpr std::size_t kMotorCount = 4;

struct MotorState {
  double position{0.0};  // rad
  double velocity{0.0};  // rad/s
};

struct IoBoardCommand {
  std::array<double, kMotorCount> velocities{};  // rad/s
  bool horn{false};
  bool lights{false};
};

// The PC side of the CANopen connection to the IO board. It knows the messages,
// but neither ROS nor the CAN interface. Times are in seconds.
//
// The motors are enabled only while all commanded speeds are zero. After a
// fault or a lost connection the robot therefore never starts by itself: the
// stick has to be released first.
class IoBoardClient {
 public:
  using Send = std::function<void(const can_frame&)>;
  using Log = std::function<void(const std::string&)>;

  IoBoardClient(uint8_t node_id, double edges_per_turn, Send send, Log log);

  // Forget everything known about the board.
  void Reset();
  void OnMessage(const can_frame& frame, double now);
  // Sends one set of commands. Call it at least 20 times per second.
  void Update(const IoBoardCommand& command, double now);
  // Disables the motors.
  void Stop();

  const std::array<MotorState, kMotorCount>& motors() const { return motors_; }
  bool enabled() const { return phase_ == Phase::kEnabled; }

 private:
  enum class Phase { kDisabled, kEnabling, kEnabled };

  bool AllMotors(uint16_t status) const;
  void Connect(double now);
  uint16_t NextControlword(uint16_t status) const;
  void SendControl(const std::array<uint16_t, kMotorCount>& controlwords);
  void SendSpeeds(const std::array<double, kMotorCount>& velocities);
  void OnPosition(std::size_t motor, int32_t position);
  void OnSdoAnswer(const can_frame& frame);
  template <typename T, std::size_t N>
  void SendValues(uint32_t id, const std::array<T, N>& values);

  const uint8_t node_id_;
  const double radians_per_edge_;
  const Send send_;
  const Log log_;

  static constexpr double kNever = -std::numeric_limits<double>::infinity();
  Phase phase_{Phase::kDisabled};
  bool connected_{false};
  bool board_known_{false};
  bool wrong_board_{false};
  double last_status_{kNever};
  double last_connect_{kNever};
  std::array<uint16_t, kMotorCount> status_{};
  std::array<int32_t, kMotorCount> positions_{};
  std::array<bool, kMotorCount> position_known_{};
  std::array<MotorState, kMotorCount> motors_{};
};

}  // namespace sbrobotics_control
