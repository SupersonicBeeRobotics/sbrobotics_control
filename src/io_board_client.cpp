#include "sbrobotics_control/io_board_client.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <utility>

namespace sbrobotics_control {
namespace {

// Message IDs without the node ID, see io_board.eds in sbrobotics_io_board.
constexpr uint32_t kNetwork = 0x000;
constexpr uint32_t kEmergency = 0x080;
constexpr uint32_t kStatus = 0x180;
constexpr uint32_t kVelocityFront = 0x280;
constexpr uint32_t kVelocityBack = 0x380;
constexpr uint32_t kPositionFront = 0x480;
constexpr uint32_t kPositionBack = 0x680;
constexpr uint32_t kControl = 0x200;
constexpr uint32_t kSpeedFront = 0x300;
constexpr uint32_t kSpeedBack = 0x400;
constexpr uint32_t kOutputs = 0x500;
constexpr uint32_t kSdoAnswer = 0x580;
constexpr uint32_t kSdoRequest = 0x600;

constexpr uint8_t kStartNode = 0x01;

// Statusword of CiA 402, without the bits that do not matter here.
constexpr uint16_t kStatusMask = 0x6F;
constexpr uint16_t kSwitchOnDisabled = 0x40;
constexpr uint16_t kReadyToSwitchOn = 0x21;
constexpr uint16_t kSwitchedOn = 0x23;
constexpr uint16_t kOperationEnabled = 0x27;

constexpr uint16_t kDisable = 0x00;
constexpr uint16_t kShutdown = 0x06;
constexpr uint16_t kSwitchOn = 0x07;
constexpr uint16_t kEnableOperation = 0x0F;
constexpr uint16_t kFaultReset = 0x80;

// Revision of the object list that this code was written for.
constexpr uint16_t kIdentity = 0x1018;
constexpr uint8_t kRevision = 3;
constexpr uint32_t kExpectedRevision = 0x00010000;

constexpr double kSpeedUnit = 0.001;  // rad/s
constexpr double kStatusTimeout = 0.2;
constexpr double kConnectInterval = 0.5;

template <typename T>
T Read(const can_frame& frame, std::size_t offset) {
  T value{};
  std::memcpy(&value, frame.data + offset, sizeof(T));
  return value;
}

std::string Hex(uint32_t value) {
  std::array<char, 11> text{};
  std::snprintf(text.data(), text.size(), "0x%X", value);
  return text.data();
}

std::string Cause(uint16_t error_code) {
  switch (error_code) {
    case 0x8100:
      return "commands were missing";
    case 0x7305:
      return "wheel is blocked or its speed signal is missing";
    default:
      return "error " + Hex(error_code);
  }
}

}  // namespace

IoBoardClient::IoBoardClient(uint8_t node_id, double edges_per_turn, Send send,
                             Log log)
    : node_id_(node_id),
      radians_per_edge_(2.0 * M_PI / edges_per_turn),
      send_(std::move(send)),
      log_(std::move(log)) {}

void IoBoardClient::Reset() {
  phase_ = Phase::kDisabled;
  connected_ = false;
  board_known_ = false;
  wrong_board_ = false;
  last_status_ = kNever;
  last_connect_ = kNever;
  position_known_.fill(false);
  for (MotorState& motor : motors_) motor.velocity = 0.0;
}

void IoBoardClient::OnMessage(const can_frame& frame, double now) {
  if ((frame.can_id & (CAN_EFF_FLAG | CAN_RTR_FLAG | CAN_ERR_FLAG)) != 0 ||
      (frame.can_id & 0x7F) != node_id_ || frame.can_dlc != CAN_MAX_DLEN) {
    return;
  }
  switch (frame.can_id - node_id_) {
    case kStatus:
      for (std::size_t i = 0; i < kMotorCount; ++i) {
        status_[i] = Read<uint16_t>(frame, 2 * i) & kStatusMask;
      }
      last_status_ = now;
      break;
    case kVelocityFront:
    case kVelocityBack: {
      const std::size_t first =
          frame.can_id - node_id_ == kVelocityFront ? 0 : 2;
      motors_[first].velocity = Read<int32_t>(frame, 0) * kSpeedUnit;
      motors_[first + 1].velocity = Read<int32_t>(frame, 4) * kSpeedUnit;
      break;
    }
    case kPositionFront:
      OnPosition(0, Read<int32_t>(frame, 0));
      OnPosition(1, Read<int32_t>(frame, 4));
      break;
    case kPositionBack:
      OnPosition(2, Read<int32_t>(frame, 0));
      OnPosition(3, Read<int32_t>(frame, 4));
      break;
    case kEmergency:
      if (Read<uint16_t>(frame, 0) != 0) {
        log_("IO board stopped the motors, motor " +
             std::to_string(Read<uint32_t>(frame, 4)) + ": " +
             Cause(Read<uint16_t>(frame, 0)));
      }
      break;
    case kSdoAnswer:
      OnSdoAnswer(frame);
      break;
    default:
      break;
  }
}

void IoBoardClient::OnPosition(std::size_t motor, int32_t position) {
  // The unsigned difference stays right when the counter overflows.
  const auto moved =
      static_cast<int32_t>(static_cast<uint32_t>(position) -
                           static_cast<uint32_t>(positions_[motor]));
  if (position_known_[motor]) {
    motors_[motor].position += moved * radians_per_edge_;
  }
  positions_[motor] = position;
  position_known_[motor] = true;
}

void IoBoardClient::OnSdoAnswer(const can_frame& frame) {
  constexpr uint8_t kFourBytes = 0x43;
  if (Read<uint8_t>(frame, 0) != kFourBytes ||
      Read<uint16_t>(frame, 1) != kIdentity ||
      Read<uint8_t>(frame, 3) != kRevision) {
    return;
  }
  const auto revision = Read<uint32_t>(frame, 4);
  // The upper half changes when the messages change.
  board_known_ = (revision >> 16) == (kExpectedRevision >> 16);
  if (!board_known_ && !wrong_board_) {
    log_("IO board has revision " + Hex(revision) + ", but this driver needs " +
         Hex(kExpectedRevision));
  }
  wrong_board_ = !board_known_;
}

void IoBoardClient::Connect(double now) {
  if (now - last_connect_ < kConnectInterval) return;
  last_connect_ = now;
  can_frame start{};
  start.can_id = kNetwork;
  start.can_dlc = 2;
  start.data[0] = kStartNode;
  start.data[1] = node_id_;
  send_(start);
  // Ask for the revision.
  SendValues<uint8_t, 8>(kSdoRequest, {0x40, kIdentity & 0xFF, kIdentity >> 8,
                                       kRevision, 0, 0, 0, 0});
}

void IoBoardClient::Update(const IoBoardCommand& command, double now) {
  const bool connected = now - last_status_ < kStatusTimeout;
  if (connected != connected_) {
    log_(connected ? "IO board connected" : "Lost the IO board");
    connected_ = connected;
    if (!connected) {
      // It may come back as another board, or with counters at zero.
      board_known_ = false;
      position_known_.fill(false);
      for (MotorState& motor : motors_) motor.velocity = 0.0;
    }
  }
  if (!connected || !board_known_) {
    phase_ = Phase::kDisabled;
    Connect(now);
    return;
  }

  const bool commands_are_zero =
      std::all_of(command.velocities.begin(), command.velocities.end(),
                  [](double velocity) { return velocity == 0.0; });
  if (phase_ == Phase::kDisabled && commands_are_zero) {
    phase_ = Phase::kEnabling;
  } else if (phase_ == Phase::kEnabling && AllMotors(kOperationEnabled)) {
    phase_ = Phase::kEnabled;
    log_("Motors enabled");
  } else if (phase_ == Phase::kEnabled && !AllMotors(kOperationEnabled)) {
    phase_ = Phase::kDisabled;
    log_("Motors disabled, release the stick to enable them again");
  }

  std::array<uint16_t, kMotorCount> controlwords{};
  std::array<double, kMotorCount> velocities{};
  if (phase_ == Phase::kEnabling) {
    std::transform(status_.begin(), status_.end(), controlwords.begin(),
                   [this](uint16_t status) { return NextControlword(status); });
  } else if (phase_ == Phase::kEnabled) {
    controlwords.fill(kEnableOperation);
    velocities = command.velocities;
  }
  // Speeds first: enabled motors need a recent one.
  SendSpeeds(velocities);
  SendControl(controlwords);
  const uint8_t outputs = (command.horn ? 1 : 0) | (command.lights ? 2 : 0);
  SendValues<uint8_t, 1>(kOutputs, {outputs});
}

void IoBoardClient::Stop() {
  phase_ = Phase::kDisabled;
  SendSpeeds({});
  SendControl({});
  SendValues<uint8_t, 1>(kOutputs, {0});
}

bool IoBoardClient::AllMotors(uint16_t status) const {
  return std::all_of(status_.begin(), status_.end(),
                     [status](uint16_t value) { return value == status; });
}

uint16_t IoBoardClient::NextControlword(uint16_t status) const {
  switch (status) {
    case kSwitchOnDisabled:
      return kShutdown;
    case kReadyToSwitchOn:
      return kSwitchOn;
    case kSwitchedOn:
    case kOperationEnabled:
      return kEnableOperation;
    default:
      return (status & 0x08) != 0 ? kFaultReset : kDisable;
  }
}

void IoBoardClient::SendControl(
    const std::array<uint16_t, kMotorCount>& controlwords) {
  SendValues(kControl, controlwords);
}

void IoBoardClient::SendSpeeds(
    const std::array<double, kMotorCount>& velocities) {
  std::array<int32_t, kMotorCount> speeds{};
  std::transform(velocities.begin(), velocities.end(), speeds.begin(),
                 [](double velocity) {
                   constexpr double kLimit = 1000.0;  // rad/s
                   return static_cast<int32_t>(std::lround(
                       std::clamp(velocity, -kLimit, kLimit) / kSpeedUnit));
                 });
  SendValues<int32_t, 2>(kSpeedFront, {speeds[0], speeds[1]});
  SendValues<int32_t, 2>(kSpeedBack, {speeds[2], speeds[3]});
}

template <typename T, std::size_t N>
void IoBoardClient::SendValues(uint32_t id, const std::array<T, N>& values) {
  static_assert(sizeof(T) * N <= CAN_MAX_DLEN);
  can_frame frame{};
  frame.can_id = id + node_id_;
  frame.can_dlc = sizeof(T) * N;
  std::memcpy(frame.data, values.data(), frame.can_dlc);
  send_(frame);
}

}  // namespace sbrobotics_control
