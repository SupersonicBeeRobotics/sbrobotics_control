#pragma once

#include <linux/can.h>

#include <string>

namespace sbrobotics_control {

// A Linux CAN interface, for example can0. Never waits.
class CanSocket {
 public:
  CanSocket() = default;
  ~CanSocket() { Close(); }
  CanSocket(const CanSocket&) = delete;
  CanSocket& operator=(const CanSocket&) = delete;

  bool Open(const std::string& interface);
  void Close();
  bool Send(const can_frame& frame);
  // Returns false when no message waits.
  bool Receive(can_frame& frame);

 private:
  int socket_{-1};
};

}  // namespace sbrobotics_control
