#include "sbrobotics_control/can_socket.hpp"

#include <linux/can/raw.h>
#include <net/if.h>
#include <sys/socket.h>
#include <unistd.h>

namespace sbrobotics_control {

bool CanSocket::Open(const std::string& interface) {
  Close();
  socket_ = socket(PF_CAN, SOCK_RAW | SOCK_NONBLOCK | SOCK_CLOEXEC, CAN_RAW);
  sockaddr_can address{};
  address.can_family = AF_CAN;
  address.can_ifindex = static_cast<int>(if_nametoindex(interface.c_str()));
  if (socket_ >= 0 && address.can_ifindex != 0 &&
      bind(socket_, reinterpret_cast<sockaddr*>(&address), sizeof(address)) ==
          0) {
    return true;
  }
  Close();
  return false;
}

void CanSocket::Close() {
  if (socket_ >= 0) close(socket_);
  socket_ = -1;
}

bool CanSocket::Send(const can_frame& frame) {
  return write(socket_, &frame, sizeof(frame)) == sizeof(frame);
}

bool CanSocket::Receive(can_frame& frame) {
  return read(socket_, &frame, sizeof(frame)) == sizeof(frame);
}

}  // namespace sbrobotics_control
