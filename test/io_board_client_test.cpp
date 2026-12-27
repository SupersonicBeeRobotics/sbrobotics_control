#include "sbrobotics_control/io_board_client.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <cstring>
#include <map>
#include <string>
#include <vector>

namespace sbrobotics_control {
namespace {

class IoBoardClientTest : public testing::Test {
 protected:
  void FromBoard(uint32_t id, const std::array<uint8_t, 8>& data) {
    can_frame frame{};
    frame.can_id = id;
    frame.can_dlc = 8;
    std::copy(data.begin(), data.end(), frame.data);
    client_.OnMessage(frame, now_);
  }

  void Status(uint8_t status) {
    FromBoard(0x18A, {status, 2, status, 2, status, 2, status, 2});
  }

  void Positions(int32_t position) {
    std::array<uint8_t, 8> data{};
    std::memcpy(data.data(), &position, 4);
    std::memcpy(data.data() + 4, &position, 4);
    FromBoard(0x48A, data);
    FromBoard(0x68A, data);
  }

  void Revision(uint8_t major) {
    FromBoard(0x58A, {0x43, 0x18, 0x10, 3, 0, 0, major, 0});
  }

  // One cycle, returns the controlword of motor 1.
  int Update() {
    sent_.clear();
    now_ += 0.01;
    client_.Update(command_, now_);
    return sent_.count(0x20A) != 0 ? sent_[0x20A].data[0] : -1;
  }

  int32_t SentSpeed(uint32_t id, std::size_t part) {
    int32_t speed = 0;
    std::memcpy(&speed, sent_.at(id).data + 4 * part, 4);
    return speed;
  }

  void Enable() {
    Revision(1);
    for (const uint8_t status : {0x40, 0x21, 0x23, 0x27}) {
      Status(status);
      Update();
    }
    ASSERT_TRUE(client_.enabled());
  }

  double now_{100.0};
  IoBoardCommand command_;
  std::map<uint32_t, can_frame> sent_;
  std::vector<std::string> log_;
  IoBoardClient client_{
      10, 90.0, [this](const can_frame& frame) { sent_[frame.can_id] = frame; },
      [this](const std::string& text) { log_.push_back(text); }};
};

TEST_F(IoBoardClientTest, StartsTheNodeAndAsksForItsRevision) {
  EXPECT_EQ(Update(), -1);
  ASSERT_EQ(sent_.count(0x000), 1U);
  EXPECT_EQ(sent_[0x000].data[0], 1);
  EXPECT_EQ(sent_[0x000].data[1], 10);
  EXPECT_EQ(sent_.count(0x60A), 1U);
  // Not in every cycle.
  Update();
  EXPECT_TRUE(sent_.empty());
}

TEST_F(IoBoardClientTest, GoesThroughAllSteps) {
  Revision(1);
  Status(0x40);
  EXPECT_EQ(Update(), 0x06);
  Status(0x21);
  EXPECT_EQ(Update(), 0x07);
  Status(0x23);
  EXPECT_EQ(Update(), 0x0F);
  EXPECT_FALSE(client_.enabled());
  Status(0x27);
  EXPECT_EQ(Update(), 0x0F);
  EXPECT_TRUE(client_.enabled());
}

TEST_F(IoBoardClientTest, SendsSpeedsHornAndLights) {
  Enable();
  command_.velocities = {1.0, -2.0, 3.5, 0.0};
  command_.horn = true;
  command_.lights = true;
  Update();
  EXPECT_EQ(SentSpeed(0x30A, 0), 1000);
  EXPECT_EQ(SentSpeed(0x30A, 1), -2000);
  EXPECT_EQ(SentSpeed(0x40A, 0), 3500);
  EXPECT_EQ(SentSpeed(0x40A, 1), 0);
  EXPECT_EQ(sent_[0x50A].data[0], 3);
}

TEST_F(IoBoardClientTest, DoesNotEnableWhileTheStickIsHeld) {
  Revision(1);
  Status(0x40);
  command_.velocities.fill(5.0);
  EXPECT_EQ(Update(), 0x00);
  EXPECT_EQ(SentSpeed(0x30A, 0), 0);
  command_.velocities.fill(0.0);
  EXPECT_EQ(Update(), 0x06);
}

TEST_F(IoBoardClientTest, FaultNeedsAReleasedStick) {
  Enable();
  command_.velocities.fill(5.0);
  Status(0x08);
  EXPECT_EQ(Update(), 0x00);
  EXPECT_EQ(Update(), 0x00);
  EXPECT_EQ(SentSpeed(0x30A, 0), 0);
  command_.velocities.fill(0.0);
  EXPECT_EQ(Update(), 0x80);
  Status(0x40);
  EXPECT_EQ(Update(), 0x06);
}

TEST_F(IoBoardClientTest, NoticesALostBoard) {
  Enable();
  FromBoard(0x28A, {0xE8, 3, 0, 0, 0, 0, 0, 0});
  EXPECT_DOUBLE_EQ(client_.motors()[0].velocity, 1.0);
  now_ += 0.3;
  EXPECT_EQ(Update(), -1);
  EXPECT_FALSE(client_.enabled());
  EXPECT_DOUBLE_EQ(client_.motors()[0].velocity, 0.0);
  EXPECT_EQ(log_.back(), "Lost the IO board");
  // It has to say again who it is.
  Status(0x40);
  EXPECT_EQ(Update(), -1);
  Revision(1);
  EXPECT_EQ(Update(), 0x06);
}

TEST_F(IoBoardClientTest, RefusesAnotherRevision) {
  Revision(2);
  Status(0x40);
  EXPECT_EQ(Update(), -1);
  EXPECT_FALSE(client_.enabled());
}

TEST_F(IoBoardClientTest, PositionSurvivesOverflowAndRestart) {
  Enable();
  Positions(INT32_MAX - 44);
  EXPECT_DOUBLE_EQ(client_.motors()[2].position, 0.0);
  Positions(INT32_MIN + 45);
  EXPECT_NEAR(client_.motors()[2].position, 2.0 * M_PI, 1e-9);
  // The board restarts and counts from zero: the wheel did not move.
  now_ += 0.3;
  Update();
  Positions(0);
  EXPECT_NEAR(client_.motors()[2].position, 2.0 * M_PI, 1e-9);
}

TEST_F(IoBoardClientTest, ExplainsAFault) {
  FromBoard(0x08A, {0x05, 0x73, 1, 0x30, 3, 0, 0, 0});
  EXPECT_NE(log_.back().find("motor 3: wheel is blocked"), std::string::npos);
}

}  // namespace
}  // namespace sbrobotics_control
