/**
 * @file can_msg_wrapper_test.cpp
 * @author your name (you@domain.com)
 * @brief
 * @version 0.1
 * @date 2021-06-20
 *
 * @copyright Copyright (c) 2021
 *
 */
#include "sbrobotics_control/can_msg_wrapper.hpp"

#include <gtest/gtest.h>

namespace sbrobotics_control {
TEST(CanMsgWrapperTest, PreservesLegacyLightFrameLayout) {
  const auto left = CanMsgWrapper::GetLightsInCan({true, false});
  const auto right = CanMsgWrapper::GetLightsInCan({false, true});

  EXPECT_EQ(left.id, 0x31u);
  EXPECT_EQ(left.dlc, 8u);
  EXPECT_EQ(left.data[3], 1u);
  EXPECT_EQ(left.data[7], 0u);
  EXPECT_EQ(right.data[3], 0u);
  EXPECT_EQ(right.data[7], 1u);
}
}  // namespace sbrobotics_control
