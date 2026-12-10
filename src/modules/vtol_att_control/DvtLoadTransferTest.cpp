#include "DvtLoadTransfer.hpp"

#include <gtest/gtest.h>

TEST(DvtLoadTransfer, DisabledOrInvalidFailsToFullRotorSupport) {
  dvt::LoadTransferController controller;
  dvt::LoadTransferConfig config{};
  dvt::LoadTransferInput input{};
  input.enabled = true;
  input.valid = true;
  input.dt = 0.1f;
  input.z = -0.3f;
  input.reference_z = 0.f;
  input.vertical_velocity = -0.2f;

  for (int i = 0; i < 20; ++i) {
    controller.update(config, input);
  }
  EXPECT_LT(controller.rotorWeight(), 1.f);

  input.enabled = false;
  EXPECT_FLOAT_EQ(controller.update(config, input), 1.f);

  input.enabled = true;
  input.valid = false;
  EXPECT_FLOAT_EQ(controller.update(config, input), 1.f);
}

TEST(DvtLoadTransfer, TracksNominalScheduleAndClimbUnloadsFurther) {
  dvt::LoadTransferController controller;
  dvt::LoadTransferConfig config{};
  dvt::LoadTransferInput input{};
  input.enabled = true;
  input.valid = true;
  input.dt = 0.1f;
  input.nominal_weight = 0.7f;
  input.z = 0.f;
  input.reference_z = 0.f;
  input.vertical_velocity = 0.f;

  for (int i = 0; i < 20; ++i) {
    controller.update(config, input);
  }
  EXPECT_NEAR(controller.rotorWeight(), 0.7f, 1e-5f);

  const float trim = controller.rotorWeight();
  input.z = -0.2f;
  input.vertical_velocity = -0.1f;
  for (int i = 0; i < 10; ++i) {
    controller.update(config, input);
  }
  EXPECT_LT(controller.rotorWeight(), trim);
}

TEST(DvtLoadTransfer, DescentReloadsFasterThanUnload) {
  dvt::LoadTransferController controller;
  dvt::LoadTransferConfig config{};
  dvt::LoadTransferInput input{};
  input.enabled = true;
  input.valid = true;
  input.dt = 0.1f;
  input.nominal_weight = 0.4f;
  input.z = 0.f;
  input.reference_z = 0.f;
  input.vertical_velocity = 0.f;

  for (int i = 0; i < 40; ++i) {
    controller.update(config, input);
  }
  const float unloaded = controller.rotorWeight();
  EXPECT_NEAR(unloaded, 0.4f, 1e-5f);

  input.z = 0.4f;
  input.vertical_velocity = 0.3f;
  for (int i = 0; i < 10; ++i) {
    controller.update(config, input);
  }
  EXPECT_GT(controller.rotorWeight() - unloaded, 0.4f);
  EXPECT_LE(controller.rotorWeight(), 1.f);
}
