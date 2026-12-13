/****************************************************************************
 *
 *   Copyright (c) 2026 PX4 Development Team. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in the
 *    documentation and/or other materials provided with the distribution.
 * 3. Neither the name PX4 nor the names of its contributors may be used to
 *    endorse or promote products derived from this software without specific
 *    prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
 * AND ANY EXPRESS OR IMPLIED WARRANTIES ARE DISCLAIMED. IN NO EVENT SHALL THE
 * COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DAMAGES ARISING IN ANY WAY
 * OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH
 * DAMAGE.
 *
 ****************************************************************************/

#include <gtest/gtest.h>

#include <lib/dual_vtol_hover/DvtTakeoffGate.hpp>

namespace {

dvt::TakeoffGateInput groundInput(uint64_t now) {
  dvt::TakeoffGateInput input{};
  input.now = now;
  input.enabled = true;
  input.position_valid = true;
  input.setpoint_valid = true;
  input.z = 0.f;
  input.vx = input.vy = input.vz = 0.f;
  input.altitude_setpoint = 0.f;
  return input;
}

dvt::TakeoffGateInput hoverInput(uint64_t now) {
  auto input = groundInput(now);
  input.takeoff_complete = true;
  input.landed = false;
  input.ground_contact = false;
  input.z = -2.f;
  input.altitude_setpoint = -2.f;
  return input;
}

TEST(DvtTakeoffGate, BlocksTheEntireTakeoffMode) {
  dvt::TakeoffGate gate{};
  dvt::TakeoffGateConfig config{};
  gate.update(config, groundInput(1'000'000));

  auto input = hoverInput(1'100'000);
  input.takeoff_complete = false;
  const auto &output = gate.update(config, input);
  EXPECT_FALSE(output.ready);
  EXPECT_EQ(output.reason, dvt::TakeoffGateReason::TakeoffInProgress);
}

TEST(DvtTakeoffGate, RequiresMinimumAndCommandedAltitude) {
  dvt::TakeoffGate gate{};
  dvt::TakeoffGateConfig config{};
  gate.update(config, groundInput(1'000'000));

  auto input = hoverInput(1'100'000);
  input.z = -1.9f;
  input.altitude_setpoint = -2.f;
  EXPECT_EQ(gate.update(config, input).reason,
            dvt::TakeoffGateReason::MinimumHeight);

  input.z = -2.f;
  input.altitude_setpoint = -2.5f;
  EXPECT_EQ(gate.update(config, input).reason,
            dvt::TakeoffGateReason::AltitudeError);
}

TEST(DvtTakeoffGate, RequiresContinuousStableDwell) {
  dvt::TakeoffGate gate{};
  dvt::TakeoffGateConfig config{};
  config.dwell_time = .5f;
  gate.update(config, groundInput(1'000'000));

  auto input = hoverInput(1'100'000);
  EXPECT_FALSE(gate.update(config, input).ready);
  input.now = 1'700'000;
  EXPECT_TRUE(gate.update(config, input).ready);

  // Brief excursions at the limit are tolerated (window mean).
  input.vx = config.maximum_horizontal_speed;
  input.now = 1'720'000;
  EXPECT_TRUE(gate.update(config, input).ready);

  // Sustained double-limit horizontal speed blocks when the window
  // mean exceeds the limit.
  input.vx = 2.f * config.maximum_horizontal_speed;
  input.now = 2'420'000;
  const auto &moving = gate.update(config, input);
  EXPECT_FALSE(moving.ready);
  EXPECT_EQ(moving.reason, dvt::TakeoffGateReason::HorizontalSpeed);

  // An instantaneous 3x-limit excursion blocks immediately.
  input.vx = 3.f * config.maximum_horizontal_speed;
  input.now = 2'440'000;
  const auto &spike = gate.update(config, input);
  EXPECT_FALSE(spike.ready);
  EXPECT_EQ(spike.reason, dvt::TakeoffGateReason::HorizontalSpeed);

  input.vx = 0.f;
  input.now = 2'460'000;
  EXPECT_FALSE(gate.update(config, input).ready);
  input.now = 2'980'000;
  EXPECT_TRUE(gate.update(config, input).ready);
}

TEST(DvtTakeoffGate, PositionResetRestartsDwell) {
  dvt::TakeoffGate gate{};
  dvt::TakeoffGateConfig config{};
  config.dwell_time = .5f;
  gate.update(config, groundInput(1'000'000));

  auto input = hoverInput(1'100'000);
  gate.update(config, input);
  input.now = 1'700'000;
  ASSERT_TRUE(gate.update(config, input).ready);

  gate.resetPosition(-1.f);
  input.z -= 1.f;
  input.altitude_setpoint -= 1.f;
  input.now = 1'720'000;
  EXPECT_FALSE(gate.update(config, input).ready);
  input.now = 2'240'000;
  EXPECT_TRUE(gate.update(config, input).ready);
}

} // namespace
