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
 *    notice, this list of conditions and the following disclaimer in
 *    the documentation and/or other materials provided with the
 *    distribution.
 * 3. Neither the name PX4 nor the names of its contributors may be
 *    used to endorse or promote products derived from this software
 *    without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 * FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 * COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 * INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 * BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS
 * OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED
 * AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
 * OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF
 * THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH
 * DAMAGE.
 *
 ****************************************************************************/

#include <gtest/gtest.h>

#include <lib/dual_vtol_hover/DvtForwardTask.hpp>

namespace
{

class DvtForwardTaskTest : public ::testing::Test
{
protected:
	dvt::ForwardConfig config()
	{
		dvt::ForwardConfig config{};
		config.hover_altitude = 2.f;
		config.hover_time = .5f;
		config.hover_z_error = .2f;
		config.land_timeout = 5.f;
		return config;
	}

	dvt::ForwardInput groundInput(uint64_t now)
	{
		auto input = flightInput(now);
		input.landed = true;
		input.ground_contact = true;
		input.flying = false;
		input.z = 0.f;
		input.altitude_setpoint = 0.f;
		return input;
	}

	dvt::ForwardInput flightInput(uint64_t now)
	{
		dvt::ForwardInput input{};
		input.now = now;
		input.position_timestamp = now;
		input.land_timestamp = now;
		input.dt = .02f;
		input.enabled = true;
		input.armed = true;
		input.flying = true;
		input.landed = false;
		input.ground_contact = false;
		input.position_valid = true;
		input.navigation_valid = true;
		input.setpoint_valid = true;
		input.navigation_mode = 4;
		input.x = 0.f;
		input.y = 0.f;
		input.z = -2.f;
		input.vx = 0.f;
		input.vy = 0.f;
		input.vz = 0.f;
		input.heading = 0.f;
		input.altitude_setpoint = -2.f;
		input.velocity_limit = 20.f;
		return input;
	}

	void refresh(dvt::ForwardInput &input, uint64_t now)
	{
		input.now = now;
		input.position_timestamp = now;
		input.land_timestamp = now;
	}

	void latchGround(dvt::ForwardTask &task, uint64_t now)
	{
		auto input = groundInput(now);
		task.update(config(), input);
	}
};

TEST_F(DvtForwardTaskTest, RequestCannotStartDuringTakeoff)
{
	dvt::ForwardTask task{};
	const uint64_t now = 1'000'000;
	latchGround(task, now);

	auto input = flightInput(now + 100'000);
	input.navigation_mode = 17;
	input.takeoff_complete = false;
	input.request = true;
	const auto &during_takeoff = task.update(config(), input);
	EXPECT_EQ(during_takeoff.state, dvt::ForwardState::WaitHover);
	EXPECT_EQ(during_takeoff.reason, dvt::ForwardReason::TakeoffInProgress);
	EXPECT_FALSE(during_takeoff.forward_authorized);
	EXPECT_FALSE(during_takeoff.override_active);
	EXPECT_FLOAT_EQ(during_takeoff.speed, 0.f);
}

TEST_F(DvtForwardTaskTest, PreTakeoffRequestIsNotQueued)
{
	dvt::ForwardTask task{};
	const uint64_t now = 1'000'000;
	latchGround(task, now);

	auto input = flightInput(now + 100'000);
	input.navigation_mode = 17;
	input.takeoff_complete = false;
	input.request = true;
	task.update(config(), input);

	input.navigation_mode = 4;
	input.takeoff_complete = true;
	refresh(input, input.now + 100'000);
	task.update(config(), input);
	refresh(input, input.now + 600'000);
	const auto &ready = task.update(config(), input);
	ASSERT_EQ(ready.state, dvt::ForwardState::Ready);
	EXPECT_FALSE(ready.override_active);

	input.request = false;
	refresh(input, input.now + 20'000);
	task.update(config(), input);
	input.request = true;
	refresh(input, input.now + 20'000);
	const auto &accepted = task.update(config(), input);
	EXPECT_EQ(accepted.state, dvt::ForwardState::Accelerate);
	EXPECT_TRUE(accepted.forward_authorized);
	EXPECT_TRUE(accepted.override_active);
}

TEST_F(DvtForwardTaskTest, MustReachActiveAltitudeSetpoint)
{
	dvt::ForwardTask task{};
	const uint64_t now = 1'000'000;
	latchGround(task, now);

	auto input = flightInput(now + 100'000);
	input.takeoff_complete = true;
	input.z = -2.f;
	input.altitude_setpoint = -2.5f;
	const auto &below_target = task.update(config(), input);
	EXPECT_EQ(below_target.reason, dvt::ForwardReason::AltitudeNotReached);
	EXPECT_FALSE(below_target.hover_ready);

	input.z = -2.4f;
	refresh(input, input.now + 100'000);
	task.update(config(), input);
	refresh(input, input.now + 600'000);
	const auto &ready = task.update(config(), input);
	EXPECT_EQ(ready.state, dvt::ForwardState::Ready);

	input.request = true;
	refresh(input, input.now + 20'000);
	const auto &accepted = task.update(config(), input);
	EXPECT_TRUE(accepted.override_active);
	EXPECT_FLOAT_EQ(accepted.altitude, input.altitude_setpoint);
}

} // namespace
