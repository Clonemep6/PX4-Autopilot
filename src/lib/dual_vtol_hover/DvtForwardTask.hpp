#pragma once
// SPDX-License-Identifier: BSD-3-Clause
// SITL forward-velocity task. Independent of PX4/uORB for deterministic tests.
#include <algorithm>
#include <cmath>
#include <cstdint>

namespace dvt
{

struct PitchedForce { float roll, fx, fz; };

// Rz(yaw)*Ry(pitch)*Rx(roll)*[fx,0,fz] reproduces the requested NED force.
// Pitch is the common aircraft attitude request, independent of the actuator
// moments that the rotor/surface allocator shares to track that attitude.
inline PitchedForce splitPitchedForce(float north, float east, float down, float yaw, float pitch)
{
	const float fx = std::cos(yaw) * north + std::sin(yaw) * east;
	const float fy = -std::sin(yaw) * north + std::cos(yaw) * east;
	const float rotated_down = std::sin(pitch) * fx + std::cos(pitch) * down;
	return {std::atan2(fy, -rotated_down), std::cos(pitch) *fx - std::sin(pitch) *down,
		-std::sqrt(fy * fy + rotated_down * rotated_down)};
}

enum class ForwardState : uint8_t { Disabled, WaitHover, Ready, Accelerate, Forward, Brake, Hold };
enum class ForwardReason : uint8_t {
	None, Disabled, Disarmed, NotFlying, GroundContact, StaleLand, InvalidPosition,
	UnsupportedMode, ModeChanged, Failsafe, InvalidConfig, QualifyingHover,
	NeedRequestEdge, InvalidSetpoint, InvalidEstimatorReset, InvalidVelocityLimit,
	TakeoffInProgress, AltitudeNotReached
};

struct ForwardConfig {
	float hover_altitude{1.f};
	float hover_vz{.3f};
	float hover_time{2.f};
	float hover_vxy{.3f};
	float hover_z_error{.25f};
	float land_timeout{2.f};
	float speed{2.f};
	float acceleration{.5f};
	float deceleration{.5f};
	float pitch{0.f}; // radians
	float pitch_rate{.034906585f}; // radians/second

	bool valid() const
	{
		return std::isfinite(hover_altitude) && hover_altitude >= .2f && hover_altitude <= 100.f
		       && std::isfinite(hover_vz) && hover_vz >= .05f && hover_vz <= 2.f
		       && std::isfinite(hover_time) && hover_time >= .5f && hover_time <= 20.f
		       && std::isfinite(hover_vxy) && hover_vxy >= .05f && hover_vxy <= 2.f
		       && std::isfinite(hover_z_error) && hover_z_error >= .05f && hover_z_error <= 5.f
		       && std::isfinite(land_timeout) && land_timeout >= 1.2f && land_timeout <= 5.f
		       && std::isfinite(speed) && speed >= .5f && speed <= 60.f
		       && std::isfinite(acceleration) && acceleration >= .1f && acceleration <= 5.f
		       && std::isfinite(deceleration) && deceleration >= .1f && deceleration <= 5.f
		       && std::isfinite(pitch) && std::fabs(pitch) <= .17453294f
		       && std::isfinite(pitch_rate) && pitch_rate >= .0017453292f && pitch_rate <= .17453294f;
	}
};

struct ForwardInput {
	uint64_t now{0}, position_timestamp{0}, land_timestamp{0};
	float dt{0.f};
	bool enabled{false}, request{false}, armed{false}, flying{false};
	bool landed{true}, ground_contact{true}, position_valid{false};
	bool navigation_valid{false}, failsafe{false}, setpoint_valid{false};
	bool takeoff_complete{false};
	uint8_t navigation_mode{255}; // PX4 POSCTL=2, AUTO_LOITER=4, AUTO_TAKEOFF=17
	float x{NAN}, y{NAN}, z{NAN}, vx{NAN}, vy{NAN}, vz{NAN}, heading{NAN};
	float altitude_setpoint{NAN};
	float velocity_limit{NAN};
};

struct ForwardOutput {
	ForwardState state{ForwardState::Disabled};
	ForwardReason reason{ForwardReason::Disabled};
	uint32_t accepted_request_counter{0};
	bool forward_authorized{false}, override_active{false}, hover_ready{false};
	float speed{0.f}, heading{NAN}, altitude{NAN}, pitch{0.f};
	float hold_x{NAN}, hold_y{NAN};
};

class ForwardTask
{
public:
	const ForwardOutput &output() const { return _output; }

	void release(ForwardReason reason)
	{
		const uint32_t counter = _output.accepted_request_counter;
		_output = ForwardOutput{};
		_output.accepted_request_counter = counter;
		_output.reason = reason;
		_qualified_since = _settled_since = 0;
		_active_mode = 255;
	}

	// Update references before the adapter latches the corresponding EKF counters.
	void resetPosition(float dx, float dy, float dz)
	{
		if (!std::isfinite(dx) || !std::isfinite(dy) || !std::isfinite(dz)) {
			_reset_invalid = true;
			release(ForwardReason::InvalidEstimatorReset);
			return;
		}

		if (std::isfinite(_takeoff_z)) { _takeoff_z += dz; }

		if (std::isfinite(_output.altitude)) { _output.altitude += dz; }

		if (std::isfinite(_output.hold_x)) { _output.hold_x += dx; }

		if (std::isfinite(_output.hold_y)) { _output.hold_y += dy; }
	}

	void resetHeading(float delta)
	{
		if (!std::isfinite(delta)) {
			_reset_invalid = true;
			release(ForwardReason::InvalidEstimatorReset);
			return;
		}

		if (std::isfinite(_output.heading)) {
			_output.heading = std::atan2(std::sin(_output.heading + delta), std::cos(_output.heading + delta));
		}
	}

	const ForwardOutput &update(const ForwardConfig &config, const ForwardInput &input)
	{
		const bool rising_edge = input.request && !_request_previous;
		_request_previous = input.request; // observe requests even while disabled/on ground

		if (input.landed && std::isfinite(input.z)) { _takeoff_z = input.z; }

		ForwardReason invalid = ForwardReason::None;

		if (!input.enabled) { invalid = ForwardReason::Disabled; }

		else if (!config.valid()) { invalid = ForwardReason::InvalidConfig; }

		else if (!input.armed) { invalid = ForwardReason::Disarmed; }

		else if (input.failsafe) { invalid = ForwardReason::Failsafe; }

		else if (!input.navigation_valid || !supportedMode(input.navigation_mode)) { invalid = ForwardReason::UnsupportedMode; }

		else if (!fresh(input.now, input.land_timestamp, static_cast<uint64_t>(config.land_timeout * 1e6f))) { invalid = ForwardReason::StaleLand; }

		else if (input.landed || input.ground_contact) { invalid = ForwardReason::GroundContact; }

		else if (!input.flying) { invalid = ForwardReason::NotFlying; }

		else if (!input.position_valid || !fresh(input.now, input.position_timestamp, 300000)
			 || !finitePosition(input)) { invalid = ForwardReason::InvalidPosition; }

		else if (!input.setpoint_valid) { invalid = ForwardReason::InvalidSetpoint; }

		else if (!std::isfinite(input.velocity_limit) || input.velocity_limit <= 0.f) { invalid = ForwardReason::InvalidVelocityLimit; }

		else if (_reset_invalid) { invalid = ForwardReason::InvalidEstimatorReset; }

		_reset_invalid = false;

		if (invalid != ForwardReason::None) {
			release(invalid);
			return _output;
		}

		if (_output.override_active && input.navigation_mode != _active_mode
		    && !(_active_mode == 17 && input.navigation_mode == 4)) {
			release(ForwardReason::ModeChanged);
			return _output;
		}

		if (_output.override_active) { _active_mode = input.navigation_mode; }

		const float dt = std::isfinite(input.dt) ? std::max(0.f, std::min(input.dt, .1f)) : 0.f;
		const float horizontal_speed = std::hypot(input.vx, input.vy);

		// Readiness is an entry condition, not a condition that must remain true
		// during forward flight. A pre-takeoff request is never queued.
		if (!_output.override_active || _output.state == ForwardState::Hold) {
			const bool minimum_altitude_reached = std::isfinite(_takeoff_z)
							      && _takeoff_z - input.z >= config.hover_altitude;
			const bool altitude_target_reached = std::isfinite(input.altitude_setpoint)
							     && std::fabs(input.z - input.altitude_setpoint) <= config.hover_z_error;
			const bool hover = input.takeoff_complete && minimum_altitude_reached && altitude_target_reached
					   && std::fabs(input.vz) < config.hover_vz
					   && horizontal_speed < config.hover_vxy;

			if (!hover) { _qualified_since = 0; }

			else if (_qualified_since == 0) { _qualified_since = input.now; }

			_output.hover_ready = hover && input.now >= _qualified_since
					      && input.now - _qualified_since >= static_cast<uint64_t>(config.hover_time * 1e6f);

			if (!_output.override_active) {
				_output.state = _output.hover_ready ? ForwardState::Ready : ForwardState::WaitHover;
				_output.reason = _output.hover_ready ? ForwardReason::NeedRequestEdge
						 : (!input.takeoff_complete ? ForwardReason::TakeoffInProgress
						    : (!minimum_altitude_reached || !altitude_target_reached
						       ? ForwardReason::AltitudeNotReached : ForwardReason::QualifyingHover));
			}

			if (_output.hover_ready && rising_edge) {
				++_output.accepted_request_counter;
				_output.state = ForwardState::Accelerate;
				_output.reason = ForwardReason::None;
				_output.override_active = _output.forward_authorized = true;
				_output.hover_ready = false;
				_output.heading = input.heading;
				_output.altitude = input.altitude_setpoint;
				_output.speed = 0.f;
				_output.hold_x = _output.hold_y = NAN;
				_qualified_since = _settled_since = 0;
				_active_mode = input.navigation_mode;
			}
		}

		if (_output.state == ForwardState::Accelerate || _output.state == ForwardState::Forward) {
			if (!input.request) {
				_output.state = ForwardState::Brake;
				_output.forward_authorized = false;
				_settled_since = 0;

			} else {
				const float target = std::min(config.speed, input.velocity_limit);
				const float rate = target >= _output.speed ? config.acceleration : config.deceleration;
				_output.speed = approach(_output.speed, target, rate * dt);
				_output.state = std::fabs(_output.speed - target) < 1e-5f ? ForwardState::Forward : ForwardState::Accelerate;
			}
		}

		if (_output.state == ForwardState::Brake) {
			_output.speed = approach(_output.speed, 0.f, config.deceleration * dt);

			if (_output.speed <= 0.f && horizontal_speed < .15f) {
				if (_settled_since == 0) { _settled_since = input.now; }

				if (input.now >= _settled_since && input.now - _settled_since >= 500000) {
					_output.state = ForwardState::Hold;
					_output.hold_x = input.x;
					_output.hold_y = input.y;
					_qualified_since = 0;
				}

			} else { _settled_since = 0; }
		}

		if (_output.override_active) {
			_output.pitch = approach(_output.pitch, _output.forward_authorized ? config.pitch : 0.f, config.pitch_rate * dt);
		}

		return _output;
	}

private:
	static bool supportedMode(uint8_t mode) { return mode == 2 || mode == 4 || mode == 17; }
	static bool fresh(uint64_t now, uint64_t stamp, uint64_t timeout) { return stamp > 0 && now >= stamp && now - stamp < timeout; }
	static float approach(float value, float target, float delta) { return value + std::max(-delta, std::min(target - value, delta)); }
	static bool finitePosition(const ForwardInput &v)
	{
		return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z)
		       && std::isfinite(v.vx) && std::isfinite(v.vy) && std::isfinite(v.vz) && std::isfinite(v.heading);
	}
	ForwardOutput _output{};
	bool _request_previous{false}, _reset_invalid{false};
	uint8_t _active_mode{255};
	uint64_t _qualified_since{0}, _settled_since{0};
	float _takeoff_z{NAN};
};

} // namespace dvt
