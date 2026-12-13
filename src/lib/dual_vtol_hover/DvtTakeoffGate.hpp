#pragma once
// SPDX-License-Identifier: BSD-3-Clause
// Deterministic takeoff-completion interlock shared by native VTOL adapters.

#include <cmath>
#include <cstdint>

namespace dvt {

enum class TakeoffGateReason : uint8_t {
  Ready,
  Disabled,
  InvalidConfig,
  TakeoffInProgress,
  GroundContact,
  InvalidPosition,
  InvalidSetpoint,
  MinimumHeight,
  AltitudeError,
  VerticalSpeed,
  HorizontalSpeed,
  Qualifying
};

struct TakeoffGateConfig {
  float minimum_height{2.f};
  float altitude_error{.25f};
  float maximum_vertical_speed{.3f};
  float maximum_horizontal_speed{.3f};
  float dwell_time{2.f};

  bool valid() const {
    return std::isfinite(minimum_height) && minimum_height >= .2f &&
           minimum_height <= 100.f && std::isfinite(altitude_error) &&
           altitude_error >= .05f && altitude_error <= 5.f &&
           std::isfinite(maximum_vertical_speed) &&
           maximum_vertical_speed >= .05f && maximum_vertical_speed <= 2.f &&
           std::isfinite(maximum_horizontal_speed) &&
           maximum_horizontal_speed >= .05f &&
           maximum_horizontal_speed <= 2.f && std::isfinite(dwell_time) &&
           dwell_time >= .5f && dwell_time <= 20.f;
  }
};

struct TakeoffGateInput {
  uint64_t now{0};
  bool enabled{false};
  bool takeoff_complete{false};
  bool landed{true};
  bool ground_contact{true};
  bool position_valid{false};
  bool setpoint_valid{false};
  float z{NAN};
  float vx{NAN};
  float vy{NAN};
  float vz{NAN};
  float altitude_setpoint{NAN};
};

struct TakeoffGateOutput {
  bool ready{false};
  TakeoffGateReason reason{TakeoffGateReason::Disabled};
};

class TakeoffGate {
public:
  const TakeoffGateOutput &update(const TakeoffGateConfig &config,
                                  const TakeoffGateInput &input) {
    if (input.landed && input.position_valid && std::isfinite(input.z)) {
      _ground_z = input.z;
    }

    _output.ready = false;
    _output.reason = evaluate(config, input);

    if (_output.reason != TakeoffGateReason::Qualifying &&
        _output.reason != TakeoffGateReason::Ready) {
      resetQualification();
      return _output;
    }

    // Horizontal speed qualifies on the dwell-window mean, not
    // instantaneously: in wind the vehicle continuously corrects for
    // gusts, so instantaneous ground speed routinely exceeds the
    // limit while the hover is genuinely stable. Sustained drift
    // still blocks (window mean above the limit), and a 3x-limit
    // instantaneous excursion blocks immediately.
    const float hspeed = std::hypot(input.vx, input.vy);

    if (hspeed >= 3.f * config.maximum_horizontal_speed) {
      resetQualification();
      _output.reason = TakeoffGateReason::HorizontalSpeed;
      return _output;
    }

    if (_qualified_since == 0) {
      _qualified_since = input.now;
      _hspeed_integral = 0.f;
      _last_qualifying_now = input.now;
      _output.reason = TakeoffGateReason::Qualifying;
      return _output;
    }

    const float dt = (_last_qualifying_now > 0 && input.now >= _last_qualifying_now)
                         ? static_cast<float>(input.now - _last_qualifying_now) * 1e-6f
                         : 0.f;
    _hspeed_integral += hspeed * dt;
    _last_qualifying_now = input.now;

    const uint64_t dwell_us = static_cast<uint64_t>(config.dwell_time * 1e6f);
    const uint64_t elapsed_us = input.now >= _qualified_since
                                    ? input.now - _qualified_since
                                    : 0;

    if (elapsed_us < dwell_us) {
      _output.reason = TakeoffGateReason::Qualifying;
      return _output;
    }

    const float elapsed_s = static_cast<float>(elapsed_us) * 1e-6f;
    const float mean_hspeed = elapsed_s > 0.f ? _hspeed_integral / elapsed_s : 0.f;

    if (mean_hspeed <= config.maximum_horizontal_speed) {
      _output.ready = true;
      _output.reason = TakeoffGateReason::Ready;
    } else {
      resetQualification();
      _qualified_since = input.now;
      _last_qualifying_now = input.now;
      _output.reason = TakeoffGateReason::HorizontalSpeed;
    }
    return _output;
  }

  void resetPosition(float delta_z) {
    resetQualification();
    _output.ready = false;

    if (std::isfinite(_ground_z) && std::isfinite(delta_z)) {
      _ground_z += delta_z;

    } else if (!std::isfinite(delta_z)) {
      _ground_z = NAN;
    }
  }

private:
  TakeoffGateReason evaluate(const TakeoffGateConfig &config,
                             const TakeoffGateInput &input) const {
    if (!input.enabled) {
      return TakeoffGateReason::Disabled;
    }

    if (!config.valid()) {
      return TakeoffGateReason::InvalidConfig;
    }

    if (!input.takeoff_complete) {
      return TakeoffGateReason::TakeoffInProgress;
    }

    if (input.landed || input.ground_contact) {
      return TakeoffGateReason::GroundContact;
    }

    if (!input.position_valid || !std::isfinite(input.z) ||
        !std::isfinite(input.vx) || !std::isfinite(input.vy) ||
        !std::isfinite(input.vz)) {
      return TakeoffGateReason::InvalidPosition;
    }

    if (!input.setpoint_valid || !std::isfinite(input.altitude_setpoint)) {
      return TakeoffGateReason::InvalidSetpoint;
    }

    if (!std::isfinite(_ground_z) ||
        _ground_z - input.z < config.minimum_height) {
      return TakeoffGateReason::MinimumHeight;
    }

    if (std::fabs(input.z - input.altitude_setpoint) > config.altitude_error) {
      return TakeoffGateReason::AltitudeError;
    }

    if (std::fabs(input.vz) >= config.maximum_vertical_speed) {
      return TakeoffGateReason::VerticalSpeed;
    }

    // Horizontal speed is judged in update() on the dwell-window mean.
    return TakeoffGateReason::Qualifying;
  }

  void resetQualification() {
    _qualified_since = 0;
    _hspeed_integral = 0.f;
    _last_qualifying_now = 0;
  }

  TakeoffGateOutput _output{};
  uint64_t _qualified_since{0};
  uint64_t _last_qualifying_now{0};
  float _hspeed_integral{};
  float _ground_z{NAN};
};

} // namespace dvt
