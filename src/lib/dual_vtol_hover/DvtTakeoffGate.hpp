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
      _qualified_since = 0;
      return _output;
    }

    if (_qualified_since == 0) {
      _qualified_since = input.now;
    }

    const uint64_t dwell_us = static_cast<uint64_t>(config.dwell_time * 1e6f);
    _output.ready = input.now >= _qualified_since &&
                    input.now - _qualified_since >= dwell_us;
    _output.reason = _output.ready ? TakeoffGateReason::Ready
                                   : TakeoffGateReason::Qualifying;
    return _output;
  }

  void resetPosition(float delta_z) {
    _qualified_since = 0;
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

    if (std::hypot(input.vx, input.vy) >= config.maximum_horizontal_speed) {
      return TakeoffGateReason::HorizontalSpeed;
    }

    return TakeoffGateReason::Qualifying;
  }

  TakeoffGateOutput _output{};
  uint64_t _qualified_since{0};
  float _ground_z{NAN};
};

} // namespace dvt
