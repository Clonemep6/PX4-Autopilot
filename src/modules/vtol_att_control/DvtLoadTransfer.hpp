#pragma once

#include <cmath>

namespace dvt {

struct LoadTransferConfig {
  float position_gain{0.8f};
  float velocity_gain{0.6f};
  float maximum_unload_rate{0.15f};
  float maximum_reload_rate{0.6f};
};

struct LoadTransferInput {
  float dt{};
  float z{};
  float reference_z{};
  float nominal_weight{1.f};
  float vertical_velocity{};
  bool enabled{};
  bool valid{};
};

class LoadTransferController {
 public:
  void reset() { _rotor_weight = 1.f; }

  float update(const LoadTransferConfig &config,
               const LoadTransferInput &input) {
    if (!input.enabled || !input.valid || !validConfig(config) ||
        !std::isfinite(input.dt) || !std::isfinite(input.z) ||
        !std::isfinite(input.reference_z) ||
        !std::isfinite(input.nominal_weight) ||
        !std::isfinite(input.vertical_velocity)) {
      reset();
      return _rotor_weight;
    }

    const float dt = clamp(input.dt, 0.f, 0.1f);
    // Airspeed supplies the expected wing-load schedule. NED altitude and
    // velocity feedback trim that schedule: negative errors mean climbing and
    // command less rotor support. Reload authority is deliberately faster.
    const float correction =
        config.position_gain * (input.z - input.reference_z) +
        config.velocity_gain * input.vertical_velocity;
    const float desired_weight = clamp(input.nominal_weight + correction, 0.f, 1.f);
    const float delta = desired_weight - _rotor_weight;
    const float step = (delta < 0.f ? config.maximum_unload_rate
                                    : config.maximum_reload_rate) * dt;
    _rotor_weight = clamp(_rotor_weight + clamp(delta, -step, step), 0.f, 1.f);
    return _rotor_weight;
  }

  float rotorWeight() const { return _rotor_weight; }

 private:
  static float clamp(float value, float lower, float upper) {
    return value < lower ? lower : (value > upper ? upper : value);
  }

  static bool validConfig(const LoadTransferConfig &config) {
    return std::isfinite(config.position_gain) && config.position_gain >= 0.f &&
           std::isfinite(config.velocity_gain) && config.velocity_gain >= 0.f &&
           std::isfinite(config.maximum_unload_rate) &&
           config.maximum_unload_rate > 0.f &&
           std::isfinite(config.maximum_reload_rate) &&
           config.maximum_reload_rate >= config.maximum_unload_rate;
  }

  float _rotor_weight{1.f};
};

}  // namespace dvt
