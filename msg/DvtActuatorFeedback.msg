# Measured SITL joint states in their SDF joint-axis conventions. Missing channels are NaN.
uint64 timestamp
uint64 timestamp_sample
float32[2] shaft_rad_s # [rad/s] signed left, right rotor shaft rates
float32[2] nacelle_rad # [rad] left, right nacelle tilt
float32[2] swash_rad # [rad] left, right swashplate
float32[4] fold_rad # [rad] L1, L2, R1, R2 blade hinges
float32[4] surface_rad # [rad] left/right aileron, left/right ruddervator
