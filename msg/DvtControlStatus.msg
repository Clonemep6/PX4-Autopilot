# Model-based cooperative allocation diagnostics for the custom dual-VTOL SITL airframe.
# Forces are body FRD N; moments are body FRD N m. These are estimates, not measurements.
uint64 timestamp
uint64 timestamp_sample
uint8 transition_state
uint8 inhibit_reason
uint8 INHIBIT_NONE = 0
uint8 INHIBIT_DISABLED = 1
uint8 INHIBIT_NO_AUTHORIZATION = 2
uint8 INHIBIT_AIRDATA = 3
uint8 INHIBIT_LOW_AIRSPEED = 4
uint8 INHIBIT_CONFIGURATION = 5
uint8 INHIBIT_OUTPUT = 6
bool forward_authorized
bool pusher_authorized
bool pusher_config_valid
uint8 pusher_inhibit_reason
uint8 PUSHER_NONE = 0
uint8 PUSHER_DISABLED = 1
uint8 PUSHER_CONFIGURATION = 2
uint8 PUSHER_NO_OWNER = 3
uint8 PUSHER_GOVERNOR_OFF = 4
uint8 PUSHER_COMBINED_INCOMPLETE = 5
uint8 PUSHER_REQUEST_CLEAR = 6
bool model_valid
bool airspeed_valid
bool cooperative_active
bool surface_saturated
float32 true_airspeed # [m/s] Accepted measured-source TAS, NaN when stale
float32 dynamic_pressure # [Pa] Model pressure, briefly held during neutral return
float32 surface_share # [0,1] Ramped requested moment fraction
float32[3] requested_moment # [N m]
float32[3] rotor_moment # [N m] Predicted after allocation and rotor servo slew
float32[3] surface_moment # [N m] Predicted after surface limits, slew and response model
float32[3] moment_residual # [N m] Requested minus combined achieved estimate
float32[4] surface_command_deg # [deg] L aileron, R aileron, L tail, R tail
float32[4] surface_estimate_deg # [deg] Servo-response model; no measured joint feedback
float32 pusher_command # [0,1] Normalized shaft-speed command
float32 pusher_force # [N] Estimated axial force before compensation gate
float32 pusher_compensation # [N] Force subtracted from rotor allocation
float32 requested_forward_force # [N]
float32 rotor_forward_force # [N]
