# Explicit ownership of the experimental dual-VTOL SITL forward trajectory.
# Published by mc_pos_control at 10 Hz and on state/authorization changes.
# FORWARD means a steady forward velocity request; it does not mean wing handover.
uint64 timestamp
uint64 timestamp_sample
uint32 accepted_request_counter
uint8 state
uint8 STATE_DISABLED = 0
uint8 STATE_WAIT_HOVER = 1
uint8 STATE_READY = 2
uint8 STATE_ACCELERATE = 3
uint8 STATE_FORWARD = 4
uint8 STATE_BRAKE = 5
uint8 STATE_HOLD = 6
uint8 inhibit_reason
uint8 REASON_NONE = 0
uint8 REASON_DISABLED = 1
uint8 REASON_DISARMED = 2
uint8 REASON_NOT_FLYING = 3
uint8 REASON_GROUND_CONTACT = 4
uint8 REASON_STALE_LAND = 5
uint8 REASON_INVALID_POSITION = 6
uint8 REASON_UNSUPPORTED_MODE = 7
uint8 REASON_MODE_CHANGED = 8
uint8 REASON_FAILSAFE = 9
uint8 REASON_INVALID_CONFIG = 10
uint8 REASON_QUALIFYING_HOVER = 11
uint8 REASON_NEED_REQUEST_EDGE = 12
uint8 REASON_INVALID_SETPOINT = 13
uint8 REASON_INVALID_EKF_RESET = 14
uint8 REASON_INVALID_VEL_LIMIT = 15
uint8 REASON_TAKEOFF_IN_PROGRESS = 16
uint8 REASON_ALTITUDE_NOT_REACHED = 17
bool forward_authorized
bool override_active
bool hover_ready
float32 forward_speed_setpoint # [m/s] Ground-relative horizontal speed request
float32 heading_setpoint # [rad] NED yaw
float32 altitude_setpoint # [m] NED z position, positive down
float32 pitch_setpoint # [rad] Common aircraft pitch request
bool max_accel_active # max-acceleration transition mode latched for this transition
