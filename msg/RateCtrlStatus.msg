uint64 timestamp		# time since system start (microseconds)

# rate controller integrator status
float32 rollspeed_integ
float32 pitchspeed_integ
float32 yawspeed_integ

# SITL diagnostic (fw_rate_control): consumed pitch inputs and computed
# terms from the same update, before output limiting. Zero when unused.
uint64 timestamp_sample		# consumed angular-velocity sample time [us]
float32 pitch_rate_sp		# consumed pitch rate setpoint [rad/s]
float32 pitch_rate_meas		# consumed measured pitch rate [rad/s]
float32 pitch_rate_error	# pitch_rate_sp - pitch_rate_meas [rad/s]
float32 pitch_deriv_in		# consumed angular acceleration input [rad/s^2]
float32 pitch_p_term		# P contribution [normalized accel units]
float32 pitch_i_term		# I state used in this update
float32 pitch_d_term		# D contribution (signed, -D*deriv)
float32 pitch_ff_term		# FF contribution (scaled gain * rate_sp)
float32 pitch_accel_sum		# P+I+D+FF before airspeed/gain scaling
float32 airspeed_scaling	# _airspeed_scaling used this update
float32 gain_compression_pitch	# pitch gain-compression gain used this update
float32 pitch_trim		# pitch trim added before limiting
float32 pitch_prelimit		# control_u pitch + trim before constrain(-1,1)
float32 pitch_output		# published normalized pitch output (post-limit)
float32 dt_s			# controller dt used this update [s]

# SITL diagnostic (vtol_att_control routing, instance 1 = FW):
# consumed virtual torque, its source timestamp, blend weight used,
# and routed output from the SAME Standard publisher update.
# Zero when unused. Verify routed == virtual_pitch * weight.
uint64 routed_timestamp_sample	# virtual torque source sample time [us]
float32 routed_virtual_pitch	# consumed virtual pitch torque (normalized)
float32 routed_weight_pitch	# _mc_pitch_weight (FW inst is unweighted; MC check)
float32 routed_pitch_out	# routed torque instance pitch after weighting
