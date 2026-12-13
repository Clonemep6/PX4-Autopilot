/****************************************************************************
 *
 *   Copyright (c) 2015-2022 PX4 Development Team. All rights reserved.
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
 * AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 * LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 * ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 *
 ****************************************************************************/

/**
 * @file standard.cpp
 *
 * @author Simon Wilks		<simon@uaventure.com>
 * @author Roman Bapst		<bapstroman@gmail.com>
 * @author Andreas Antener	<andreas@uaventure.com>
 * @author Sander Smeets	<sander@droneslab.com>
 *
 */

#include "standard.h"
#include "vtol_att_control_main.h"

#include <float.h>

using namespace matrix;

Standard::Standard(VtolAttitudeControl *attc) : VtolType(attc) {}

void Standard::parameters_update() {
  VtolType::updateParams();

  // Keep both lift restoration and the optional pusher hold inside the maximum
  // back-transition duration.
  _param_vt_b_trans_ramp.set(
      math::min(_param_vt_b_trans_ramp.get(), _param_vt_b_trans_dur.get()));
  _param_vt_b_psher_dly.set(
      math::min(_param_vt_b_psher_dly.get(), _param_vt_b_trans_dur.get()));
}

bool Standard::dualWingSupportReady() {
  // Use joint feedback from this vehicle. ESC command echoes cannot prove unloading.
  const hrt_abstime now = hrt_absolute_time();
  _allocation_sub.update(&_allocation);
  const auto fresh = [now](uint64_t t) { return t > 0 && t <= now && now - t < 300_ms; };
  // Max-accel mode relaxes the altitude band for the same reason as
  // the quad-chute loss band: the full-pusher build bobs altitude by
  // more than the stock 0.5 m while the wing loads.
  const float alt_band = _attc->maxAccelActive() ? math::max(0.5f, _param_dvt_maxacc_loss.get()) : 0.5f;
  bool ready = PX4_ISFINITE(_attc->get_calibrated_airspeed()) && isFrontTransitionCompletedBase() &&
               fresh(_joints.timestamp_sample) && fresh(_allocation.timestamp) &&
               fresh(_local_pos->timestamp) && fresh(_v_att->timestamp) &&
               _local_pos->z_valid && _local_pos->v_z_valid &&
               fabsf(_local_pos->vz) < 0.3f &&
               fabsf(_local_pos->z - _local_position_z_start_of_transition) < alt_band &&
               _allocation.airspeed_valid && !_allocation.surface_saturated &&
               _allocation.surface_share > 0.f;
  for (int i = 0; i < 2; ++i) {
    // At 30% of measured hover shaft speed the squared-speed load proxy is 9%.
    ready = ready && _hover_shaft_speed[i] > 1.f &&
            fabsf(_joints.shaft_rad_s[i]) <= 0.3f * _hover_shaft_speed[i];
  }
  // Compare measured joint angle with the FEASIBLE target actually sent to
  // that joint: the allocator command clamped to physical joint travel
  // (ruddervator SDF limits ±0.436332313 rad; aileron slots use their
  // bridge ±25.783° range). Over-authority requests remain separately
  // indicated by _allocation.surface_saturated above and still block
  // completion; this gate only checks motion tracking. Tolerance unchanged.
  static constexpr float kTailJointLimitRad = 0.436332313f;
  static constexpr float kAileronLimitRad = 0.45f; // .45 rad bridge range (25.783°)
  for (int i = 0; i < 4; ++i) {
    const float limit_rad = (i < 2) ? kAileronLimitRad : kTailJointLimitRad;
    const float target_rad = math::constrain(math::radians(_allocation.surface_command_deg[i]),
                                             -limit_rad, limit_rad);
    ready = ready && fabsf(_joints.surface_rad[i] - target_rad) < math::radians(3.f);
  }
  const Eulerf attitude{Quatf(_v_att->q)};
  const Eulerf commanded{Quatf(_v_att_sp->q_d)};
  ready = ready && fabsf(matrix::wrap_pi(attitude.phi() - commanded.phi())) < math::radians(5.f) &&
          fabsf(attitude.theta() - commanded.theta()) < math::radians(5.f);
  if (!ready) {
    _wing_ready_since = 0;
  } else if (_wing_ready_since == 0) {
    _wing_ready_since = now;
  }
  return ready && now - _wing_ready_since >= 1_s;
}

bool Standard::dualLiftRotorsReady() const {
  const hrt_abstime now = hrt_absolute_time();
  bool ready = _joints.timestamp_sample > 0 && now >= _joints.timestamp_sample &&
      now - _joints.timestamp_sample < 300_ms;
  for (int i = 0; i < 2; ++i) {
    ready = ready && fabsf(_joints.shaft_rad_s[i]) >= _param_dvt_bk_omega.get();
  }
  return ready;
}

void Standard::update_vtol_state() {
  // Checks to see if Motors need to fold
  if (_vtol_mode == vtol_mode::FW_MODE) {
    _motor_fold_target = 1.5708f;
  } else {
    _motor_fold_target = 0.0f;
  }

  if (_attc->isDualVtol()) {
    _joint_sub.update(&_joints);
    if (_vtol_mode != vtol_mode::TRANSITION_TO_FW) {
      _wing_ready_since = 0;
      _dual_load_transfer.reset();
      _dual_vertical_weight = 1.f;
      _dual_load_last_update = 0;
      _dual_transition_pitch_trim = 0.f;
      _dual_pitch_last_update = 0;
    }
    if (_vtol_mode != vtol_mode::TRANSITION_TO_MC) {
      _dual_backtransition_ready_ts = 0;
      _backtransition_pitch_valid = false;
      _backtransition_z_valid = false;
    }
    if (_vtol_mode == vtol_mode::MC_MODE) {
      for (int i = 0; i < 2; ++i) {
        _hover_shaft_speed[i] = _v_control_mode->flag_armed && !_land_detected->landed &&
          _joints.timestamp_sample && hrt_elapsed_time(&_joints.timestamp_sample) < 300_ms
          ? fabsf(_joints.shaft_rad_s[i]) : 0.f;
      }
    }
  }

  /* After flipping the switch the vehicle will start the pusher (or tractor)
   * motor, picking up forward speed. After the vehicle has picked up enough
   * speed the rotors shutdown. For the back transition the pusher motor is
   * immediately stopped and rotors reactivated.
   */

  float mc_weight = _mc_roll_weight;

  if (_vtol_vehicle_status->fixed_wing_system_failure) {
    // Failsafe event, engage mc motors immediately
    _vtol_mode = vtol_mode::MC_MODE;
    mc_weight = 1.0f;
    _pusher_throttle = 0.0f;

  } else if (!_attc->is_fixed_wing_requested()) {

    // the transition to fw mode switch is off
    if (_vtol_mode == vtol_mode::MC_MODE) {
      // in mc mode
      _vtol_mode = vtol_mode::MC_MODE;
      mc_weight = 1.0f;

    } else if (_vtol_mode == vtol_mode::FW_MODE) {
      // Regular backtransition. Capture TECS thrust so configured aircraft can
      // keep airspeed until their lift system has begun restoring authority.
      resetTransitionStates();
      _backtransition_pusher_throttle =
          PX4_ISFINITE(_last_thr_in_fw_mode)
              ? math::constrain(_last_thr_in_fw_mode, 0.f, 1.f)
              : 0.f;
      _pusher_throttle = _backtransition_pusher_throttle;
      _vtol_mode = vtol_mode::TRANSITION_TO_MC;

    } else if (_vtol_mode == vtol_mode::TRANSITION_TO_FW) {
      // A cancelled front transition can already have stopped the lift rotors
      // and accelerated the aircraft to fixed-wing speed. Do not drop the
      // pusher or jump straight to hover control. Restore lift authority with
      // the same measured back-transition ramp used from fixed-wing mode.
      _backtransition_pusher_throttle =
          math::constrain(_pusher_throttle, 0.f, 1.f);
      resetTransitionStates();
      _pusher_throttle = _backtransition_pusher_throttle;
      _vtol_mode = vtol_mode::TRANSITION_TO_MC;

    } else if (_vtol_mode == vtol_mode::TRANSITION_TO_MC) {
      // speed exit condition: use ground if valid, otherwise airspeed
      bool exit_backtransition_speed_condition = false;

      if (_local_pos->v_xy_valid) {
        const Dcmf R_to_body(Quatf(_v_att->q).inversed());
        const Vector3f vel =
            R_to_body *
            Vector3f(_local_pos->vx, _local_pos->vy, _local_pos->vz);
        exit_backtransition_speed_condition =
            vel(0) < _param_mpc_xy_cruise.get();

      } else if (PX4_ISFINITE(_attc->get_calibrated_airspeed())) {
        exit_backtransition_speed_condition =
            _attc->get_calibrated_airspeed() < _param_mpc_xy_cruise.get();
      }

      const bool exit_backtransition_time_condition =
          _time_since_trans_start > _param_vt_b_trans_dur.get();

      const bool lift_rotors_ready = !_attc->isDualVtol() || dualLiftRotorsReady();
      if (can_transition_on_ground() ||
          (lift_rotors_ready && exit_backtransition_speed_condition) ||
          (!_attc->isDualVtol() && exit_backtransition_time_condition)) {
        _vtol_mode = vtol_mode::MC_MODE;
      }
    }

  } else {
    // the transition to fw mode switch is on
    if (_vtol_mode == vtol_mode::MC_MODE ||
        _vtol_mode == vtol_mode::TRANSITION_TO_MC) {
      // start transition to fw mode
      /* NOTE: The failsafe transition to fixed-wing was removed because it can
       * result in an unsafe flying state. */
      resetTransitionStates();
      _vtol_mode = vtol_mode::TRANSITION_TO_FW;

    } else if (_vtol_mode == vtol_mode::FW_MODE) {
      // in fw mode
      _vtol_mode = vtol_mode::FW_MODE;
      mc_weight = 0.0f;

    } else if (_vtol_mode == vtol_mode::TRANSITION_TO_FW) {

      // For the dual rotor aircraft neither a timer nor ground contact
      // establishes that the wing can take over.
      const bool completed = _attc->isDualVtol()
          ? (!can_transition_on_ground() &&
             dualWingSupportReady())
          : isFrontTransitionCompleted();

      if (completed) {
        _vtol_mode = vtol_mode::FW_MODE;

        // don't set pusher throttle here as it's being ramped up elsewhere
        _trans_finished_ts = hrt_absolute_time();
        _front_transition_pitch = Eulerf(Quatf(_v_att_sp->q_d)).theta();
      }
    }
  }

  _mc_roll_weight = mc_weight;
  _mc_pitch_weight = mc_weight;
  _mc_yaw_weight = mc_weight;
  _mc_throttle_weight = _attc->isDualVtol() && _vtol_mode == vtol_mode::TRANSITION_TO_FW
      ? _dual_vertical_weight : mc_weight;

  // map specific control phases to simple control modes
  switch (_vtol_mode) {
  case vtol_mode::MC_MODE:
    _common_vtol_mode = mode::ROTARY_WING;
    break;

  case vtol_mode::FW_MODE:
    _common_vtol_mode = mode::FIXED_WING;
    break;

  case vtol_mode::TRANSITION_TO_FW:
    _common_vtol_mode = mode::TRANSITION_TO_FW;
    break;

  case vtol_mode::TRANSITION_TO_MC:
    _common_vtol_mode = mode::TRANSITION_TO_MC;
    break;
  }

}

void Standard::update_transition_state() {
  const hrt_abstime now = hrt_absolute_time();
  float mc_weight = 1.0f;

  VtolType::update_transition_state();

  // we get attitude setpoint from a multirotor flighttask if climbrate is
  // controlled. in any other case the fixed wing attitude controller publishes
  // attitude setpoint from manual stick input.
  if (_v_control_mode->flag_control_climb_rate_enabled) {
    // we need the incoming (virtual) attitude setpoints (both mc and fw) to be
    // recent, otherwise return (means the previous setpoint stays active)
    if (_mc_virtual_att_sp->timestamp < (now - 1_s) ||
        _fw_virtual_att_sp->timestamp < (now - 1_s)) {
      return;
    }

    *_v_att_sp = *_mc_virtual_att_sp;

  } else {
    // we need a recent incoming (fw virtual) attitude setpoint, otherwise
    // return (means the previous setpoint stays active)
    if (_fw_virtual_att_sp->timestamp < (now - 1_s)) {
      return;
    }

    *_v_att_sp = *_fw_virtual_att_sp;
    _v_att_sp->thrust_body[2] = -_fw_virtual_att_sp->thrust_body[0];
  }

  const Eulerf attitude_setpoint_euler(Quatf(_v_att_sp->q_d));
  float roll_body = attitude_setpoint_euler.phi();
  float pitch_body = attitude_setpoint_euler.theta();
  float yaw_body = attitude_setpoint_euler.psi();

  if (_vtol_mode == vtol_mode::TRANSITION_TO_FW) {

    if (_v_control_mode->flag_control_climb_rate_enabled) {
      roll_body = Eulerf(Quatf(_fw_virtual_att_sp->q_d)).phi();
    }

    const float transition_throttle = getFrontTransitionThrottle();

    if (_param_vt_psher_slew.get() <= FLT_EPSILON) {
      // just set the final target throttle value
      _pusher_throttle = transition_throttle;

    } else if (_pusher_throttle <= transition_throttle) {
      // ramp up throttle to the target throttle value
      const float dt =
          math::min((now - _last_time_pusher_transition_update) / 1e6f, 0.05f);
      _pusher_throttle =
          math::min(_pusher_throttle + _param_vt_psher_slew.get() * dt,
                    transition_throttle);

      _last_time_pusher_transition_update = now;
    }

    _airspeed_trans_blend_margin = getTransitionAirspeed() - getBlendAirspeed();

    // do blending of mc and fw controls if a blending airspeed has been
    // provided and the minimum transition time has passed
    if (_airspeed_trans_blend_margin > 0.0f &&
        PX4_ISFINITE(_attc->get_calibrated_airspeed()) &&
        _attc->get_calibrated_airspeed() > 0.0f &&
        _attc->get_calibrated_airspeed() >= getBlendAirspeed() &&
        _time_since_trans_start > getMinimumFrontTransitionTime()) {

      mc_weight =
          1.0f - fabsf(_attc->get_calibrated_airspeed() - getBlendAirspeed()) /
                     _airspeed_trans_blend_margin;
      // time based blending when no airspeed sensor is set

    } else if (!_attc->isDualVtol() && !PX4_ISFINITE(_attc->get_calibrated_airspeed())) {
      mc_weight =
          1.0f - _time_since_trans_start / getMinimumFrontTransitionTime();
      mc_weight = math::constrain(2.0f * mc_weight, 0.0f, 1.0f);
    }

    // Constrain before applying pitch; otherwise airspeed above VT_ARSP_TRANS
    // overdrives the configured pitch target.
    mc_weight = math::constrain(mc_weight, 0.0f, 1.0f);
    const float transition_pitch = _attc->isDualVtol() ? _param_dvt_tr_pitch.get() : _param_fw_psp_off.get();
    pitch_body = math::radians(transition_pitch) * (1.0f - mc_weight);

    if (_attc->isDualVtol()) {
      // TECS is intentionally disabled while a VTOL is in transition. Once the
      // lift rotors unload, the wing alone has to hold the transition altitude,
      // so the fixed pitch target must be trimmed by the vertical state. Fade
      // the correction with the rotor load share: while the rotors carry the
      // aircraft the fixed transition pitch remains in charge, and as the wing
      // takes over the altitude loop gets full authority. z/vz are both EKF
      // signals already required by the wing-support handover check.
      const float airspeed = _attc->get_calibrated_airspeed();
      const bool fresh_position = _local_pos->timestamp > 0 &&
          now >= _local_pos->timestamp && now - _local_pos->timestamp < 300_ms;

      if (fresh_position && _local_pos->z_valid && _local_pos->v_z_valid &&
          PX4_ISFINITE(_local_position_z_start_of_transition) &&
          PX4_ISFINITE(airspeed) && airspeed >= getBlendAirspeed()) {
        const float wing_share = math::constrain(1.0f - _dual_vertical_weight, 0.0f, 1.0f);
        const float z_error = _local_pos->z - _local_position_z_start_of_transition;
        const float vz_command = -_param_dvt_tr_z_p.get() * z_error;
        const float pitch_pd = _param_dvt_tr_v_p.get() * (_local_pos->vz - vz_command);
        const float pitch_limit = math::radians(_param_dvt_tr_p_lim.get());

        const float dt = _dual_pitch_last_update > 0 && now >= _dual_pitch_last_update
            ? math::min((now - _dual_pitch_last_update) * 1e-6f, 0.1f) : 0.f;
        _dual_pitch_last_update = now;

        // Integrate the altitude error only while the wing carries most of the
        // load. This finds the trim pitch needed at the current airspeed and
        // removes the steady offset a pure PD loop would leave behind.
        // Conditional integration: do not integrate further into a saturated
        // correction, otherwise the trim winds to the limit during the
        // initial climb overshoot and the pitch command stays pinned there
        // long after the altitude error changes sign.
        if (wing_share > 0.5f && dt > 0.f && _param_dvt_tr_i_tc.get() > FLT_EPSILON) {
          const float trim_rate = _param_dvt_tr_v_p.get() * z_error /
              _param_dvt_tr_i_tc.get();
          const float new_trim = math::constrain(_dual_transition_pitch_trim + trim_rate * dt,
                                                 -pitch_limit, pitch_limit);
          const float unsat = pitch_pd + new_trim;
          const bool into_saturation = (unsat > pitch_limit && trim_rate > 0.f) ||
                                       (unsat < -pitch_limit && trim_rate < 0.f);

          if (!into_saturation) {
            _dual_transition_pitch_trim = new_trim;
          }
        }

        const float correction = math::constrain(pitch_pd + _dual_transition_pitch_trim,
                                                 -pitch_limit, pitch_limit);
        pitch_body += correction * wing_share;
      }
    }

    _v_att_sp->thrust_body[0] = _pusher_throttle;
    const Quatf q_sp(Eulerf(roll_body, pitch_body, yaw_body));
    q_sp.copyTo(_v_att_sp->q_d);

  } else if (_vtol_mode == vtol_mode::TRANSITION_TO_MC) {

    // continually increase mc attitude control as we transition back to mc mode
    if (_param_vt_b_trans_ramp.get() > FLT_EPSILON) {
      mc_weight = _time_since_trans_start / _param_vt_b_trans_ramp.get();
    }

    mc_weight = math::constrain(mc_weight, 0.0f, 1.0f);

    if (_v_control_mode->flag_control_climb_rate_enabled) {
      // control backtransition deceleration using pitch.
      pitch_body = Eulerf(Quatf(_mc_virtual_att_sp->q_d)).theta();

      if (_attc->isDualVtol()) {
        // Blend pitch from the FW trim pitch captured at back-transition
        // entry to the MC pitch over the ramp, mirroring the roll blend
        // below. Taking the MC pitch outright steps the setpoint from FW
        // trim (~7 deg) to ~0 deg at wing-borne speed while the pusher is
        // held for the lift-rotor spool gate; the wing keeps lifting on
        // the old pitch, ballooning several metres before the tails
        // saturate forcing the pitch down (log 05_07_17).
        const float pitch_body_fw = Eulerf(Quatf(_fw_virtual_att_sp->q_d)).theta();

        if (!_backtransition_pitch_valid && PX4_ISFINITE(pitch_body_fw)) {
          _backtransition_pitch = pitch_body_fw;
          _backtransition_pitch_valid = true;
        }

        if (_backtransition_pitch_valid) {
          // Pitch blends over half the roll ramp: pitch lag is what builds
          // the balloon, roll lag is benign, so pitch authority hands over
          // (and the altitude term below bites) sooner.
          const float pitch_ramp = math::max(_param_vt_b_trans_ramp.get() * 0.5f, FLT_EPSILON);
          const float pitch_weight = math::constrain(
              _time_since_trans_start / pitch_ramp, 0.f, 1.f);
          pitch_body = pitch_weight * pitch_body + (1.0f - pitch_weight) * _backtransition_pitch;
        }

        // Altitude feedback on the back-transition pitch command, same
        // signs/limit as the front-transition loop but with dedicated,
        // firmer gains (DVT_BK_Z_P/V_P): the back-transition balloon is
        // built in the first ~3 s while the pusher is held, so this loop
        // must demand pitch-down faster than the front loop ever does.
        // While the pusher is held and the wing is still lifting, MC thrust
        // authority is still ramping in, so pitch is the only fast vertical
        // actuator: without this term the aircraft balloons ~3-4 m on the
        // old FW pitch before the rate-loop integrator unwinds (logs
        // 05_07_17, 14_00_48). Faded out with airspeed so MC thrust owns
        // altitude again once wing-borne flight ends. z/vz are the same EKF
        // signals the front-transition loop and handover gate already use.
        const bool fresh_position = _local_pos->timestamp > 0 &&
            now >= _local_pos->timestamp && now - _local_pos->timestamp < 300_ms;
        const float airspeed = _attc->get_calibrated_airspeed();

        if (!_backtransition_z_valid && fresh_position && _local_pos->z_valid &&
            PX4_ISFINITE(_local_pos->z)) {
          _backtransition_z_start = _local_pos->z;
          _backtransition_z_valid = true;
        }

        if (_backtransition_z_valid && fresh_position && _local_pos->z_valid &&
            _local_pos->v_z_valid && PX4_ISFINITE(airspeed)) {
          const float z_error_back = _local_pos->z - _backtransition_z_start;
          const float vz_command_back = -_param_dvt_bk_z_p.get() * z_error_back;
          float correction_back = _param_dvt_bk_v_p.get() *
              (_local_pos->vz - vz_command_back);
          correction_back = math::constrain(correction_back,
                                            -math::radians(_param_dvt_tr_p_lim.get()),
                                            math::radians(_param_dvt_tr_p_lim.get()));
          const float wing_fade = math::constrain(
              (airspeed - getBlendAirspeed()) / 12.f, 0.f, 1.f);
          pitch_body += correction_back * wing_fade;
        }
      }

      // blend roll setpoint between FW and MC
      const float roll_body_fw = Eulerf(Quatf(_fw_virtual_att_sp->q_d)).phi();
      roll_body = mc_weight * roll_body + (1.0f - mc_weight) * roll_body_fw;
    }

    const Quatf q_sp(Eulerf(roll_body, pitch_body, yaw_body));

    q_sp.copyTo(_v_att_sp->q_d);

    float pusher_elapsed = _time_since_trans_start;
    bool awaiting_lift_rotors = false;
    if (_attc->isDualVtol()) {
      if (_dual_backtransition_ready_ts == 0 && dualLiftRotorsReady()) {
        _dual_backtransition_ready_ts = now;
      }
      awaiting_lift_rotors = _dual_backtransition_ready_ts == 0;
      if (_dual_backtransition_ready_ts > 0) {
        pusher_elapsed = (now - _dual_backtransition_ready_ts) * 1e-6f;

      } else if (_time_since_trans_start > _param_vt_b_trans_dur.get()) {
        // Bound the lift-rotor wait by the maximum back-transition duration.
        // At wing-borne speed the vertical controller only commands the thrust
        // needed to hold altitude, so the measured shafts can sit below
        // DVT_BK_OMEGA while a held pusher keeps the wing flying. Releasing
        // the pusher lets the aircraft slow and the lift controller restore
        // (and spool) the rotors naturally; the spool gate itself is unchanged.
        awaiting_lift_rotors = false;
        pusher_elapsed = _param_vt_b_psher_dly.get() +
                         (_time_since_trans_start - _param_vt_b_trans_dur.get());
      }
    }

    const float pusher_hold = _param_vt_b_psher_dly.get();

    if (awaiting_lift_rotors ||
        (pusher_hold > FLT_EPSILON && pusher_elapsed <= pusher_hold)) {
      _pusher_throttle = _backtransition_pusher_throttle;

    } else if (pusher_hold > FLT_EPSILON &&
               _param_vt_psher_slew.get() > FLT_EPSILON) {
      const float rundown_time = math::max(pusher_elapsed - pusher_hold, 0.f);
      _pusher_throttle =
          math::max(_backtransition_pusher_throttle -
                        _param_vt_psher_slew.get() * rundown_time,
                    0.f);

    } else {
      _pusher_throttle = 0.0f;
    }
  }

  if (_attc->isDualVtol() && _vtol_mode == vtol_mode::TRANSITION_TO_FW) {
    const float airspeed = _attc->get_calibrated_airspeed();
    const bool fresh_position = _local_pos->timestamp > 0 &&
        now >= _local_pos->timestamp && now - _local_pos->timestamp < 300_ms;
    dvt::LoadTransferConfig config{};
    config.position_gain = _param_dvt_ld_z_p.get();
    config.velocity_gain = _param_dvt_ld_v_p.get();
    config.maximum_unload_rate = _param_dvt_ld_dn.get();
    config.maximum_reload_rate = _param_dvt_ld_up.get();
    const float load_transfer_span =
        math::max(_param_dvt_ld_air.get() - getBlendAirspeed(), 1.f);

    dvt::LoadTransferInput input{};
    input.dt = _dual_load_last_update > 0 && now >= _dual_load_last_update
        ? math::min((now - _dual_load_last_update) * 1e-6f, 0.1f) : 0.f;
    input.z = _local_pos->z;
    input.reference_z = _local_position_z_start_of_transition;
    input.nominal_weight = math::constrain(
        (_param_dvt_ld_air.get() - airspeed) / load_transfer_span, 0.f, 1.f);
    input.vertical_velocity = _local_pos->vz;
    input.enabled = PX4_ISFINITE(airspeed) && airspeed >= getBlendAirspeed() &&
        _time_since_trans_start > getMinimumFrontTransitionTime();
    input.valid = fresh_position && _local_pos->z_valid && _local_pos->v_z_valid &&
        PX4_ISFINITE(_local_position_z_start_of_transition);
    _dual_vertical_weight = _dual_load_transfer.update(config, input);
    _dual_load_last_update = now;

  } else {
    _dual_load_transfer.reset();
    _dual_vertical_weight = 1.f;
    _dual_load_last_update = 0;
  }

  _mc_roll_weight = mc_weight;
  _mc_pitch_weight = mc_weight;
  _mc_yaw_weight = mc_weight;
  _mc_throttle_weight = _attc->isDualVtol() && _vtol_mode == vtol_mode::TRANSITION_TO_FW
      ? _dual_vertical_weight : mc_weight;
}

void Standard::update_mc_state() {
  VtolType::update_mc_state();

  _pusher_throttle = VtolType::pusher_assist();
}

void Standard::update_fw_state() { VtolType::update_fw_state(); }

/**
 * Prepare message to actuators with data from mc and fw attitude controllers.
 * An mc attitude weighting will determine what proportion of control should be
 * applied to each of the control groups (mc and fw).
 */
void Standard::fill_actuator_outputs() {
  _torque_setpoint_0->timestamp = hrt_absolute_time();
  _torque_setpoint_0->timestamp_sample =
      _vehicle_torque_setpoint_virtual_mc->timestamp_sample;
  _torque_setpoint_0->xyz[0] = 0.f;
  _torque_setpoint_0->xyz[1] = 0.f;
  _torque_setpoint_0->xyz[2] = 0.f;

  _torque_setpoint_1->timestamp = hrt_absolute_time();
  _torque_setpoint_1->timestamp_sample =
      _vehicle_torque_setpoint_virtual_fw->timestamp_sample;
  _torque_setpoint_1->xyz[0] = 0.f;
  _torque_setpoint_1->xyz[1] = 0.f;
  _torque_setpoint_1->xyz[2] = 0.f;

  _thrust_setpoint_0->timestamp = hrt_absolute_time();
  _thrust_setpoint_0->timestamp_sample =
      _vehicle_thrust_setpoint_virtual_mc->timestamp_sample;
  _thrust_setpoint_0->xyz[0] = 0.f;
  _thrust_setpoint_0->xyz[1] = 0.f;
  _thrust_setpoint_0->xyz[2] = 0.f;

  _thrust_setpoint_1->timestamp = hrt_absolute_time();
  _thrust_setpoint_1->timestamp_sample =
      _vehicle_thrust_setpoint_virtual_fw->timestamp_sample;
  _thrust_setpoint_1->xyz[0] = 0.f;
  _thrust_setpoint_1->xyz[1] = 0.f;
  _thrust_setpoint_1->xyz[2] = 0.f;

  switch (_vtol_mode) {
  case vtol_mode::MC_MODE:

    // MC actuators:
    _torque_setpoint_0->xyz[0] = _vehicle_torque_setpoint_virtual_mc->xyz[0];
    _torque_setpoint_0->xyz[1] = _vehicle_torque_setpoint_virtual_mc->xyz[1];
    _torque_setpoint_0->xyz[2] = _vehicle_torque_setpoint_virtual_mc->xyz[2];
    _thrust_setpoint_0->xyz[2] = _vehicle_thrust_setpoint_virtual_mc->xyz[2];

    // FW actuators:
    if (!_param_vt_elev_mc_lock.get()) {
      _torque_setpoint_1->xyz[0] = _vehicle_torque_setpoint_virtual_fw->xyz[0];
      _torque_setpoint_1->xyz[1] = _vehicle_torque_setpoint_virtual_fw->xyz[1];
    }

    // Stop motor by sending NAN (see VehicleThrustSetpoint.msg) if setpoint
    // below 2%. This value was determined empirically (RC stick inaccuracy)
    _thrust_setpoint_0->xyz[0] =
        _pusher_throttle < 0.02f ? NAN : _pusher_throttle;

    break;

  case vtol_mode::TRANSITION_TO_FW:

  // FALLTHROUGH
  case vtol_mode::TRANSITION_TO_MC:
    // MC actuators:
    _torque_setpoint_0->xyz[0] =
        _vehicle_torque_setpoint_virtual_mc->xyz[0] * _mc_roll_weight;
    _torque_setpoint_0->xyz[1] =
        _vehicle_torque_setpoint_virtual_mc->xyz[1] * _mc_pitch_weight;
    _torque_setpoint_0->xyz[2] =
        _vehicle_torque_setpoint_virtual_mc->xyz[2] * _mc_yaw_weight;

    // SITL diagnostic: same-update MC routing capture (pitch path).
    {
      rate_ctrl_status_s routing{};
      routing.timestamp = _torque_setpoint_0->timestamp;
      routing.timestamp_sample = _torque_setpoint_0->timestamp_sample;
      routing.routed_timestamp_sample = _vehicle_torque_setpoint_virtual_mc->timestamp_sample;
      routing.routed_virtual_pitch = _vehicle_torque_setpoint_virtual_mc->xyz[1];
      routing.routed_weight_pitch = _mc_pitch_weight;
      routing.routed_pitch_out = _torque_setpoint_0->xyz[1];
      routing.pitch_output = _torque_setpoint_0->xyz[1];
      _diag_routing_pub.publish(routing);
    }
    _thrust_setpoint_0->xyz[2] =
        _vehicle_thrust_setpoint_virtual_mc->xyz[2] * _mc_throttle_weight;

    // FW actuators
    _torque_setpoint_1->xyz[0] = _vehicle_torque_setpoint_virtual_fw->xyz[0];
    _torque_setpoint_1->xyz[1] = _vehicle_torque_setpoint_virtual_fw->xyz[1];
    _torque_setpoint_1->xyz[2] = _vehicle_torque_setpoint_virtual_fw->xyz[2];
    _thrust_setpoint_0->xyz[0] = _pusher_throttle;

    // SITL diagnostic: same-update routing capture (FW pitch path).
    // FW routed output is virtual_fw unweighted (weight 1.0 by construction
    // here); MC pitch weight is recorded alongside for the MC check.
    {
      rate_ctrl_status_s routing{};
      routing.timestamp = _torque_setpoint_1->timestamp;
      routing.timestamp_sample = _torque_setpoint_1->timestamp_sample;
      routing.routed_timestamp_sample = _vehicle_torque_setpoint_virtual_fw->timestamp_sample;
      routing.routed_virtual_pitch = _vehicle_torque_setpoint_virtual_fw->xyz[1];
      routing.routed_weight_pitch = 1.f;
      routing.routed_pitch_out = _torque_setpoint_1->xyz[1];
      routing.pitch_output = _torque_setpoint_1->xyz[1];
      _diag_routing_pub.publish(routing);
    }

    break;

  case vtol_mode::FW_MODE:

    // FW actuators
    _torque_setpoint_1->xyz[0] = _vehicle_torque_setpoint_virtual_fw->xyz[0];
    _torque_setpoint_1->xyz[1] = _vehicle_torque_setpoint_virtual_fw->xyz[1];
    _torque_setpoint_1->xyz[2] = _vehicle_torque_setpoint_virtual_fw->xyz[2];
    _thrust_setpoint_0->xyz[0] = _vehicle_thrust_setpoint_virtual_fw->xyz[0];
    _torque_setpoint_0->xyz[2] = _motor_fold_target;
    break;
  }
}

void Standard::waiting_on_tecs() {
  // keep thrust and pitch from transition
  blendThrottleAfterFrontTransition(0.0f);
  blendPitchAfterFrontTransition(0.0f);
};

void Standard::blendThrottleAfterFrontTransition(float scale) {
  const float tecs_throttle = _v_att_sp->thrust_body[0];
  _v_att_sp->thrust_body[0] =
      scale * tecs_throttle + (1.0f - scale) * _pusher_throttle;
}

void Standard::blendPitchAfterFrontTransition(float scale) {
  if (!PX4_ISFINITE(_front_transition_pitch)) {
    return;
  }

  const Eulerf fw_attitude_setpoint(Quatf(_v_att_sp->q_d));
  const float pitch_body = scale * fw_attitude_setpoint.theta() +
                           (1.0f - scale) * _front_transition_pitch;
  const Quatf q_sp(Eulerf(fw_attitude_setpoint.phi(), pitch_body,
                          fw_attitude_setpoint.psi()));
  q_sp.copyTo(_v_att_sp->q_d);
}
