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
 * @file standard.h
 * VTOL with fixed multirotor motor configurations (such as quad) and a pusher
 * (or puller aka tractor) motor for forward flight.
 *
 * @author Simon Wilks 		<simon@uaventure.com>
 * @author Roman Bapst 		<bapstroman@gmail.com>
 * @author Andreas Antener	<andreas@uaventure.com>
 * @author Sander Smeets 	<sander@droneslab.com>
 *
 */

#ifndef STANDARD_H
#define STANDARD_H
#include "vtol_type.h"
#include "DvtLoadTransfer.hpp"
#include <uORB/Publication.hpp>
#include <uORB/Subscription.hpp>
#include <uORB/topics/dvt_actuator_feedback.h>
#include <uORB/topics/dvt_control_status.h>
#include <uORB/topics/rate_ctrl_status.h>

class Standard : public VtolType {

protected:
  float _motor_fold_target{0.0f};

public:
  Standard(VtolAttitudeControl *_att_controller);
  ~Standard() override = default;

  void update_vtol_state() override;
  void update_transition_state() override;
  void update_fw_state() override;
  void update_mc_state() override;
  void fill_actuator_outputs() override;
  void waiting_on_tecs() override;
  void blendThrottleAfterFrontTransition(float scale) override;
  void blendPitchAfterFrontTransition(float scale) override;

private:
  enum class vtol_mode {
    MC_MODE = 0,
    TRANSITION_TO_FW,
    TRANSITION_TO_MC,
    FW_MODE
  };

  vtol_mode _vtol_mode{
      vtol_mode::MC_MODE}; /**< vtol flight mode, defined by enum vtol_mode */

  float _pusher_throttle{0.0f};
  float _backtransition_pusher_throttle{0.0f};
  float _airspeed_trans_blend_margin{0.0f};
  hrt_abstime _last_time_pusher_transition_update{0};
  float _front_transition_pitch{NAN};
  dvt::LoadTransferController _dual_load_transfer{};
  float _dual_vertical_weight{1.f};
  hrt_abstime _dual_load_last_update{};
  float _dual_transition_pitch_trim{0.f};
  hrt_abstime _dual_pitch_last_update{};
  float _backtransition_pitch{0.f};
  bool _backtransition_pitch_valid{false};
  float _backtransition_z_start{0.f};
  bool _backtransition_z_valid{false};
  hrt_abstime _dual_backtransition_ready_ts{};

  bool dualWingSupportReady();
  bool dualLiftRotorsReady() const;
  uORB::Subscription _joint_sub{ORB_ID(dvt_actuator_feedback)};
  uORB::Subscription _allocation_sub{ORB_ID(dvt_control_status)};
  dvt_actuator_feedback_s _joints{};
  dvt_control_status_s _allocation{};
  float _hover_shaft_speed[2]{};
  hrt_abstime _wing_ready_since{};

  // SITL diagnostic: same-update routing capture for FW pitch
  // (virtual source sample, virtual value, weight used, routed value).
  // (Publication declared via vtol_att_control_main.h includes below.)
  uORB::Publication<rate_ctrl_status_s> _diag_routing_pub{ORB_ID(rate_ctrl_status)};

  void parameters_update() override;

  DEFINE_PARAMETERS_CUSTOM_PARENT(
      VtolType, (ParamFloat<px4::params::VT_PSHER_SLEW>)_param_vt_psher_slew,
      (ParamFloat<px4::params::VT_B_PSHER_DLY>)_param_vt_b_psher_dly,
      (ParamFloat<px4::params::VT_B_TRANS_RAMP>)_param_vt_b_trans_ramp,
      (ParamFloat<px4::params::DVT_TR_PITCH>)_param_dvt_tr_pitch,
      (ParamFloat<px4::params::DVT_TR_Z_P>)_param_dvt_tr_z_p,
      (ParamFloat<px4::params::DVT_TR_V_P>)_param_dvt_tr_v_p,
      (ParamFloat<px4::params::DVT_TR_I_TC>)_param_dvt_tr_i_tc,
      (ParamFloat<px4::params::DVT_TR_P_LIM>)_param_dvt_tr_p_lim,
      (ParamFloat<px4::params::DVT_BK_Z_P>)_param_dvt_bk_z_p,
      (ParamFloat<px4::params::DVT_BK_V_P>)_param_dvt_bk_v_p,
      (ParamFloat<px4::params::DVT_BK_OMEGA>)_param_dvt_bk_omega,
      (ParamFloat<px4::params::DVT_LD_AIR>)_param_dvt_ld_air,
      (ParamFloat<px4::params::DVT_LD_Z_P>)_param_dvt_ld_z_p,
      (ParamFloat<px4::params::DVT_LD_V_P>)_param_dvt_ld_v_p,
      (ParamFloat<px4::params::DVT_LD_DN>)_param_dvt_ld_dn,
      (ParamFloat<px4::params::DVT_LD_UP>)_param_dvt_ld_up,
      (ParamFloat<px4::params::FW_PSP_OFF>)_param_fw_psp_off)
};
#endif
