#pragma once
// SITL research prototype. See package README before enabling motor output.
#include "control_allocation/actuator_effectiveness/ActuatorEffectiveness.hpp"
#include <px4_platform_common/module_params.h>
#include <uORB/Subscription.hpp>
#include <uORB/Publication.hpp>
#include <uORB/topics/airspeed_validated.h>
#include <uORB/topics/dvt_actuator_feedback.h>
#include <uORB/topics/dvt_transition_status.h>
#include <uORB/topics/dvt_control_status.h>
#include <uORB/topics/vehicle_status.h>
#include <uORB/topics/vehicle_land_detected.h>
#include <uORB/topics/vehicle_local_position.h>
#include <uORB/topics/vehicle_attitude_setpoint.h>
#include <drivers/drv_hrt.h>
#include <lib/dual_vtol_hover/DualVtolHoverMath.hpp>
#include <lib/dual_vtol_hover/DvtCooperativeControl.hpp>

class ActuatorEffectivenessDualVtol : public ModuleParams, public ActuatorEffectiveness
{
public:
 explicit ActuatorEffectivenessDualVtol(ModuleParams *parent);
 bool getEffectivenessMatrix(Configuration &configuration, EffectivenessUpdateReason reason) override;
 int numMatrices() const override { return 2; }

 void getDesiredAllocationMethod(AllocationMethod methods[MAX_NUM_MATRICES]) const override
 {
  static_assert(MAX_NUM_MATRICES >= 2, "dual VTOL requires two allocation matrices");
  methods[0]=AllocationMethod::PSEUDO_INVERSE;
  methods[1]=AllocationMethod::PSEUDO_INVERSE;
 }

 void getNormalizeRPY(bool normalize[MAX_NUM_MATRICES]) const override
 {
  static_assert(MAX_NUM_MATRICES >= 2, "dual VTOL requires two allocation matrices");
  normalize[0]=false;
  normalize[1]=false;
 }

 void setFlightPhase(const FlightPhase &flight_phase) override;
 void updateSetpoint(const matrix::Vector<float, NUM_AXES> &control_sp, int matrix_index,
                     ActuatorVector &actuator_sp, const ActuatorVector &actuator_min,
                     const ActuatorVector &actuator_max) override;
 void getUnallocatedControl(int matrix_index, control_allocator_status_s &status) override;
 const char *name() const override { return "Dual VTOL hover (experimental SITL)"; }
private:
 void updateParams() override;
 void updateSurfaceSetpoint(const matrix::Vector<float, NUM_AXES> &request,
                            ActuatorVector &out, const ActuatorVector &minimum,
                            const ActuatorVector &maximum);
 void putResidual(const matrix::Vector<float, NUM_AXES> &request, const dvh::V5 &achieved, float lateral_force = 0.f);
 void setSafeOutput(ActuatorVector &out) const;
 float readFloat(const char *name, float fallback);
 int32_t readInt(const char *name, int32_t fallback);
 float readOptionalFloat(const char *name, float fallback, bool &valid);
 int32_t readOptionalInt(const char *name, int32_t fallback, bool &valid);
 void publishStatus(const dvt_control_status_s &status);
 dvh::Config _cfg{};
 dvh::C5 _previous{};
 float _nacelle_fold_rad{}; ///< commanded nacelle fold angle [rad], 0 = vertical thrust
 float _fw_phase_time{}; ///< time spent in current FORWARD_FLIGHT episode [s]
 float _idle_omega{400.f};
 float _spool_seconds{5.f};
 bool _run_requested{false};
 bool _dvt_enabled{false};
 bool _dvt_surface_test_enabled{false};
 bool _dvt_armed_surface_test_enabled{false};
 bool _dvt_surface_mix_enabled{false};
 bool _dvt_coop_diag_enabled{false};

 float _dvt_surface_mix[3]{};
 float _dvt_surface_flight_output[4]{};
 float _dvt_surface_test[4]{}; // L/R aileron, L/R ruddervator

 bool _dvt_force_comp_enabled{false};
 bool _dvt_forward_only{false};
 bool _dvt_speed_control_enabled{false};
 float _dvt_speed_kp{0.12f};
 float _dvt_speed_ff{0.20f};
 bool _dvt_combined_requested{false};
 bool _dvt_combined_enabled{false};
 bool _dvt_forward_requested{false};
 float _dvt_forward_throttle{0.f};
 float _dvt_pusher_output{0.f};
 bool _config_valid{false};
 bool _armed_last{false};
 bool _allow_run{false};
 bool _reported_invalid{false};
 hrt_abstime _arm_time{0};
 hrt_abstime _last_time{0};
 hrt_abstime _dvt_last_diag_time{0};
 hrt_abstime _dvt_last_status_time{0};
 uint8_t _dvt_last_reason{255};
 uint8_t _dvt_last_state{255};
 bool _dvt_optional_valid{true};
 bool _dvt_model_valid{false};
 bool _dvt_pusher_valid{false};
 bool _dvt_aero_options_valid{true};
 bool _dvt_coop_enabled{false};
 bool _dvt_coop_tracking{false};
 bool _dvt_air_ready{false};
 bool _dvt_pusher_dynamics{false};
 float _dvt_coop_share{.15f};
 float _dvt_land_timeout{2.f};
 float _dvt_airspeed_timeout{.5f};
 float _dvt_airspeed_on{8.f};
 float _dvt_airspeed_off{6.f};
 float _dvt_airspeed_max{60.f};
 float _dvt_rho{1.2041f};
 float _dvt_last_q{0.f};
 hrt_abstime _dvt_last_air_time{0};
 float _dvt_pusher_max_force{14.020f};
 float _dvt_pusher_up{.15f};
 float _dvt_pusher_down{.15f};
 float _dvt_pusher_tau_up{.5f};
 float _dvt_pusher_tau_down{.25f};
 float _dvt_back_omega{500.f};
 float _dvt_pusher_estimate{0.f};
 float _dvt_servo_center[4]{};
 float _dvt_servo_half_range[4]{25.7831008f,25.7831008f,25.f,25.f};
 dvt::CooperativeConfig _dvt_aero_config{};
 dvt::CooperativeController _dvt_cooperative{};
 uORB::Subscription _dvt_transition_sub{ORB_ID(dvt_transition_status)};
 uORB::Subscription _dvt_feedback_sub{ORB_ID(dvt_actuator_feedback)};
 dvt_actuator_feedback_s _dvt_feedback{};
 dvt_transition_status_s _dvt_transition{};
 uORB::Subscription _dvt_airspeed_sub{ORB_ID(airspeed_validated)};
 airspeed_validated_s _dvt_airspeed{};
 uORB::Publication<dvt_control_status_s> _dvt_control_pub{ORB_ID(dvt_control_status)};
 dvt_control_status_s _dvt_pending_status{};
 float _residual[NUM_AXES]{};
 uORB::Subscription _status_sub{ORB_ID(vehicle_status)};
 vehicle_status_s _status{};
 uORB::Subscription _land_sub{ORB_ID(vehicle_land_detected)};
 vehicle_land_detected_s _land{};
 uORB::Subscription _local_pos_sub{ORB_ID(vehicle_local_position)};
 uORB::Subscription _mc_attitude_sp_sub{ORB_ID(mc_virtual_attitude_setpoint)};
 vehicle_local_position_s _local_pos{};
 vehicle_attitude_setpoint_s _mc_attitude_sp{};
};
