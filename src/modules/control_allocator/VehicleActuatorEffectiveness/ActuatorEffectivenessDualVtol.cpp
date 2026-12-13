#include "ActuatorEffectivenessDualVtol.hpp"
#include <px4_platform_common/log.h>
#include <cstdio>
#include <cmath>
using matrix::Vector3f;

ActuatorEffectivenessDualVtol::ActuatorEffectivenessDualVtol(ModuleParams *parent) : ModuleParams(parent)
{
 _motor_direction_bitmasks.vertical=0x3u;
 _motor_direction_bitmasks.longitudinal=0x4u;
 updateParams();
 PX4_WARN("Dual VTOL hover: experimental SITL allocator; no deployment feedback");
}
float ActuatorEffectivenessDualVtol::readFloat(const char *name, float fallback)
{
 const param_t h=param_find(name);
 if(h==PARAM_INVALID || param_get(h,&fallback)!=0){_config_valid=false;}
 return fallback;
}
int32_t ActuatorEffectivenessDualVtol::readInt(const char *name, int32_t fallback)
{
 const param_t h=param_find(name);
 if(h==PARAM_INVALID || param_get(h,&fallback)!=0){_config_valid=false;}
 return fallback;
}
float ActuatorEffectivenessDualVtol::readOptionalFloat(const char *name, float fallback, bool &valid)
{
 const param_t h=param_find(name);
 if(h==PARAM_INVALID || param_get(h,&fallback)!=0 || !std::isfinite(fallback)){valid=false;}
 return fallback;
}
int32_t ActuatorEffectivenessDualVtol::readOptionalInt(const char *name, int32_t fallback, bool &valid)
{
 const param_t h=param_find(name);
 if(h==PARAM_INVALID || param_get(h,&fallback)!=0){valid=false;}
 return fallback;
}
void ActuatorEffectivenessDualVtol::publishStatus(const dvt_control_status_s &status)
{
 if(status.timestamp-_dvt_last_status_time>=100000
    || status.inhibit_reason!=_dvt_last_reason || status.transition_state!=_dvt_last_state){
  _dvt_control_pub.publish(status);
  _dvt_last_status_time=status.timestamp;
  _dvt_last_reason=status.inhibit_reason;
  _dvt_last_state=status.transition_state;
 }
 if(_dvt_coop_diag_enabled && status.timestamp-_dvt_last_diag_time>=1000000){
  _dvt_last_diag_time=status.timestamp;
  PX4_INFO("DVT state=%u inhibit=%u share=%.2f pusher=%.3f air=%.1f",
   unsigned(status.transition_state),unsigned(status.inhibit_reason),
   double(status.surface_share),double(status.pusher_command),double(status.true_airspeed));
 }
}
void ActuatorEffectivenessDualVtol::updateParams()
{
 ModuleParams::updateParams();
 _config_valid=true;
 _run_requested=readInt("DVH_RUN",0)==1;
 // Optional transition and aero configuration cannot invalidate the working hover path.
 _dvt_optional_valid=true;
 _dvt_aero_options_valid=true;
 const auto af=[&](const char *n,float v){return readOptionalFloat(n,v,_dvt_aero_options_valid);};
 const auto oi=[&](const char *n,int32_t v){return readOptionalInt(n,v,_dvt_optional_valid);};
 const auto of=[&](const char *n,float v){return readOptionalFloat(n,v,_dvt_optional_valid);};
 _dvt_enabled=oi("DVT_EN",0)==1;
 _dvt_surface_test_enabled=oi("DVT_SURF_EN",0)==1;
 _dvt_armed_surface_test_enabled=oi("DVT_SURF_FLT",0)==1;
 _dvt_surface_mix_enabled=oi("DVT_SURF_MIX",0)==1;
 _dvt_coop_diag_enabled=oi("DVT_COOP_DIAG",0)==1;
 _dvt_coop_enabled=oi("DVT_COOP_EN",0)==1;
 _dvt_coop_share=af("DVT_COOP_W",.15f);
 _dvt_land_timeout=of("DVT_LAND_T",2.f);
 _dvt_airspeed_timeout=af("DVT_AIR_T",.5f);
 _dvt_airspeed_on=af("DVT_AIR_ON",8.f);
 _dvt_airspeed_off=af("DVT_AIR_OFF",6.f);
 _dvt_airspeed_max=af("DVT_AIR_MAX",60.f);
 _dvt_speed_kp=of("DVT_SPD_KP",.12f);
 _dvt_speed_ff=of("DVT_SPD_FF",.20f);
 _dvt_pusher_up=of("DVT_PUSH_UP",.15f);
 _dvt_pusher_down=of("DVT_PUSH_DN",.15f);
 _dvt_back_omega=of("DVT_BK_OMEGA",500.f);
 _dvt_pusher_dynamics=oi("DVT_PUSH_DYN",0)==1;
 _dvt_forward_requested=oi("DVT_FWD_REQ",0)==1;
 _dvt_forward_throttle=of("DVT_FWD_THR",0.f);
 _dvt_force_comp_enabled=oi("DVT_FF_EN",0)==1;
 _dvt_forward_only=oi("DVT_FWD_ONLY",0)==1;
 _dvt_speed_control_enabled=oi("DVT_SPD_CTL",0)==1;
 _dvt_combined_requested=oi("DVT_COMBINED_EN",0)==1;
 _dvt_combined_enabled=_dvt_combined_requested && _dvt_enabled && oi("DVT_VEL_EN",0)==1;
 _dvt_aero_options_valid=_dvt_aero_options_valid && _dvt_coop_share>=0.f && _dvt_coop_share<=1.f
  && _dvt_airspeed_timeout>=.2f && _dvt_airspeed_timeout<=2.f
  && _dvt_airspeed_on>_dvt_airspeed_off && _dvt_airspeed_off>=.5f
  && _dvt_airspeed_max>=_dvt_airspeed_on && _dvt_airspeed_max<=100.f;
 _dvt_optional_valid=_dvt_optional_valid && _dvt_land_timeout>=1.2f && _dvt_land_timeout<=5.f
  && _dvt_speed_kp>=0.f && _dvt_speed_kp<=2.f
  && _dvt_speed_ff>=0.f && _dvt_speed_ff<=1.f
  && _dvt_pusher_up>=.01f && _dvt_pusher_up<=5.f
  && _dvt_pusher_down>=.01f && _dvt_pusher_down<=5.f
  && _dvt_back_omega>=100.f && _dvt_back_omega<=1000.f
  && _dvt_forward_throttle>=0.f && _dvt_forward_throttle<=1.f;
 const char *mix_names[3]={"DVT_MIX_ROLL","DVT_MIX_PITCH","DVT_MIX_YAW"};
 for(int i=0;i<3;i++){
  bool valid=true;
  _dvt_surface_mix[i]=readOptionalFloat(mix_names[i],0.f,valid);
  if(!valid || std::fabs(_dvt_surface_mix[i])>.10f){_dvt_surface_mix_enabled=false;_dvt_surface_mix[i]=0.f;}
 }
 const char *surface_names[4]={"DVT_SAIL_L","DVT_SAIL_R","DVT_SRV_L","DVT_SRV_R"};
 const float surface_max[4]={20.f/25.7831008f,20.f/25.7831008f,.25f,.25f};
 for(int i=0;i<4;i++){
  bool valid=true;
  _dvt_surface_test[i]=readOptionalFloat(surface_names[i],0.f,valid);
  if(!valid || std::fabs(_dvt_surface_test[i])>surface_max[i]){
   _dvt_surface_test_enabled=false;_dvt_surface_test[i]=0.f;
  }
 }
 // Freeze aircraft-model and bridge calibration while armed. These parameters
 // are marked restart-required because Gazebo also caches its servo scales at startup.
 if(!_armed_last){
  _dvt_model_valid=true;
  const auto mf=[&](const char *n,float v){return readOptionalFloat(n,v,_dvt_model_valid);};
  _dvt_rho=mf("DVT_RHO",1.2041f);
  _dvt_aero_config.area=mf("DVT_WING_S",.37161216f);
  _dvt_aero_config.span=mf("DVT_WING_B",2.5906207f);
  _dvt_aero_config.chord=mf("DVT_WING_C",.1524f);
  _dvt_aero_config.cp={{mf("DVT_CP_X",-.117346114f),mf("DVT_CP_Y",.000014552f),mf("DVT_CP_Z",.00726404f)}};
  _dvt_pusher_valid=true;
  _dvt_pusher_max_force=readOptionalFloat("DVT_PUSH_FMAX",14.020f,_dvt_pusher_valid);
  _dvt_pusher_tau_up=readOptionalFloat("DVT_PUSH_TUP",.5f,_dvt_pusher_valid);
  _dvt_pusher_tau_down=readOptionalFloat("DVT_PUSH_TDN",.25f,_dvt_pusher_valid);
  const int32_t push_func=readOptionalInt("SIM_GZ_EC_FUNC3",0,_dvt_pusher_valid);
  const int32_t push_min=readOptionalInt("SIM_GZ_EC_MIN3",0,_dvt_pusher_valid);
  const int32_t push_max=readOptionalInt("SIM_GZ_EC_MAX3",0,_dvt_pusher_valid);
  const int32_t push_reverse=readOptionalInt("SIM_GZ_EC_REV",0,_dvt_pusher_valid);
  _dvt_pusher_valid=_dvt_pusher_valid && push_func==103 && push_min==0 && push_max>0
   && (push_reverse & 4)==0
   && _dvt_pusher_max_force>=.1f && _dvt_pusher_max_force<=500.f
   && _dvt_pusher_tau_up>=.01f && _dvt_pusher_tau_up<=5.f
   && _dvt_pusher_tau_down>=.01f && _dvt_pusher_tau_down<=5.f;
  const int slots[4]={0,1,2,4};
  const char *suffix[6]={"CD","CY","CL","CR","CP","CN"};
  const float defaults[4][6]={{-.000059f,.000171f,-.011940f,-.003331f,.001498f,-.000057f},
   {-.000059f,-.000171f,-.011940f,.003331f,.001498f,.000057f},
   {0.f,0.f,0.f,0.f,.08f,.0125f},{0.f,0.f,0.f,0.f,.08f,-.0125f}};
  for(int i=0;i<4;i++){
   char n[32];float coef[6]{};
   for(int j=0;j<6;j++){std::snprintf(n,sizeof(n),"DVT_S%d_%s",i,suffix[j]);coef[j]=mf(n,defaults[i][j]);}
   _dvt_aero_config.derivatives[i]={coef[0],coef[1],coef[2],coef[3],coef[4],coef[5]};
   std::snprintf(n,sizeof(n),"DVT_S%d_MIN",i);_dvt_aero_config.lower_deg[i]=mf(n,-20.f);
   std::snprintf(n,sizeof(n),"DVT_S%d_MAX",i);_dvt_aero_config.upper_deg[i]=mf(n,20.f);
   std::snprintf(n,sizeof(n),"DVT_S%d_RATE",i);_dvt_aero_config.rate_deg_s[i]=mf(n,60.f);
   std::snprintf(n,sizeof(n),"DVT_S%d_TAU",i);_dvt_aero_config.tau_s[i]=mf(n,.05f);
   std::snprintf(n,sizeof(n),"SIM_GZ_SV_MINA%d",slots[i]+1);const float lo=mf(n,0.f);
   std::snprintf(n,sizeof(n),"SIM_GZ_SV_MAXA%d",slots[i]+1);const float hi=mf(n,0.f);
   _dvt_servo_center[i]=.5f*(hi+lo);_dvt_servo_half_range[i]=.5f*(hi-lo);
   std::snprintf(n,sizeof(n),"SIM_GZ_SV_FUNC%d",slots[i]+1);
   const int32_t function=readOptionalInt(n,0,_dvt_model_valid);
   // This adapter assumes unchanged motor/swash/nacelle slot topology. Aero
   // travel is configurable, but output reversal must be expressed in the model derivatives.
   _dvt_model_valid=_dvt_model_valid && function==201+slots[i] && hi>lo && lo<=0.f && hi>=0.f
    && std::fabs(_dvt_servo_center[i])<.002f
    && _dvt_aero_config.lower_deg[i]>=lo && _dvt_aero_config.upper_deg[i]<=hi;
  }
  bool reversals_valid=true;
  const int32_t reversals=readOptionalInt("SIM_GZ_SV_REV",0,reversals_valid);
  _dvt_model_valid=_dvt_model_valid && reversals_valid && (reversals & 0x17)==0
   && _dvt_rho>=.1f && _dvt_rho<=2.f;
 }
 const float share_rate=af("DVT_COOP_RATE",.1f);
 const bool share_rate_valid=std::isfinite(share_rate) && share_rate>=.01f && share_rate<=2.f;
 _dvt_aero_options_valid=_dvt_aero_options_valid && share_rate_valid;
 if(share_rate_valid){_dvt_aero_config.share_rate=share_rate;} // keep last valid rundown rate

 _cfg.omega_max=readFloat("DVH_OMEGA_MAX",1000.f);
 _cfg.arm_l=readFloat("DVH_ARM_L",1.33714025f);
 _cfg.arm_r=readFloat("DVH_ARM_R",1.33695575f);
 _cfg.pivot_x=readFloat("DVH_PIV_X",.02577691f);
 _cfg.pivot_z=readFloat("DVH_PIV_Z",.01250282f);
 _cfg.cyclic_pitch=readFloat("DVH_CY_P",-.06194f);
 _cfg.cyclic_roll=readFloat("DVH_CY_R",.02178f);
 _cfg.tilt_limit=readFloat("DVH_TILT_MAX",10.f)*dvh::pi/180.f;
 _cfg.tilt_trim[0]=readFloat("DVH_TRIM_L",-.0534036732f);
 _cfg.tilt_trim[1]=readFloat("DVH_TRIM_R",-.0534036732f);
 _cfg.tilt_rate=readFloat("DVH_TILT_RATE",.3f);
 _cfg.cyclic_rate=readFloat("DVH_CY_RATE",2.f);
 _cfg.moment_scale[0]=readFloat("DVH_MX_SCALE",10.f);
 _cfg.moment_scale[1]=readFloat("DVH_MY_SCALE",2.f);
 _cfg.moment_scale[2]=readFloat("DVH_MZ_SCALE",10.f);
 _idle_omega=readFloat("DVH_IDLE_W",400.f);
 _spool_seconds=readFloat("COM_SPOOLUP_TIME",5.f);
 _config_valid=_config_valid && _cfg.valid() && std::isfinite(_idle_omega)
  && _idle_omega>=0.f && _idle_omega<_cfg.omega_max
  && std::isfinite(_spool_seconds) && _spool_seconds>=1.f;
 // The allocator already performs the thrust -> RPM inverse. Do not transform twice.
 _config_valid=(std::fabs(readFloat("THR_MDL_FAC",0.f))<1e-6f) && _config_valid;
 _config_valid=(readInt("CA_R_REV",0)==0) && _config_valid;
 const float expected_angle[8]={.45f*180.f/dvh::pi,.45f*180.f/dvh::pi,25.f,
   .0314f*180.f/dvh::pi,25.f,90.f,.0314f*180.f/dvh::pi,90.f};
 char name[32];
 for(int i=1;i<=8;i++){
  if(i==1 || i==2 || i==3 || i==5){continue;} // aero-only channels validated separately
  std::snprintf(name,sizeof(name),"SIM_GZ_SV_FUNC%d",i);
  _config_valid=(readInt(name,0)==200+i) && _config_valid;
  std::snprintf(name,sizeof(name),"SIM_GZ_SV_MINA%d",i);
  _config_valid=(std::fabs(readFloat(name,0.f)+expected_angle[i-1])<.002f) && _config_valid;
  std::snprintf(name,sizeof(name),"SIM_GZ_SV_MAXA%d",i);
  _config_valid=(std::fabs(readFloat(name,0.f)-expected_angle[i-1])<.002f) && _config_valid;
  std::snprintf(name,sizeof(name),"CA_SV%d_SLEW",i-1);
  _config_valid=(std::fabs(readFloat(name,0.f))<1e-6f) && _config_valid;
 }
 for(int i=1;i<=2;i++){
  std::snprintf(name,sizeof(name),"SIM_GZ_EC_FUNC%d",i);
  _config_valid=(readInt(name,0)==100+i) && _config_valid;
  std::snprintf(name,sizeof(name),"SIM_GZ_EC_MIN%d",i);
  _config_valid=(readInt(name,0)==0) && _config_valid;
  std::snprintf(name,sizeof(name),"CA_R%d_SLEW",i-1);
  _config_valid=(std::fabs(readFloat(name,0.f))<1e-6f) && _config_valid;
  if(i<=2){
   std::snprintf(name,sizeof(name),"SIM_GZ_EC_MAX%d",i);
   _config_valid=(std::fabs(float(readInt(name,0))-_cfg.omega_max)<.1f) && _config_valid;
  }
 }
 _dvt_aero_config.torque_scale=_cfg.moment_scale;
 if(!_armed_last){_dvt_model_valid=_dvt_model_valid && dvt::cooperative_detail::validConfig(_dvt_aero_config);}
 // The custom transition supervisor continues to use the MC stack; lift rotors stay active.
 if(!_config_valid && !_reported_invalid){
  PX4_ERR("DVH config mismatch: outputs inhibited; check airframe wiring/scales and DVH params");
  _reported_invalid=true;
 }else if(_config_valid && _reported_invalid){PX4_INFO("DVH config valid");_reported_invalid=false;}
}

bool ActuatorEffectivenessDualVtol::getEffectivenessMatrix(Configuration &c, EffectivenessUpdateReason reason)
{
 if(reason==EffectivenessUpdateReason::NO_EXTERNAL_UPDATE){return false;}
 // Matrix 0 owns the three motors plus the cyclic/nacelle servos. Matrix 1 owns
 // the four aerodynamic surfaces and consumes native fixed-wing torque setpoints.
 // Actuators are still added in physical output order so the Gazebo mapping stays unchanged.
 const dvh::Config cfg=_cfg.valid() ? _cfg : dvh::Config{};
 const auto scale=dvh::scales(cfg);
 const float tmax=dvh::lookup(cfg.omega_max).thrust;
 dvh::C5 x{{.364f,.364f,0.f,0.f,.416f}};
 dvh::V5 deriv[5]{};
 for(int col=0;col<5;col++){
  auto a=x,b=x;a[col]+=.001f;b[col]-=.001f;
  const auto fa=dvh::forward(cfg,a),fb=dvh::forward(cfg,b);
  for(int row=0;row<5;row++){deriv[col][row]=(fa[row]-fb[row])/.002f/scale[row];}
 }
 const float w=dvh::omegaForThrust(x[0]*tmax);
 const float dtdw=(dvh::lookup(w+1.f).thrust-dvh::lookup(w-1.f).thrust)*.5f;
 auto add_hover=[&](ActuatorType type,int col,float factor){
  dvh::V5 v{};if(col>=0){for(int row=0;row<5;row++){v[row]=deriv[col][row]*factor;}}
  return c.addActuator(type,Vector3f{v[0],v[1],v[2]},Vector3f{v[3],0.f,-v[4]})>=0;
 };
 c.selected_matrix=0;
 bool ok=add_hover(ActuatorType::MOTORS,0,dtdw*cfg.omega_max/tmax);
 ok=add_hover(ActuatorType::MOTORS,1,dtdw*cfg.omega_max/tmax) && ok;
 ok=add_hover(ActuatorType::MOTORS,-1,0.f) && ok;

 const Vector3f surface_torque[4]={{-.5f,0.f,0.f},{.5f,0.f,0.f},
  {0.f,.5f,.5f},{0.f,.5f,-.5f}};
 for(int physical_slot=0;physical_slot<8;physical_slot++){
  int surface_index=-1;
  if(physical_slot<=2){surface_index=physical_slot;}
  else if(physical_slot==4){surface_index=3;}
  if(surface_index>=0){
   c.selected_matrix=1;
   ok=c.addActuator(ActuatorType::SERVOS,surface_torque[surface_index],Vector3f{})>=0 && ok;
  }else{
   c.selected_matrix=0;
   int col=-1;float factor=0.f;
   if(physical_slot==3 || physical_slot==6){col=4;factor=.5f;}
   if(physical_slot==5 || physical_slot==7){
    col=physical_slot==5 ? 2 : 3;factor=(dvh::pi/2.f)/cfg.tilt_limit;
   }
   ok=add_hover(ActuatorType::SERVOS,col,factor) && ok;
  }
 }
 return ok;
}
void ActuatorEffectivenessDualVtol::setSafeOutput(ActuatorVector &out) const
{
 // Local matrix-0 order is motors L/R/pusher, cyclic L, tilt L, cyclic R, tilt R.
 out.setZero();
 out(4)=std::isfinite(_cfg.tilt_trim[0]) ? dvh::bound(_cfg.tilt_trim[0]/(dvh::pi/2.f),-1.f,1.f) : 0.f;
 out(6)=std::isfinite(_cfg.tilt_trim[1]) ? dvh::bound(_cfg.tilt_trim[1]/(dvh::pi/2.f),-1.f,1.f) : 0.f;
}
void ActuatorEffectivenessDualVtol::setFlightPhase(const FlightPhase &flight_phase)
{
 if(getFlightPhase()==flight_phase){return;}
 ActuatorEffectiveness::setFlightPhase(flight_phase);
 // Clear the stop mask before either transition so lift motors are available
 // immediately on a reverse transition. Only steady fixed-wing flight stops them.
 _stopped_motors_mask_due_to_flight_phase=flight_phase==FlightPhase::FORWARD_FLIGHT
  ? _motor_direction_bitmasks.vertical : 0u;
}
void ActuatorEffectivenessDualVtol::putResidual(const matrix::Vector<float,NUM_AXES> &request,const dvh::V5 &achieved,float lateral_force)
{
 const auto scale=dvh::scales(_cfg.valid() ? _cfg : dvh::Config{});
 for(int i=0;i<3;i++){_residual[i]=request(i)-achieved[i]/scale[i];}
 _residual[3]=request(3)-achieved[3]/scale[3];
 _residual[4]=request(4)-lateral_force/scale[3]; // surfaces may create lateral force
 _residual[5]=request(5)+achieved[4]/scale[4];
 for(float &v:_residual){if(!std::isfinite(v)){v=0.f;}else if(std::fabs(v)<1e-5f){v=0.f;}}
}
void ActuatorEffectivenessDualVtol::updateSurfaceSetpoint(
  const matrix::Vector<float,NUM_AXES> &request,ActuatorVector &out,
  const ActuatorVector &minimum,const ActuatorVector &maximum)
{
 _status_sub.update(&_status);
 const bool armed=_status.arming_state==vehicle_status_s::ARMING_STATE_ARMED;
 const bool native_vtol=_status.is_vtol;
 if(!native_vtol){
  out.setZero();
  if(!armed && _dvt_surface_test_enabled && _dvt_model_valid){
   for(int i=0;i<4;i++){out(i)=_dvt_surface_test[i];}
  }else if(armed && _allow_run && _config_valid && _dvt_model_valid){
   for(int i=0;i<4;i++){out(i)=_dvt_surface_flight_output[i];}
  }
  return;
 }

 dvt_control_status_s diag=_dvt_pending_status;
 diag.timestamp=hrt_absolute_time();
 bool bounds_valid=true;
 bool surface_bounds_valid[4]{};
 for(int i=0;i<4;i++){
  surface_bounds_valid[i]=std::isfinite(minimum(i)) && std::isfinite(maximum(i))
   && minimum(i)<=maximum(i) && std::isfinite(_dvt_servo_center[i])
   && std::isfinite(_dvt_servo_half_range[i]) && _dvt_servo_half_range[i]>.001f;
  bounds_valid=bounds_valid && surface_bounds_valid[i];
 }
 const bool surface_phase=getFlightPhase()!=FlightPhase::HOVER_FLIGHT;
 const bool output_enabled=armed && _allow_run && _config_valid && _dvt_model_valid
  && bounds_valid && surface_phase;
 if(!output_enabled){out.setZero();}

 bool saturated=false;
 for(int i=0;i<4;i++){
  if(!std::isfinite(out(i)) || !surface_bounds_valid[i]){
   out(i)=0.f;
  }else{
   out(i)=dvh::bound(out(i),minimum(i),maximum(i));
  }
  saturated=saturated || (output_enabled
   && (std::fabs(out(i)-minimum(i))<1e-4f || std::fabs(out(i)-maximum(i))<1e-4f));
  diag.surface_command_deg[i]=_dvt_servo_center[i]+_dvt_servo_half_range[i]*out(i);
  diag.surface_estimate_deg[i]=diag.surface_command_deg[i];
 }

 const auto scale=dvh::scales(_cfg.valid() ? _cfg : dvh::Config{});
 for(int i=0;i<3;i++){
  diag.requested_moment[i]=request(i)*scale[i];
  diag.surface_moment[i]=0.f;
 }
 dvt::cooperative_detail::Matrix34 h{},force{};
 const bool matrix_valid=diag.airspeed_valid && _dvt_model_valid
  && dvt::cooperative_detail::matrices(_dvt_aero_config,diag.dynamic_pressure,h,force);
 if(matrix_valid){
  for(int row=0;row<3;row++){
   for(int i=0;i<4;i++){diag.surface_moment[row]+=h[row][i]*diag.surface_command_deg[i];}
  }
 }
 for(int i=0;i<3;i++){
  diag.moment_residual[i]=diag.requested_moment[i]-diag.surface_moment[i];
 }
 diag.cooperative_active=false;
 diag.surface_share=output_enabled ? 1.f : 0.f;
 diag.surface_saturated=saturated;
 diag.inhibit_reason=!_config_valid || !_dvt_model_valid || !bounds_valid
  ? dvt_control_status_s::INHIBIT_CONFIGURATION
  : (!surface_phase ? dvt_control_status_s::INHIBIT_DISABLED
    : (!armed || !_allow_run ? dvt_control_status_s::INHIBIT_NO_AUTHORIZATION
      : dvt_control_status_s::INHIBIT_NONE));
 _dvt_pending_status=diag;
 publishStatus(diag);
}
void ActuatorEffectivenessDualVtol::updateSetpoint(const matrix::Vector<float,NUM_AXES> &request,int matrix_index,
  ActuatorVector &out,const ActuatorVector &minimum,const ActuatorVector &maximum)
{
 if(matrix_index==1){updateSurfaceSetpoint(request,out,minimum,maximum);return;}
 if(matrix_index!=0){return;}
 setSafeOutput(out);
 _status_sub.update(&_status);
 _dvt_transition_sub.update(&_dvt_transition);
 const bool native_vtol=_status.is_vtol;

 const auto now=hrt_absolute_time();
 const float dt=_last_time!=0 && now>=_last_time ? float(now-_last_time)*1e-6f : .01f;
 _last_time=now;
 dvt_control_status_s diag{};
 diag.timestamp=now;
 diag.timestamp_sample=now;
 diag.transition_state=_dvt_transition.state;
 diag.inhibit_reason=dvt_control_status_s::INHIBIT_DISABLED;
 diag.model_valid=_dvt_model_valid;
 diag.pusher_config_valid=_dvt_pusher_valid && (native_vtol || _dvt_optional_valid);
 diag.pusher_inhibit_reason=dvt_control_status_s::PUSHER_DISABLED;
 diag.true_airspeed=NAN;
 const auto diagnostic_scale=dvh::scales(_cfg.valid() ? _cfg : dvh::Config{});
 for(int i=0;i<3;i++){diag.requested_moment[i]=request(i)*diagnostic_scale[i];}
 const auto finish_status=[&](){
  _dvt_pending_status=diag;
  if(!native_vtol){publishStatus(diag);}
 };
 const bool armed=_status.arming_state==vehicle_status_s::ARMING_STATE_ARMED;
 if(armed && !_armed_last){
  _allow_run=_run_requested && _config_valid;
  _arm_time=now;_previous={};_nacelle_fold_rad=0.f;_fw_phase_time=0.f;
 }
 if(!armed){_allow_run=false;_arm_time=0;_previous={};_nacelle_fold_rad=0.f;_fw_phase_time=0.f;_dvt_pusher_output=0.f;
  _dvt_pusher_estimate=0.f;_dvt_cooperative.reset();_dvt_coop_tracking=false;
  _dvt_air_ready=false;_dvt_last_air_time=0;_dvt_last_q=0.f;
  for(float &v:_dvt_surface_flight_output){v=0.f;}
 }
 _armed_last=armed;
 // Disabling RUN stops automatic output immediately; re-enable only after disarming.
 if(!_run_requested){_allow_run=false;}
 bool finite=true;for(int i=0;i<NUM_AXES;i++){finite=finite && std::isfinite(request(i));}
 const bool supported_vehicle=native_vtol
  || _status.vehicle_type==vehicle_status_s::VEHICLE_TYPE_ROTARY_WING;
 if(!armed || !_allow_run || !_config_valid || !finite || !supported_vehicle){
  _dvt_pusher_output=0.f;
  putResidual(request,{});
  if(native_vtol){_residual[3]=request(3);}
  finish_status();return;
 }
 const float elapsed=now>=_arm_time ? float(now-_arm_time)*1e-6f : 0.f;
 const float tmax=dvh::lookup(_cfg.omega_max).thrust;
 const auto scale=dvh::scales(_cfg);
 if(elapsed<_spool_seconds){
  // Keep the normal motor spool ramp, but do not leave the thrust-offset
  // pitch moment uncompensated. The same quasi-static model used by the
  // allocator predicts My = pivot_x * sum(T) + cyclic_pitch * sum(T) * u_c
  // at neutral nacelle angles. Solve that relation for the cyclic command,
  // including the current pitch-torque request.
  const float omega=_idle_omega*dvh::bound(elapsed/_spool_seconds,0.f,1.f);
  const float rotor_thrust=dvh::lookup(omega).thrust;
  const float motor_fraction=rotor_thrust/tmax;
  dvh::C5 spool_controls{{motor_fraction,motor_fraction,0.f,0.f,0.f}};
  const float total_thrust=2.f*rotor_thrust;

  if(total_thrust>1.f){
   const float requested_pitch_torque=request(1)*scale[1];
   const float pitch_bias=_cfg.pivot_x*total_thrust;
   const float pitch_per_cyclic=_cfg.cyclic_pitch*total_thrust;
   const float cyclic_ff=(requested_pitch_torque-pitch_bias)/pitch_per_cyclic;
   spool_controls[4]=dvh::bound(cyclic_ff,-1.f,1.f);
  }

  // Apply the configured cyclic slew limit so the commanded swash position
  // remains continuous when the motors leave spool-up and normal allocation
  // takes over. The physical SDF joint limits still apply independently.
  dvh::limitServoRate(_cfg,dt,_previous,spool_controls);
  _previous=spool_controls;

  out(0)=omega/_cfg.omega_max;out(1)=out(0);
  out(3)=_previous[4];
  out(5)=_previous[4];
  const auto achieved=dvh::forward(_cfg,_previous);
  for(int i=0;i<3;i++){diag.rotor_moment[i]=achieved[i];diag.moment_residual[i]=diag.requested_moment[i]-achieved[i];}
  putResidual(request,achieved);
  if(native_vtol){_residual[3]=request(3);}
  finish_status();return;
 }
 // Explicit, short-lived ownership from mc_pos_control replaces the inference
 // from NaN XY setpoints. Land detection has a separate 1 Hz-compatible timeout.
 _land_sub.update(&_land);
 _local_pos_sub.update(&_local_pos);
 _dvt_airspeed_sub.update(&_dvt_airspeed);
 const auto fresh=[&](uint64_t stamp,float timeout){return stamp>0 && now>=stamp
   && std::isfinite(timeout) && timeout>0.f && double(now-stamp)<double(timeout)*1e6;};
 const bool fresh_position=fresh(_local_pos.timestamp,.3f);
 const bool fresh_owner=fresh(_dvt_transition.timestamp,.3f);
 const bool supported_mode=_status.nav_state==vehicle_status_s::NAVIGATION_STATE_AUTO_LOITER
  || _status.nav_state==vehicle_status_s::NAVIGATION_STATE_AUTO_TAKEOFF
  || _status.nav_state==vehicle_status_s::NAVIGATION_STATE_POSCTL;
 const bool flight_valid=fresh(_status.timestamp,1.5f) && !_status.failsafe && supported_mode
  && fresh(_land.timestamp,_dvt_land_timeout) && !_land.landed && !_land.ground_contact
  && fresh_position && _local_pos.z_valid && _local_pos.v_xy_valid && _local_pos.v_z_valid
  && std::isfinite(_local_pos.z) && std::isfinite(_local_pos.vz)
  && std::isfinite(_local_pos.vx) && std::isfinite(_local_pos.vy);
 const bool trajectory_owned=!native_vtol && flight_valid && fresh_owner
  && _dvt_transition.override_active;
 const bool combined_blocked=_dvt_combined_requested && !_dvt_combined_enabled;
 const float desired_speed=_dvt_transition.forward_speed_setpoint;
 const float desired_heading=_dvt_transition.heading_setpoint;
 const bool legacy_forward_active=_dvt_enabled && _dvt_optional_valid && _dvt_pusher_valid
  && !combined_blocked && _dvt_forward_requested && _dvt_speed_control_enabled
  && trajectory_owned && _dvt_transition.forward_authorized && std::isfinite(desired_speed)
  && desired_speed>=0.f && desired_speed<=60.f && std::isfinite(desired_heading);
 const auto phase = getFlightPhase();
 const bool native_pusher_authorized=native_vtol && _dvt_pusher_valid
  && phase != FlightPhase::HOVER_FLIGHT && !_longitudinal_motors_stopped_by_thrust;
 diag.forward_authorized=native_vtol
  ? getFlightPhase()!=FlightPhase::HOVER_FLIGHT
  : trajectory_owned && _dvt_transition.forward_authorized;
 diag.pusher_authorized=native_vtol ? native_pusher_authorized : legacy_forward_active;
 if(native_vtol){
  diag.pusher_inhibit_reason=!_dvt_pusher_valid ? dvt_control_status_s::PUSHER_CONFIGURATION
   : (!native_pusher_authorized ? dvt_control_status_s::PUSHER_REQUEST_CLEAR
     : dvt_control_status_s::PUSHER_NONE);
 }else{
  diag.pusher_inhibit_reason=legacy_forward_active ? dvt_control_status_s::PUSHER_NONE
   : (!_dvt_enabled ? dvt_control_status_s::PUSHER_DISABLED
     : (!_dvt_pusher_valid || !_dvt_optional_valid ? dvt_control_status_s::PUSHER_CONFIGURATION
       : (!trajectory_owned ? dvt_control_status_s::PUSHER_NO_OWNER
         : (!_dvt_speed_control_enabled ? dvt_control_status_s::PUSHER_GOVERNOR_OFF
           : (combined_blocked ? dvt_control_status_s::PUSHER_COMBINED_INCOMPLETE
             : dvt_control_status_s::PUSHER_REQUEST_CLEAR)))));
 }
 const float forward_speed=std::isfinite(desired_heading)
  ? _local_pos.vx*std::cos(desired_heading)+_local_pos.vy*std::sin(desired_heading) : 0.f;
 const float legacy_pusher_target=legacy_forward_active
  ? dvh::bound(_dvt_speed_ff+_dvt_speed_kp*(desired_speed-forward_speed),0.f,_dvt_forward_throttle) : 0.f;
 const float pusher_target=native_vtol
  ? (native_pusher_authorized ? dvh::bound(request(3),0.f,1.f) : 0.f)
  : legacy_pusher_target;
 // Native VTOL already applies VT_PSHER_SLEW before publishing instance 0.
 // The 4500 legacy governor keeps its own authorization and slew semantics.
 if(native_vtol){
  _dvt_pusher_output=pusher_target;
 }else if(!trajectory_owned || !_dvt_optional_valid || !_dvt_pusher_valid){
  _dvt_pusher_output=0.f;
 }else{
  const float rate=pusher_target>_dvt_pusher_output ? _dvt_pusher_up : _dvt_pusher_down;
  const float step=rate*dvh::bound(dt,0.f,.1f);
  _dvt_pusher_output+=dvh::bound(pusher_target-_dvt_pusher_output,-step,step);
 }
 _dvt_pusher_output=dvh::bound(_dvt_pusher_output,0.f,1.f);
 if(_dvt_pusher_dynamics && _dvt_pusher_valid){
  const float tau=_dvt_pusher_output>_dvt_pusher_estimate ? _dvt_pusher_tau_up : _dvt_pusher_tau_down;
  _dvt_pusher_estimate+=(_dvt_pusher_output-_dvt_pusher_estimate)*(1.f-std::exp(-dvh::bound(dt,0.f,.1f)/tau));
 }else{_dvt_pusher_estimate=_dvt_pusher_output;}
 const float estimated_pusher=_dvt_pusher_valid
  ? _dvt_pusher_max_force*_dvt_pusher_estimate*_dvt_pusher_estimate : 0.f;
 const bool compensate=!native_vtol && trajectory_owned
  && (_dvt_force_comp_enabled || _dvt_combined_enabled);
 const float pusher_force=compensate ? estimated_pusher : 0.f;

 // Real measured-source TAS is required. Ground velocity cannot silently stand
 // in for aerodynamic authority under wind. Apply hysteresis to avoid chattering.
 const float tas=_dvt_airspeed.true_airspeed_m_s;
 const bool measured_source=_dvt_airspeed.airspeed_source>=airspeed_validated_s::SOURCE_SENSOR_1
   && _dvt_airspeed.airspeed_source<=airspeed_validated_s::SOURCE_SENSOR_3;
 const bool air_valid=_dvt_model_valid && _dvt_aero_options_valid && fresh(_dvt_airspeed.timestamp,_dvt_airspeed_timeout)
   && measured_source && std::isfinite(tas) && tas>=0.f && tas<=_dvt_airspeed_max;
 if(air_valid){
  _dvt_last_air_time=now;
  _dvt_last_q=.5f*_dvt_rho*tas*tas;
  _dvt_air_ready=_dvt_air_ready ? tas>=_dvt_airspeed_off : tas>=_dvt_airspeed_on;
 }else{_dvt_air_ready=false;}
 // On airdata loss, command neutral. Hold the last pressure briefly while the
 // surface response estimate decays, then remove that unobserved estimate.
 const float age=_dvt_last_air_time>0 && now>=_dvt_last_air_time ? float(now-_dvt_last_air_time)*1e-6f : 10.f;
 const float pressure=air_valid ? _dvt_last_q
   : _dvt_last_q*dvh::bound(1.f-fmaxf(0.f,age-.5f),0.f,1.f);
 diag.airspeed_valid=air_valid;
 diag.true_airspeed=air_valid ? tas : NAN;
 diag.dynamic_pressure=pressure;
 diag.pusher_command=_dvt_pusher_output;
 diag.pusher_force=estimated_pusher;
 diag.pusher_compensation=pusher_force;
 // The Standard VTOL X setpoint controls the pusher. Read the position
 // controller's separate rotor demand before Standard mixes in pusher throttle.
 _dvt_feedback_sub.update(&_dvt_feedback);
 const bool backtransition_spooled = _dvt_feedback.timestamp_sample > 0 &&
   now >= _dvt_feedback.timestamp_sample && now - _dvt_feedback.timestamp_sample < 300000 &&
   std::fabs(_dvt_feedback.shaft_rad_s[0]) >= _dvt_back_omega &&
   std::fabs(_dvt_feedback.shaft_rad_s[1]) >= _dvt_back_omega;
 float native_rotor_fx = 0.f;
 if (native_vtol) {
  const float lift = std::max(-request(5), 0.f) * scale[4];
  const float max_fx = lift * std::tan(_cfg.tilt_limit);
  if (phase == FlightPhase::TRANSITION_HF_TO_FF && native_pusher_authorized) {
   // Ramp nacelle assistance with the pusher and available vertical thrust.
   native_rotor_fx = max_fx * pusher_target;
  } else if (phase == FlightPhase::HOVER_FLIGHT ||
             (phase == FlightPhase::TRANSITION_FF_TO_HF && backtransition_spooled)) {
   _mc_attitude_sp_sub.update(&_mc_attitude_sp);
   const float fx = _mc_attitude_sp.thrust_body[0];
   const float fz = _mc_attitude_sp.thrust_body[2];
   if (fresh(_mc_attitude_sp.timestamp, .3f) && std::isfinite(fx) && std::isfinite(fz) && fz < -.001f) {
    native_rotor_fx = dvh::bound(lift * (fx / -fz), -max_fx, max_fx);
   }
  }
 }
 diag.requested_forward_force=native_vtol
  ? native_rotor_fx + _dvt_pusher_max_force*pusher_target*pusher_target : request(3)*scale[3];

 float yaw_request=request(2)*scale[2];
  if(native_vtol){
   // In forward flight vtol_att_control encodes the nacelle fold angle
   // (pi/2) in this slot instead of a yaw moment; fade MC yaw authority
   // out as the nacelles fold (FW yaw is owned by the surface matrix).
   // No hard zero at FW entry: abrupt allocation changes there were
   // measured to dip the aircraft ~0.8 m through the post-transition
   // altitude-loss window.
   yaw_request*=1.f-dvh::bound(std::fabs(_nacelle_fold_rad)/(dvh::pi/2.f),0.f,1.f);
  }
  const std::array<float,3> moment_request{{request(0)*scale[0],request(1)*scale[1],yaw_request}};
 dvt::CooperativeResult surfaces{};
 surfaces.rotor_moment=moment_request;
 bool manual_neutral=true;
 for(float v:_dvt_surface_flight_output){manual_neutral=manual_neutral && std::fabs(v)<1e-6f;}
 const bool handle_cooperative=(_dvt_coop_enabled && manual_neutral) || _dvt_coop_tracking;
 if(native_vtol){
  _dvt_cooperative.reset();
  _dvt_coop_tracking=false;
  for(float &v:_dvt_surface_flight_output){v=0.f;}
 }else if(handle_cooperative){
  auto aero_config=_dvt_aero_config;
  bool bounds_valid=true;
  for(int i=0;i<4;i++){
   const float lower=_dvt_servo_center[i]-_dvt_servo_half_range[i];
   const float upper=_dvt_servo_center[i]+_dvt_servo_half_range[i];
   bounds_valid=bounds_valid && std::isfinite(lower) && std::isfinite(upper)
    && _dvt_servo_half_range[i]>.001f;
   aero_config.lower_deg[i]=fmaxf(aero_config.lower_deg[i],lower);
   aero_config.upper_deg[i]=fminf(aero_config.upper_deg[i],upper);
   bounds_valid=bounds_valid && aero_config.lower_deg[i]<=aero_config.upper_deg[i];
  }
  const bool enable=_dvt_coop_enabled && _dvt_enabled && _dvt_aero_options_valid
   && _dvt_model_valid && bounds_valid && trajectory_owned && air_valid && _dvt_air_ready;
  surfaces=_dvt_cooperative.step(moment_request,pressure,
    _dvt_aero_options_valid ? _dvt_coop_share : 0.f,dt,enable,aero_config);
  if(!_dvt_model_valid || !bounds_valid){
   _dvt_cooperative.reset();surfaces={};surfaces.rotor_moment=moment_request;
  }
  _dvt_coop_tracking=false;
  for(int i=0;i<4;i++){
   _dvt_coop_tracking=_dvt_coop_tracking || std::fabs(surfaces.commanded_deg[i])>1e-5f
    || std::fabs(surfaces.estimated_deg[i])>1e-5f;
   const float half=_dvt_servo_half_range[i];
   _dvt_surface_flight_output[i]=half>.001f
    ? dvh::bound((surfaces.commanded_deg[i]-_dvt_servo_center[i])/half,-1.f,1.f) : 0.f;
   diag.surface_command_deg[i]=surfaces.commanded_deg[i];
   diag.surface_estimate_deg[i]=surfaces.estimated_deg[i];
  }
  diag.cooperative_active=enable && surfaces.valid;
  diag.surface_share=surfaces.share;
  diag.surface_saturated=surfaces.saturated;
  diag.inhibit_reason=!_dvt_model_valid || !_dvt_aero_options_valid || !bounds_valid || !surfaces.valid
   ? dvt_control_status_s::INHIBIT_CONFIGURATION
   : (!_dvt_coop_enabled ? dvt_control_status_s::INHIBIT_DISABLED
     : (!trajectory_owned ? dvt_control_status_s::INHIBIT_NO_AUTHORIZATION
       : (!air_valid ? dvt_control_status_s::INHIBIT_AIRDATA
         : (!_dvt_air_ready ? dvt_control_status_s::INHIBIT_LOW_AIRSPEED : dvt_control_status_s::INHIBIT_NONE))));
 }else{
  // Existing manual surface commissioning remains available when cooperation is
  // off. It is intentionally not credited as feedback-driven moment allocation.
  const float speed=flight_valid ? std::hypot(_local_pos.vx,_local_pos.vy) : 0.f;
  const bool manual_active=!_dvt_coop_enabled && _dvt_armed_surface_test_enabled
    && legacy_forward_active && speed>=5.f;
  const float r=_dvt_surface_mix[0],p=_dvt_surface_mix[1],y=_dvt_surface_mix[2];
  const float mixed[4]={-r,r,p+y,p-y};
  const float step=.20f*dvh::bound(dt,0.f,.1f);
  for(int i=0;i<4;i++){
   const float source=_dvt_surface_mix_enabled ? mixed[i] : _dvt_surface_test[i];
   const float target=manual_active ? dvh::bound(source,-.10f,.10f) : 0.f;
   _dvt_surface_flight_output[i]+=dvh::bound(target-_dvt_surface_flight_output[i],-step,step);
   diag.surface_command_deg[i]=_dvt_servo_center[i]+_dvt_servo_half_range[i]*_dvt_surface_flight_output[i];
  }
  diag.inhibit_reason=_dvt_coop_enabled ? dvt_control_status_s::INHIBIT_OUTPUT : dvt_control_status_s::INHIBIT_DISABLED;
 }

 // Subtract the moment/force estimate AFTER physical limits, slew and modeled
 // servo response. Both actuator families use the same PX4 attitude/rate demand.
 const float residual_fx=native_vtol ? native_rotor_fx
  : request(3)*scale[3]-pusher_force-surfaces.surface_force[0];
 const float allocated_fx=legacy_forward_active && _dvt_forward_only ? fmaxf(0.f,residual_fx) : residual_fx;
 const dvh::V5 target{{surfaces.rotor_moment[0],surfaces.rotor_moment[1],surfaces.rotor_moment[2],
   allocated_fx,-request(5)*scale[4]+surfaces.surface_force[2]}};
 // During a measured front transition the vertical command can fall below
 // idle thrust as the wing takes the load. Keep the normal idle floor in hover.
 float allocation_idle = _idle_omega;
 if (native_vtol && phase == FlightPhase::TRANSITION_HF_TO_FF && air_valid && _dvt_air_ready) {
  const float requested_per_rotor = 0.5f * std::max(target[4], 0.f);
  allocation_idle = std::min(allocation_idle, dvh::omegaForThrust(requested_per_rotor));
 }
 auto result=dvh::allocate(_cfg,target,allocation_idle,&_previous);
 if(!result.valid){
  setSafeOutput(out);_dvt_pusher_output=0.f;
  diag.inhibit_reason=dvt_control_status_s::INHIBIT_OUTPUT;
  putResidual(request,{});
  if(native_vtol){_residual[3]=request(3);}
  finish_status();return;
 }
 dvh::limitServoRate(_cfg,dt,_previous,result.controls);
 _previous=result.controls;
 out(0)=dvh::bound(dvh::omegaForThrust(_previous[0]*tmax)/_cfg.omega_max,0.f,1.f);
 out(1)=dvh::bound(dvh::omegaForThrust(_previous[1]*tmax)/_cfg.omega_max,0.f,1.f);
 out(2)=_dvt_pusher_output;
 out(3)=_previous[4];out(5)=_previous[4];
 out(4)=(_cfg.tilt_trim[0]+_previous[2]*_cfg.tilt_limit)/(dvh::pi/2.f);
 out(6)=(_cfg.tilt_trim[1]+_previous[3]*_cfg.tilt_limit)/(dvh::pi/2.f);
 if(native_vtol){
  // Nacelle fold: rotate the lift motors backward to horizontal only in
  // steady fixed-wing flight, where they are stopped and unloaded, and
  // back to neutral (full MC tilt authority) for hover. Folding during
  // the forward transition quad-chuted a run (tilting the still-loaded
  // lift thrust away sank through the 1 m altitude-loss band before
  // the wing took over); folding immediately at FW entry also sank
  // ~1.7 m through the post-transition window (pod rotation vs the
  // slow TECS pitch loop). So fold-in starts 4 s into forward flight
  // at 0.10 rad/s. Untilting is fast (0.5 rad/s) at the start of the
  // back transition, while the motors are still stopped: spooling them
  // first and untilting slowly produced a +5.7 m balloon as vertical
  // thrust appeared suddenly near hover recovery.
  const float dt_bounded=dvh::bound(dt,0.f,.1f);
  _fw_phase_time = phase==FlightPhase::FORWARD_FLIGHT ? _fw_phase_time+dt_bounded : 0.f;
  float fold_target=0.f;
  if(phase==FlightPhase::FORWARD_FLIGHT && _fw_phase_time>4.f){
   fold_target=-dvh::pi/2.f; // fold backward (motors trail aft)
  }
  const float fold_rate = fold_target>_nacelle_fold_rad ? 0.10f : 0.5f;
  const float fold_step=fold_rate*dt_bounded;
  _nacelle_fold_rad+=dvh::bound(fold_target-_nacelle_fold_rad,-fold_step,fold_step);
  const float fold_frac=dvh::bound(std::fabs(_nacelle_fold_rad)/(dvh::pi/2.f),0.f,1.f);
  out(4)=dvh::bound((_nacelle_fold_rad+(1.f-fold_frac)*out(4)*(dvh::pi/2.f))/(dvh::pi/2.f),-1.f,1.f);
  out(6)=dvh::bound((_nacelle_fold_rad+(1.f-fold_frac)*out(6)*(dvh::pi/2.f))/(dvh::pi/2.f),-1.f,1.f);
  // Hold the lift motors off while untilting for the back transition:
  // spooling them against a folded nacelle balloons the aircraft as
  // vertical thrust appears mid-untilt. They spool from neutral once
  // the fold completes (frac<0.02), matching the baseline transition
  // timing this tuning was verified against (measured sink inside the
  // transition window is <0.7 m in all fold configurations; larger
  // readings were landing-descent contamination after recovery).
  if(phase==FlightPhase::TRANSITION_FF_TO_HF && fold_frac>0.02f){out(0)=0.f;out(1)=0.f;}
 }
 auto achieved=dvh::forward(_cfg,_previous);
 diag.rotor_forward_force=achieved[3];
 for(int i=0;i<3;i++){
  diag.rotor_moment[i]=achieved[i];
  diag.surface_moment[i]=surfaces.surface_moment[i];
  achieved[i]+=surfaces.surface_moment[i];
  diag.moment_residual[i]=moment_request[i]-achieved[i];
 }
 achieved[3]+=(native_vtol ? 0.f : estimated_pusher)+surfaces.surface_force[0];
 achieved[4]-=surfaces.surface_force[2];
 putResidual(request,achieved,surfaces.surface_force[1]);
 finish_status();
 if(native_vtol){_residual[3]=request(3)-_dvt_pusher_output;}
}
void ActuatorEffectivenessDualVtol::getUnallocatedControl(int matrix_index,control_allocator_status_s &status)
{
 if(matrix_index!=0){return;}
 for(int i=0;i<3;i++){status.unallocated_torque[i]=_residual[i];status.unallocated_thrust[i]=_residual[3+i];}
}
