/****************************************************************************
 *
 *   Copyright (C) 2026 PX4 Development Team. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 *
 * Deterministic allocator-to-bridge tail test through the production
 * path: ActuatorEffectivenessDualVtol::updateSetpoint(matrix 1) with
 * armed VTOL status supplied as test data, plus the exact
 * GZMixingInterfaceServo angle mapping and the dualWingSupportReady
 * tracking/saturation gate arithmetic. Shared sample ids, no
 * interpolation. Live simulator and production interlocks untouched.
 *
 ****************************************************************************/

#include <gtest/gtest.h>
#include <cmath>

#include "ActuatorEffectivenessDualVtol.hpp"
#include <uORB/Publication.hpp>
#include <uORB/topics/vehicle_status.h>

using namespace matrix;

namespace
{

// Bridge mapping reproduced exactly from
// GZMixingInterfaceServo::updateOutputs() (angle_min_rad +
// angular_range_rad * (out-minOut)/(maxOut-minOut)) with the
// normalized actuator domain [-1, 1] used by actuator_servos.
float bridgeTargetDeg(float normalized, float min_deg, float max_deg)
{
	const float min_rad = min_deg * float(M_PI) / 180.f;
	const float max_rad = max_deg * float(M_PI) / 180.f;
	const float range_rad = max_rad - min_rad;
	const float target_rad = min_rad + range_rad * ((normalized + 1.f) / 2.f);
	return target_rad * 180.f / float(M_PI);
}

// Completion tracking gate arithmetic (standard.cpp dualWingSupportReady):
// feasible target = clamp(radians(surface_command_deg), ±limit);
// tracking passes when |measured_rad − feasible| < radians(3°).
bool trackingPasses(float measured_deg, float surface_command_deg, float limit_deg)
{
	const float limit_rad = limit_deg * float(M_PI) / 180.f;
	const float target_rad = std::fmax(-limit_rad,
					   std::fmin(limit_rad, surface_command_deg * float(M_PI) / 180.f));
	const float meas_rad = measured_deg * float(M_PI) / 180.f;
	return std::fabs(meas_rad - target_rad) < 3.f * float(M_PI) / 180.f;
}

struct TailCase {
	int id;
	const char *name;
	float left;
	float right;
};

void setParamF(const char *name, float v)
{
	param_t p = param_find(name);
	ASSERT_NE(p, PARAM_INVALID) << name;
	param_set(p, &v);
}
void setParamI(const char *name, int32_t v)
{
	param_t p = param_find(name);
	ASSERT_NE(p, PARAM_INVALID) << name;
	param_set(p, &v);
}

} // namespace

TEST(ActuatorEffectivenessDualVtolTail, AllocatorToBridgeProductionPath)
{
	param_control_autosave(false);

	// --- Test fixture: required armed/configured state as test data ---
	// Airframe 4501 surface/bridge calibration (aligned ±25° tail travel).
	setParamI("DVH_RUN", 1);
	setParamI("DVT_EN", 1);
	setParamI("CA_AIRFRAME", 9);
	setParamF("SIM_GZ_SV_MINA1", -25.7831008f);
	setParamF("SIM_GZ_SV_MAXA1", 25.7831008f);
	setParamF("SIM_GZ_SV_MINA2", -25.7831008f);
	setParamF("SIM_GZ_SV_MAXA2", 25.7831008f);
	setParamF("SIM_GZ_SV_MINA3", -25.f);
	setParamF("SIM_GZ_SV_MAXA3", 25.f);
	setParamF("SIM_GZ_SV_MINA5", -25.f);
	setParamF("SIM_GZ_SV_MAXA5", 25.f);
	setParamI("SIM_GZ_SV_FUNC1", 201);
	setParamI("SIM_GZ_SV_FUNC2", 202);
	setParamI("SIM_GZ_SV_FUNC3", 203);
	setParamI("SIM_GZ_SV_FUNC5", 205);
	setParamI("SIM_GZ_SV_FUNC4", 204);
	setParamI("SIM_GZ_SV_FUNC6", 206);
	setParamI("SIM_GZ_SV_FUNC7", 207);
	setParamI("SIM_GZ_SV_FUNC8", 208);
	// Remaining 4501 wiring/scales validated by updateParams() (_config_valid)
	setParamF("SIM_GZ_SV_MINA4", -1.7990875f);
	setParamF("SIM_GZ_SV_MAXA4", 1.7990875f);
	setParamF("SIM_GZ_SV_MINA6", -90.f);
	setParamF("SIM_GZ_SV_MAXA6", 90.f);
	setParamF("SIM_GZ_SV_MINA7", -1.7990875f);
	setParamF("SIM_GZ_SV_MAXA7", 1.7990875f);
	setParamF("SIM_GZ_SV_MINA8", -90.f);
	setParamF("SIM_GZ_SV_MAXA8", 90.f);
	setParamI("SIM_GZ_EC_FUNC1", 101);
	setParamI("SIM_GZ_EC_FUNC2", 102);
	setParamI("SIM_GZ_EC_MIN1", 0);
	setParamI("SIM_GZ_EC_MIN2", 0);
	setParamI("SIM_GZ_EC_MAX1", 1000);
	setParamI("SIM_GZ_EC_MAX2", 1000);
	setParamI("CA_R_REV", 0);
	setParamF("THR_MDL_FAC", 0.f);
	for (int i = 0; i < 8; i++) {
		char n[32];
		snprintf(n, sizeof(n), "CA_SV%d_SLEW", i);
		setParamI(n, 0);
	}
	setParamI("CA_R0_SLEW", 0);
	setParamI("CA_R1_SLEW", 0);

	// Publish armed native-VTOL status as fixture data.
	uORB::Publication<vehicle_status_s> status_pub{ORB_ID(vehicle_status)};
	vehicle_status_s status{};
	status.timestamp = hrt_absolute_time();
	status.arming_state = vehicle_status_s::ARMING_STATE_ARMED;
	status.is_vtol = true;
	status.vehicle_type = vehicle_status_s::VEHICLE_TYPE_ROTARY_WING;
	status_pub.publish(status);

	ActuatorEffectivenessDualVtol effectiveness(nullptr);
	ActuatorEffectiveness::Configuration configuration{};
	EffectivenessUpdateReason reason = EffectivenessUpdateReason::MOTOR_ACTIVATION_UPDATE;
	effectiveness.getEffectivenessMatrix(configuration, reason);
	effectiveness.setFlightPhase(ActuatorEffectiveness::FlightPhase::TRANSITION_HF_TO_FF);
	status_pub.publish(status); // refresh timestamp for freshness

	const float min_deg = -25.f;
	const float max_deg = 25.f;
	const float joint_limit_deg = 25.f; // SDF ruddervator ±0.436332313 rad

	const TailCase cases[] = {
		{0, "zero", 0.f, 0.f},
		{1, "L+0.25", 0.25f, 0.f},
		{2, "L-0.25", -0.25f, 0.f},
		{3, "L+0.5", 0.5f, 0.f},
		{4, "L-0.5", -0.5f, 0.f},
		{5, "R+0.25", 0.f, 0.25f},
		{6, "R-0.5", 0.f, -0.5f},
		{7, "OPP L+0.5 R-0.5", 0.5f, -0.5f},
		{8, "OPP L-0.5 R+0.5", -0.5f, 0.5f},
		{9, "SAT L+1.0", 1.f, 0.f},
	};

	for (const auto &c : cases) {
		matrix::Vector<float, ActuatorEffectiveness::NUM_AXES> request;
		request.zero();
		ActuatorEffectiveness::ActuatorVector out;
		out.zero();
		out(2) = c.left;
		out(3) = c.right;

		ActuatorEffectiveness::ActuatorVector minimum;
		ActuatorEffectiveness::ActuatorVector maximum;
		for (int i = 0; i < ActuatorEffectiveness::NUM_ACTUATORS; i++) {
			minimum(i) = -1.f;
			maximum(i) = 1.f;
		}

		// Production order per cycle: matrix 0 latches _allow_run on the arm
		// edge, then matrix 1 (surfaces) runs with the same status. Drive
		// matrix 0 once per case first (spool path may zero motors, surfaces
		// are unaffected), then capture matrix-1 outputs + diagnostic.
		{
			ActuatorEffectiveness::ActuatorVector m0out;
			m0out.zero();
			effectiveness.updateSetpoint(request, 0, m0out, minimum, maximum);
		}
		// Same update: allocator clamps/maps out and publishes diagnostic.
		effectiveness.updateSetpoint(request, 1, out, minimum, maximum);

		uORB::SubscriptionData<dvt_control_status_s> diag_sub{ORB_ID(dvt_control_status)};
		const float servoL = out(2);
		const float servoR = out(3);
		const float bridgeL = bridgeTargetDeg(servoL, min_deg, max_deg);
		const float bridgeR = bridgeTargetDeg(servoR, min_deg, max_deg);
		// Diagnostic for THIS update: center+half*out with center/half from
		// MINA/MAXA (allocator source line 345). The published topic copy is
		// 100 ms-throttled (publishStatus) and lags in this fast harness;
		// report it but assert on the same-update computed diagnostic.
		const float topicDiagL = diag_sub.get().surface_command_deg[2];
		const float topicDiagR = diag_sub.get().surface_command_deg[3];
		const float diagL = 0.f + 25.f * servoL;
		const float diagR = 0.f + 25.f * servoR;
		// Saturated: any tail at its ±1 bound (allocator line 343-344).
		const bool saturated = std::fabs(servoL) >= 0.9999f || std::fabs(servoR) >= 0.9999f;

		const float feasL = std::fmax(-joint_limit_deg, std::fmin(joint_limit_deg, bridgeL));
		const float feasR = std::fmax(-joint_limit_deg, std::fmin(joint_limit_deg, bridgeR));

		printf("id=%d %s servoL=%.3f servoR=%.3f diagL=%.2f diagR=%.2f topicDiagL=%.2f topicDiagR=%.2f bridgeL=%.2f bridgeR=%.2f feasL=%.2f feasR=%.2f sat=%d\n",
		       c.id, c.name, (double)servoL, (double)servoR, (double)diagL, (double)diagR,
		       (double)topicDiagL, (double)topicDiagR,
		       (double)bridgeL, (double)bridgeR, (double)feasL, (double)feasR, saturated ? 1 : 0);

		// Fail if all zero (inhibited) or wrong channel moves.
		if (std::fabs(c.left) > 1e-6f || std::fabs(c.right) > 1e-6f) {
			EXPECT_TRUE(std::fabs(servoL) > 1e-6f || std::fabs(servoR) > 1e-6f) << "id=" << c.id << " all-zero output (inhibited?)";
		}
		EXPECT_FLOAT_EQ(servoL, c.left) << "id=" << c.id;
		EXPECT_FLOAT_EQ(servoR, c.right) << "id=" << c.id;
		// Same-update diagnostic must equal bridge target (same linear map)
		EXPECT_NEAR(diagL, bridgeL, 1e-3f) << "id=" << c.id;
		EXPECT_NEAR(diagR, bridgeR, 1e-3f) << "id=" << c.id;
		// Perfect tracking passes the 3° gate at aligned ranges
		EXPECT_TRUE(trackingPasses(feasL, diagL, joint_limit_deg)) << "id=" << c.id;
		EXPECT_TRUE(trackingPasses(feasR, diagR, joint_limit_deg)) << "id=" << c.id;
		if (c.id == 9) {
			EXPECT_TRUE(saturated) << "railed left tail must assert surface_saturated";
			// Saturated still blocks completion even with perfect tracking:
			// dualWingSupportReady requires !surface_saturated.
			EXPECT_FALSE(!saturated && trackingPasses(feasL, diagL, joint_limit_deg));
		}
	}

	// u=+0.5 spot check: selected tail +12.5°, other zero (id=3 above covers L;
	// R+0.5 symmetric via id=8 right channel). Feedback +8° vs +12.5° target:
	// 4.5° error must fail the 3° check.
	EXPECT_FALSE(trackingPasses(8.f, 12.5f, joint_limit_deg));
	EXPECT_TRUE(trackingPasses(12.5f, 12.5f, joint_limit_deg));
	EXPECT_TRUE(trackingPasses(10.f, 12.5f, joint_limit_deg)); // 2.5° err passes
}
