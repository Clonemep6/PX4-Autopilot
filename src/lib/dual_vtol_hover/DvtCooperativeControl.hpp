#pragma once
// Copyright (c) 2026. SPDX-License-Identifier: BSD-3-Clause
// Experimental SITL surface / rotor moment sharing. All moments are body FRD,
// N m. This is a small-angle model, not a measured hardware effectiveness map.
#include <array>
#include <cmath>

namespace dvt {
using CooperativeVector3 = std::array<float, 3>;
using CooperativeVector4 = std::array<float, 4>;

struct SurfaceDerivatives {
	// Coefficient change per DEGREE of measured joint angle. Not per normalized
	// servo command, and not per radian. roll/pitch/yaw are Cl/Cm/Cn.
	float cd{0.f}, cy{0.f}, cl{0.f}, roll{0.f}, pitch{0.f}, yaw{0.f};
};

struct CooperativeConfig {
	float area{.37161216f}, span{2.5906207f}, chord{.1524f};
	// Aerodynamic application point relative to CG, in body FRD metres.
	CooperativeVector3 cp{{-.117346114f, .000014552f, .00726404f}};
	// Left aileron, right aileron, left ruddervator, right ruddervator.
	std::array<SurfaceDerivatives, 4> derivatives{{
		{-.000059f, .000171f, -.011940f, -.003331f, .001498f, -.000057f},
		{-.000059f, -.000171f, -.011940f, .003331f, .001498f, .000057f},
		{0.f, 0.f, 0.f, 0.f, .08f, .0125f},
		{0.f, 0.f, 0.f, 0.f, .08f, -.0125f}
	}};
	CooperativeVector4 lower_deg{{-25.7831008f, -25.7831008f, -25.f, -25.f}};
	CooperativeVector4 upper_deg{{25.7831008f, 25.7831008f, 25.f, 25.f}};
	CooperativeVector4 rate_deg_s{{60.f, 60.f, 60.f, 60.f}};
	// Estimated actuator dynamics only. Actual servo feedback is preferable.
	CooperativeVector4 tau_s{{.08f, .08f, .08f, .08f}};
	CooperativeVector3 torque_scale{{10.f, 2.f, 10.f}};
	float share_rate{.1f}; // Fraction of requested moment per second.
	float regularization{1e-6f}; // Penalty on squared fraction of angular range.
};

struct CooperativeResult {
	CooperativeVector4 commanded_deg{};
	CooperativeVector4 estimated_deg{};
	CooperativeVector3 surface_moment{};
	CooperativeVector3 surface_force{}; // Body FRD N, including signed Fz.
	CooperativeVector3 rotor_moment{};
	float share{0.f};
	bool saturated{false}; // Bounds/slew or deficient moment authority.
	bool valid{false};
};

namespace cooperative_detail {
inline float minimum(float a, float b) { return a < b ? a : b; }
inline float maximum(float a, float b) { return a > b ? a : b; }
inline float clamp(float x, float lo, float hi) { return maximum(lo, minimum(x, hi)); }
inline float move(float x, float target, float delta) { return clamp(target, x - delta, x + delta); }
inline bool finite(float x) { return std::isfinite(x); }
using Matrix34 = std::array<CooperativeVector4, 3>;

inline bool validConfig(const CooperativeConfig &c)
{
	if (!finite(c.area) || c.area <= 0.f || !finite(c.span) || c.span <= 0.f
	    || !finite(c.chord) || c.chord <= 0.f || !finite(c.share_rate) || c.share_rate <= 0.f
	    || !finite(c.regularization) || c.regularization <= 0.f) { return false; }
	for (unsigned i = 0; i < 3; ++i) {
		if (!finite(c.cp[i]) || !finite(c.torque_scale[i]) || c.torque_scale[i] <= 0.f) { return false; }
	}
	for (unsigned i = 0; i < 4; ++i) {
		const auto &d = c.derivatives[i];
		if (!finite(d.cd) || !finite(d.cy) || !finite(d.cl) || !finite(d.roll)
		    || !finite(d.pitch) || !finite(d.yaw) || !finite(c.lower_deg[i])
		    || !finite(c.upper_deg[i]) || c.lower_deg[i] > 0.f || c.upper_deg[i] < 0.f
		    || c.lower_deg[i] >= c.upper_deg[i] || !finite(c.rate_deg_s[i])
		    || c.rate_deg_s[i] <= 0.f || !finite(c.tau_s[i]) || c.tau_s[i] < 0.f) { return false; }
	}
	return true;
}

// Linearized at alpha=beta=0. H gives N m/degree; F gives N/degree.
// Additional base-airframe lift/drag, induced-drag changes and rate derivatives
// are not attributed to these control deflections.
inline bool matrices(const CooperativeConfig &c, float q, Matrix34 &h, Matrix34 &f)
{
	const float qs = q * c.area;
	for (unsigned i = 0; i < 4; ++i) {
		const auto &d = c.derivatives[i];
		f[0][i] = -qs * d.cd;
		f[1][i] = qs * d.cy;
		f[2][i] = -qs * d.cl;
		h[0][i] = qs * c.span * d.roll + c.cp[1] * f[2][i] - c.cp[2] * f[1][i];
		h[1][i] = qs * c.chord * d.pitch + c.cp[2] * f[0][i] - c.cp[0] * f[2][i];
		h[2][i] = qs * c.span * d.yaw + c.cp[0] * f[1][i] - c.cp[1] * f[0][i];
		for (unsigned row = 0; row < 3; ++row) {
			if (!finite(h[row][i]) || !finite(f[row][i])) { return false; }
		}
	}
	return true;
}

// Pivoted elimination on a fixed, at most 3x3 matrix; no dynamic allocation.
inline bool solve(float a[3][3], float b[3], unsigned n, float x[3])
{
	for (unsigned k = 0; k < n; ++k) {
		unsigned p = k;
		for (unsigned i = k + 1; i < n; ++i) {
			if (std::fabs(a[i][k]) > std::fabs(a[p][k])) { p = i; }
		}
		if (!finite(a[p][k]) || std::fabs(a[p][k]) < 1e-20f) { return false; }
		if (p != k) {
			for (unsigned j = k; j < n; ++j) { const float t = a[k][j]; a[k][j] = a[p][j]; a[p][j] = t; }
			const float t = b[k]; b[k] = b[p]; b[p] = t;
		}
		const float divisor = a[k][k];
		for (unsigned j = k; j < n; ++j) { a[k][j] /= divisor; }
		b[k] /= divisor;
		for (unsigned i = 0; i < n; ++i) {
			if (i == k) { continue; }
			const float factor = a[i][k];
			for (unsigned j = k; j < n; ++j) { a[i][j] -= factor * a[k][j]; }
			b[i] -= factor * b[k];
		}
	}
	for (unsigned i = 0; i < n; ++i) { x[i] = b[i]; if (!finite(x[i])) { return false; } }
	return true;
}

// Equivalent virtual controls are [roll, tail-left, tail-right]. The physical
// mixer is [-roll,+roll,pitch+yaw,pitch-yaw], with pitch=(L+R)/2 and yaw=(L-R)/2.
// This variable change gives independent box constraints while preserving zero
// commanded collective aileron. Enumerating 3^3 active sets solves the bounded
// strictly convex regularized least-squares problem, including slew constraints.
inline bool allocate(const Matrix34 &h, const CooperativeConfig &c,
		     const CooperativeVector3 &target, const CooperativeVector3 &lo,
		     const CooperativeVector3 &hi, const CooperativeVector3 &range,
		     CooperativeVector3 &best, bool &constrained)
{
	float bmat[3][3]{};
	float wanted[3]{};
	for (unsigned r = 0; r < 3; ++r) {
		bmat[r][0] = (h[r][1] - h[r][0]) / c.torque_scale[r];
		bmat[r][1] = h[r][2] / c.torque_scale[r];
		bmat[r][2] = h[r][3] / c.torque_scale[r];
		wanted[r] = target[r] / c.torque_scale[r];
	}
	float normal[3][3]{}, rhs[3]{}, penalty[3]{};
	for (unsigned i = 0; i < 3; ++i) {
		penalty[i] = c.regularization / (range[i] * range[i]);
		for (unsigned r = 0; r < 3; ++r) {
			rhs[i] += bmat[r][i] * wanted[r];
			for (unsigned j = 0; j < 3; ++j) { normal[i][j] += bmat[r][i] * bmat[r][j]; }
		}
		normal[i][i] += penalty[i];
	}
	bool found = false;
	float best_cost = 0.f;
	for (unsigned state = 0; state < 27; ++state) {
		unsigned digit = state, nfree = 0, free_idx[3]{};
		bool is_free[3]{};
		CooperativeVector3 candidate{};
		for (unsigned i = 0; i < 3; ++i) {
			const unsigned mode = digit % 3; digit /= 3;
			is_free[i] = mode == 0;
			if (is_free[i]) { free_idx[nfree++] = i; }
			else { candidate[i] = mode == 1 ? lo[i] : hi[i]; }
		}
		float a[3][3]{}, y[3]{}, solved[3]{};
		for (unsigned i = 0; i < nfree; ++i) {
			const unsigned row = free_idx[i]; y[i] = rhs[row];
			for (unsigned j = 0; j < 3; ++j) {
				if (!is_free[j]) { y[i] -= normal[row][j] * candidate[j]; }
			}
			for (unsigned j = 0; j < nfree; ++j) { a[i][j] = normal[row][free_idx[j]]; }
		}
		if (!solve(a, y, nfree, solved)) { continue; }
		for (unsigned i = 0; i < nfree; ++i) { candidate[free_idx[i]] = solved[i]; }
		bool feasible = true;
		for (unsigned i = 0; i < 3; ++i) {
			if (!finite(candidate[i]) || candidate[i] < lo[i] - 1e-5f || candidate[i] > hi[i] + 1e-5f) { feasible = false; }
			candidate[i] = clamp(candidate[i], lo[i], hi[i]);
		}
		if (!feasible) { continue; }
		float cost = 0.f;
		for (unsigned r = 0; r < 3; ++r) {
			float error = -wanted[r];
			for (unsigned i = 0; i < 3; ++i) { error += bmat[r][i] * candidate[i]; }
			cost += error * error;
		}
		for (unsigned i = 0; i < 3; ++i) { cost += penalty[i] * candidate[i] * candidate[i]; }
		if (!finite(cost)) { continue; }
		if (!found || cost < best_cost) { best = candidate; best_cost = cost; found = true; constrained = state != 0; }
		if (state == 0) { break; } // Feasible unconstrained optimum is global.
	}
	return found;
}
} // namespace cooperative_detail

class CooperativeController {
public:
	void reset() { _commanded = {}; _estimated = {}; _share = 0.f; }

	CooperativeResult step(const CooperativeVector3 &requested_moment, float q,
			       float target_share, float dt, bool enabled, const CooperativeConfig &c)
	{
		using namespace cooperative_detail;
		CooperativeResult out{};
		// Even rejected nonfinite requests never escape into output NaNs.
		for (unsigned i = 0; i < 3; ++i) { out.rotor_moment[i] = finite(requested_moment[i]) ? requested_moment[i] : 0.f; }
		bool input_valid = finite(q) && q >= 0.f && finite(target_share) && finite(dt) && dt >= 0.f && validConfig(c);
		for (float value : requested_moment) { input_valid = input_valid && finite(value); }
		Matrix34 h{}, force{};
		if (!input_valid || !matrices(c, q, h, force)) { reset(); return out; }
		const float step_dt = minimum(dt, .1f); // No jump after a scheduler stall.
		_share = move(_share, enabled ? clamp(target_share, 0.f, 1.f) : 0.f, c.share_rate * step_dt);
		const float roll_min = maximum(-c.upper_deg[0], c.lower_deg[1]);
		const float roll_max = minimum(-c.lower_deg[0], c.upper_deg[1]);
		const float roll_rate = minimum(c.rate_deg_s[0], c.rate_deg_s[1]);
		CooperativeVector3 previous{{clamp(.5f * (_commanded[1] - _commanded[0]), roll_min, roll_max),
			clamp(_commanded[2], c.lower_deg[2], c.upper_deg[2]),
			clamp(_commanded[3], c.lower_deg[3], c.upper_deg[3])}};
		CooperativeVector3 lo{{maximum(roll_min, previous[0] - roll_rate * step_dt),
			maximum(c.lower_deg[2], previous[1] - c.rate_deg_s[2] * step_dt),
			maximum(c.lower_deg[3], previous[2] - c.rate_deg_s[3] * step_dt)}};
		CooperativeVector3 hi{{minimum(roll_max, previous[0] + roll_rate * step_dt),
			minimum(c.upper_deg[2], previous[1] + c.rate_deg_s[2] * step_dt),
			minimum(c.upper_deg[3], previous[2] + c.rate_deg_s[3] * step_dt)}};
		CooperativeVector3 range{{maximum(maximum(-roll_min, roll_max), 1e-3f),
			maximum(maximum(-c.lower_deg[2], c.upper_deg[2]), 1e-3f),
			maximum(maximum(-c.lower_deg[3], c.upper_deg[3]), 1e-3f)}};
		CooperativeVector3 target{}, controls{};
		// A disable always commands a release toward neutral. Residual physical
		// surface moment remains subtracted until the lag estimate reaches neutral.
		for (unsigned i = 0; i < 3; ++i) { target[i] = enabled ? _share * requested_moment[i] : 0.f; }
		if (!enabled) {
			for (unsigned i = 0; i < 3; ++i) {
				controls[i] = clamp(0.f, lo[i], hi[i]);
				out.saturated = out.saturated || std::fabs(controls[i]) > 0.f;
			}
		} else if (!allocate(h, c, target, lo, hi, range, controls, out.saturated)) { reset(); return out; }
		_commanded = {{-controls[0], controls[0], controls[1], controls[2]}};
		for (unsigned i = 0; i < 4; ++i) {
			_estimated[i] = clamp(_estimated[i], c.lower_deg[i], c.upper_deg[i]);
			const float response = c.tau_s[i] > 0.f ? -std::expm1(-step_dt / c.tau_s[i]) : (step_dt > 0.f ? 1.f : 0.f);
			_estimated[i] += response * (_commanded[i] - _estimated[i]);
			_estimated[i] = clamp(_estimated[i], c.lower_deg[i], c.upper_deg[i]);
		}
		float normalized_command_error = 0.f;
		for (unsigned row = 0; row < 3; ++row) {
			float commanded_moment = 0.f;
			for (unsigned i = 0; i < 4; ++i) {
				out.surface_moment[row] += h[row][i] * _estimated[i];
				out.surface_force[row] += force[row][i] * _estimated[i];
				commanded_moment += h[row][i] * _commanded[i];
			}
			out.rotor_moment[row] = requested_moment[row] - out.surface_moment[row];
			const float error = (commanded_moment - target[row]) / c.torque_scale[row];
			normalized_command_error += error * error;
			if (!finite(out.surface_moment[row]) || !finite(out.surface_force[row]) || !finite(out.rotor_moment[row])) {
				reset(); CooperativeResult safe{};
				for (unsigned i = 0; i < 3; ++i) { safe.rotor_moment[i] = requested_moment[i]; }
				return safe;
			}
		}
		out.saturated = out.saturated || normalized_command_error > 1e-6f;
		out.commanded_deg = _commanded;
		out.estimated_deg = _estimated;
		out.share = _share;
		out.valid = true;
		return out;
	}

private:
	CooperativeVector4 _commanded{};
	CooperativeVector4 _estimated{};
	float _share{0.f};
};
} // namespace dvt
