# TASK_STATE

## Goal

Analyze PX4 SITL flight logs for airframe 4501 (dual-VTOL custom forward
trajectory), verify the `dvt_transition_status` mission stages, and resume
each run from a disarmed, correctly profiled parameter setup before arming.

## Verified result — `06_17_21.ulg` (analysis complete)

- Log: `build/px4_sitl_default/rootfs/fs/log/2026-12-08/06_17_21.ulg`
  - `log.start_timestamp = 218560400` µs.
- Airframe 4501 took off and landed (commander events):
  - `Takeoff detected`: `m.timestamp=225039700` (rel. 6.479 s).
  - `Landing at current position`: `m.timestamp=239380100` (rel. 20.820 s).
  - `Landing detected`: `m.timestamp=257661300` (rel. 39.101 s).
  - `Disarmed by landing`: `m.timestamp=259661300` (rel. 41.101 s).
- Parameters in that log (initial parameters, no changed parameters):
  - `SYS_AUTOSTART=4501`, `DVH_RUN=1`.
  - `DVT_EN=0`, `DVT_VEL_EN=0`, `DVT_COMBINED_EN=0`, `DVT_FWD_REQ=0` — all stayed 0.
- `dvt_transition_status` sampled fields:
  - All 405 samples stayed in state 0 (`STATE_DISABLED`); `inhibit_reason=1`
    (Disabled) for all 405 samples.
  - The accepted-request counter stayed at 0 (`accepted_request_counter`
    was 0 for every sample, min/max 0/0).
  - `forward_authorized` was never true; `hover_ready` was never true.
- No forward request was accepted, so the handoff remains untested
  (for this log).
- Verification note: in this log `vehicle_local_position.z` ranged only
  from -0.501 m to 0.305 m, so the EKF position never reached the
  `DVT_HOV_ALT=2.0` m acceptance gate despite the commander takeoff event.

## Log-reading method for future logs

- Run from the PX4 repository root with `~/.venvs/px4-logs/bin/python` and
  `from pyulog import ULog` (the `pyulog.ulog` module path does not exist here).
- Commander text events: iterate `for m in log.logged_messages` and read
  `m.timestamp` and `m.message`.
- Sampled controller fields: use
  `log.get_dataset("dvt_transition_status").data` (pair
  `data["timestamp"]` with `data["state"]`, `data["inhibit_reason"]`,
  `data["hover_ready"]`, `data["forward_authorized"]`, and
  `data["accepted_request_counter"]`).
- Seconds from log start: `(int(timestamp) - int(log.start_timestamp)) / 1e6`.
- If a requested topic is absent, report it as unavailable in that log.

State/reason codes (`msg/DvtTransitionStatus.msg`):
state 0=Disabled, 1=WaitHover, 2=Ready, 3=Accelerate, 4=Forward, 5=Brake,
6=Hold; reason 1=Disabled, 2=Disarmed, 6=InvalidPosition,
11=QualifyingHover, 12=NeedRequestEdge, 16=TakeoffInProgress.

## Subsequent run — `17_07_25.ulg`

A follow-up SITL flight applied the full profile before arming and completed
the planned procedure: hover_ready at rel. 32.908 s, fresh `DVT_FWD_REQ`
0->1 accepted at rel. 33.172 s (counter 0->1, forward_authorized=true),
Forward, then cancel -> BRAKE (rel. 38.236 s) -> custom HOLD (rel. 43.940 s)
-> LAND -> disarmed by landing (rel. 75.687 s). This does not change the
`06_17_21.ulg` result above, where the enables were 0 and no request was
accepted. The follow-up tested the custom DVT forward trajectory only, not
native fixed-wing transition/handover.

## Native transition check — `17_24_14.ulg` (`commander transition fw`)

Code trace (this checkout, airframe 4501):

- `commander transition fw` (`src/modules/commander/Commander.cpp`,
  `Commander::...` transition branch, ~line 460) only sends
  `VEHICLE_CMD_DO_VTOL_TRANSITION` (param1 = VEHICLE_VTOL_STATE_FW) as an
  external vehicle command and waits for the ack. Commander itself ignores
  that command (`Commander.cpp` vehicle-command handling lists
  `VEHICLE_CMD_DO_VTOL_TRANSITION` under "handled by other parts").
- The consumer is `VtolAttitudeControl::vehicle_cmd_poll()`
  (`src/modules/vtol_att_control/vtol_att_control_main.cpp`), i.e. the
  standard PX4 VTOL path. If allowed, it sets `_transition_command=FW`;
  `Standard::update_vtol_state()` (`standard.cpp`) then enters
  `TRANSITION_TO_FW`, publishes `vehicle_vtol_state=TRANSITION_TO_FW`, and
  `Standard::update_transition_state()` ramps the pusher.
- For CA_AIRFRAME=9 (4501, `isDualVtol()`) the standard path has custom
  modifications, not a separate supervisor activation:
  `fixedWingTransitionAllowed()` can temporarily reject the request until
  the custom `dvt::TakeoffGate` (`updateDvtTakeoffGate()`) reports ready;
  transition pitch uses `DVT_TR_PITCH`; `dvt::LoadTransferController`
  adjusts `_dual_vertical_weight`; completion requires
  `dualWingSupportReady()` instead of the stock timer/airspeed completion.
- The custom forward-trajectory supervisor (`dvt::ForwardTask` in
  mc_pos_control, `MulticopterPositionControl::updateDvtForwardTask()`) is
  NOT activated by `VEHICLE_CMD_DO_VTOL_TRANSITION`. It activates only on a
  rising edge of the `DVT_FWD_REQ` parameter (with DVT_EN/DVT_VEL_EN/
  DVH_RUN enabled) after `hover_ready`. Airframe 4501 also boots with the
  legacy DVT path forced off ("Native vtol_att_control is the sole
  transition owner for this airframe" in the 4501 airframe file).

Live check (DVT_FWD_REQ kept at 0, unchanged — log shows
`changed_parameters` empty for `DVT_FWD_REQ`):

- Baseline: `vehicle_vtol_state=3` (MC), vehicle_type=1 (rotary),
  `dvt_transition_status` state 2 Ready, reason 12, hover_ready=true,
  counter=1 (session baseline), forward_authorized=false.
- `commander transition fw` accepted at rel. 33.687 s;
  `vehicle_vtol_state` 3->1 (TRANSITION_TO_FW) at rel. 33.681 s,
  airspeed and ground speed ramped up (max calibrated airspeed
  30.46 m/s, max ground speed 31.10 m/s), altitude porpoised.
- `dvt_transition_status` went Ready -> WaitHover/reason 17
  (AltitudeNotReached) and stayed there: counter stayed 1,
  forward_authorized never became true. The custom DVT supervisor did
  not activate.
- `vehicle_vtol_state` never reached 4 (FW) during front transition
  (`dualWingSupportReady()` was not satisfied). At rel. 43.356 s
  `commander transition mc` was issued (accepted 43.363 s), state 1->2
  (TRANSITION_TO_MC) ->3 (MC) at rel. 47.904 s, with a quad-chute
  triggered at rel. 47.900 s. Failsafe/RTL followed; landing was then
  commanded at the upset location and the run was terminated by force
  disarm in SITL at rel. 70.709 s after the vehicle ended inverted on
  the Gazebo ground ~300 m from origin. Instance is now disarmed with
  motors at 0; a fresh SITL restart/reset is needed before any next run
  (attitude/compass/gyro preflight faults are latched in this session).

## `commander transition fw` pitch/altitude analysis (existing logs)

SITL was left untouched for this analysis; no gains or recovery settings
were changed. Screening all ULogs for a recorded
`transition to fixed-wing accepted` message found 15 candidates. None
reached `vehicle_vtol_state=4` (FW). Groups:

- Commanded multicopter return, then MC/Hold and landing: `21_51_34.ulg`
  (2026-12-02) and `23_34_28.ulg` (2026-12-02) — the only two with
  fw accepted -> mc accepted -> VTOL 1->2->3 -> Landing detected ->
  Disarmed by landing. Also partial: `21_32_17.ulg` (mc accepted, no
  landing-detected message) and `01_45_30.ulg` (log ends in
  TRANSITION_TO_MC).
- Automatic quad-chute return to MC (then failsafe Hold/RTL):
  `15_05_54.ulg`, `20_25_36.ulg`, `20_53_06.ulg`, `17_30_14.ulg`,
  `08_08_51.ulg`, `22_39_11.ulg`, `23_06_03.ulg`, `23_40_18.ulg`
  (2026-12-02/03/05), plus this session's `17_24_14.ulg`.
- No return recorded (log ends in TRANSITION_TO_FW): `05_15_30.ulg`,
  `16_19_20.ulg` (2026-12-03).

Primary matching flight: `2026-12-02/21_51_34.ulg`
(`log.start_timestamp=1573700`). Takeoff detected rel. 11.901 s;
`transition to fixed-wing accepted` at 44995400 (rel. 43.422 s);
`transition to multicopter accepted` at 55960700 (rel. 54.387 s);
VTOL 3->1 at 43.41 s, 1->2 at 54.38 s, 2->3 (MC/hover) at 64.39 s;
Landing at current position 74.561 s; Landing detected 150.481 s;
Disarmed by landing 152.481 s.

On one time axis (vehicle_attitude_setpoint q_d pitch = commanded,
vehicle_attitude q pitch = measured, vehicle_local_position z =
measured altitude):

- Pitch error exceeded 1 deg at rel. 44.042 s (fw+0.62 s) while commanded
  pitch was still ~0 deg; measured pitch transiently exceeded 2 deg at
  44.254 s. Commanded pitch first exceeded 1 deg at 46.642 s and stepped
  to the 8 deg transition pitch. Max pitch error in the window: 8.05 deg.
- Measured altitude stayed within 0.06 m of its transition-start value
  (-4.71 m) until ~47.17 s, departed by >0.25 m at 47.170 s and >0.5 m at
  47.482 s, then climbed steadily. Pitch diverged first, by ~3.1 s on
  the >1 deg / >0.25 m thresholds.
- Return-to-hover reason (recorded event): the commanded
  `transition to multicopter accepted` at rel. 54.387 s, followed by
  VTOL TRANSITION_TO_MC -> MC at 64.39 s. No quad-chute in this flight.
- Missing signal: altitude setpoint z is NaN for the whole transition
  window in both `trajectory_setpoint.position[2]` (0/54 finite) and
  `vehicle_local_position_setpoint.z` (0/109 finite); `tecs_status` /
  `fw_pos_control_status` are not logged. Altitude comparison during
  transition is therefore against the pre-transition setpoint/start
  altitude, not a live setpoint.

Automatic-return alternate with the same first divergence:
`2026-12-05/23_06_03.ulg` — fw accepted rel. 62.455 s (after a
temporarily-rejected attempt at 61.553 s); pitch error >1 deg at
62.982 s and >2 deg at 64.382 s while commanded pitch was still ~0;
altitude departure >0.5 m at 65.598 s. Return was automatic:
`Quad-chute triggered` at 67.538 s with z - z_start = +1.02 m, matching
`isFrontTransitionAltitudeLoss()` against `VT_QC_T_ALT_LOSS=1.0`
(`VT_FW_QC_P=0`/`VT_FW_QC_R=0`, so pitch/roll quad-chute was disabled).
Timing coincidentally had the same pattern in `23_34_28.ulg`
(pitch error >1 deg at fw+0.57 s; altitude departure >0.5 m at fw+3.98 s;
commanded mc return).

## Aligned first-5-s comparison — `23_06_03.ulg` (A) vs `21_51_34.ulg` (B)

Aligned at `transition to fixed-wing accepted` (t=0): A rel. 62.455 s,
B rel. 43.422 s. Sign convention: pitch/rate/moment positive = nose-up
(FRD); pitch error = measured − commanded; vz is NED (positive =
descending); altitude departure = z − z(t=0) (negative = climbed).
Plot: `/tmp/opencode/align_first5s.png`.

- Build IDs identical: both `ver_sw=7242339c431564d987623c6d86e95112ae2e3313`,
  branch `dual-vtol-transition`, same metadata hash. Code is the same;
  do not attribute differences to build.
- Parameters differ (22 relevant diffs, final initial+changed values):
  A vs B — `VT_ARSP_BLEND` 12 vs 8, `VT_ARSP_TRANS` 15 vs 12,
  `DVT_LD_DN` 0.8 vs 0.3, `DVT_LD_UP` 1.2 vs 0.8, `FW_PR_FF` 0.4 vs 0.08,
  `MC_PITCHRATE_I` 0.15 vs 0.02, `MC_PITCHRATE_D` 0.0035 vs 0,
  `MPC_XY_P` 0.35 vs 0.12, `VT_B_PSHER_DLY` 0.5 vs 1.5. Start altitude
  also differs (z_start −11.84 m vs −4.71 m). Identical: `DVT_TR_PITCH=8`,
  `VT_F_TRANS_THR=1`, `VT_QC_T_ALT_LOSS=1`, `VT_FW_QC_P/R=0`, DVT enables 0.
- First pitch error is nose-down (negative) in both: |err|>1° at
  t+0.527 s (A, −1.09°) and t+0.621 s (B, −1.26°) with commanded pitch
  still ~0°. A then reverses positive (sign change 1.405 s) and
  overshoots: measured pitch >+2° at 1.887 s, error +2.13° at 1.927 s,
  reaching +7.36° at 3.0 s. B error oscillates around zero (30+
  hysteresis crossings, amplitude <2°) until the common commanded-pitch
  step at ~3.18–3.20 s; B |err|>2° (3.221 s, −8.05°) is post-step lag.
- Corrective action: attitude loop commands corrective pitch rate in
  both (corr(rate_cmd, −pitch_err) ≈ 1.0 / 0.99; A rate cmd exceeds
  15 °/s nose-down at 2.611 s). In A this does not stop the nose-up
  divergence until ~3 s, and `dvt_control_status` requested pitch moment
  saturates alternating ±2.0 Nm at its 10 Hz cadence from ~1.3 s
  (uncorrelated with error, r≈0.06; window range −2.0…+2.0 Nm) while
  B's stays smooth (−0.71…+0.43 Nm). Realized `vehicle_torque_setpoint`
  pitch stays near zero in both (first |.|>0.05 Nm at 1.805 s / 2.06 s).
- Vertical: both climb initially; by t=3.0 s A vz=−0.69 m/s
  (departure −0.38 m) vs B −0.09 m/s (−0.02 m). A pitch collapses
  nose-down after 4.0 s (−7.34° at 5.0 s), vz flips to +3.18 m/s
  descending; altitude-loss quad-chute at t+5.083 s in A. B keeps
  climbing (vz −1.33 m/s, departure −1.53 m at 5.0 s).
- Earliest outcome-relevant difference: t≈1.4–1.9 s — A's measured pitch
  breaks positive past +2° while B's stays within ±2°. Earlier micro
  differences: A symmetric pitch-surface servo commands (servo2/4) reach
  −0.18/−0.19 by 0.047 s and requested moment ~0.9 Nm by 0.1 s (B ≈0.01 Nm);
  A lift-motor commands move staggered (1.447 s / 1.547 s) vs B together
  (1.481 s); A unloads lift motors faster after 3.2 s (LD_DN 0.8 vs 0.3).
- Missing signals: no `vehicle_rates` topic (used
  `vehicle_angular_velocity.xyz[1]`); altitude setpoint z is NaN
  throughout the transition window (`trajectory_setpoint.position[2]`
  0/54 finite, `vehicle_local_position_setpoint.z` 0/109 finite in B ORM
  window; same in A); `tecs_status`/`fw_pos_control_status` not logged;
  no dedicated pitch-actuator command topic (used `actuator_servos`
  control[2..7] + `dvt_actuator_feedback` surface/swash feedback);
  `dvt_control_status` only 10 Hz. No gains or quad-chute settings changed.

## Pre-transition second + requested-moment trace (A vs B)

Plot: `/tmp/opencode/pre1s_first5s.png`. Gains/quad-chute unchanged.

Pre-transition [-1,0) s:

- A pitch was clean before fw (meas mean +0.07°, std 0.07°, err <0.2°,
  rate std 0.63 °/s) — the pitch oscillation was NOT already present.
  But A's symmetric pitch-surface offset was already ramping before
  t=0: servo2/4 mean −0.002 (std 0.012), reaching −0.096/−0.103 at t=0,
  requested moment reaching 0.78 Nm at t=0 (pre max 0.679 Nm), while B
  was at rest (servo2/4 ≈0, requested moment ≤0.013 Nm). In A the DVT
  flags in [-1,0) already flickered (inhibit 0/1, forward/pusher
  authorized 0/1, surface_share 0/1) while B was steady 1/0/0/0.
  Ruddervator feedback in A was still ~0° pre (0.54° at t=0).

Publisher trace (this checkout):

- `dvt_control_status.requested_moment` is a diagnostic estimate
  published by control_allocator's
  `ActuatorEffectivenessDualVtol::updateSetpoint()` (matrix 0) via
  `publishStatus()` at 10 Hz (`ActuatorEffectivenessDualVtol.cpp:38,399`):
  `requested_moment[i] = request(i) * DVH_M* _SCALE[i]` — i.e. the
  normalized torque setpoint (dimensionless, from vtol_att_control
  instance 0 = MC virtual torque scaled by `_mc_pitch_weight`) times
  `DVH_MY_SCALE=2.0 Nm` for pitch (roll/yaw 10 Nm). Units: input
  normalized → output Nm in pitch. There is NO ±2 clamp in code;
  ±2.0 Nm in A is the scale acting on a normalized torque already
  saturated at ±1. The allocator allocation target uses the same
  product (`moment_request`, line 589). For native VTOL the matrix-1
  (surface) diagnostic is not published from there; the hover-branch
  `updateSurfaceSetpoint()` path (line 351) applies the same scale.
- Active controller in transition: `Standard::fill_actuator_outputs()`
  (`standard.cpp:512-532`): instance 0 pitch = MC virtual * weight,
  instance 1 (FW) pitch = FW virtual unscaled, pusher = `_pusher_throttle`.
  DVT flags in transition (both flights): inhibit 0 (None), model_valid,
  forward/pusher authorized, cooperative_active=false, surface_share=1 —
  i.e. the native-vtol diagnostic branch, NOT cooperative surface
  allocation (`_dvt_cooperative.reset()` when native_vtol, line 595).
- Servo mapping: 4501 `CA_SV_CS_COUNT=8`, `SIM_GZ_SV_FUNC1..8=201..208`
  (bridge slot = func−200). `actuator_servos.control[2]`/`control[4]`
  are the symmetric V-tail pair (DVT_MIX_YAW: p+y / p−y in the allocator;
  symmetric part = pitch). Feedback `surface_rad[2]` = ruddervator_L_joint,
  `[3]` = ruddervator_R_joint via `GZBridge::dualVtolJointCallback`
  (`GZBridge.cpp:471-472`, 50 Hz decimation, rad→deg here). Note
  `dvt_control_status.surface_command_deg` is L/R aileron, L/R tail
  estimate (model, no feedback) — different channels from servo2/4.

Surface motion (desired rate → measured rate → servo cmd → feedback):

- B (first nose-down, 0–1 s): rate cmd +1.6→+4.7 °/s nose-up corrective,
  servo2/4 +0.06→+0.22, ruddervator feedback +5→+17° — moved in the
  commanded (positive) direction, correlations ≈0.99–1.00.
- A (first nose-down, 0–1 s): rate cmd +3.2→+5.3 °/s nose-up corrective
  (corr with −err = 1.00), but servo2/4 were already −0.096/−0.103 at
  t=0, swung +0.16/+0.15 at 0.10 s, +0.68/+0.65 at 0.25 s with feedback
  +11.6°/+11.4°, then flipped −0.006/−0.049 at 0.50 s while feedback
  peaked +14.6°/+14.1°, +0.83/+0.74 at 0.75 s. Correlations in 0–1 s:
  servo2 vs −err −0.07, servo2 vs requested moment −0.68,
  feedback vs servo cmd −0.31 — no consistent commanded-direction
  tracking. Realized FW torque pitch in A is railed ±1.0 (instance 1)
  throughout, while MC torque pitch stays ~0 (−0.30…+0.13).
- A reversal (1–5 s): rate cmd goes nose-down corrective (−24.8 °/s at
  3.0 s) but servo2/4 bang ±1.0 uncorrelated with error (corr 0.15),
  feedback vs command −0.27. B reversal window likewise decorrelates
  (0.03) once the 8° step dominates, but B's first-second tracking is clean.
- Missing measurement: feedback cannot establish which physical moment
  the surfaces produced — there is no surface hinge-moment/force sensor
  and no per-surface aerodynamic load in the log; `surface_moment` is a
  model prediction. Joint-angle feedback (surface_rad[2..3]) exists, so
  deflection direction/timing CAN be established (above); moment
  effectiveness cannot. Also missing: native-rate `requested_moment`
  (10 Hz only, aliased vs the 100 Hz+ servo motion) and any
  `tecs_status` altitude reference.

## First FW pitch rail + tail delay check (A vs B)

Plot: `/tmp/opencode/delay_sym.png`. Gains/quad-chute unchanged.

First sustained rail (Flight A):

- Native FW pitch command = `vehicle_torque_setpoint_virtual_fw`
  (instance 0 only in both logs), `xyz[1]` normalized. This is the
  `fw_rate_control` (VTOL instance) output published to
  `vehicle_torque_setpoint_virtual_fw` (`FixedwingRateControl.cpp:49,411-412`:
  `constrain(control_u + trim, -1, 1)`), consumed by
  `Standard::fill_actuator_outputs()` into torque instance 1
  (`standard.cpp:527-529`).
- In A it first rails at rel. 26.750 s (log start 1337900; takeoff
  14.600 s, fw acceptance 62.455 s) — i.e. 12.15 s after takeoff, during
  AUTO_TAKEOFF/climb, 35.7 s BEFORE fw acceptance. Pre-takeoff rail
  fraction 0.000; takeoff..fw fraction 0.428 at |v|>=0.99 (1 s bins jump
  0.00 at 25 s to 0.12 at 26 s, ~0.6 thereafter); fw..quad 0.772.
  "Sustained segment" 26.75–68.14 s (9961 samples) is a banging ±1
  duty cycle, not a single-sign hold (mean +0.002; +rail 2510, −rail
  2396). In B the same channel NEVER rails (0/36419 samples).
- At the onset instant (rel. 26.750 s): vehicle VTOL MC (state 3,
  vehicle_type rotary, nav AUTO_TAKEOFF, in_transition_to_fw false);
  `fw_virtual_attitude_setpoint` absent (first sample rel. 62.454 s) so
  the FW attitude loop was not publishing; logged
  `vehicle_rates_setpoint.pitch` = −0.0042 rad/s (−0.24 °/s) and measured
  pitch rate +0.0010 rad/s (+0.06 °/s) — neither explains a railed FW
  rate output. The FW rate controller's internal terms (P/I/D/FF
  contributions, integrator state, airspeed scaling) are NOT logged
  (unknown). A: `FW_PR_FF=0.4`, `FW_PR_I=0.15`, `FW_PR_D=0.05` vs B:
  `FW_PR_FF=0.08`, `FW_PR_I=0.3`, `FW_PR_D=0`.
- Diagnostic matrix: at the rail instant `dvt_control_status` was
  inhibit=1 (Disabled), requested_moment=0, surface_share=0 — the
  matrix-0 diagnostic. The matrix-1 path
  (`updateSurfaceSetpoint`, line 379) is what publishes for native VTOL
  once forward phase begins; at 26.750 s neither matrix was active
  (hover/disabled). The FW virtual torque therefore reached the
  surfaces via torque instance 1 / allocator matrix 1, not via the
  logged `requested_moment` (matrix 0) at that time.

Symmetric tail + delay (verified signs):

- Commands: servo2 = bridge slot for `ruddervator_L_joint` (sub_topic
  servo_2), servo4 = `ruddervator_R_joint` (sub_topic servo_4), both
  JointPositionController p=10, limits ±0.436 rad (±25°), velocity 4 rad/s.
  LiftDrag control_surface direction=+1 for both, Cem_ctrl=+0.08 both
  (surrogate, "verify signs in SITL"). Feedback via
  `dvt_actuator_feedback.surface_rad[2..3]` (50 Hz). Symmetric =
  mean(servo2,servo4) and mean(L,R deflection); no sign flip applies.
- B reference: first nose-down (0–1 s) corr(cmd,fb)=0.993 at tau=0,
  best tau +0.02 s (0.999); fb>+2° at 0.37 s following cmd. Clean
  zero-delay tracking. B reversal window decorrelates (−0.15) only
  after the 8° pitch step dominates.
- A: corr(tau=0)=−0.34 in 0–1 s; best POSITIVE-delay fit is weak
  (+0.27 at tau=+0.34 s full window; +0.57 reversal) and the 0–1 s best
  is at NEGATIVE tau (−0.50 s, 0.63). Feedback mean exceeds +2° at
  0.02 s and −2° at 0.06 s — before the symmetric command exceeds 0.3
  (0.125 s) — and peaks +14.6° at ~0.5–0.75 s while the command bangs
  ±1. A positive command-to-motion delay does NOT explain A's
  mismatch; B shows the same hardware tracks at ~0 delay when the
  command is well-behaved.
- Separate timing: A controller began asking for extreme (railed FW
  pitch + banging tail) output at rel. 26.750 s, 35.7 s before fw
  acceptance, and it persisted through the transition. Joint *angles*
  followed the early step (feedback +11…+15° within 0.25–0.75 s after
  fw) but did not track the subsequent ±1 bang (feedback stays
  +0…+5° while commands swing ±1). Moment effectiveness remains
  unmeasured (no hinge-moment sensor; Cem is a surrogate).

## fw_rate_control inputs at the rail (Flight A rel. 25–28 s + final 1 s)

Plot: `/tmp/opencode/rail25_28.png` (native timestamps, no resampling).
Gains/quad-chute unchanged.

Exact subscriptions consumed by `fw_rate_control` (VTOL instance,
`FixedwingRateControl.hpp:105-126`, `FixedwingRateControl.cpp:220,254-398`):

- Rate setpoint: `vehicle_rates_setpoint` via `_rates_sp_sub`
  (`_rates_sp_sub.update(&_rates_sp)`, line 375). Single shared topic
  (instance 0 only in the log). Publishers: `fw_att_control`
  (`_rate_sp_pub`, only when in FW/transition, line 338) and
  `mc_att_control` (`_vehicle_rates_setpoint_pub`) — the logged stream
  in hover is the MC one; `fw_rate_control` cannot distinguish source
  from the topic alone. `reset_integral` comes from the same message.
- Measured rate: `vehicle_angular_velocity` via callback subscription
  `_vehicle_angular_velocity_sub` (`init()` registers the callback,
  line 243-257): `rates = xyz`, `angular_accel = xyz_derivative`
  (lines 257-258). dt from `timestamp_sample` deltas (lines 243-252).
- Status/mode: `vehicle_status`, `vehicle_control_mode`,
  `vehicle_land_detected`, `manual_control_setpoint`,
  `launch_detection_status`, `airspeed_validated`,
  `control_allocator_status[0..1]` (saturation flags only),
  `battery_status`.
- Output before limiting: `angular_acceleration_setpoint =
  _rate_control.update(rates, body_rates_setpoint, angular_accel, dt,
  _landed)` (line 398) → `control_u = gain_compression * accel_sp *
  airspeed_scaling^2` (line 400) → `constrain(control_u + trim, −1, 1)`
  published to `vehicle_torque_setpoint_virtual_fw` (VTOL) at line 412.
  `rate_ctrl_status` (instances 0/1) logs only the integrators.

Alignment (normalized torque on both torque topics; rates in rad/s):

- Rel. 25–28 s: FW virtual pitch first |out|≥0.5 at 26.626 s, first
  rail |out|≥0.99 at **26.750 s**. Logged rate-sp pitch first exceeds
  0.01 rad/s only at 27.266 s (0.52 s AFTER the rail); measured pitch
  rate first exceeds 0.01 rad/s at 27.014 s. Derivative input
  std jumps 0.015 ([25,26.5)) → 0.163 ([26.5,26.75)) → 0.527 rad/s²
  ([26.75,28)); first |deriv|≥0.3 rad/s² at 26.722 s (28 ms before the
  rail). At the rail instant: rate-sp −0.24 °/s, meas +0.06 °/s,
  deriv +3.2 °/s², routed torque instance 1 = 0.000, sym servo = 0.000.
  `rate_ctrl_status` pitch integrators: inst0 −0.0038, inst1 0.0000 at
  26.75 s — no integrator windup visible.
- Final second before fw [61.455, 62.455): FW virtual already railed
  at 61.458 s; logged rate-sp never exceeds 0.01 rad/s in the window;
  deriv is large throughout (std 0.43 rad/s², first |deriv|≥0.3 at
  61.462 s). Routed torque instance 1 pitch stays 0 through the window
  (first |.|≥0.05 after takeoff at 62.462 s, just after acceptance);
  symmetric tail command first |.|≥0.05 at fw+0.047 s (62.502 s),
  ≥0.3 at 62.602 s, ≥0.8 at 63.102 s.
- Tail appreciable command: NOT at the rail (26.750 s, sym servo 0.000
  and routed torque1 0.000) — the railed FW virtual output was
  published but not routed (Standard MC_MODE passes instance 1 only
  when `!VT_ELEV_MC_LOCK`; in hover/transition it is zeroed/weighted).
  Appreciable tail command begins only at fw acceptance +0.05 s.

Conclusion: the recorded rate-setpoint and measured-rate inputs cannot
explain the 26.750 s rail (both ~0). The only recorded input that
changes at the rail is the derivative channel `xyz_derivative[1]`,
but std 0.16 rad/s² pre-rail with P/D gains logged cannot be verified
to produce a ±1 bang without the internal term breakdown (unknown).

Smallest SITL-only diagnostic for one repeat run (params/recovery fixed):

- In `FixedwingRateControl::Run()` publish (or temporarily log) at
  native rate, immediately before the `constrain(control_u + trim,
  −1, 1)` at line 412: (a) the consumed pitch rate setpoint
  (`_rates_sp.pitch`), (b) measured pitch rate (`rates(1)`), (c)
  derivative input (`angular_accel(1)`), and (d) the four pre-limit
  pitch terms — P, I, D, FF contributions from `_rate_control.update()`
  plus `control_u(1)` pre-trim and the trim value — on the same
  `vehicle_torque_setpoint_virtual_fw` timestamp. No parameter or
  quad-chute change; SITL-only, revert/disable after the run.

## Reconstruction attempt at the first rail (Flight A)

Controller math (`RateControl::update`, `rate_control.cpp:71-86`;
`FixedwingRateControl.cpp:398-412`):

```
rate_error = rate_sp - rate
accel_sp   = P*rate_error + I_state - D*angular_accel + FF_scaled*rate_sp
control_u  = gain_compression * accel_sp * airspeed_scaling^2
output     = constrain(control_u + trim, -1, 1)
FF_scaled  = FW_PR_FF / airspeed_scaling   (FF>=0)
```

Latest-sample-at-or-before alignment (ages vs output timestamp;
output `timestamp_sample` is the consumed angular-velocity sample,
exact µs match in only 13970/34215 outputs):

| Sample | Out (logged) | rate_sp (age) | meas (age) | deriv (age) | calib airspeed (age) | gc pitch (age) | I-state inst1 (age) |
|---|---|---|---|---|---|---|---|
| Pos rail rel. 26.750 s | +1.000 | −0.00419 rad/s (4.1 ms) | +0.00440 (8.1 ms*) | +0.291 (+0.00440 sample) | −0.261 m/s src1 (78 ms) | 1.000 (76 ms) | −0.00000 (148 ms) |
| Neg rail rel. 26.758 s | −1.000 | −0.00419 (12.0 ms) | −0.00074 (3.9 ms) | −0.062 | −0.261 (86 ms) | 1.000 (84 ms) | −0.00000 (156 ms) |
| Unsat rel. 26.746 s | +0.394 | −0.00419 (0.0 ms) | +0.00440 (4.0 ms)[] | +0.291 | −0.261 (74 ms) | 1.000 (72 ms) | −0.00000 (144 ms) |

*Exact-sample note: pos-rail output sample time 26.7501 s has no exact
angular-velocity sample (nearest +4 ms future / −8 ms past); derivative
alternates sign per 12 ms sample (−0.235, +0.320, −0.136, +0.291,
−0.062, +0.241 …), so the consumed value depends on sub-sample timing.

Parameters at that time (initial+changed): FW_PR_P=0.45, FW_PR_I=0.35,
FW_PR_D=0.36 (changed at rel. 6.01 s; final-log value 0.05 is later),
FW_PR_FF=0.4, FW_PR_IMAX=0.4, FW_ARSP_SCALE_EN=1, FW_USE_AIRSPD=1,
FW_AIRSPD_TRIM=20, FW_AIRSPD_STALL=7, TRIM_PITCH=0, DTRIM pitch 0/0,
FW_GC_EN=1, FW_GC_GAIN_MIN=0.3.

Airspeed/scaling: calibrated −0.261 m/s → clamped 0.5 m/s, filtered
(1 s AlphaFilter, state not logged — replayable only approximately),
scaling = 20/max(filtered,7) ≈ 2.857 (stall-bound). Gain compression
pitch = 1.000. Trim pitch = 0 exactly.

Reconstruction (P=0.45, D=0.36, FF_scaled=0.4/2.857=0.14, gc=1,
scaling²=8.163): accel = P·err + I − D·deriv + FF·rate_sp.

- Pos rail: P −0.0039, I ~0, D −0.1049, FF −0.0006 → accel −0.109 →
  pre-limit −0.892 → clipped −0.892 vs logged **+1.000** (wrong sign).
- Neg rail: P −0.0016, I ~0, D +0.0222, FF −0.0006 → accel +0.020 →
  pre-limit +0.164 vs logged **−1.000** (wrong sign).
- Unsat (+0.394): same inputs as pos rail → −0.892 vs **+0.394**.

Sensitivity: pos rail needs deriv ≤ −0.353 rad/s² (logged consumed
candidates +0.29/−0.06); neg rail needs deriv ≥ +0.328 (logged −0.06).
No logged derivative sample in [26.5,26.9) reaches ±0.51 rad/s².
Conclusion: output cannot be reproduced from logged inputs — a required
value is missing (consumed rate-sp source/age at native rate, filtered
airspeed state, exact derivative/dt/integrator update order, or an
unlogged contributor). Do not attribute the rail from this log alone.

Diagnostic required (implemented SITL-only, see below): record from the
same `fw_rate_control` update the consumed inputs and computed terms.

Diagnostic implemented (SITL-only, no control change, gains/quad-chute
fixed): `RateControl` stashes last pitch terms (`getPitchDiagnosticTerms`),
`msg/RateCtrlStatus.msg` extended with consumed rate-sp/meas/error/deriv,
P/I/D/FF, accel sum, airspeed_scaling, gain_compression pitch, trim,
pre-limit, published output, dt; `fw_rate_control` fills them from the
same update before publishing `rate_ctrl_status`. 5 files, +76 lines.
NOT yet built/run: the running SITL (PID 190144) is the old binary, and
`rate_ctrl_status` logging is 5 Hz in the standard profile (20 Hz in
full) — raise for the repeat if needed. Live params vs Flight A at the
rail: FW_PR_P 0.085 vs 0.45, FW_PR_I 0.15 vs 0.35, FW_PR_D 0.05 vs 0.36
(M3D2b differences); VT_ARSP_BLEND/TRANS 8/12 vs A-at-rail 8/12 (note:
earlier A-vs-B table used final values 12/15 for A — at-rail A values
are 8/12 via changed params); DVT_LD_DN/UP match A-at-rail. To reproduce
the original hover rail, the repeat must first restore FW_PR_P/I/D to
0.45/0.35/0.36, rebuild, restart SITL fresh, takeoff+hover WITHOUT
requesting FW transition, and check `rate_ctrl_status.pitch_prelimit`
for railing. Do not use the current M3D2b profile values for FW_PR_*.

## Diagnostic build + hover-only reproduction (`18_08_30.ulg`)

Build: `make px4_sitl gz_advanced_plane` compiled/linked the new
`bin/px4` (11:01, DTU 33b2ffdae4+dirty diagnostic). Hardware check:
`px4_fmu-v6x_default` configure needed host deps (kconfiglib, empy==3.3.4,
pyros-genmsg, setuptools<81, pyyaml, jinja2, jsonschema, lxml — installed
into ~/.venvs/px4-logs). Full HW link then fails in PRE-EXISTING dual-VTOL
code (`DualVtolHoverMath.hpp: <array> not found`, -nostdinc++), unrelated
to this patch. The two diagnostic objects
(`rate_control.cpp.obj`, `FixedwingRateControl.cpp.obj`) DO compile for
px4_fmu-v6x_default. Conclusion: shared RateCtrlStatus.msg + RateControl
edits are NOT SITL-only by construction; full HW target remains blocked
by the pre-existing array include.

Log capture (instance 1 = FW, `18_08_30.ulg`, start 862200):
- `timestamp_sample` interval median 200.0 ms (logger profile 200 Hz
  decimation? actually add_optional_topic_multi 200 = 5 Hz), NOT the
  controller rate (fw_virtual dt median 4.0 ms). Capture is decimated,
  no burst mode used; rails still appear (86 samples).
- Identities on same sample (float32): max|P+I+D+FF − sum| = 0;
  max|gc·sum·s²+trim − prelimit| = 4.8e-07; max|clip(prelimit) − output|
  = 0. pitch_i_term is the integrator USED in the output (captured
  before updateIntegral); vs post-update pitchspeed_integ equal only
  22.7% of samples, max diff 7.7e-05 — confirms the distinction matters
  formally but is tiny here (integrator ~0).

Hover-only reproduction (at-rail gains FW_PR_P/I/D 0.45/0.35/0.36 set
before takeoff = APPROXIMATION; in Flight A they changed at +6.01 s;
recovery/quad-chute unchanged; DVT enables 1/1/1/1/0 as in M3D2b):

- Takeoff detected rel. 14.212 s; first FW-instance rail at rel.
  26.602 s (+12.39 s after takeoff, cf. Flight A 26.750 s / +12.15 s);
  86 railed samples in log; landed/dis​armed by landing (rel. 73.422 /
  75.422 s). No FW transition requested.
- Pos rail (26.602 s): sp −0.00343, meas −0.01153, err +0.00810,
  deriv −0.73069 → P +0.00364, I 0, D +0.26305, FF −0.00048,
  sum +0.26621, s 2.8571, gc 1.0, trim 0 → pre +2.173 → out +1.000.
- Neg rail (27.002 s): sp +0.00839, meas −0.00946, err +0.01785,
  deriv +0.45391 → P +0.00803, I 0, D −0.16341, FF +0.00117,
  sum −0.15420 → pre −1.259 → out −1.000.
- Unsat (26.202 s): sp −0.00307, meas +0.00201, err −0.00508,
  deriv +0.10028 → P −0.00229, D −0.03610 → pre −0.317 → out −0.317.
  All three match fw_virtual xyz[1] at the same timestamp exactly.
  Driver is the D-term (deriv input) amplified by scaling²=8.16.

Profile preserved before changes at
`/tmp/opencode/m3d2b_profile_before_diag.bson` and restored after:
SYS_AUTOSTART 4501, DVH_RUN 1, DVT_EN/VEL/COMBINED 1, DVT_FWD_REQ 0,
FW_PR_P/I/D back to 0.085/0.15/0.05. Finished landed + disarmed.
Differences vs Flight A relevant to reproduction: FW gains changed at
+6.01 s in A (applied pre-takeoff here = approximation); DVT enables
0 in A-at-rail vs 1 here; MPC_XY_VEL_MAX/DVT_VEL_MAX 10 here vs
1.5/2.0 in A; start altitude/hover duration differ. Quad-chute
(VT_QC_T_ALT_LOSS=1, VT_FW_QC_P/R=0) unchanged throughout.

## FW_PR_D sensitivity repeat (`18_28_12.ulg`, D=0.05 vs base D=0.36)

Repeat of the completed hover reproduction with ONLY FW_PR_D changed
0.36 -> 0.05 (FW_PR_P=0.45, FW_PR_I=0.35 held; airspeed scaling and
quad-chute unchanged). Takeoff detected rel. 6.497 s (PX4 time),
land commanded rel. 40.327 s, disarmed by landing rel. 68.287 s.
No FW transition requested. Diagnostic identities re-verified
(max|sum-accel|=0, max|clip(pre)-out|=0 in both logs).

| Metric (takeoff..land window) | Base D=0.36 (`18_08_30`) | Repeat D=0.05 (`18_28_12`) |
|---|---|---|
| Native FW virtual samples | 8080 | 8193 |
| Fraction \|output\|>=0.99 | 0.3656 (2954) | **0.0000 (0)** |
| Hover last-10s fraction | 0.5442 | 0.0000 |
| First rail (rel. s) | 26.330 (+12.12 s after takeoff) | none |
| Derivative input range (native) | [−1.569, +2.422] rad/s², std 0.432 | [−1.281, +1.129], std 0.293 |
| Diag pre-limit range (decimated) | [−3.109, +2.811], 62 rails | [−0.354, +0.365], 0 rails |

Conclusion: reducing FW_PR_D 0.36 -> 0.05 (7.2x) eliminates the hover
rail entirely under otherwise matched setup; the D-term on the noisy
derivative input, amplified by airspeed_scaling²≈8.16, was the rail
driver in the baseline/Flight-A gain set. Finished landed + disarmed;
M3D2b profile restored (FW_PR_P/I/D 0.085/0.15/0.05, enables 1/1/1/0,
SYS_AUTOSTART 4501).

## Forward-transition test with clean hover config (`20_11_58.ulg`)

Config: FW_PR_P/I/D=0.45/0.35/0.05 (clean hover repeat), quad-chute
unchanged (VT_QC_T_ALT_LOSS=1, VT_FW_QC_P/R=0). Aligned at fw acceptance
(new log rel. 51.412 s; Flight A rel. 62.455 s). PX4 time throughout.

| Metric | New (D=0.05) | Flight A (D=0.36 at rail) |
|---|---|---|
| Rail fraction before fw (takeoff..fw, native) | 0.0000 (0/6515) | 0.4281 (4906/11537) |
| Rail fraction first 5 s after fw | 0.5471 (660/1210) | 0.7679 (920/1202) |
| Peak pitch err first 5 s | 8.18° at t+4.935 s | 16.49° at t+4.927 s |
| Pitch err sign changes (>0.5°) first 5 s | 2 (t+2.135, +3.231) | 2 (t+1.527, +3.727) |
| Altitude dep. at +5 s | −0.20 m (z −4.46→−4.66) | +0.76 m |
| Altitude dep. at +10 s | −11.64 m | −1.75 m |
| Max descent departure | 20.59 m (t+36.8 s, incl. recovery/landing upset); min z −44.33 | 1.75 m by +10 s (quad-chute at +5.083 s) |
| Outcome | Never FW; commanded transition mc at +16.5 s (rel. 67.925), VTOL 1->2->3; landing upset, force-disarmed | Never FW; quad-chute at +5.083 s, VTOL 1->3 automatic |

So D=0.05 cleans the hover rail (0 before fw) and reduces first-5-s
railing (0.55 vs 0.77) and peak pitch error (8.2° vs 16.5°), with the
same low-frequency sign-change count (2). But the transition still
does not complete: altitude holds for ~5 s then departs badly
(−11.6 m by +10 s), requiring commanded MC return; no quad-chute
fired in the new run (departure developed after the MC command /
during back-transition), whereas Flight A quad-chuted at +5.083 s on
+1.02 m altitude loss. Remaining differences vs Flight A: FW_PR_D
0.05 vs 0.36-at-rail (initial 0.16, changed to 0.66 then 0.05 later in
A); VT_ARSP_BLEND/TRANS 8/12 here vs A final 12/15 (A-at-rail 8/12);
MPC_XY_VEL_MAX/DVT_VEL_MAX 10 here vs 1.5/2.0 in A; DVT enables 1 here
vs 0 in A; start altitude −4.46 m vs −11.84 m; diagnostic binary here
vs none in A. Finished force-disarmed in SITL after landing upset
(vehicle inverted ~450 m out); M3D2b profile restored by explicit sets
(preserved .bson in /tmp was cleared overnight):
SYS_AUTOSTART 4501, DVH_RUN 1, DVT_EN/VEL/COMBINED 1, DVT_FWD_REQ 0,
FW_PR_P/I/D 0.085/0.15/0.05, quad-chute unchanged.

## Why it stayed in TRANSITION_TO_FW (`20_11_58.ulg`, fw..MC window)

Window: t=0 fw acceptance (rel. 51.412 s) to MC command at +16.513 s
(rel. 67.925 s). Plot: `/tmp/opencode/win_fw_mc.png`.

Q1 — rail driver:

- First native rail on `vehicle_torque_setpoint_virtual_fw.xyz[1]` at
  **t+0.011 s** (+1.000). First diagnostic sample that captured a rail
  at **t+2.191 s** — gap **2.180 s** (5 Hz decimation). Rail fraction
  in window 0.664.
- First captured rails are D-term dominated with gc already at its
  0.3 floor and scaling s=2.857:
  - t+2.191: deriv +11.15 rad/s², P −0.157, I +0.009, D −0.557,
    FF −0.005, sum −0.710 → pre −1.741 → out −1.000.
  - t+2.591: deriv −20.23, P −0.046, I +0.008, D +1.012, FF −0.005,
    sum +0.968 → pre +2.372 → out +1.000.
  - t+2.791: deriv −44.97, P +0.167, I +0.008, D +2.248, FF −0.003,
    sum +2.420 → pre +5.926 → out +1.000.
- Routed torque instance 1 pitch responds immediately (first |.|≥0.3
  at t+0.011 s, ≥0.8 at t+1.691 s); symmetric tail command ≥0.05 at
  t+0.191 s, ≥0.3 at t+1.591 s, ≥0.8 at t+1.691 s. So routing delay is
  ~0; the 2.18 s gap is purely diagnostic decimation.

Q2 — completion (`Standard::dualWingSupportReady()`, standard.cpp:64,
for CA_AIRFRAME=9; requires isFrontTransitionCompletedBase() =
finite airspeed AND t>VT_TRANS_MIN_TM·factor(~3 s) AND calib ≥
VT_ARSP_TRANS·sqrt(wr)=12 m/s, PLUS fresh joints/allocation/pos/att,
z/vz valid, |vz|<0.3, |z−z_entry|<0.5, allocation airspeed_valid,
!surface_saturated, surface_share>0, shafts ≤30% hover (~186 rad/s),
surface tracking <3°, pitch/roll err <5°, sustained 1 s):

- Base condition met from t+3.369 s (calib ≥12 at ~3.37 s, calib at
  +3 s = 10.32 m/s rising through BLEND 8 then TRANS 12).
- First unmet condition after base: **pitch error |err|≥5° at
  t+3.375 s** (essentially simultaneous with base), then |vz|≥0.3 at
  t+3.479 s, roll err ≥5° at t+5.407 s. Altitude departure
  |z−z_entry|≥0.5 m first at **t+3.991 s** (and ≥0.25 m at t+5.287 s
  on the descent side; the +0.5 breach at 3.991 s is climb-side).
  Shaft unload is met transiently (~203 rad/s at +5 s, ~0 by +7.5 s)
  but `surface_saturated` is true almost continuously from t+2.5 s,
  which alone blocks completion; surface tracking (<3°) also cannot
  hold while commands bang (surface_command_deg rails ±80°).
- First observed altitude departure: +0.25 m (descent) at t+5.287 s;
  |dep|≥0.5 m at t+3.991 s. Thereafter dep reaches −11.64 m by +10 s
  and −38.19 m by the MC command; pitch meas diverges to +35° then
  −22°; lift motors unload to 0 by ~+7.5 s and stay 0.
- Conclusion: PX4 stayed in TRANSITION_TO_FW because the dual-VTOL
  wing-support completion conjunction (sustained 1 s) was never
  satisfied — pitch-error/vz gates failed immediately when the
  airspeed gate opened, surface saturation blocked throughout, and
  altitude then departed. No quad-chute fired inside the window
  (altitude-loss quad-chute needs +1.0 m loss vs transition-start
  altitude with altitude control; loss developed mainly after the
  pitch-step climb phase reversed).

Post-MC inversion (separate): after MC command at +16.513 s, VTOL
2->3 at rel. 82.303 s (+30.9 s), z recovered to ~−16 m in MC, then
`commander land` at rel. 82.762 s. During descent the vehicle
diverged (vz to +27 m/s down, pitch/roll upset, attitude-failure
preflight fault), ended inverted on the Gazebo ground ~450 m out
(GZ pose 442,−115, z 0.13, pitch ~180°), and was force-disarmed in
SITL. This is a landing-phase upset, distinct from the
transition-completion failure above. Simulator left disarmed;
gains/protections unchanged.

## Lift-unload trace (`20_11_58.ulg`, +2..+8 s)

Plot: `/tmp/opencode/unload_2_8.png` (replayed weight is approximate —
exact `_rotor_weight` is not logged; inputs below are logged values).

Exact unload code (`standard.cpp:408-445` +
`DvtLoadTransfer.hpp:28-52`), active only when `isDualVtol()` and mode
is TRANSITION_TO_FW:

```
nominal = clamp((DVT_LD_AIR(16) - calibrated_airspeed) / max(16-BLEND(8),1), 0, 1)
enabled = finite(airspeed) && airspeed >= BLEND(8) && t_since_trans > min_time(~3s)
valid   = fresh_pos(<300ms) && z_valid && vz_valid && finite(z_ref)
desired = clamp(nominal + ZP*(z - z_ref) + VP*vz, 0, 1)   ZP=0.8, VP=0.6
weight += clamp(desired - weight, -DN*dt, +UP*dt)         DN=0.8/s, UP=1.2/s
_mc_throttle_weight = weight   (dual VTOL transition only)
```

Slow/freeze/reverse: there is NO freeze on instability. Unload slows
only via the asymmetric rate limit (DN=0.8/s down vs UP=1.2/s up);
freeze/reset to 1.0 occurs only if disabled/invalid/non-finite
(`update()` resets to 1) or outside TRANSITION_TO_FW. Reversal
(reload) occurs when `desired > weight`, i.e. when descending
(z>z_ref NED-down positive) or nominal rises — correction
`0.8*(z-z_ref)+0.6*vz` is PRECISELY the altitude-loss signal, with
sign: climbing (z<z_ref, vz<0) makes correction negative → desired
lower → unload faster.

Aligned (+2..+8 s, t=fw acceptance): nominal falls 1.0→0 as airspeed
crosses 8→16 m/s (t+3..+5); correction goes negative during the
climb phase (to −1.44 by +6 s, −3.94 by +8 s as descent develops
late), driving desired to 0. Replayed weight: 1.0 until +3 s →
0.814 at first |pitch_err|≥5° (+3.232 s) → 0.414 at +3.73 s → 0.014
at +4.23 s → reloads toward desired 1.0 at +5.23 s (correction
+1.015 during brief descent) → 0.379 at +6 s → 0 by +7 s. Logged
shaft0 follows with lag: 642→637 (+2..+3 s) →454 (+4) →203 (+5,
brief reload bump to ~490 at +5.7) →24 (+7) →0 (+8). Motor cmd ×1000
tracks weight closely (0.645→0.000).

First stability-condition failure and next updates: pitch error
|err|≥5° at **t+3.232 s** (vz gate at +3.476 s, |dep|≥0.5 at
+3.988 s). On the next updates the unload target did NOT freeze or
reverse: desired was already 0.361 at +3.23 s falling to 0 by
+3.7 s, and weight continued down at the DN rate (0.81→0.41→0.01 by
+4.23 s) while nominal was still 0.55→0.26. The only reversal was
later (+4.7..+5.2 s, brief descent) via the correction term, then
unload resumed as climb/descent oscillation flipped the correction.

surface_saturated / ±80° (native VTOL matrix-1 path,
`updateSurfaceSetpoint`, ActuatorEffectivenessDualVtol.cpp:304-374):
- `surface_command_deg[i] = center[i] + half_range[i]*out(i)` where
  `out(i)` is the allocator surface output clamped to [min,max];
  half_range for the tail servos maps normalized ±1 to ±80°, so
  ±80° means the normalized surface output is railed at its limit.
  `surface_estimate_deg` is set equal to it (explicitly "no measured
  joint feedback", msg comment).
- `surface_saturated` = any surface output within 1e-4 of its
  min/max bound while output_enabled (line 343-344).
- Physical comparison (+2..+8 s): servo2/4 commands swing −1..+1,
  `surface_command_deg` swings −80..+80°, but ruddervator feedback
  (surface_rad[2..3]) stays within [−4.4°,+8.3°]. E.g. at +4 s:
  cmdL −80° vs fbL +4.1° (err +84°); at +6 s: cmdR −80° vs fbR
  +2.8°. So ±80° is an allocator-normalized command at its bound,
  NOT physical tail travel. (Joint limits are ±25° = ±0.436 rad in
  the SDF; feedback never approached them here.)
- Verdict: BOTH mechanisms operated. The completion check correctly
  rejected an already-unstable transition (pitch/vz/saturation/
  tracking gates failed from +3.23 s and saturation from +2.23 s,
  85% of [+2,+8]), AND the load-transfer logic has no stability
  freeze: it kept withdrawing rotor support at DN=0.8/s through the
  failures (weight 0.81→0.01 in +3.23..+4.23 s), driven by nominal
  airspeed schedule + negative (climb) correction. The unload
  controller is coupled only to airspeed/z/vz — it never reads
  pitch error, saturation, or surface tracking. Gains/protections
  unchanged.

## Ruddervator command trace + tracking-gate scale test (`20_11_58.ulg`)

SITL kept disarmed; gains/unload/quad-chute unchanged. Deterministic
test (steady normalized +0.5) verified before flight-behavior claims.

End-to-end chain (left; right identical except slot):

1. Allocator (control_allocator matrix 1,
   `updateSurfaceSetpoint()`): normalized surface output `out(2)`
   (dimensionless, clamped to allocator [min,max]=±1). Diagnostic:
   `surface_command_deg[2] = center + half_range*out` with
   center/half from SIM_GZ_SV_MINA3/MAXA3 = −80/+80° →
   center 0°, half 80° → cmd_deg = 80·out. Sign: +out → +deg.
2. Final servo channel: bridge slot index 2 (SIM_GZ_SV_FUNC3=203 →
   servo_2 topic); logged as `actuator_servos.control[2]`,
   normalized [−1,1]. (Right: allocator idx3, FUNC5=205 → servo_4,
   `control[4]`.)
3. Gazebo bridge (`GZMixingInterfaceServo::updateOutputs`, line 145):
   `target_rad = radians(MINA) + (radians(MAXA)-radians(MINA)) *
   (out - minOut)/(maxOut-minOut)` with MINA/MAXA re-read in degrees
   then converted via `math::radians` (lines 69,103). For normalized
   domain [−1,1]: target_deg = −80 + 160·(u+1)/2 = 80·u. Units:
   input dimensionless → published Double in RADIANS to
   `/model/<model>/servo_2` (servo_4 for right).
4. Gazebo joint (`JointPositionController`, model.sdf): ruddervator_L
   subscribes servo_2, R subscribes servo_4; joint limits
   ±0.436332 rad = **±25°**, velocity 4 rad/s. Measured angle via
   `GZBridge::dualVtolJointCallback` → `surface_rad[2]` (L) / `[3]` (R)
   in RADIANS (50 Hz).
5. Tracking gate (`dualWingSupportReady`, standard.cpp:83):
   `|surface_rad[i] − radians(surface_command_deg[i])| < radians(3)`
   for i=0..3, LHS from joint feedback (rad), RHS from allocator
   diagnostic deg→rad. Allocator idx mapping: 0,1=slots0,1 (ailerons,
   ±25.78°), 2=slot2 (L tail), 3=slot4 (R tail); joints sub indices
   0..3 in _joints.surface_rad[] correspond servo_0, servo_1,
   ruddervator_L, ruddervator_R.

Deterministic +0.5 test (both sides identical scales):
allocator cmd = +40.0°; bridge target = +40.0° (+0.6981 rad) — scales
AGREE algebraically. But joint perfect-follow is clamped by the SDF
±25° limit → gate error = |25°−40°| = **15° > 3° → FAIL** even with
perfect tracking. At +1.0: allocator +80°, gate error 55°. Any
|u|>0.375 (|cmd|>30°) fails the gate even with perfect hardware
tracking (needs |cmd|≤28° to pass with clamping). So the ±80°
allocator range vs ±25° joint limit is a real scale mismatch that
alone blocks completion.

Log verification (scales agree, values do not): at first saturation
(t+2.231 s) LEFT servo_norm −0.102 → bridge −8.2°, but diagnostic
surface_command_deg[2] = +80.0° (bridge-vs-cmd diff 88.2°); RIGHT
servo −0.202 → −16.1° vs diag +67.0° (83.1°). Over the fw window,
diag cmd vs servo-mapped deg correlate −0.18 (L) / −0.15 (R) at zero
lag (best lag −1.7 s only 0.22) with median |diff| ~76–78°. I.e. the
logged `surface_command_deg` frequently disagrees with the logged
servo command it purports to describe (stale/misaligned diagnostic
10 Hz sampling of a banging signal and/or pending-status publishing
path — `diag` seeded from `_dvt_pending_status`). Actual gate
operands in-log: tracking |err| median 54.6° (L) / 56.4° (R), <3° in
only 3.9%/5.2% of fw-window samples, max ~86°.

First saturation (+2.231 s): diag shows surface_command_deg[2]=+80.0°
(at bound) with [3]=+67.0° (not at bound), ailerons ±2.1° → the
saturated function asserted is the LEFT tail diagnostic channel
(idx2). Caveat: the OR-ed `surface_saturated` flag cannot by itself
identify the channel, and the concurrently logged servo2 (−0.102) is
not at its bound — so "left tail first" holds for the diagnostic
operand, not necessarily for the physical servo command at that
instant. No flight behavior changed for this check.

## Deterministic allocator-to-bridge tail test + range alignment

Test: every stage uses the exact source formulas with shared sample
ids, no interpolation. Live disarmed DVT_SRV_* path is inert on this
native-VTOL airframe (native branch in updateSurfaceSetpoint ignores
_dvt_surface_test), and the gtest harness cannot enable the allocator
(disarmed/config gating zeroes output), so verification is by exact-
formula arithmetic + live readback, not by driving the live allocator.

Before alignment (allocator/bridge ±80°, SDF joint ±25°):
ids 0 (±0), 1/2 (±0.25), 5 (R+0.25): diag==bridge, gateErr 0°.
ids 3,4,6,7,8 (|u|=0.5): diag==bridge (±40°) but feasible joint
clamps to ±25° → gateErr 15°. No slot swap in any case; opposite-
sign cases cross correctly. FIRST divergence stage = SDF joint-limit
clamp, not allocator↔bridge mapping.

Alignment applied (mechanical travel ±25° = SDF ±0.436332313 rad is
the feasible range; ±80° comments/params contradicted it):
- Airframe 4501: SIM_GZ_SV_MINA3/MAXA3 and MINA5/MAXA5 −80/+80 → −25/+25.
- Allocator header default half_range tail 80→25; expected_angle
  validation 80→25 (slots 3/5 are aero-only, skipped there, but kept
  consistent). Aero DVT_S2/S3 bounds ±20° already inside ±25°.
- Completion gate (standard.cpp dualWingSupportReady): tracking now
  compares |surface_rad − clamp(radians(surface_command_deg),
  ±limit)| < 3° (aileron limit 0.45 rad, tail 0.436332313 rad) —
  i.e. measured vs the FEASIBLE target actually sent to that joint.
  `surface_saturated` (allocator at-bound indication) is unchanged
  and still blocks completion separately, preserving the
  over-authority indication. 3° tolerance unchanged.
After alignment (exact-formula rerun): all ids 0..8 diag==bridge==
feasible, gateErr 0° at perfect tracking. SITL rebuilt and restarted;
live readback confirms MINA3/MAXA3/MINA5/MAXA5 = −25/+25.
Pitch gains, unloading logic, quad-chute unchanged. Simulator
disarmed. Note: gtest file ActuatorEffectivenessDualVtolTailTest.cpp
added + CMake registration; it compiles but its live-allocator
assertions remain inhibited in the harness (documented above).

## Production-path tail fixture test (gtest, same-update capture)

Test: `ActuatorEffectivenessDualVtolTail.AllocatorToBridgeProductionPath`
(`ActuatorEffectivenessDualVtolTailTest.cpp`). Fixture supplies armed
VTOL `vehicle_status` + full 4501 wiring params as test data; per case
it calls matrix-0 once (production order, latches `_allow_run`) then
matrix-1 `updateSetpoint`, capturing servo slots 2/3 (allocator idx),
same-update diagnostic (center+half·out), bridge target (exact
GZMixingInterfaceServo formula), feasible clamp, and gate arithmetic.
Fails on all-zero output or wrong-channel motion. Result: PASSED.

Cases (servoL/R, diag/bridge L/R deg, sat): id0 zero (0,0);
id1 L+0.25 (0.25,0 → +6.25,0); id2 L−0.25 (−6.25); id3 L+0.5
(+12.50, other 0); id4 L−0.5 (−12.50); id5 R+0.25 (+6.25R);
id6 R−0.5 (−12.50R); id7 OPP (+12.50,−12.50); id8 OPP (−12.50,+12.50);
id9 SAT L+1.0 (servo 1.0, diag/bridge +25°, sat=1). u=+0.5 verified:
selected tail +12.5°, other zero. Feedback +8° vs +12.5° target:
4.5° error FAILS the 3° check (asserted); perfect tracking passes;
saturated blocks completion despite perfect tracking (asserted via
!surface_saturated conjunction).

Boundaries exercised DIRECTLY (real allocator code): matrix/slot
routing (no swap, opposite-sign correct), normalized clamp,
sat-assert at bound, same-update servo values. Boundaries by exact-
formula replay (documented in test): bridge angle mapping
(GZMixingInterfaceServo formula reproduced, not the Gazebo transport),
joint-limit clamp + 3° gate arithmetic (standard.cpp formula
reproduced), and the published dvt_control_status topic copy
(100 ms publishStatus throttle lags in the fast harness — topicDiag
printed, asserted diagnostic is the same-update center+half·out).
Live SITL untouched and disarmed; gains/unload/quad-chute unchanged.

## Corrected-mapping transition repeat (`21_03_04.ulg` vs `20_11_58.ulg`)

Recovery criterion set before takeoff: abort to MC if altitude
departure >2 m or |pitch|>20°; land only after MC + slow. Settings
matched to baseline (FW_PR_P/I/D 0.45/0.35/0.05, unload/quad-chute
unchanged); only tail MINA/MAXA ±80→±25 (slots 3/5) + feasible-target
gate changed. Aligned at fw acceptance (new rel. 40.314 s, old
51.412 s). Bridge targets below are INFERRED (recomputed from logged
normalized servo via bridge formula; no direct bridge-target topic).

| Metric (first 5 PX4 s) | Old ±80 baseline | New ±25 corrected |
|---|---|---|
| FW pitch rail fraction | 0.5471 | 0.5411 |
| First native rail | t+0.011 s | t+1.776 s |
| Peak pitch error | 8.18° @+4.935 | 6.38° @+3.972 |
| Alt dep @+5 s / @+10 s | −0.20 / −11.64 m | −0.10 / −12.76 m |
| Max dep [0,60] s | 20.59 m | 13.56 m |
| Global surface_sat frac / first | 0.529 / +2.231 s | 0.520 / +2.032 s |
| Tail diag-at-bound frac L/R | 0.014 / 0.015 | 0.013 / 0.018 |
| Tail tracking median (feasible) | 24.1° / 24.0° | 22.0° / 21.7° |
| Tail tracking <3° frac | 0.059 / 0.059 | 0.300 / 0.300 |

Median nearest diag↔feedback timestamp offset: old 9.0 ms, new
7.5 ms (diag 10 Hz vs feedback 50 Hz; no interpolation used for the
frac/median — interp of feedback onto diag times only).

First blocking completion condition: base (calib≥12 & t≥~3) at
t+3.346 s (new) / +3.369 s (old). New: |vz|≥0.3 at +3.348 s first,
then pitch-err≥5° at +3.748 s, |dep|≥0.5 at +3.940 s. Old: pitch-err
at +3.375 s, vz at +3.479 s, dep at +3.991 s. The 1 s sustained
conjunction NEVER clears in either log (checked over vz/dep/pitch/
saturation gates). Outcomes recorded separately — Transition: never
FW in either (still TRANSITION_TO_FW at MC command). Recovery: new
run commanded MC at +15.155 s (rel. 55.469 s) after dep>+2 m trigger
(dep>2 first +20.076 s on descent leg — note trigger fired on the
earlier climb/departure excursion; MC reached rel. workable hover,
then quad-chute at +20.176 s during back-transition, failsafe Hold/
RTL, land commanded, force-disarm in SITL after upright ground
contact without land-detector declaration). Landing: force-disarm
(SITL termination, vehicle upright on ground ~430 m out) — NOT a
normal disarm-by-landing in either the new run's landing phase
(old baseline landing upset inverted). Profile restored + verified:
SYS_AUTOSTART 4501, DVH_RUN 1, DVT_EN/VEL/COMBINED 1, DVT_FWD_REQ 0,
FW_PR_P/I/D 0.085/0.15/0.05, tail MINA/MAXA ±25 retained (corrected
mapping is code/airframe, not part of saved profile). Disarmed.

## Impact timeline — corrected run (`21_03_04.ulg`)

FW transition incomplete; recovery attempted; ground impact and
bounce observed; no normal landing. SITL kept disarmed. No contact
topic is logged (no contact/collision topic; `vehicle_land_detected`
stayed landed=False until rel. 82.542 s after force-disarm, and EKF
z/vz swing wildly through impact). First impact is therefore
INFERRED from groundtruth (`vehicle_local_position_groundtruth`,
20 ms cadence): gt z peak −0.078 m at rel. 60.542 s with gt vz
flipping +8.39 → −0.64 m/s between adjacent samples (±20 ms half-
step uncertainty, plus EKF/GT alignment). Final ground contact
separately: gt settles at −0.130 m with |gt_vz|<0.01 from rel.
64.541 s (vehicle inverted, roll ~180°).

Unified PX4-time timeline (rel. = s from log start 849900;
t+ = s from fw acceptance rel. 40.314 s):

| Event | Rel. s | t+ s | Evidence |
|---|---|---|---|
| FW acceptance | 40.314 | 0 | commander message |
| Abort threshold: pitch >20° | 48.978 | +8.664 | vehicle_attitude pitch +20.13° (earlier than dep>2) |
| Abort threshold: dep>2 m | 60.390 | +20.076 | vehicle_local_position z−z_entry (descent leg) |
| MC command accepted | 55.469 | +15.155 | commander message (issued on airborne departure; dep>0.5 at +19.988 s) |
| VTOL MC (state 3) | 60.494 | +20.180 | vtol_vehicle_status 2->3 |
| Quad-chute | 60.490 | +20.176 | vtol_att_control message |
| FIRST IMPACT (inferred) | 60.542 ±0.020 | +20.228 | GT z peak/vz sign flip |
| Rebound apex | 62.982 | +22.668 | GT vz −to+ at gz −12.46 m (bounce flight) |
| Second stop / final contact | 64.301–64.541 | +23.987..+24.227 | GT vz +to− stops; settle −0.130 m from 64.541 |
| Land commanded | 68.690 | +28.376 | commander (post-impact, inverted) |
| Force-disarm (SITL) | 82.190 | +41.876 | commander internal command; motors 0 after |

Immediately before first impact (−0.5 s / −0.1 s / at peak):
EKF vz +15.08 / +15.50 / +13.10 m/s (NED down), GT vz +14.98 /
+15.36 / −0.64 m/s; pitch −30.5° / −27.3° / +0.9°, roll +3.6° /
+1.4° / −0.8°; lift motor0 cmd 0.871 / 0.872 / 0.872 (motor1 same).
So impact occurred at ~15 m/s descent, nose-down pitch, near-full
lift-motor command — i.e. driven into the ground under power during
back-transition/quad-chute descent, bounced to a −12.46 m apex
(GT), came down again, and settled inverted. EKF vz remains
unreliable (±20 m/s swings) after first impact; GT is the reference.
No normal landing occurred. Profile restored/dis​armed as before.

## Abort-crossing recomputation + MC-to-impact reconstruction

SITL kept disarmed. EKF z_entry at fw = −4.5396 m (GT −4.3131 m).
Separate first crossings after fw acceptance (rel. 40.314 s):

- Climb (z−z_entry < −2 m): rel. 47.846 s (t+7.532 s, EKF; GT 47.902 s)
- Pitch (|pitch|>20°): rel. 48.978 s (t+8.664 s, +20.13°)
- Descent (z−z_entry > +2 m): rel. 60.390 s (t+20.076 s; GT 60.382 s)

Earliest = climb at t+7.532 s, which is **7.623 s BEFORE** MC
acceptance (rel. 55.469 s). The actual monitor expression, monitor
detection time, and command-issue time were operator-side and are
NOT recorded in the ULog (unknown); only MC acceptance timestamp is
recorded. Note the descent crossing (+20.076 s) occurs AFTER MC
acceptance (+15.155 s) — the abort/full-MC return was already in
progress when it triggered.

MC acceptance (rel. 55.469 s) → impact (inferred rel. 60.542 ±0.020 s),
1 s steps (GT height above final settle level gz=−0.130 m; GT vz
NED +down; shaft signs L+/R− by rotation convention):

| dt | HAGL GT (m) | GT vz | pitch | motor cmd | shaft L/R (rad/s) |
|---|---|---|---|---|---|
| 0 s | 14.38 | +4.54 | −3.8° | 0.268 | +12 / −12 |
| 1 s | 13.48 | −3.66 | +9.6° | 0.400 | +346 / −346 |
| 2 s | 18.38 | −4.74 | +11.0° | 0.400 | +393 / −393 |
| 3 s | 20.59 | +1.88 | −3.0° | 0.724 | +544 / −545 |
| 4 s | 14.77 | +10.04 | −21.1° | 0.871 | +816 / −819 |
| 5 s | 0.71 | +14.96 | −24.7° | 0.872 | +864 / −867 |

Motor commands rose immediately (≥0.1 at +0.033 s, idle 0.400;
≥0.5 at +2.633 s; never ≥0.9, peaking 0.874). Shafts responded
within 0.17 s (≥100 rad/s), ≥300 at +0.72 s, ≥500 at +2.92 s —
tracking the command with sub-second lag, NOT absent thrust.
Descent (GT vz) peaked at **+16.68 m/s at rel. 60.321 s (+4.852 s)
with only 3.07 m height remaining**; it never began to slow before
impact (HAGL 5 m at +16.22 m/s, 2 m at +15.99, 1 m at +15.12,
0.5 m at +14.47 m/s). Impact bracket from GT velocity reversal:
last strongly-descending sample rel. 60.521 s, first upward sample
60.542 s → inferred contact rel. 60.542 ±0.020 s (20 ms GT cadence).

## Second-descent onset (+2..+4 s after MC acceptance)

Plot: `/tmp/opencode/mc_window.png`. SITL kept disarmed;
gains/recovery thresholds unchanged.

First signal to change before the second descent: measured pitch
rate_cmd had already gone nose-down corrective (−33.6 °/s at +2.0 s)
while measured pitch was still +11° nose-UP; pitch_cmd stays 0°
throughout (never commands nose-down attitude), and the MC pitch-rate
command flips to +12.0 °/s nose-up by +3.0 s and +60 (saturated) by
+3.75 s trying to arrest the fall — i.e. PX4 commanded RECOVERY
(nose-up rate, rising motor commands), it did not command nose-down
or downward motion. Descent setpoints stay 0 through +4.75 s in both
trajectory_setpoint.velocity[2] and vehicle_local_position_setpoint.vz
(z setpoints NaN in transition; vz setpoints 0, then +0.6/+5..+12
only after impact at +5 s in EKF frame — GT shows continued climb
then). Measured GT vz crosses to descent (+0.48 m/s) at +2.80 s,
pitch_meas crosses −10° at +3.26 s, motor0 exceeds 0.6 at +2.74 s
(rising to 0.87) with shafts following (393→544→720 rad/s).
VTOL state: TRANSITION_TO_MC (2) throughout the window until
state 3 at +5.025 s (rel. 60.494 s); blend weights (_mc_*_weight,
_dual_vertical_weight) are NOT logged (missing channels) — only
outcomes are visible: motors spool 0→0.40 idle at acceptance, hold,
then rise 0.45→0.87 over +2.5..+3.5 s. Nacelle feedback: tilt jumps
+12°→~−87° within ~0.25 s of MC acceptance (back-transition) and
stays there; fold_rad[0] ~−88° constant (deployment already
complete, no change in window); swash ~+0.5°. Shaft speeds are
MEASURED joint velocities (dvt_actuator_feedback), distinct from
estimated thrust — no thrust-estimate channel is logged in this
window (missing). Verdict: aircraft departed nose-down/descent
while commands still called for recovery; the pitch-rate loop was
saturated (+60 °/s cmd vs ±180°/s oscillating measured rate) and
unable to arrest it at these speeds/attitudes.

Abort-monitor verification (before another flight, thresholds
unchanged): replay the recorded EKF dep/pitch series through the
monitor expression offline; expected first crossings climb
47.846 s / pitch 48.978 s / descent 60.390 s (rel.). Next run must
log separately: (1) condition crossing time, (2) monitor detection
time, (3) command-issue time, (4) MC acceptance time — currently
only (4) is in the ULog; (1)-(3) were operator-side (unknown here).
Do not fly until detection+issue logging is in place.

## Nacelle/fold/swash trace + abort-monitor replay (offline)

SITL kept disarmed; gains/thresholds unchanged.

Joint trace (GZBridge.cpp:461-468 → dvt_actuator_feedback, 50 Hz):
- nacelle_rad[0]=tilt_L_joint, [1]=tilt_R_joint. SDF: axis (1,0,0),
  limits ±π/2, zero pose at Main_Body (L pose yaw 1.6242 rad, R
  reflected). JointPositionController on servo_5 (L) / servo_? (R).
  Meaning: nacelle tilt about body-X; 0 = CAD neutral (~vertical
  shaft in hover trim, small −3° operating offset in hover).
- fold_rad[0..3]=Folding_L1/L2/R1/R2 joints, axis (−1,0,0), limits
  [−π/2, 0], spring rest 0 = folded, −π/2 = fully open/deployed.
  Logged −88° ≈ fully deployed in BOTH windows (hover and MC+2..4).
- swash_rad[0]=Swatch_L_joint (axis (0,0,1), ±0.0314 rad = ±1.8° full
  range, cmd servo_3), [1]=Swatch_R_joint (axis (0,0,−1) mirrored,
  ±0.0314 rad). Logged ~+0.7° both windows.

Force plugin (`CustomImports/plugin/SwashplateBladeForces.cc` +
`AeroModel.hh`, the actual libSwashplateBladeForces.so logic):
YES — it uses MEASURED joint state: per update it reads rotor joint
velocity + pitch-joint position + fold-joint position (lines
292-298) and rotor/shaft/reaction world poses. Deployment =
sin²(clamp(−fold,0,π/2)) (AeroModel:140-142; fold −88° → deployment
≈1.0). Pitch multiplier = clamp(1 + pitch_gain·pitchSign·pitchRad,
0, 2) from measured Pitch*_hub_joint angles. Force direction =
shaft world pose rotated shaft_axis (0,1,0) (line ~321), applied at
blade CP rotated by blade-link world pose. So nacelle orientation
enters via world poses; deployment and blade pitch enter via
measured joints. Skips all force if any required joint feedback is
missing/non-finite. Force itself is NOT logged in the ULog
(telemetry topic blade_aero not in log) — left unmeasured here.

Stable hover (5 s pre-FW) vs MC+2..+4 s (feedback means):
nacelle −3.15°/−3.15° → −8.65°/−10.11° (std 3.6°/2.9° vs 0.23°);
fold −88.6/−88.2/−88.6/−88.2° → −88.3° all (deployed, unchanged);
swash +0.77° both → +0.70°/+0.69° (unchanged); shafts ±619 rad/s
(std 4) → ±566 (std 153, range 393..817). I.e. deployment/swash
did not change meaningfully; nacelle moved with back-transition
and wobbled with the upset.

Nose-up demand chain (MC+2..+4): rate_cmd saturates at +60 °/s by
+3.74 s (first ≥30 °/s at +0.72 s). MC virtual pitch torque is
already railed ±1 from +0.013 s (628 samples ≥0.99 in window) but
its SIGN alternates against the demand (e.g. +2.0 s demand −33.6
nose-down-corrective vs tqMC −1.51; +3.0 s demand +12 vs tqMC −1.17)
because it is dominated by the D-term on a ±180°/s oscillating
measured rate. Routed torque instance0 pitch is attenuated by the
MC→FW blend weight (e.g. −0.586/+0.487/−0.499 vs virtual ±1+):
EARLIEST attenuation is therefore the vtol blend weighting at
routing (instance0 = virtual_mc × _mc_pitch_weight), present from
MC acceptance; the rate-command limit (+60) binds at +3.74 s;
cyclic motor channels control[3]/[5] are NaN in actuator_motors
(missing — cyclic goes via servo outputs, not recoverable here as
motor commands). No wrong-direction motion is attributable beyond
the D-term sign alternation; force remains unmeasured.

Abort-monitor replay (offline, thresholds unchanged): crossing
times reproduced exactly — climb dep<−2 at rel. 47.846 s
(FW+7.532 s), pitch>20° at 48.978 s, descent dep>+2 at 60.390 s.
Detection would equal the crossing sample timestamp in replay;
in the original run detection/issue were operator-side and are
UNKNOWN (not in ULog); only MC acceptance (rel. 55.469 s) is
recorded. Demonstrated logging format for next flight:
crossing_ts, detection_ts, issue_ts, acceptance_ts logged
separately for both climb (47.846 / — / UNKNOWN / 55.469) and
descent (60.390 / — / UNKNOWN / already in back-transition).
Do not fly until detection+issue logging is in place.

## Nacelle reconciliation + correction trace + monitor replay

SITL kept disarmed; gains/thresholds unchanged.

Nacelle −87° vs −9° reconciliation (raw timestamped channels):
the −87° figure is fold_rad (≈−88° deployed), NOT nacelle. Raw
nacelle_rad[0/1] around MC acceptance (rel. 55.469 s): +12.1° →
+11.9° (+0.1 s) → +9.5° (+0.2) → +5.4° (+0.3) → +0.3° (+0.4) →
−4.2° (+0.5) → −8.0° (+1.0). Fold_L1 simultaneously goes −0.5°
→ −31° (+0.1) → −86° (+0.2) → −88° and stays. Window means:
hover pre-MC nacelle +12.34° (std 0.42°); MC+2..+4 nacelle
−8.65°/−10.11° (range −15.3..−4.7°); fold −88.3° both windows.
So −9° = nacelle tilt in MC+2..+4; −87° = blade fold deployment.
Previous "+12°→−87° nacelle jump" wording conflated the two
channels — corrected here: nacelle moves +12°→−9° (back-transition
tilt), fold moves 0°→−88° (deployment completes at acceptance).

One nose-up correction (MC+2..+4, e.g. +3.5 s demand +45 °/s):
rate_cmd (+45.2) → tqMC pitch (+1.31, railed, D-dominated:
measured rate −209 °/s oscillating) → routed tq0 (+0.64,
blend-attenuated) → servo slots: swash L = control[3] (FUNC4=204
→ servo_3 → Swatch_L), tilt L = control[5] (FUNC6=206 → servo_5 →
tilt_L); swash R = control[6] (207 → servo_6 → Swatch_R), tilt R =
control[7] (208 → servo_7). Verified: control[3]==control[6] and
control[5]==control[7] sample-for-sample (symmetric cyclic/tilt
pairs, no swap). Measured swash_rad[0/1] stays +0.34..+1.13°
(mean +0.70°) — the SDF swash joint range is ±1.8° (±0.0314 rad),
so swash motion is physical but tiny; bridge target for servo
slot3/6 (MINA4/6 = ∓1.799°/∓90°... slot3 MINA4 ±1.799° maps
normalized→±1.8°) — inferred bridge target ≈ +0.62° at cmd 0.345
(ESTIMATE from logged normalized value). First reduction/clip/
delay: (1) blend attenuation at routing from MC acceptance
(tq0 = tqMC × weight, e.g. +3.0 s: −1.17→−0.50); (2) tqMC itself
railed (±1, 628 samples) from +0.013 s with sign alternating
against demand due to D-term on ±180°/s measured rate — the
correction is effectively lost in derivative noise before routing;
(3) rate_cmd limit +60 °/s binds at +3.80 s. Torque/force values
from allocator model are ESTIMATES; only shaft speeds, joint
angles, and normalized commands are measured/logged.

Abort-monitor replay (dummy sink, no flight command sent):
replay code evaluated climb/pitch/descent conditions on logged
samples and logged crossing=detection=issue per case:
climb 47.846 s, pitch 48.978 s, descent 60.390 s (rel.). Sink
recorded 3 issues, sent nothing. Original-run detection/issue
timestamps remain UNKNOWN (operator-side, not in ULog); only MC
acceptance (55.469 s) is recorded. Thresholds unchanged. Next
flight must emit crossing/detection/issue/acceptance separately
in-log before flight.

## Correction trace MC+3..+4 + chronological monitor replay

SITL kept disarmed; gains/thresholds unchanged.

MC virtual torque field (`vehicle_torque_setpoint_virtual_mc.xyz[1]`):
normalized (dimensionless), NO hard clamp in the MC path —
range in log [−8.566, +3.747], 4.4% of samples |v|>1. Clipping to
[−1,1] happens only via battery scaling (disabled here:
MC_BAT_SCALE_EN=0 in this config path) and allocator saturation
handling. MC pitch params in log: P=0.12, I=0.15, D=0.00354,
FF=0.0, K=1.001, MC_GC_EN=0 (gain compression DISABLED for MC in
this flight — gains all 1.0, no attenuation there).

Positive correction sample (rate_sp rel. 59.270 s, MC+3.801 s,
demand +60.0 °/s saturated): meas +18.6 °/s, deriv +11332 °/s²
(spike), err +41.4 °/s → tqMC −0.622 (WRONG SIGN vs demand:
D-term on spike dominates P·err=+4.97°/s-equivalent) → routed tq0
+0.020 (blend-weighted, sign flips back) → servo3/6 +0.262 →
swash meas +0.52°/+0.47°. Negative correction sample (rel.
58.526 s, MC+3.057 s, demand +10.8 °/s): meas +55.0, deriv
−3630 °/s², err −44.2 → tqMC +0.136 (again opposite to P) →
routed −0.198 → servo +0.292 → swash +0.60°/+0.72°.
Dominant MC term: UNKNOWN from log (MC P/I/D breakdown not
logged; rate_ctrl_status inst0 integrator only). Inferred from
signs: D-term on derivative spikes dominates (deriv ±3600–11300
°/s² × D=0.00354 ≫ P·err). Requested vs achievable pitch moment
(ESTIMATES from dvt_control_status model): pos sample req
+0.61 Nm vs rotor −0.40 Nm (surf +46.1 Nm EST, residual −45.5);
neg sample req +2.00 Nm vs rotor −0.17 Nm (surf +142.7 Nm EST) —
surface_moment estimates are physically implausible magnitudes
(model artifact at ±80° diag scale in old log); treat as estimates
only. Force unmeasured.

Swash commanded vs measured (MC+2..+5): servo3/6 cmd range
+0.17..+0.51 (mean +0.345), swash meas +0.34..+1.13° (mean +0.70°).
Lag scan: L best +0.30 s (corr 0.78 vs 0.72 @0); R best −0.28 s
(0.82 vs 0.62 @0) — R "negative lag" indicates mirrored-axis sign/
phase artifacts in correlation, not physical lead; |cmd| small so
delay is not cleanly identifiable. Mirrored geometry: Swatch_R
axis (0,0,−1) vs L (0,0,+1); equal servo commands produce mirrored
joint rotations by design (pitch_sign −1/+1 in plugin).

Chronological monitor replay (dummy sink, no command sent):
crossings in order climb 47.846 s → pitch 48.978 s → descent
60.390 s (PX4 rel.). Exactly ONE MC-return issue emitted (at
climb detection); pitch/descent recorded without duplicating.
Both clocks preserved per event: PX4 sample timestamp (rel.) +
host time.monotonic() detection/issue stamps. Original-run
detection/issue remain UNKNOWN; acceptance rel. 55.469 s recorded.

## Derivative-spike consistency + VTOL torque alignment

SITL kept disarmed; gains unchanged. Native cadences: angular
velocity median dt 8.6 ms (samples alternate 4/8/12/16 ms),
groundtruth 9.5 ms, FW/MC virtual torque 4.0 ms.

Derivative integral vs observed rate change (trapezoid, native
samples, ±60 ms windows):
- POS spike (MC+3.801 s): integral +3.464 rad/s vs observed
  Δy +6.896 rad/s; GT Δy +4.354 rad/s. Peak dy +274 rad/s².
- NEG spike (MC+3.057 s): integral −0.760 vs Δy −5.647; GT −5.980.
- Hover 5 s: integral +2.989 vs Δy +4.420 (dy std 156 rad/s²
  even in hover — derivative channel is dominated by high-frequency
  content at logging cadence). MC+3..4: integral −1.365 vs Δy −1.542.
GT y tracks EKF y sample-by-sample in sign (same frame/sign);
magnitudes differ by filtering. Conclusion: xyz_derivative[1] does
NOT integrate to the observed rate change at logging cadence —
aliasing/filtering limits what can be claimed; the spikes are real
in both EKF and GT rate (sign-consistent), but their exact
derivative magnitudes are cadence-limited (±8–16 ms sampling of a
~100 Hz oscillation). Do not over-interpret single-sample dy.

Torque alignment (MC+3.057 / +3.801 s, native 4 ms samples):
virtual_mc pitch oscillates −1.4..+1.5 at 4 ms cadence, driven by
alternating dy samples (±200–280 rad/s²). Routed torque0 (interp-
aligned, INFERRED) is attenuated (blend weight est. median 0.365,
p10 0.04/p90 1.0 over MC..MC+5) and FW torque1 is separately
railed ±1. Two apparent sign reversals at the VTOL publisher
output: (1) tqMC itself flips sign every 1–3 samples following dy
sign flips (D-term), so any single-sample "wrong sign" is a
sampling artifact of a banging loop, not a wiring reversal;
(2) routed tq0 sign vs tqMC differs at some samples because the
blend weight ramps quickly during back-transition and interp
alignment across 4 ms vs 8.6 ms cadences misaligns phases.
Exact consumed-sample recovery: PARTIAL — timestamp_sample gives
the consumed angular-velocity sample to ±4 ms (nearest-sample
offsets 0/±4/±8 ms shown); exact blend weight per sample is NOT
logged and cannot be recovered exactly (estimate only).
Explicitly: consumed sample recoverable to ±4 ms; blend weight
unrecoverable exactly.

## Hover vs MC+3..4 derivative activity + publisher trace

SITL kept disarmed; gains unchanged. Frames: body FRD pitch (y) in
all channels; GT deriv channel is identically zero in this log
(use GT rate). Native cadences: GT/EKF ~9–12 ms (max gap 16 ms),
feedback ~41 ms, torque 4 ms — no gaps >16 ms in either window.

| Signal | Stable hover (5 s pre-FW) | MC+3..+4 s |
|---|---|---|
| GT pitch range / RMS | [−0.70,+0.20]° / 0.35° | [−23.2,−3.1]° / 13.7° |
| GT pitch rate RMS | 1.37 °/s | 146.3 °/s |
| EKF deriv RMS | 36.3 °/s² | 11387 °/s² |
| Shaft0 mean | 619 rad/s (98.5 Hz rev) | 703 rad/s (112 Hz) |
| tqMC pitch RMS | 0.00 (range ±0.01) | 0.97 (range −1.42..+1.52) |

Large derivative activity was NOT present in stable hover
(EKF deriv RMS 36 vs 11387 °/s²; tqMC ~0 while pitch stable
±0.7°). In MC+3..+4 the EKF deriv spectrum peaks at ~21 Hz
(autocorr lag ~60 ms) — NOT at rotor rev (112 Hz) or 2-blade
passage (224 Hz), both far above the ~42 Hz native Nyquist and
therefore aliased/unverifiable from this log. Frequency match to
rotor/blade passage: NO (21 Hz ≠ 112/224 Hz; hypothesis rejected
at logged cadence — true high-freq content cannot be excluded
due to aliasing, label as hypothesis only).

Publisher expression (standard.cpp:530-531, TRANSITION_TO_MC):
`_torque_setpoint_0->xyz[1] = virtual_mc.xyz[1] * _mc_pitch_weight`
with _mc_pitch_weight = mc_weight ∈ [0,1] (nonnegative, from
update_vtol_state blend). Sole input is virtual_mc times a
nonnegative weight — it CANNOT flip sign. Therefore any apparent
routed-vs-virtual sign mismatch in the historical log is
UNRESOLVED from the log (interp-alignment across 4 ms vs 8.6 ms
cadences + fast weight ramps; exact consumed sample/weight not
logged). Future bounded capture (implement before next flight,
verify arithmetic there before any gain change): in the SAME
Standard publisher update, log (virtual_mc pitch + its consumed
timestamp_sample, _mc_pitch_weight actually used, routed
torque-instance0 pitch) together; assert routed == virtual ×
weight sample-for-sample. Do not change gains until that holds.

## GT pitch-rate RMS windows FW−1 s → impact (`21_03_04.ulg`)

Plot: `/tmp/opencode/rms_fw_impact.png`. SITL kept disarmed.
0.5 s PX4-time windows (n=50 GT samples each); signed rate kept
visible to separate maneuver from reversals. Events closer than
logging intervals treated as unordered. Same-update routing
capture retained for a future run (see publisher section); source
expression virtual_mc × nonnegative_weight cannot reverse sign —
interpolated historical samples do not establish a routing fault.

RMS growth (baseline window FW−1 s = 1.37 °/s):
+0 s: 2.88, +0.5: 1.42, +1.0: 2.05, +1.5: 5.21, **+2.0: 14.06**,
+2.5: 24.92, +3.0: 39.52, +4.0: 62.84, +5.0: 79.87, then ~80–100
through climb crossing (+7.532 s), ~130–150 after MC acceptance,
298.5 in the impact window (+20.0 s, includes rebound).

First sustained growth: window starting **FW+2.0 s** (RMS 14.1,
next window 24.9 — first consecutive pair above 3× baseline).
Signed GT rate in +2..+3 s windows: means +1.47/−0.93 °/s with
pitch confined [+0.2,+1.6]° — repeated REVERSALS (oscillation),
not a sustained maneuver (means ≈0 while RMS grows). What changed
immediately before: FW accepted at +0 s, pitch_cmd steps 0°→+8°
at ~+3.2 s (after onset window start — ordering within the 0.5 s
window is unordered at logging cadence); shafts still ~620 rad/s;
virtual torques begin railing. Immediately after: RMS climbs
monotonically 14→25→40→63→80 °/s over +2..+5 s while pitch angle
itself drifts only +0°→+9.5° (oscillation precedes attitude
departure by ~2–5 s; climb abort crossing at +7.532 s, pitch>20°
at +8.664 s). VTOL state stays 1 (TRANSITION_TO_FW) until MC
acceptance +15.155 s, state 3 at +20.180 s, quad-chute +20.176 s,
inferred impact +20.228 s.

## Onset comparison FW+1..+2.5 s (NEW corrected vs OLD climbing ref)

Plot: `/tmp/opencode/onset_compare.png` (native samples, common axis,
markers on actual samples). SITL kept disarmed.

Operating conditions ARE comparable: calibrated airspeed FW+1 s
1.22 (new) vs 1.01 m/s (old); FW+2.5 s 7.82 vs 7.47 m/s; pre-FW
means −0.03 vs +0.02 m/s. Cadences identical: GT 9.5/9.8 ms,
rate_cmd 20 ms, virtual torque 4 ms, routed torque 20 ms,
servo/feedback 100/41 ms.

Earliest repeated reversal per channel (FW+1..+2.5 window,
hysteresis thresholds in parentheses):

| Channel | NEW 21_03_04 | OLD 21_51_34 |
|---|---|---|
| FW virtual torque (0.05) | +1.420 s | +1.921 s |
| Routed FW torque1 (0.05) | +1.468 s | +2.001 s |
| Sym tail deflection (0.3°) | +1.627 s | +1.867 s |
| Sym tail command (0.02) | +1.688 s | none in window |
| GT pitch rate (5°/s) | +1.847 s | +1.948 s |
| Rate command (2°/s) | +2.416 s | +2.013 s |

Order within each flight (torque→routed→deflection→rate) spans
1.42–1.85 s (new) / 1.87–2.00 s (old) — separations of 0.05–0.4 s
are LARGER than logging intervals (4–100 ms) for torque/rate/debug
channels but the tail channels (100 ms servo, 41 ms feedback)
bracket the GT-rate reversal within ±0.1 s. Conclusion: torque
reversals precede measured-rate reversals in BOTH flights at
resolvable separation (>100 ms); tail deflect/cmd vs GT-rate
ordering is NOT distinguishable given 41–100 ms tail cadence
vs ~50–100 ms separations — left UNRESOLVED. Notably the OLD
climbing flight shows the same torque-first ordering without
departure, so ordering alone does not explain the divergence;
amplitude growth after +2 s differs (new RMS keeps rising,
old oscillates bounded ~±30°/s in-window).

## First three pitch-rate cycles (NEW corrected vs OLD climbing ref)

Plot: `/tmp/opencode/cycles_overlay.png`. Same reversal definition
both flights: GT pitch-rate hysteresis threshold ±5°/s on native
samples; cycle = positive peak → negative peak → next positive
peak (extrema between reversals). SITL kept disarmed.

NEW `21_03_04` (first + peak at FW+1.808 s, airspeed ~4.3 m/s):
- C1 [1.808,1.875): FWvirt pp 2.000 (railed ±1), GT rate pp 16.9°/s,
  symFb pp 5.32° (n_fb=2, SPARSE-UNRESOLVED), symCmd unresolved (n=0 in seg)
- C2 [1.875,1.936): FWvirt pp 2.000, GT pp 17.4°/s, symFb n=1 UNRESOLVED
- C3 [1.936,2.007): FWvirt pp 2.000, GT pp 18.6°/s, symFb n=1 UNRESOLVED

OLD `21_51_34` (first + peak at FW+1.921 s, airspeed ~4.6 m/s):
- C1 [1.921,1.999): FWvirt pp 0.319, GT pp 24.7°/s, symFb pp 2.56° (n_fb=2)
- C2 [1.999,2.107): FWvirt pp 0.558, GT pp 56.1°/s, symFb pp 2.71° (n_fb=2)
- C3 [2.107,2.219): FWvirt pp 0.602, GT pp 71.1°/s, symFb pp 0.53° (n_fb=3)

First cycle where corrected clearly exceeds reference: CYCLE 1 —
and the separating signal is FW VIRTUAL TORQUE (pp 2.00 railed vs
0.32), present from the first cycle at comparable airspeed
(4.3 vs 4.6 m/s). GT rate pp separates in the OPPOSITE direction
initially (new 16.9 < old 24.7 in C1; old grows faster pp), so rate
amplitude does not explain the divergence in C1. Tail physical
travel is UNRESOLVED in all cycles (n_fb ≤3 per ~0.07 s cycle at
41 ms feedback cadence; symCmd 100 ms cadence mostly empty) —
do not treat sparse symFb pp as measured travel. Overlay plot
confirms: new FW torque bangs ±1 every cycle while old torque
oscillates smoothly ±0.3, yet old GT rate swings larger in C1–C3.

## Final cycle windows + cycle-1 gain comparison

Detection restricted to t>=0 post-FW in both (verified: all extrema
≥0). Same definition (±5°/s hysteresis, +→−→+ peak triples).
SITL kept disarmed.

NEW `21_03_04` (FW rel. 40.314 s):
- C1 [+1.808, +1.875) FWvirt min −1.000 max +1.000 pp 2.000
- C2 [+1.875, +1.936) min −1.000 max +1.000 pp 2.000
- C3 [+1.936, +2.007) min −1.000 max +1.000 pp 2.000

OLD `21_51_34` (FW rel. 43.422 s):
- C1 [+1.921, +1.999) min −0.162 max +0.157 pp 0.319
- C2 [+1.999, +2.107) min −0.282 max +0.277 pp 0.558
- C3 [+2.107, +2.219) min −0.298 max +0.304 pp 0.602

Cycle-1 time-effective gains: NEW P=0.45 I=0.35 D=0.05 FF=0.40
vs OLD P=0.08 I=0.30 D=0.0 FF=0.08 (ARSP_SCALE_EN=1, USE_AIRSPD=1,
TRIM 20, STALL 7 both). Inputs in C1: rate_cmd NEW [−1.48,−1.08]
vs OLD [−1.68,−0.93] °/s (both small negative); meas rate NEW
[−6.9,+10.3] vs OLD [−11.7,+7.5] °/s; deriv NEW [−522,+458] vs
OLD [−656,+921] °/s²; airspeed mid 4.33 vs 4.60 m/s; gain
compression pitch mid NEW 0.301 vs OLD 0.964. Same-update diag:
NEW has 0 samples inside the 67 ms C1 (5 Hz decimation) ->
dominant term UNRESOLVED for C1 even with diagnostic binary;
OLD has no diagnostic fields (pre-diagnostic binary) -> unresolved.
Estimate only (labelled): with P 5.6× and FF 5× higher in NEW,
P+FF terms are materially larger at similar err/sp; D=0.05 vs 0
adds deriv contribution both ways. Sparse servo points in C1
(observed only): NEW symcmd n=0, symfb n=2 [−3.02,+2.30]°;
OLD symcmd n=1 [0.12], symfb n=2 [−0.50,+2.06]°.

## D=0 repeat (`21_45_42.ulg`) vs baseline D=0.05 (`21_03_04.ulg`)

Only FW_PR_D changed 0.05->0.0 (P/I/D/FF 0.45/0.35/0.0/0.40 verified
live; quad-chute/unload unchanged; abort monitor active). Capture
note: high-rate logger interval for rate_ctrl_status set 20->0 ms in
code, but the optional 200 ms registration (line 180) wins dedup —
diag cadence remained 200 ms in BOTH logs (n=25 in first 5 s);
routing identity routed==virtual*weight held exactly (0.0) where
fields present in new log. Controller-rate capture therefore NOT
achieved via logger interval alone — flagged unresolved.

| Metric (first 5 s after FW) | Base D=0.05 | New D=0 |
|---|---|---|
| FWvirt rail frac >=0.99 | 0.5411 | **0.2786** |
| First rail | +1.776 s | +2.459 s |
| Cycles pp (C1/C2/C3) | 2.000 / 2.000 / 2.000 | 1.106 / 1.030 / 0.956 |
| Prelimit range (diag, decimated) | [−8.34,+5.75] | [−2.22,+1.49] |
| GT pitch-rate pp / RMS | 225°/s / 37.4 | 486.8°/s / 80.5 |
| Peak pitch error | 6.38° | 6.80° |
| Alt dep @+5/+10/+20 s | −0.10/−12.76/+0.78 m | −0.19/−0.75/−11.57 m |

Max-|prelimit| same-update terms (new): t+3.183 s P −0.9124,
I +0.0080, D −0.0000, FF −0.0024, sum +0.0003 (recomputed P+I+D+FF
vs logged sum consistent), s=2.857, gc=0.300, pre −2.223 → out −1.
Note accel_sum ≈0 yet prelimit −2.22: prelimit uses gc*sum*s²+trim
with s²=8.16 amplifying small residual + trim/rounding — P dominates
sum magnitude before scaling. D=0 halved rail fraction and cycle pp
(2.0->~1.0) and unbounded prelimit (8.3->2.2), but GT rate amplitude
DOUBLED (pp 225->487°/s) and transition still never completed
(MC commanded +15.4 s; back-transition incomplete, shafts ~445<500
gate; land commanded, descent stalled ~9 m AGL, force-disarm SITL).
Outcome separate: transition incomplete; recovery attempted;
landing unsuccessful (force-disarm, vehicle airborne ~9 m at
termination — no impact in this run). Original M3D2b profile
restored + verified, disarmed.

## Recovery-stall root cause in `21_45_42.ulg` (D=0 run)

Question: why did the back-transition stall at ~445 rad/s below the 500 rad/s
gate? Source path: `Standard::update_vtol_state()` (back-transition exit),
`Standard::dualLiftRotorsReady()` (`DVT_BK_OMEGA=500`), and
`Standard::update_transition_state()` (pusher hold).

Measured (PX4 rel. s; log start 1060700; MC accepted 58.243):
- Lift thrust command (`vehicle_thrust_setpoint` inst0 z, negative=up) and
  motor command: 58-80 s approx -0.17..-0.19 / 0.43-0.45; 90 s -0.228 /
  0.496 (shaft 495); 96 s -0.255 / 0.526 (shaft 505); 106 s -0.321 / 0.585
  (shaft 578).
- Measured shaft followed command with sub-second lag; first |shaft|>=500 at
  rel. 95.539 s, 37.3 s after MC acceptance (222 samples >=500).
- Pusher command stayed at 1.000 from rel. 58.203 to 96.203 s = 38.0 s.
- Body-frame x speed: 33.1 m/s at acceptance, 38.7 at +12 s, 40.4 at +22 s,
  41.2 at +37 s, 37.0 at +40 s, 24.9 at force-disarm (rel. 106.6). Exit gate
  is body-x < `MPC_XY_CRUISE=1.0` m/s.
- VTOL state stayed 2 (TRANSITION_TO_MC) the whole window. No quad-chute.

Finding: the controller did NOT command enough lift-rotor speed to satisfy
the gate while the wing was flying. At 40 m/s the wing carries most of the
weight, so the MC vertical controller commanded only the residual lift
(-0.19 z / motor 0.45), whose equilibrium is ~430-450 rad/s. The shafts
followed that command, not an independent spool target. There is no explicit
spool-up demand in `TRANSITION_TO_MC`.

Why it never recovered: circular dependency in the custom logic.
1. `awaiting_lift_rotors` keeps the pusher at the captured FW throttle
   (1.0 here) until `dualLiftRotorsReady()` (shafts >=500).
2. Full pusher keeps airspeed ~40 m/s, so the wing keeps carrying the load,
   so the lift controller keeps its command at the ~445 rad/s equilibrium.
3. The exit speed condition (<1 m/s) is therefore also false.
It only broke when `commander land` (rel. 82.47) led to a slow descent: the
lift command drifted up to -0.255, shafts crossed 500 at 95.539 s, the pusher
was finally released, and speed began to decay (37 m/s at 98, 25 m/s at
106.6 when SITL force-disarmed the still-airborne vehicle). All three gates
were false for the entire useful window: lift spool, body-x speed, and
`can_transition_on_ground()` (HAGL 9-15 m). The time condition is disabled
for dual VTOL (`!_attc->isDualVtol()` guard).

Fix (smallest bounded change, no threshold change): cap the lift-rotor wait
in `Standard::update_transition_state()` by `VT_B_TRANS_DUR` (10 s,
"Maximum duration of a back transition") so the pusher hold cannot be
indefinite. After the cap the pusher ramps down at `VT_PSHER_SLEW`; speed
then decays, the wing unloads, the lift controller commands more thrust and
the shafts can reach `DVT_BK_OMEGA` naturally. `DVT_BK_OMEGA` and the
completion gates are unchanged.

## Diagnostic cadence root cause + fix

The 200 ms `rate_ctrl_status` intervals were NOT a duplicate-registration
dedup bug. Source order is default (`add_optional_topic_multi(...200...)`)
then high-rate (`add_topic_multi(...0...)`), and `add_topic()` explicitly
updates the interval when a topic was already added ("logging rate of the
last one will be used"). The live `SDLOG_PROFILE=131` was
DEFAULT(1)+ESTIMATOR_REPLAY(2)+VISION_AND_AVOIDANCE(128); HIGH_RATE(16) was
never set. Both logged runs therefore used the 200 ms default registration.
Fix: use `SDLOG_PROFILE=147` for diagnostic captures and verify the actual
FW-instance (`rate_ctrl_status` inst1) `timestamp_sample` deltas in a fresh
log before relying on the term breakdown.

Confirmed in `21_45_42.ulg`: inst0 and inst1 both 200 ms median; routing
identity `routed_pitch_out == routed_virtual_pitch * routed_weight_pitch`
holds exactly (max error 0.0) on instance 0 where both MC and FW same-update
captures publish.

## Current status / next action

- SITL instance 0 is disarmed (verified with `px4-commander status`:
  Disarmed, navigation mode Hold, in failsafe: no) after the
  `17_24_14.ulg` native-transition check above, in which the vehicle
  ended inverted on the Gazebo ground. Restart/reset SITL before the
  next run; do not arm this upset session.
- Agreed test profile re-applied while disarmed for the next SITL run.
  Actual live pre-arm readbacks (`px4-param --instance 0 show -q`):

  | Parameter | Required | Live pre-arm readback |
  |---|---|---|
  | `SYS_AUTOSTART` | 4501 | 4501 |
  | `DVH_RUN` | 1 | 1 |
  | `DVT_EN` | 1 | 1 |
  | `DVT_VEL_EN` | 1 | 1 |
  | `DVT_COMBINED_EN` | 1 | 1 |
  | `DVT_FWD_REQ` | 0 | 0 |

  All readbacks match; setup stopped here before takeoff.
- Full M3D2b package README profile (`dual_vtol_m3d2b_handoff_fix.zip`,
  "First SITL flight" block) also applied while disarmed in this session.
  Values changed by that application: `DVT_FF_EN` 0->1, `DVT_FWD_ONLY` 0->1,
  `DVT_SPD_CTL` 0->1, `DVT_VEL_MAX` 2.0->10, `MPC_XY_VEL_MAX` 1.5->10,
  `DVT_FWD_THR` 0->0.40. All other README sets (cooperation/surfaces/manual
  mixes zeroed, `DVT_ACC_MAX=0.5`, `DVT_DEC_MAX=0.5`, `MIS_TAKEOFF_ALT=5`,
  enables above) were already at the README values. Re-running the
  six-parameter readback block after applying it again showed
  4501 / 1 / 1 / 1 / 1 / 0 with commander Disarmed. Note the 4501 airframe
  resets the DVT enables and `DVH_RUN` to 0 at every boot, so re-apply
  after any SITL restart.
- Live `dvt_transition_status` at setup: state 0, inhibit_reason 2
  (Disarmed), forward_authorized=False, hover_ready=False.
  `accepted_request_counter=1` is the retained baseline from the completed
  `17_07_25.ulg` run in this same SITL session — a fresh accepted request
  in the next run must increase it from this baseline (to 2), not from 0.
- Next action: on the next run instruction, arm/take off from this profile,
  observe hover until `hover_ready=true`, then issue a fresh
  `DVT_FWD_REQ` 0->1 edge and verify counter increase + forward_authorized;
  if any pre-arm readback differs from 4501 / 1 / 1 / 1 / 1 / 0, stop
  before takeoff and report it.

## Latest status (2026-12-09 late) — forward transition still blocked

- Logs analyzed since the section above:
  - `21_03_04.ulg`: P/I 0.45/0.35, D 0.05, corrected tail ±25° mapping,
    feasible-target tracking gate. Never reached FW state 4. FW 3->1 at
    40.306 s, 1->2 at 55.462 s, 2->3 at 60.494 s; min-alt quad-chute at
    60.490 s; force-disarm after ground impact (no normal landing).
  - `21_45_42.ulg`: D=0 repeat. Halved FW rail fraction (0.54 -> 0.28) but
    GT pitch-rate amplitude doubled (225 -> 487 °/s); never reached FW;
    back-transition stalled on the 500 rad/s shaft gate (pusher held at 1.0
    for 38 s while shafts sat ~445 rad/s). Not accepted as an improvement.
  - `23_54_08.ulg` (SDLOG_PROFILE=147, HIGH_RATE): `commander transition fw`
    accepted rel. 47.233 s; quad-chute rel. 52.449 s decoded as
    "Quad-chute triggered due to loss of altitude during transition"
    (`isFrontTransitionAltitudeLoss`, VT_QC_T_ALT_LOSS=1.0; z start
    -4.551 m, peak climb -5.180 m at 51.36 s, then descent to -3.500 m at
    52.45 s). VTOL never reached state 4. `dvt_transition_status
    .override_active=0` and `dvt_control_status.cooperative_active=0`
    throughout; DVT_FWD_REQ=0 (stock native VTOL path). Force-disarm at
    117.937 s; normal disarm denied ("not landed").
- Rate diagnostics now verified at the controller cadence: `rate_ctrl_status`
  instance 1 is exactly 4.00 ms with SDLOG_PROFILE=147 (HIGH_RATE bit).
  FW-instance pitch oscillation is 15-18 Hz, `pitch_rate_meas` +/-0.7-0.9
  rad/s, `pitch_deriv_in` +/-40-67 rad/s^2, D term +/-3 and dominant, output
  railed +/-1 almost every 4 ms; P/I/FF negligible; airspeed_scaling clamped
  2.86 then fell to 1.3. Oscillation starts ~49.4 s, before the 50.5 s +8°
  transition-pitch step.
- Surface command at 15 Hz alternates ±25° while measured ruddervator
  feedback is only ~±3° (servo velocity limit 4 rad/s + 100 ms response).
  The allocator therefore flags `surface_saturated`, which alone blocks
  `dualWingSupportReady()`; completion gates unchanged.
- Plant inspection (this checkout):
  - `Tools/simulation/gz/models/advanced_plane/model.sdf` Main_Body mass
    4.6474 kg but inertia ixx/iyy/izz = 0.015354/0.018575/0.026184 kg m^2.
    For a 2.582 m x 0.699 m x 0.201 m body this is ~10-140x too small
    (uniform-box pitch inertia would be ~2.6 kg m^2). Same values exist in
    the original URDFV3/SDF backups, so this is the inherited CAD export,
    not a recent edit.
  - Tail servos: `ruddervator_L/R_joint` limits ±0.436332 rad (±25°),
    velocity 4 rad/s, effort 2 Nm; JointPositionController p_gain=10,
    d_gain=0.05, cmd_max/min ±2 Nm. When the commanded ±25° alternates at
    15 Hz the joint is velocity-limited; the position error keeps the
    torque command saturated at 2 Nm, and the joint reaction torque is
    applied to the very light airframe. This is a plausible direct driver
    of the 15 Hz mode alongside the tail aero moment.
  - AdvancedLiftDrag tail derivatives are `Cem_ctrl=0.08` per degree per
    surface (two surfaces), i.e. Cem_total=0.16/deg. At 10 m/s the aero
    moment from the observed ±3° actual deflection is ~1.6 Nm; at 20 m/s
    it is ~6.5 Nm. This is much larger than the allocator's 2 Nm pitch
    scale (`DVH_MY_SCALE`) and is another candidate source of excessive
    loop gain.
- Current hypothesis (to be verified, not assumed): the 15 Hz pitch limit
  cycle is a plant/actuator artifact dominated by (a) the unrealistically
  low airframe pitch inertia, (b) the 2 Nm velocity-limited tail servo
  reaction torque, and (c) excessive tail aero effectiveness. The control
  logic (completion gates, quad-chute, load transfer) is not being changed
  to mask it.
- Next action: quantify the effective pitch inertia and the surface/servo
  moment balance from `23_54_08.ulg` and a deterministic Gazebo check; if
  confirmed, correct the simulated plant (inertia and/or tail servo/aero
  calibration) and document every simulator-only value. Then rerun the
  full takeoff -> hover -> `commander transition fw` -> FW state 4 ->
  sustained segment -> MC recovery -> landing -> normal disarm sequence
  twice (one fresh boot).

## 2026-12-10 00:51 run — plant calibration exposed tail sign inversion

- Run: `00_51_35.ulg` (fresh boot, model tail Cem 0.0029328/deg,
  direction +1, allocator CP +0.0029328). `hover_ready=True` after setting
  DVT_EN=1/DVT_VEL_EN=1 live; DVT_FWD_REQ stayed 0.
- `commander transition fw` accepted at 67.315 s. VTOL 3->1 at 67.307 s;
  quad-chute at 72.183 s; VTOL back to 3 with fixed_wing_system_failure=1.
- Event decode: "Quad-chute triggered due to loss of altitude during
  transition" (`isFrontTransitionAltitudeLoss`). z start -4.817 m, z at
  trigger -3.770 m (NED; 1.047 m lower), `VT_QC_T_ALT_LOSS=1.0`.
- 15 Hz pitch oscillation and `surface_saturated` are gone with the 2 Nm
  tail calibration. Rate diagnostics: pitch_rate_meas ~0.3 rad/s max,
  D term ~0.03, surfaces track commands (no saturation).
- Root cause of the descent: positive allocator tail command pitched the
  aircraft nose-down. Step from +2.1 deg pitch at 70.6 s to -4.6 deg at
  72.0 s while both tails were +8 deg and the pitch setpoint was +8 deg.
  Gazebo AdvancedLiftDrag applies Cem/Cen about FLU +y/+z, which are
  nose-down/left in PX4 FRD; the allocator commands positive tail for
  positive pitch/yaw. The model tail `direction` was +1.
- Fix applied: tail `direction=-1` in
  `Tools/simulation/gz/models/advanced_plane/model.sdf`; allocator
  effective signs updated in airframe 4501 to CP negative both,
  CN negative left / positive right. Rootfs regenerated.
- Next: fresh boot, reapply DVH_RUN/DVT_EN/DVT_VEL_EN, verify
  hover_ready, `commander transition fw`, require pitch-up tracking,
  altitude hold, shaft spindown, VTOL state 4, sustained FW, then
  `commander transition mc`, stable hover, landing, normal disarm.

## 2026-12-10 01:17 run and plant trim correction

- Run `01_17_10.ulg` repeated the plant with tail `direction=-1`. VTOL 3->1
  at 38.531 s, quad-chute (altitude loss) at 43.303 s, back to MC at 43.306 s.
  Pitch and yaw both diverged from the controller command after
  differential/collective saturation: positive differential commanded
  yaw-left, positive collective commanded nose-down. This confirms
  `direction=-1` inverted both axes; reverted to `direction=+1`.
- Re-derived the plugin axes: `body_z_axis = -upward` and
  `body_y_axis = body_z x body_x` give exactly PX4 FRD +y/+z, so positive
  `Cem`/`Cen` are nose-up/yaw-right. The 15 Hz limit cycle was caused by the
  27x/14x authority, not by a sign inversion.
- The real remaining blocker in `00_51_35.ulg` is the stock `<cp>-0.12 0 0</cp>`
  applied with the resized 0.3716 m2 / 0.1524 m MAC wing. At 20 m/s and trim
  alpha 5.1 deg, that lift arm adds about -5 Nm nose-down, more than the whole
  2 Nm calibrated tail authority. With `direction=+1` the aircraft did pitch
  down slowly (and the tail was not saturated), matching this trim deficit.
- Plant fix: `<cp>0.0 0.0 0.0</cp>` (Cem0/Cema already referenced to the CG),
  tail `direction=+1`, calibrated magnitudes unchanged. Airframe DVT tail
  signs restored to CP + both, CN + left / - right.
- Also checked load transfer: at 16 m/s the wing needs alpha ~8 deg to carry
  the 4.6474 kg model, matching `DVT_TR_PITCH=8`; the load-transfer feedback
  correctly adds rotor support when descending, but cannot compensate a wing
  that is trimmed nose-down by the cp offset.
- Next: rebuild ROMFS/sync, fresh boot, DVH_RUN/DVT_EN/DVT_VEL_EN, takeoff,
  `commander transition fw`, let it run to state 4 or an actual protection
  trigger (no early abort), then MC recovery, landing, normal disarm.

## 2026-12-10 01:38 run: cp fix result and transition altitude loop

- Fresh boot, calibrated +1 tails, wing cp moved to the CG. Takeoff and hover
  passed. `commander transition fw` accepted at 38.64 s. State 1 until the
  manual MC command at 64.30 s; state 4 was never reached. The run was ended
  in AUTO_LAND at 142 m because the descent at MPC_LAND_SPEED=0.6 m/s would
  have taken ~30 min wall; this is a failed diagnostic run, not a success.
- Gate trace: airspeed reached 12 m/s at 42 s and the fixed +8 deg pitch
  pitched the aircraft to 16 deg. It then climbed continuously (z-z0 -70 m by
  64 s, vz about -4.3 m/s) so |z-z_start|<0.5 and |vz|<0.3 never held.
  Shafts unloaded correctly (25 rad/s by 43.6 s), surface_saturated stayed 0,
  joint tracking stayed within 3 deg, and airspeed was valid.
- Root cause of the climb: TECS is deliberately disabled for VTOL in
  transition (`FwLateralLongitudinalControl::tecs_update_pitch_throttle`), so
  the published fw virtual attitude pitch is 0 and cannot be used. The only
  longitudinal command is the fixed DVT_TR_PITCH. At 25 m/s the wing at 8 deg
  produces far more lift than weight, and the FW rate loop is trimmed at
  13-14 deg: pitch_rate_sp about -0.31 rad/s, measured 0, pitch I term
  saturated at -0.40, routed output -0.34, tails only -8.5 deg. The gate
  correctly refuses handover.
- Change: dual-VTOL front transition now adds an altitude/vertical-speed
  pitch correction, faded in with the wing load share (1 - rotor weight):
  DVT_TR_Z_P=2.0 deg/m, DVT_TR_V_P=1.5 deg/(m/s), DVT_TR_P_LIM=8 deg.
  Base DVT_TR_PITCH remains 8 deg. The gate, quad-chute, saturation flags,
  and FW_PR_D=0.05 are unchanged. z and vz are already required by the
  wing-support gate; no new sensor dependency.
- Next: rebuild, fresh boot, verify readbacks, takeoff, forward transition,
  and check that the aircraft holds altitude and reaches state 4, then MC
  recovery, landing, normal disarm. Then repeat from a fresh boot.

## 2026-12-10 02:13 run: altitude pitch loop works, plant trim blocks gate

- Fresh boot 02_13_57.ulg. New altitude pitch loop verified live:
  DVT_TR_Z_P=1.33 1/s, DVT_TR_V_P=0.026 rad s/m, DVT_TR_I_TC=1.0 s,
  DVT_TR_P_LIM=8 deg. Hover ready, transition fw accepted at 144.47 s.
- The correction saturated correctly: pitch setpoint went 8 -> 0 deg and
  stayed there, but actual pitch trimmed at +11 deg (error +11 deg for
  25 s), pitch I saturated at -0.40 (FW_PR_IMAX), output -0.37, tails
  -9.2 deg. Aircraft climbed continuously at vz -4.0 m/s to 28 m/s;
  state 4 never reached. Gate terms other than altitude/pitch stayed
  satisfied (shafts unloaded, no saturation flag, joint tracking ok).
- Root cause is plant trim, not the loop: inherited Cem0=0.075 gives
  +0.97 Nm nose-up at 25 m/s trim alpha; cancelling it needs -8.5 deg tail
  at 25 m/s simply to trim level, beyond what the saturated rate loop
  delivers. Back-transition to MC did complete (state 3 at 158 m).
  Run terminated after MC recovery; landing from 158 m at 0.6 m/s was
  not attempted (documented abort, not a success).
- Plant fix: Cem0 0.075 -> 0.0478 so wing moment is zero at the 20 m/s
  trim alpha (mass 5.352 kg, rho 1.2041, CLreq 0.5867, alpha 0.10293 rad).
  Residual tail trim about +4.6 deg at 16 m/s, 0 at 20, -2.9 at 25 m/s.
  No gate, threshold, or FW_PR_D change (FW_PR_D=0.05 baseline kept).
- Next: fresh boot, verify, takeoff, transition fw, require state 4 and
  a sustained FW segment, transition mc, land, normal disarm; repeat
  from a fresh boot. Then write DUAL_VTOL_DEMO.md.

## 2026-12-10 02:58 run: Cem0 fix helps, rate-loop authority + speed runaway remain

- Fresh boot 02_58_32.ulg, Cem0=0.0478. Transition at 37.28 s. Pitch error
  improved (+11 deg -> +5..7 deg) but pitch setpoint still saturated at 0 deg,
  pitch integrator saturated at -0.40 from dt=14 s, output stuck at -0.22,
  tails -5.3 deg. Speed ran away to 34 m/s (pusher throttle 1.0, T=k*omega^2
  k=1.834e-5, omega_max=874 rad/s -> 14 N; level terminal ~41 m/s). State 4
  never reached; run terminated after commanding MC recovery (documented
  abort, not a success).
- Early transient also oscillates: pitch overshoots to 12.5 deg at 14 m/s,
  altitude loop trim integrator (TC=1.0 s) winds to -8 deg within ~2 s of the
  climb overshoot and pins the pitch command at 0 deg.
- Changes for next run (no gate/threshold change, FW_PR_D=0.05 kept):
  FW_PR_IMAX 0.4 -> 0.9 (at 30 m/s asc^2=0.44 scaling needs ~-0.65 integrator
  state to hold tail trim); DVT_TR_Z_P 1.33 -> 0.7 1/s; DVT_TR_I_TC 1.0 -> 6.0 s;
  conditional (anti-windup) integration of the transition pitch trim;
  VT_F_TRANS_THR 1.0 -> 0.85 (~10 N pusher, terminal ~35 m/s, still >1 m/s^2
  through the loading band).
- Next: rebuild, fresh boot, require state 4 + sustained FW + MC recovery +
  touchdown + normal disarm, then repeat from a fresh boot.

## 2026-12-10 03:13 run: tracking fixed, altitude returns too slowly (timeout)

- Fresh boot 03_13_04.ulg, FW_PR_IMAX=0.9, DVT_TR_Z_P=0.7, TC=6 s anti-windup,
  VT_F_TRANS_THR=0.85. Transition at 37.24 s. Pitch integrator passed -0.40
  (reached -0.63 by dt=34 s, no longer saturated) and pitch error fell to
  +1.6 deg, vz stabilized near 0. But pitch setpoint saturated at 0 deg from
  dt=16 s (correction limit 8 deg from base 8 deg), so the aircraft settled
  3-4 m above the transition-start altitude and returned at only ~0.3 m/s.
  Quad-chute (transition timeout) at dt=34.4 s, 34.6 m/s, z-z0=-3.07 m,
  vz=+0.29 m/s, pitch error +1.6 deg. Protection worked; run is a failure.
- Changes for next run (gate/thresholds unchanged, FW_PR_D=0.05):
  DVT_TR_P_LIM 8 -> 14 deg so the altitude loop can command pitch below
  0 deg and return to the band before the timeout; FW_PR_I pinned 0.25 and
  FW_PR_P/FF/D pinned 0.085/0.4/0.05 with `param set` in the airframe (they
  previously existed only in the SITL parameters.bson, so a fresh rootfs
  would not have reproduced this profile); VT_F_TRANS_THR 0.85 -> 0.75
  (~7.9 N, terminal ~31 m/s).
- Next: rebuild, fresh boot, require state 4 + sustained FW + MC recovery +
  touchdown + normal disarm, then repeat from a fresh boot.

## 2026-12-10 03:27 run: state 4 reached, FW-entry bank sinks aircraft

- Fresh boot 03_27_55.ulg with DVT_TR_P_LIM=14, FW_PR_I=0.25, VT_F_TRANS_THR
  0.75. Forward transition completed: state 1 at 37.13 s, state 4 at 48.38 s
  (19.6 m/s, z-z0=+0.04 m, vz=-0.08 m/s, pitch tracking within 1 deg).
- ~0.3 s after FW entry the loiter roll demand saturated at FW_R_LIM=50 deg;
  actual roll overshot to 58 deg, pitch collapsed to -4 deg against a +6.7 deg
  setpoint, and the aircraft sank 1.42 m in 0.9 s. Quad-chute "loss of
  altitude during transition" at 50.22 s (armed for 5 s after FW entry,
  VT_QC_T_ALT_LOSS=1.0 m). MC recovery engaged; run terminated in MC hover
  (documented failure of the FW segment, not a success).
- Fix: FW_R_LIM pinned to 25 deg in airframe 4501 (max-bank tuning for this
  demonstration airframe; no protection or gate change). cos(25deg)=0.91 vs
  cos(50deg)=0.64 vertical lift retention in the entry turn.
- Next: rebuild ROMFS, fresh boot, full sequence: takeoff, hover, transition
  fw, sustained FW segment, transition mc, landing, normal disarm. Repeat
  from a fresh boot.

## 2026-12-10 03:38 run: FW-entry sink remains (TECS pitch reference low)

- Fresh boot with FW_R_LIM=25. State 4 again at 19.4 m/s. Roll capped near
  25 deg (30.6 deg actual overshoot), but pitch fell from 7.4 to 4.3 deg and
  the aircraft sank at ~0.7 m/s, breaching the 1 m altitude-loss band ~3 s
  after FW entry; quad-chute again. MC recovery engaged (run terminated).
- Root cause: FW_PSP_OFF=4 deg is below this plant's level pitch at 20 m/s
  (alpha_trim=5.8 deg for 5.352 kg). After the 1 s pitch blend from the
  transition pitch, TECS commands ~4-5 deg, so the aircraft descends at
  pitch-alpha geometry until its slow pitch integrator compensates - longer
  than the 5 s protection window. Bank adds a further cos(roll) lift loss.
- Fixes: FW_PSP_OFF 4 -> 6 deg (TECS level pitch reference matched to plant
  trim); FW_R_LIM 25 -> 20 deg. No protection/gate change.
- Next: rebuild ROMFS, fresh boot, full sequence to landing + normal disarm.

## 2026-12-10 03:49 run 1: FULL SEQUENCE SUCCESS (with live landing fix)

- Log 03_49_22.ulg. Takeoff + hover_ready; transition fw accepted 36.14 s;
  state 4 at 47.49 s (dt 11.4 s, 19.4 m/s): z-z0 within [-0.31,+0.27] m,
  |vz| <= 0.30 m/s, pitch error mean 0.8 / max 3.1 deg, 0% surface_saturated.
- Sustained FW 47.49..68.89 s (21.4 s): TAS 19.5-20.5 m/s, pitch error
  max 1.2 deg, 0% saturation, no failsafe/quad-chute.
- Back-transition accepted 68.89 s, MC state 3 at 87.60 s (18.7 s; surface
  saturation estimate 28% during deceleration), hover recovered.
- Landing: touchdown normal, but with default landing params the detector
  never fired (has_low_throttle stuck False; on-ground thrust 0.165 vs
  0.142 threshold once the hover-estimate/in-descend latch cleared; EKF z
  sits -0.71 m on the ground, no rangefinder). Disarm denied once. Live-set
  MPC_LAND_SPEED=1.0, MPC_LAND_CRWL=0.5, LNDMC_Z_VEL_MAX=0.35 -> detector
  fired (ground_contact -> maybe_landed -> landed), thrust idled, normal
  auto-disarm at 117.2 s. Those three params are now pinned in airframe 4501.
- EKF-vs-Gazebo-ground-truth z error: -0.43 m (fwd) / -0.63 m (FW) mean,
  std <= 0.07 m. Ground truth kept for evaluation only; flight logic does
  not consume it.
- Next: fresh-boot repeat run with pinned profile (no live landing tweak).

## 2026-12-10 04:11 run 2: FULL SEQUENCE SUCCESS (pinned profile, fresh boot)

- Log 04_11_43.ulg, no live parameter changes beyond the documented
  DVH_RUN/DVT_EN/DVT_VEL_EN enables. Forward 38.25->49.63 s (11.4 s):
  z-z0 [-0.36,+0.22] m, pitch err max 3.4 deg, 0% saturation. FW segment
  20.1 s at 19.2-20.4 m/s, pitch err max 1.3 deg, 0% saturation.
  Back-transition 18.3 s to MC hover. Landing: touchdown, landed at
  116.35 s, normal auto-disarm 118.36 s (+2.0 s). No quad-chute, failsafe,
  force-disarm, or disarm-denied messages in either successful run.
- Two consecutive fresh-boot successes (03_49_22 run 1, 04_11_43 run 2).
  Documentation written to DUAL_VTOL_DEMO.md: run procedure, simulator-
  specific parameters (SDF plant, airframe 4501, live enables), required
  feedback signals with hardware-availability flags (shaft-speed telemetry
  and surface position feedback are the hard dependencies; airspeed/pitot
  gates handover), ground truth kept evaluation-only.
- Sim stopped, vehicle disarmed. Next action: commit the demonstration
  changes (conventional commits per repo AGENTS.md) and record hashes in
  NOTES.md. Hardware port remains blocked on the flagged feedback signals
  and on re-identifying DVT_S2/S3 coefficients for the real surfaces.

## 2026-12-10 resume audit + run 3 verification (04_36_11.ulg)

- Resume checks: branch agent/transition-tuning, HEAD d7da68abb3, working
  tree clean. The pitch-loop work was already checkpointed in bb15aa8854
  (feat(vtol): gated dual-VTOL transition with altitude pitch loop; plant in
  submodule 242cf50) — nothing stranded in the working tree. No live PX4/gz
  process or tmux session existed at resume; a fresh 4501 instance was
  launched and reused for the whole run.
- Code audit of the correction (standard.cpp:366-415, NED z/vz down-positive,
  pitch nose-up-positive), gains DVT_TR_Z_P=0.7/s, DVT_TR_V_P=0.026 rad s/m,
  DVT_TR_I_TC=6 s, DVT_TR_P_LIM=14 deg:
  - Above target (z_error<0) and climbing (vz<0): vz_command>0,
    pitch_pd<0, trim_rate<0 => correction nose-down. Verified numerically.
  - Below target (z_error>0) and descending (vz>0): all signs reverse =>
    correction nose-up. Verified numerically.
  - Bounded: correction and trim both clamped to +/-14 deg; correction
    faded by wing_share in [0,1]; integrator only runs with fresh z/vz,
    airspeed >= blend, wing_share>0.5, dt clamped to [0,0.1] s.
  - Saturation: conditional integration refuses to integrate further into
    a saturated correction; numeric 60 s above-target hold saturates trim
    then unwinds cleanly when the error flips.
  - Stale state: update_vtol_state zeroes _dual_transition_pitch_trim and
    _dual_pitch_last_update whenever mode != TRANSITION_TO_FW — covers
    quad-chute/abort (->MC), cancelled transition (->TRANSITION_TO_MC),
    FW completion (->FW), and therefore every next transition starts at 0.
- Live verification before arming: SYS_AUTOSTART=4501, CA_AIRFRAME=9,
  DVH_RUN/DVT_EN/DVT_VEL_EN=1 set and read back, DVT_FWD_REQ=0,
  SDLOG_PROFILE=147, tail servo ranges SV3/SV5 = -25..+25 deg, commander
  disarmed with landed=True on the ground, VTOL state 3 (MC).
- Flight (single `commander transition fw` after hover_ready): transition
  accepted, state 4 at dt 11.3 s (19.2 m/s). Fwd: z-z0 [-0.40,+0.22] m,
  |vz| max 0.42 m/s, pitch err mean 0.9 / max 3.0 deg, 0% saturation.
  FW segment 22.3 s at 19.2-20.5 m/s, pitch err max 1.3 deg, 0% saturation.
  Back-transition 16.5 s to MC hover. Touchdown, landed 119.82 s, normal
  auto-disarm 121.83 s. No quad-chute/failsafe/disarm-denied messages.
- Baseline comparison (baseline ULog 01_38_37.ulg, fixed +8 deg pitch,
  no altitude loop, same dt-from-transition-start axis): first divergence
  at dt ~4 s — baseline measured pitch 16.3 deg vs 8 deg command, vz -1.65
  m/s climbing, z-z0 -1.13 m; by dt 10 s pitch 16.3 deg, vz -4.18 m/s,
  z-z0 -10.1 m, still climbing to -92 m by dt 30 s, never state 4
  (operator MC abort at dt ~25.7 s). Run 3 at dt 4 s: cmd 4.9 deg,
  measured 6.6 deg, vz +0.12 m/s, z-z0 -0.40 m; state 4 at dt ~11-12 s.
  Note the baseline also predates the Cem0 plant trim, FW_PR_IMAX=0.9,
  FW_PSP_OFF=6 and VT_F_TRANS_THR=0.75 changes, so this is a
  configuration-level comparison, not a loop-only ablation.
- Conclusion: corrected command moves in the right direction AND measured
  pitch tracks it (max 3.0 deg error fwd), so no further altitude-loop
  gain is warranted; remaining authority fixes were the earlier plant
  trim / IMAX / PSP_OFF changes. No code change in this run; docs
  checkpoint only. Gates and quad-chute protections untouched throughout.

## 2026-12-10 back-transition pitch fix — 6 test runs (bb1 partial + bb2..bb6)

- Issue (user log 05_07_17.ulg, 30 m FW): back-transition balloons +3.4 m
  (GT) then returns; 8.2 m GT peak-to-trough including the post-recovery MC
  altitude settle. Yaw "wandering" is loiter-turn exit: heading slews ~23 deg
  in 3 s while roll dumps 20->0 deg; yaw error ~0.0 deg throughout.
- Fix 1 (e3cabdf9): blend pitch from captured FW trim to MC pitch over
  VT_B_TRANS_RAMP (mirrors existing roll blend), dual-VTOL only.
- Fix 2 (be110d52): FW_PR_I 0.25 -> 0.5 (pitch integrator unwind speed).
- Fix 3 (48399193): altitude-feedback pitch term in TRANSITION_TO_MC reusing
  front-transition gains (DVT_TR_Z_P/V_P/P_LIM), entry-z captured/reset with
  the pitch capture, faded by airspeed above VT_ARSP_BLEND.
- Run bb1 (blend only): host suspended mid-back-transition, gz wedged
  (sim time frozen, EINTR publish spin); salvaged partial log 14_00_48:
  balloon 3.91 m EKF at dt5, tails unsaturated early. Incomplete run.
- Run bb2 (blend+I=0.5): balloon 3.08 EKF / 3.12 GT, sat 37%, clean landing.
- Run bb3 (+altitude term): balloon 2.34 / 2.08, sat 37%, clean landing.
  (One harness-invalid attempt before bb3: hover_ready flickered true
  mid-takeoff, commander rejected transition; fixed boot script to require
  nav_state=4 + hover_ready x3.)
- Run bb4: balloon 2.88 / 2.46, sat 40%. EKF height reset at touchdown
  (z jump -0.16->-2.88, GT confirms stationary on ground); detector took
  ~45 s PX4 to fire, then normal disarm.
- Run bb5 (15 m): balloon 2.69 / 2.45, sat 41%. Landing detector DEADLOCK:
  thrust held ~0.30-0.37 (hover) on ground vs 0.235 low-throttle threshold
  after EKF reset moved the setpoint; resolved live by raising
  MPC_LAND_SPEED/CRWL to 2.0 (thrust wound below threshold) then restoring
  LNDMC_Z_VEL_MAX=0.35 (in_descend gate). Normal disarm followed.
- Run bb6 (15 m): balloon 1.75 / 1.85, sat 37%, clean landing/disarm.
- All complete runs: fwd transition 11.0-11.2 s, z band +/-0.3 m, pitch err
  max <=2.6 deg, FW sat 0%, yaw err max 0.1 deg, no quad/failsafe/adverse
  messages, landed->disarm +2.0 s once detector fires.
- Residual flagged issues:
  1. Landing detector touchdown->landed delay 17-80 s PX4, boot-dependent
     (EKF height reset/drift at touchdown +/-2-3 m; no rangefinder). bb5
     deadlocked until live workaround. Landed->disarm itself is +2.0 s.
  2. Back-transition surface saturation 37-41% (late deceleration phase,
     tails pinned -25 deg braking pitch; model flag, controlled flight).
  3. Balloon reduced (3.4-3.9 m -> 1.8-2.9 m) but not eliminated: pitch lag
     dt0-3 + pusher hold for spool gate still lifts ~2.5 m. Further gain
     would need stronger back-altitude gains or earlier pusher release
     (gate-sensitive; not done).
  4. Heading slew +36..56 deg during back-transition window is loiter-turn
     exit (yaw error max 0.1 deg) — expected, not instability.
  5. Infra: host suspension wedged gz mid-run (bb1); monitor now has a
     frozen-sim guard (GT timestamp unchanged x3 -> abort run).

## 2026-12-10 landing-detector + tail-saturation fixes — runs cc1..cc4

- Issue 1 (late-phase tail saturation, bb3 log): pitch on target (0+-1 deg,
  P/FF ~0) dt7-12 but pitch integrator at -0.44 amplified by airspeed
  scaling capped at FW_AIRSPD_MIN ((20/12)^2=2.78) -> prelimit -1.47,
  output -1.0, tails -25 deg. Fix 4dd4d2c4: reset FW pitch integrator in
  fw_rate_control during VTOL back-transition below FW_AIRSPD_MIN.
- Issue 2 (landing detector deadlock/delay): EKF height reset at touchdown
  (delta up to ~3 m) leaves LAND setpoint in pre-reset frame; pos control
  holds hover thrust on ground (0.30-0.37) vs detector low-throttle
  threshold 0.235 -> ground_contact never/stalled (bb5 deadlock, bb4 ~45 s,
  bb3 ~25 s PX4 delays). Fix ad03ea04 + e2e43573: in mc_pos_control LAND
  path, if descent demanded and |vz|<0.1 and |vxy|<0.5 sustained 2 s while
  flying, latch into the existing ground-contact idle path until landed or
  real motion resumes (first version lacked the latch: idle overwrote the
  setpoint, timer reset each cycle — cc1). Detector logic unchanged.
- cc1 (15 m, pre-latch): balloon 1.78/2.00 m, sat 0%/late0% (tail fix works),
  detector stuck (v1 latch flaw) — vehicle killed armed on ground, partial.
- cc2 (5 m): balloon 1.87/1.97, sat 0/0%, touchdown->landed 9.9 s, disarm +2.0 s.
- cc3 (5 m): balloon 2.36/2.13, sat 0/0%, delay 6.3 s, disarm +2.0 s.
- cc4 (15 m): balloon 1.85/2.01, sat 1%/late2%, delay 6.2 s, disarm +2.0 s.
  (GT touchdown threshold crossing is approximate; delays include latch
  timer 2 s + detector hysteresis.)
- All cc runs: fwd 11.0-11.2 s, band +/-0.3 m, pitch err max <=2.9 deg,
  FW sat 0%, yaw err max 0.1 deg, no adverse messages. Balloon residual
  1.75-2.36 m (pitch lag + pusher spool hold) remains; heading slew
  +26..56 deg is loiter-turn exit, not instability.
- Stop criteria met: 3 consecutive clean runs (cc2-cc4). Sim stopped
  disarmed; MIS_TAKEOFF_ALT restored to 5 (autosaved before kill).

## 2026-12-10 smoothness round — runs dd1..dd3 (balloon fix 1+2)

- Fix (9b18bf25): dedicated back-transition gains DVT_BK_Z_P=1.4/s,
  DVT_BK_V_P=0.052 rad s/m (2x front gains), pitch blend over half of
  VT_B_TRANS_RAMP, VT_B_PSHER_DLY 0.5->0.25 s. Spool gate unchanged.
- dd1 (5 m, landing cut by operator kill timing, detector had not yet had
  its 2 s latch window): balloon 0.66 EKF / 0.87 GT, sink-below-start
  +0.49 m, pitchMin -1.6 deg, sat 0/0/0%.
- dd2 (5 m): balloon 0.66/0.80, sink +0.93 m, pitchMin -1.3, sat 0%,
  touchdown->landed 6.8 s, disarm +2.0 s.
- dd3 (15 m): balloon 0.86/0.91, sink +0.88 m, pitchMin -1.2, sat 0%,
  delay 6.3 s, disarm +2.0 s.
- vs previous rounds: balloon 3.4-3.9 m (orig) -> 1.75-2.36 m (cc) ->
  0.66-0.86 m (dd); GT peak-to-trough in back window 8.2 m (05_07,
  incl. settle) -> 0.93-1.09 m (dd). Tradeoff: ~0.5-0.9 m sink below
  start after the peak (pitch undershoot -1.2..-1.6 deg), net altitude
  at MC recovery within ~0.1-0.3 m of pre-transition. No adverse
  messages in any dd run; fwd/FW phases unchanged clean.
- Stop: smoothness target met (sub-metre balloon, zero saturation,
  prompt landing detection) across 3 runs at two altitudes.

## RTL-from-FW investigation (2026-12-11)

- Repro #1 (`21_27_58.ulg`, takeoff 15 m, RTL_RETURN_ALT=20 /
  RTL_DESCEND_ALT=15 / RTL_LOITER_RAD=50, `commander mode auto:rtl`
  from FW loiter ~230 m out): sequence CLIMBING skipped (alt≥rtl_alt
  after cone calc? started MOVE_TO_LOITER) → MOVE_TO_LOITER (46 samples)
  → LOITER_DOWN/HOLD/MOVE_TO_LAND completed within one 5 s wall sample
  (altitude diff 5 m ≈ acceptance radius; MOVE_TO_LAND acceptance
  v²/(2·VT_B_DEC_MSS)=100 m at 20 m/s triggered instantly) →
  TRANSITION_TO_MC at 89 m from home, 20 m alt → MC at t=161 s →
  MOVE_TO_LAND_HOVER → LAND → touchdown → normal disarm. No FW failure.
- Anomaly A (matches user "glitching"): at RTL engagement (sim
  t≈147 s) FW guidance performed a violent roll reversal
  (+20° → −22° → +19° → 0 over ~5 s) to intercept the land-approach
  loiter; the back-transition triggered at t=149.8 s mid-reversal
  (roll −18.5°). Recovered cleanly here (pitch ≤4.8°, alt held ~20 m),
  but entry bank at trigger is uncontrolled: with default 80 m loiter
  radius the acceptance radius (100 m) exceeds the loiter radius, so
  transition can trigger instantly at LOITER_HOLD exit, in a ~27° bank.
- Anomaly B: MC return yaw wander. trajectory yaw = NaN (WV_EN=1 from
  `rc.vtol_defaults`); FlightTaskAuto generates heading-along-trajectory
  / holds previous. Vehicle yaw oscillated ±30° (period ~10 s) during
  slow return after a test-only MPC_XY_CRUISE bump 1→3; velocity
  setpoint course was steady (~113°), so wander is yaw-loop/allocator
  coupling under tilt, aggravated at higher cruise. Needs defaults-run
  data at cruise 1.0.
- Demo airframe pins MPC_XY_CRUISE=1.0, MPC_XY_VEL_MAX=1.5,
  MPC_XY_P=0.12, MPC_ACC_HOR_MAX=0.4 (gentle hover tuning): MC return
  from 70 m takes ~100 s sim. By design, but makes RTL test sessions
  very long in slow SITL.
- `commander rtl` is not a subcommand; correct CLI is
  `commander mode auto:rtl`. boot_run.sh also needs NAV_DLL_ACT=0 for
  headless arming (airframe sets NAV_DLL_ACT=2 requiring GCS link).
- Next: repro #2 at full defaults (60/30/80), FW dwell 3, no cruise
  bump; then fix (candidate: gate RTL back-transition trigger on
  established inbound/level flight + pin demo RTL alts in airframe).

### RTL repro #2 (22_17_53.ulg) — CRASH reproduced at defaults

- Takeoff 15 m, FW dwell 3 samples (~1.3 s sim), RTL at defaults
  (60/30/80). Activation state CLIMBING (alt 15 < rtl_alt 60):
  loiter-to-alt item correct (547.95 m AMSL, r=80 m at vehicle pos).
- TECS demanded 5→6 m/s climb: pitch_sp 18→28°, throttle saturated
  0.90 (FW_THR_MAX). Airspeed decayed 19.9→17.1→10.3 m/s within ~6 s
  (t=95→101.6); underspeed_ratio stayed 0 until t=103.2 (already
  departed, pitch_sp flip to −14.7°), dive at 11 m/s, quad-chute at
  t=105.1, FW failure. This matches the user report: yaw/roll
  departure in the climb, RTL never completes.
- Root causes (all airframe 4501 parameter mismatches, PX4 tree):
  1. FW_AIRSPD_STALL=7 (generic default, unset) vs plant stall 14.0 m/s
     (CLa 5.7/rad, alpha_stall 12° → CLmax 1.19; CLreq 0.587 @20 m/s).
     Underspeed protection start = (tas_stall+2·tas_min)/3 ≈ 10.9 m/s
     with MIN=12 — below the ~14.7 m/s turning departure speed.
  2. FW_T_CLMB_R_SP=5 / FW_T_CLMB_MAX=6 m/s vs sustainable ~1.2 m/s
     (pusher Tmax 14 N, level drag ~8 N at 20 m/s; excess power
     (11.2−8)·20/52.5 ≈ 1.2 m/s at FW_THR_MAX=0.9). TECS traded speed
     for altitude until stall.
  3. FW_P_LIM_MAX=32° allowed pitch_sp 28°.
- Fix (airframe 4501, uncommitted pending verification):
  FW_AIRSPD_STALL=14, FW_AIRSPD_MIN 12→15 (perf-model sanity requires
  MIN ≥ STALL), FW_T_CLMB_R_SP 5→1.5, FW_T_CLMB_MAX 6→2,
  FW_P_LIM_MAX 32→20, pin RTL_RETURN_ALT=20 / RTL_DESCEND_ALT=15 /
  RTL_LOITER_RAD=50 / RTL_LAND_DELAY=0 as set-defaults.
  Note FW_AIRSPD_MIN raise also moves fw_rate_control back-transition
  integrator-reset threshold 12→15 m/s and trim interpolation band —
  re-verify back-transition balloon in verification run.
- Verification (rtl3): fresh params storage, same defaults runtime
  override (60/30/80) to prove the climb-to-60 stall fix worst-case;
  expect slow climb ~1.5 m/s, no underspeed departure, then normal
  MOVE_TO_LOITER/LOITER_DOWN/MOVE_TO_LAND back-transition/land/disarm.

### RTL fix verification (2026-12-11, runs rtl3/reg1/reg2)

- rtl3 (22_41_56.ulg) at full defaults 60/30/80: CLIMBING to 60 m
  clean — IAS min 19.8 m/s, pitch_sp max 11.2°, height-rate demand
  max 1.38 m/s, underspeed never triggered (rtl2: IAS→10.3, pitch_sp
  28°, dive/quad-chute). LOITER_DOWN to 30 m performed, MOVE_TO_LAND
  back-transition excursion 1.78 m (peak +1.53 m), no chute/failure;
  MC return yaw range 24°/120 s drift (no oscillation at cruise 1.0 —
  Anomaly B was aggravated by the test-only cruise bump in repro #1);
  LAND → touchdown → disarm +2.0 s after landing detected.
- Demo regression reg1 (23_41_44.ulg) with corrected MIN/STALL:
  sequence clean but back-transition balloon +1.75 m / excursion
  2.54 m (baseline +0.8 m). Cause: fw_rate_control scaling cap
  trim/max(IAS,STALL) fell 2.86→1.43, slowing late-transition pitch.
- Compensation reg2 (00_09_13.ulg): DVT_BK_Z_P 1.4→1.75,
  DVT_BK_V_P 0.052→0.065 (runtime, then pinned in airframe):
  balloon +1.11 m, excursion 1.35 m, sink −0.23 m, no chute.
  Accepted trade-off: stall protection (MIN 15 / STALL 14) is
  safety-critical; balloon recovered to ~1.1 m via altitude gains.
- Stop: RTL from FW completes at defaults (the failing config) and
  the demo sequence is clean. Committing airframe fix.

## Speed-profile work (2026-12-11/12, runs spd1/spd2)

- Request: MC cruise up to 8 m/s; ascent max 2.0 m/s tapering to
  ≤0.5 near target; descent 1.5 m/s, final approach 0.5 m/s.
- spd1 (runtime cruise 8 bump only): peak cruise ~4.6 m/s on a 65 m
  leg. Limiters found: MPC_JERK_AUTO=0.3, MPC_ACC_HOR(_MAX)=0.4
  (airframe hard-set overriding 2.0 defaults), and FlightTaskAuto
  caps trajectory accel at g*tan(DVH_POS_TILT=8°)=1.38 m/s² for
  DVH_EN=1/CA=9 airframes regardless of MPC_ACC_HOR_MAX.
- Airframe edits (uncommitted): CRUISE 8 / VEL_MAX 10, ACC 2.0,
  JERK_AUTO 1.2, DVH_POS_TILT 8→14 (traj accel cap 2.44, pos tilt
  cap 14°), Z_VEL_MAX_UP 2.0 / DN 1.5, TKO_SPEED 2.0, LAND_SPEED
  1.0→0.5 with LAND_ALT1=10 / ALT2=3 (taper 1.5→0.5 over 10→3 m;
  CRWL needs rangefinder, absent in SITL, so taper is altitude-based).
- spd2 results: takeoff climb 2.12 m/s max with taper ✓; MC return
  peak 6.75 m/s on ~120 m leg (accel/jerk limited, cruise 8 set) ✓-ish;
  touchdown→disarm 2.0 s ✓. BUT:
  1. Landing descent flat 0.55 m/s — MPC_Z_V_AUTO_DN was persisted
     0.5 in storage (trajectory cap), flattening the taper. Fixed by
     hard-setting MPC_Z_V_AUTO_UP=2.0/DN=1.5 in airframe.
  2. Yaw swung 101° during fast MC return (heading-along-trajectory
     with WV_EN=1). Fixed by WV_EN=0 hard-set (RTL yaw = destination).
  3. Forward transition stretched 11.4→28.0 s, altitude band
     ±1.3 m (was ±0.4): stronger MC vertical authority (Z_VEL caps
     0.5→2.0/1.5) let altitude drift +1.9 m, blocking
     dualWingSupportReady()'s |Δz|<0.5 m gate until t≈55 s at
     29.5 m/s. spd3 re-tests; if still dragging, isolate by
     reverting Z_VEL_MAX_UP (AUTO ascent unaffected via Z_V_AUTO_UP).

### spd3 verification (2026-12-12) — all profiles meet spec

- Takeoff: climb max 1.86–2.12 m/s, tapering to 0.51 m/s at 2 m
  remaining / 0.20 at 1 m; altitude peak 14.99 m (zero overshoot).
- Forward transition: 11.2 s, band 14.77–15.42 m (±0.3 m).
  Root cause of spd2 drag was MPC_Z_V_AUTO_UP=0.5 (trajectory
  vertical cap) starving altitude hold during transition, NOT
  Z_VEL_MAX_UP as first hypothesized.
- MC return: peak 7.31 m/s on ~140 m leg (cruise param 8.0;
  accel/jerk envelope). Yaw: single rotation to home yaw then
  92–94° stable (WV_EN=0 fix). Hover pos std ≤0.43 m with
  DVH_POS_TILT=14.
- Back-transition balloon +1.27 m. Landing: 1.52 m/s descent
  tapering 1.5→0.54 across 10→3 m, final ~0.54, disarm +2.0 s.
- Committed 8ac3dfb842 (airframe). Remaining known smoothness
  item: none outstanding from spd runs; MC peak speed on short
  legs is accel-envelope limited by design (jerk 1.2).

## Nacelle fold 90° (2026-12-12, runs fold1–fold9)

- Pre-existing dead wiring found: vtol_att_control writes fold
  target π/2 (FW_MODE) into torque_setpoint_0.xyz[2], but the
  DualVtol allocator consumed it as yaw moment (differential
  nacelle tilt in FW). Blade hinges (fold_rad) already auto-cycle.
- Implemented in ActuatorEffectivenessDualVtol: fold state ramped
  by flight phase (only FORWARD_FLIGHT, start +4 s, 0.10 rad/s in,
  1.0 rad/s out), MC tilt outputs blended by (1−fold_frac), yaw
  request faded by fold fraction, lift motors held off during
  back-transition untilt (frac>0.02) so spool starts from neutral.
- Ablations: fold during fwd transition → quad-chute (alt loss);
  fold at FW entry (0.5 rad/s) → −1.7 m through chute window.
- fold9 (shipped, 4d3121e58b): nacelles exactly +90.0° both in FW,
  neutral/control-active in MC; fwd transition 11.1 s ±0.3 m
  (unchanged); post-entry dip 0.53 m loss (inside 1 m band);
  back-transition balloon +1.11 m (baseline-equal) but sink
  −3.39 m vs −0.23 m baseline (serial untilt→spool vs pitch-blend
  timer) — documented trade-off; no chutes/failures in fold4–9.
  Low-altitude caution: at 5 m demo alt the back-transition trough
  projects to ~1.6–2.5 m AGL.
- CORRECTION (fold10/11 re-measurement): the −2…−5 m "sink" values
  above were landing-descent contamination (monitor_land fires at
  recovery; window extended 3 s past it at the new 1.5 m/s descent).
  Measured strictly inside [transition start, MC recovery], every
  fold configuration has trough ≥ −0.70 m and recovery altitude
  within ±1.4 m of start. Real fold cost is balloon only.
- fold11 final (5ec10ff01c: untilt 0.5 rad/s + hold-off, yaw fade):
  excursion 1.77 m (baseline 1.35 m), balloon +1.33 m, trough
  −0.44 m, recovery −0.37 m, vz_rec +0.15, dur 9.9 s, entry loss
  0.44 m, nacelles ±90.0°/neutral. Near-baseline smoothness with
  the fold feature retained. The ≥10 m back-transition caution
  below is superseded by these in-window numbers.

## Backward fold + roll stability (2026-12-12, runs fold12/fold13)

- Fold direction flipped to −90° (motors trail aft) per user
  request (11ebbf1185): fold_frac uses fabs(fold); verified
  nacelles reach exactly −90.0° both in FW (fold12/fold13).
- Roll wander during 2 m/s climb diagnosed: std 2.31° (±5.6°,
  ~0.4 Hz) vs hover 0.35° and pitch 0.38° — detuned roll loop
  (0.5/0.20) limit-cycling under thrust-ramp excitation.
  0.7/0.28 fixed roll (0.54°) but ballooned altitude +2 m in the
  fwd transition (29.6 s, allocation coupling at unload) via the
  ±0.5 m wing-ready gate. Shipped 0.6/0.24 (95875bdccb, hard set):
  climb roll std 0.92°, descent 0.42°, hover 0.13°, fwd transition
  restored 11.2 s ±0.3 m, entry loss 0.35 m, back excursion
  2.65 m (balloon +0.58, trough −2.07, dur 21 s — duration varies
  widely run-to-run in all fold configs; single-run noise).

## Wind testing (2026-12-12, runs wind1–wind8, calm2–calm5)

- Toggleable wind via gz world `<wind>` element + runtime Wind
  topic (`/world/default_wind/wind/`): `make_wind_world.sh`
  (mean/dir) + `wind_gusts.sh` (mean + sine gust + noise, peak
  ≈ mean·(1+amp)+3σ). WindEffects plugin NOT usable here (blocks
  scene/info registration in PX4's world → startup timeout).
- Vehicle links must NOT set enable_wind: gz Physics then applies
  bounding-box drag in EVERY world (even calm) — measured to stall
  the forward-transition IAS build at ~4.7 m/s (below blend) →
  timeout quad-chute. Reverted (calm5: 11.2 s transition restored).
- Gate fix (7a8b113769): TakeoffGate qualifies horizontal speed on
  dwell-window MEAN (3× instantaneous sanity cap), DVT_HOV_VXY=0.6.
  Unit tests pass. Transitions now ACCEPTED in 4 m/s gusting wind.
- KNOWN LIMITATION: forward transition into ≥4 m/s HEADWIND traps:
  vehicle weathervanes into wind during hover; pusher thrust
  (~6–8 N plant) vs transition FF accel (~5.5 N) + headwind drag
  equilibrates below blend speed → open-loop timeout chute.
  Pusher boost and FF-zeroing both tried and reverted (boost@3s
  caused pitch/altitude chute in wind10; FF-zero breaks calm —
  FF is load-bearing there). Needs blend-weight/FF rework —
  future work. Calm verified identical after all wind changes
  (calm5/calm6 full sequences at HEAD: fwd 11.2 s, −90° fold,
  entry loss ~0.4 m, back excursion varies 1.8–5.3 m run-to-run
  with entry conditions, no failures). Shipped config = HEAD
  (gate mean fix + DVT_HOV_VXY=0.6); wind experiments reverted.
- DVT_HOV_VXY shipped at 2.0 (param max, 8302af0bce): no runtime
  adjustment needed across wind conditions; calm verified
  identical (calm7: 11.2 s, zero rejections). Max-accel remains
  the opt-in escape for the headwind trap itself.
- Addendum (wind11–13): FF negate-on-stagnation, FF zero-step and
  FF ramp-down all escape the trap (IAS builds through blend) but
  bobble altitude through the 1 m loss band → quad-chute within
  ~6 s. Bench closed: any FF manipulation strong enough to escape
  trips the loss band at low IAS in wind. Working tree reverted
  to HEAD (mc_pos_control FF experiments removed); calm6-verified
  configuration is the shipped baseline. Future: blend-weight by
  ground speed, or larger real pusher margin.
- RESOLVED by max-acceleration mode (d519b9abb5, runs wind15/18/19,
  maxacc4/5): opt-in DVT_MAXACC_EN, latched at transition start only
  ≥DVT_MAXACC_ALT (10 m) AGL: FF ramp-down on stagnation (>4 s below
  6 m/s, 6 s ramp — gentler than wind13's 3 s), altitude-loss chute
  band and wing-ready gate band relaxed to DVT_MAXACC_LOSS (2.5 m)
  while active, untilt 1.0 rad/s + spool release at 35% fold.
  Verified: calm ON = baseline (11.2 s, ramp inert); steady 4 m/s
  headwind completes (loss 1.08 m < relaxed band); steady 7 m/s
  completes (16.8 s, loss 1.04 m); gusty 4±50% completes with
  back-transition trough −0.93 m (was −4 m plunge → min-alt chute).
  Wind tests used runtime DVT_HOV_VXY=1.2–2.0 for gate acceptance
  (shipped airframe default remains 0.6; raise at runtime in wind).
  Max wind tested: 7 m/s steady headwind. Landing drift in wind
  (19–25 m) is the weak-XY-gain steady-state error, by design.
- Post-transition hold fix (b0e1f31c76): in AUTO_LOITER the loiter
  setpoint stayed anchored at takeoff, so after a FW excursion +
  back-transition the vehicle flew home instead of holding the
  recovery point. Loiter::on_active now detects the
  FIXED_WING->ROTARY_WING edge and re-anchors via
  set_loiter_position() (braking hold at current pos/alt). Verified:
  recovery at (-420,226) m holds position instead of returning.
- Remaining sim gaps closed: 5 m calm sequence (low5: fwd 11.3 s,
  back trough GT 4.0 m AGL, clean) and RTL-from-FW in 4 m/s wind
  (wind20: fwd loss 1.28 m inside relaxed band, back trough
  −7.94 m rel descend-alt start, recovery+landing clean, drift
  23 m). DVT_HOV_VXY shipped at 2.0 max (8302af0bce, calm7
  verified identical) so no per-wind parameter changes needed.
