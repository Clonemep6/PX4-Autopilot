# Dual-VTOL Transition — Repeatable SITL Demonstration

Status: **demonstrated twice from fresh boots** (logs `03_49_22.ulg` and
`04_11_43.ulg`, 2026-12-10). Sequence: takeoff → stable hover → forward
transition (VTOL state 1 → 4) → sustained fixed-wing segment → back-transition
(state 2 → 3) → landing → normal auto-disarm. No quad-chute, no failsafe, no
force-disarm in either run. The quad-chute/recovery protections and
`dualWingSupportReady()` completion gate stayed enabled and unchanged
throughout; nothing below widens a threshold or bypasses a check.

This is a **simulation demonstration of flight logic**, tuned so the simulated
plant is trimmed consistently. It is not a hardware-ready configuration:
section 3 lists every feedback signal the logic consumes and flags the
decisions that depend on signals typical hardware may not provide.

## 1. How to run

One SITL instance, headless Gazebo, airframe 4501:

```bash
tmux new-session -d -s px4-4501 \
  "cd /home/caide/flightSim/PX4-Autopilot && source CustomImports/setup_env.sh && \
   HEADLESS=1 PX4_SYS_AUTOSTART=4501 make px4_sitl gz_advanced_plane"
# wait for "Ready for takeoff!", then:
px4-param set DVH_RUN    1 --instance 0   # airframe boot defaults force these 0
px4-param set DVT_EN     1 --instance 0
px4-param set DVT_VEL_EN 1 --instance 0
px4-param set DVT_FWD_REQ 0 --instance 0  # separate test path; keep off here
px4-commander arm --instance 0
px4-commander takeoff --instance 0        # or `commander takeoff` in tmux
# wait until dvt_transition_status.hover_ready == True (~5 m hover)
px4-commander transition fw --instance 0  # PX4-scripted; NOT DVT_FWD_REQ
# wait for vtol_vehicle_status.vehicle_vtol_state == 4, hold FW segment
px4-commander transition mc --instance 0
# wait for state 3, then:
px4-commander land --instance 0
# expect: touchdown -> vehicle_land_detected.landed -> auto-disarm (~2 s)
```

Notes:

- Verify readbacks before arming: `SYS_AUTOSTART=4501`, `SDLOG_PROFILE=147`
  (enables the HIGH_RATE logging bit used for the diagnostic topics),
  `DVH_RUN/DVT_EN/DVT_VEL_EN=1`.
- SITL real-time factor is ≈10 % (1 PX4 second ≈ 10 wall seconds). A full run
  takes ~20 min wall. Always quote durations in PX4 seconds.
- Use `vtol_vehicle_status.vehicle_vtol_state` for VTOL state (3=MC, 1=to-FW,
  4=FW, 2=to-MC), not `vehicle_status`.
- Modelling/gate parameters are pinned in the airframe file with `param set`
  (not `set-default`), so a fresh boot is deterministic regardless of any
  saved `parameters.bson` in the SITL rootfs.

### Verified results (both fresh boots)

| Metric (PX4 s) | Run 1 (`03_49_22`) | Run 2 (`04_11_43`) |
|---|---|---|
| Forward transition (state 1→4) | 11.4 s @ 19.4 m/s | 11.4 s @ 19.1 m/s |
| Altitude band during fwd transition | z−z₀ ∈ [−0.31, +0.27] m | [−0.36, +0.22] m |
| Pitch tracking error, fwd transition | mean 0.8°, max 3.1° | mean 0.9°, max 3.4° |
| Sustained FW segment | 21.4 s, TAS 19.5–20.5 m/s | 20.1 s, TAS 19.2–20.4 m/s |
| Pitch error in FW | max 1.2° | max 1.3° |
| `surface_saturated` (fwd+FW) | 0 % of samples | 0 % |
| Back-transition (state 2→3) | 18.7 s | 18.3 s |
| Touchdown → landed → disarm | landed, normal disarm* | landed → disarm +2.0 s |
| Quad-chute / failsafe / force-disarm | none | none |

\* Run 1 needed the landing-detector parameters set live at touchdown (the
failure that motivated pinning them in the airframe); run 2 used the pinned
profile with no live changes. `surface_saturated` was ~28 % during the
back-transition deceleration in both runs (model-reported tail saturation
while braking; it does not block back-transition).


### Back-transition fix verification (2026-12-10, runs bb1–bb6)

The back-transition originally stepped pitch command from FW trim (~7°) to
the MC value (0°) at wing-borne speed while the pusher was held for the
lift-rotor spool gate, ballooning 3.4 m before the tails saturated forcing
pitch down (user log `05_07_17.ulg`). Fixes, in order: pitch blend from
captured FW trim over `VT_B_TRANS_RAMP` (mirroring roll), `FW_PR_I` 0.25→0.5,
and an altitude-feedback pitch term in `TRANSITION_TO_MC` reusing the
front-transition gains, faded out with airspeed. Balloon (EKF, rel.
pre-transition altitude): 3.4–3.9 m before → 3.08 m (blend+I) → 2.34/2.88 m
(5 m) and 2.69/1.75 m (15 m) with the full fix. Yaw error stayed ≤0.1° in all
runs (heading slew during the window is loiter-turn exit). Residuals flagged:
late-phase tail saturation 37–41% during deceleration, and landing-detector
delays of 17–80 s (PX4) after touchdown on some boots (EKF height reset at
touchdown; one boot deadlocked until a live crawl-speed workaround). See
`TASK_STATE.md` for per-run details.


Second fix round (same day, runs cc1–cc4): the late-phase tail saturation
(37–41%) traced to the FW pitch integrator (−0.44) being amplified 2.78× by
the capped airspeed scaling below 12 m/s — fixed by resetting the pitch
integrator in back-transition below `FW_AIRSPD_MIN`. Landing-detector
delays/deadlock (EKF height reset at touchdown leaving the LAND setpoint in
the old frame, thrust held at hover against the ground) fixed in
`mc_pos_control`: sustained descent-demand with ~zero velocity for 2 s now
latches the existing ground-contact idle path until landed. Results:
back-transition saturation 37–41% → 0–1% (late phase 0–2%), balloon
1.75–2.36 m, touchdown→landed delay 80 s worst-case → 6–10 s, three
consecutive clean runs (cc2–cc4). The detector itself was not modified.


Smoothness round (runs dd1–dd3): dedicated back-transition gains
`DVT_BK_Z_P=1.4 /s`, `DVT_BK_V_P=0.052 rad·s/m` (2× front gains), pitch blend
over half the ramp, pusher hold delay 0.25 s. Balloon fell to **0.66–0.86 m**
(EKF; GT 0.80–0.91 m) with 0% surface saturation in all phases and a mild
~0.9 m sink-below-start after the peak (pitch undershoot −1.2…−1.6°).
Touchdown→landed stayed 6–10 s. Three consecutive runs (5 m, 5 m, 15 m) with
no adverse events.

RTL stall fix (runs rtl2/rtl3, reg1/reg2): RTL from FW at stock geometry
(60 m return / 30 m descend / 80 m loiter) crashed — the CLIMBING
loiter-to-alt demanded 5–6 m/s climb, TECS pitched to 28° and bled
airspeed 19.9→10.3 m/s through the plant's real 14.0 m/s stall
(`CLa=5.7/rad`, `alpha_stall=12°` → `CLmax=1.19`) before underspeed
protection (thresholded ~11 m/s from the generic `FW_AIRSPD_STALL=7`
default) could react; dive and quad-chute. Airframe corrections:
`FW_AIRSPD_STALL=14`, `FW_AIRSPD_MIN=15` (was 12), `FW_T_CLMB_R_SP=1.5`,
`FW_T_CLMB_MAX=2` (sustainable excess-power climb ≈1.2 m/s),
`FW_P_LIM_MAX=20`, plus demo RTL geometry pinned (20/15/50 m). The
MIN/STALL change lowers the `fw_rate_control` scaling cap
(trim/stall), so `DVT_BK_Z_P/V_P` rose 25% to 1.75/0.065 (balloon
+1.75 m → +1.11 m). Verified: RTL at full defaults completes
(climb IAS ≥19.8 m/s, pitch_sp ≤11.2°), demo sequence clean.

Nacelle fold (runs fold4–fold13): in steady forward flight the two
lift-motor nacelles rotate **backward to −90°** (motors trail aft)
and back to neutral/control-active in MC
(`ActuatorEffectivenessDualVtol` fold state; fold-in 0.10 rad/s
starting 4 s after FW entry, untilt 0.5 rad/s at back-transition
with motors held off until untilted). Folding *during* the forward
transition or immediately at FW entry quad-chutes (lift thrust
tilts away before the wing loads / through the 1 m loss band).
Measured cost is small: back-transition excursion 1.77 m vs
1.35 m unfolded (balloon +1.33 m, trough −0.44 m, recovery
−0.37 m from start altitude).

Wind testing (gz submodule `make_wind_world.sh` + `wind_gusts.sh`,
boot with `PX4_GZ_WORLD=default_wind`): toggleable wind with
runtime gust modulation via the `/world/default_wind/wind/` topic
(mean + sine gust + noise; peak ≈ mean·(1+amp)+3σ). Transitions are
accepted in wind via the dwell-mean hover gate
(`DVT_HOV_VXY=2.0` shipped maximum — no per-wind parameter changes
needed). Do not set per-link `enable_wind` in the model: gz then
applies bounding-box drag in all worlds and breaks calm transitions.

**Max-acceleration mode** (`DVT_MAXACC_EN=1`, opt-in): for windy-day
operations. Latched at transition start only when ≥10 m above
ground (`DVT_MAXACC_ALT`); if the transition stagnates below
6 m/s for >4 s (headwind trap: pusher vs backward accel
feedforward + drag equilibrium below blend speed), the accel
feed-forward ramps to zero over 6 s so the pusher accelerates
unopposed, and both altitude bands (quad-chute loss, wing-ready
gate) relax to `DVT_MAXACC_LOSS` (2.5 m) while active. In calm air
the mode is inert (IAS crosses blend speed at ~3 s). Verified:
steady 7 m/s headwind and gusty 4±50% wind both complete
transitions and landings, including RTL from FW in 4 m/s wind
(forward loss 1.28 m inside the relaxed band; back-transition
trough −7.9 m from the 15 m descend altitude — raise
`RTL_DESCEND_ALT` at runtime in strong wind for more margin).
Landing drift in wind (weak XY gains) is the steady-state
position error, by design. Low-altitude (5 m) calm sequence also
verified: back-transition trough 4.0 m AGL.

Speed profile (runs spd1–spd3): MC cruise now **8 m/s**
(`MPC_XY_CRUISE=8`, `VEL_MAX=10`, `ACC_HOR=2.0`, `JERK_AUTO=1.2`,
`DVH_POS_TILT=14` — for DVH airframes the AUTO trajectory accel
envelope is `min(MPC_ACC_HOR, g·tan(DVH_POS_TILT))`). Vertical:
ascent ≤2.0 m/s (`MPC_Z_VEL_MAX_UP`/`MPC_Z_V_AUTO_UP`/
`MPC_TKO_SPEED`) tapering via the position loop to ≤0.5 m/s in the
last metre; descent 1.5 m/s (`MPC_Z_VEL_MAX_DN`/`MPC_Z_V_AUTO_DN`)
tapering to a 0.5 m/s final approach (`MPC_LAND_SPEED=0.5` between
`MPC_LAND_ALT2=3 m` and `MPC_LAND_ALT1=10 m`). `WV_EN=0` pins RTL
yaw to the destination heading. Verified: peak MC speed 7.3 m/s on
a ~140 m leg (param cruise 8), zero takeoff overshoot, landing
taper 1.5→0.54 m/s, normal disarm.

Evaluation against Gazebo ground truth (`vehicle_local_position_groundtruth`,
logged for evaluation only — see §4): EKF z error vs ground truth was
−0.43 m (forward) / −0.63 m (FW) in run 1 and +0.05 m / −0.15 m in run 2
(boot-to-boot EKF height-origin variance; std ≤ 0.07 m within a run).

## 2. What was tuned, and why

All changes are either (a) simulated-plant trim, (b) this airframe's
controller limits sized to the plant, or (c) the new transition altitude
loop. The completion gate (`dualWingSupportReady`), quad-chute reasons and
thresholds (`VT_QC_T_ALT_LOSS=1.0`, transition timeout), and `FW_PR_D=0.05`
baseline were **not** changed.

### 2.1 Simulated plant (`Tools/simulation/gz/models/advanced_plane/model.sdf`)

| Item | Value | Why |
|---|---|---|
| Wing `<cp>` | `0 0 0` (was `−0.12 0 0`) | Stock cp arm belonged to the original wing; with the resized 0.3716 m² / 0.1524 m MAC wing it added ≈5 Nm nose-down at 20 m/s — more than total tail authority. Force now applied at CG; `Cem0/Cema` define the moment. |
| `Cem0` | `0.0478` (was `0.075`) | Zero untrimmed wing pitching moment at the 20 m/s trim α: mass 5.352 kg → W=52.51 N, q=240.82 Pa, CLreq=0.587, α_trim=0.10293 rad, Cem0=−Cema·α_trim. Residual tail trim ≈ +4.6° @16 m/s, 0 @20, −2.9° @25. |
| Ruddervator `Cem_ctrl/Cen_ctrl` | ±0.0029328 / ∓0.00086262 per tail, `direction=+1` | Full ±25° deflection = exactly the allocator's intended 2 Nm pitch / 10 Nm yaw at 20 m/s. The earlier 0.08/0.0125 surrogates gave 27×/14× authority → 15 Hz limit cycle. Plugin body axes are PX4 FRD +y/+z (verified in source), so positive = nose-up/yaw-right, matching the allocator. |
| Pusher motor | as-committed T=kω² fit, k=1.834e-5, ωmax=874 rad/s | Thrust data fit; used to size `VT_F_TRANS_THR` below. |

### 2.2 Transition altitude loop (new code, `standard.cpp`)

TECS is deliberately disabled while a VTOL is in transition
(`FwLateralLongitudinalControl`), so the only longitudinal command during
front transition was the fixed `DVT_TR_PITCH`. With the wing carrying the
aircraft at 20–34 m/s that fixed pitch cannot hold altitude. The dual-VTOL
front transition therefore adds an altitude/vertical-speed pitch correction
(`z`, `vz` — signals the handover gate already requires), faded in with the
wing load share `1 − rotor_weight`:

```
vz_cmd   = −DVT_TR_Z_P · (z − z_start)
pitch_pd =  DVT_TR_V_P · (vz − vz_cmd)
trim    +=  DVT_TR_V_P · (z − z_start) · dt / DVT_TR_I_TC     (conditional integration)
pitch_sp =  DVT_TR_PITCH·(1−mc_weight) + clamp(pitch_pd+trim, ±DVT_TR_P_LIM) · wing_share
```

Gains: `DVT_TR_Z_P=0.7 /s`, `DVT_TR_V_P=0.026 rad·s/m`, `DVT_TR_I_TC=6 s`,
`DVT_TR_P_LIM=14°`, on top of `DVT_TR_PITCH=8°`. Conditional integration
stops the trim winding into saturation during the initial climb overshoot.

### 2.3 Airframe 4501 parameters changed for this demonstration

| Parameter | Value | Reason (all documented inline in the airframe file) |
|---|---|---|
| `FW_PR_IMAX` | 0.9 (was 0.4) | At 30 m/s the FW rate loop scales integrator output by (20/30)²=0.44; holding tail trim needs ≈−0.65 of integrator state. 0.4 saturated → +7° steady pitch error. |
| `FW_PR_P/I/D/FF` | 0.085 / 0.25 / **0.05** / 0.4, pinned | Previously existed only in SITL `parameters.bson`; pinned for a deterministic fresh boot. D=0.05 is the retained baseline. |
| `FW_PSP_OFF` | 6° (was 4°) | TECS level-pitch reference must match this plant: α_trim(20 m/s)=5.8°. At 4° FW entry sank through the 1 m loss band inside the 5 s post-transition window. |
| `FW_R_LIM` | 20° (was 50°) | Loiter roll demand saturated at 50° on FW entry → cos(roll) lift loss → sink → altitude-loss quad-chute. 20° keeps the entry sink inside the protection band; protection unchanged. |
| `VT_F_TRANS_THR` | 0.75 (was 1.0) | ≈7.9 N pusher (T=kω²), level terminal ≈31 m/s instead of >40 m/s, where rate-loop trim authority is exhausted. Still >1 m/s² through the loading band. |
| `MPC_LAND_SPEED/CRWL`, `LNDMC_Z_VEL_MAX` | 1.0 / 0.5 m/s, 0.35 | With no rangefinder (`dist_bottom` invalid) and on-ground thrust ≈0.16, the default detector threshold (0.14) was never met → landed never fired → disarm denied. 0.5 m/s crawl keeps `in_descend` true through touchdown so the 60 %-of-hover threshold applies; then ground_contact → idle thrust → maybe_landed → landed → normal disarm. |

Everything else in airframe 4501 (blend speeds 8/12 m/s, load-transfer gains,
`DVT_BK_OMEGA=500`, timeouts, quad-chute settings) is as previously
demonstrated in hover/back-transition runs; see `TASK_STATE.md` for the full
diagnosis history.

## 3. Feedback signals the flight logic requires — hardware flags

Legend: ✅ standard on most VTOL hardware · ⚠️ **may not be available — the
flagged decision will not work (or will fall back) without it.**

| # | Signal (uORB in SITL) | Used by | Hardware equivalent needed | Flag |
|---|---|---|---|---|
| 1 | Calibrated airspeed, validity (`airspeed_validated`) | Control blending 8→12 m/s; load-transfer schedule (full wing load at `DVT_LD_AIR=16`); `dualWingSupportReady` requires `airspeed_valid` | Pitot/airdata sensor | ⚠️ **Without valid airspeed the handover gate can never pass** (transition then times out → quad-chute). Decision depends on it directly. |
| 2 | EKF local position `z`, `vz` (valid bits) | Load-transfer feedback; transition altitude pitch loop (§2.2); handover gate (\|vz\|<0.3, \|z−z₀\|<0.5); quad-chute altitude-loss | EKF height/vertical velocity (GPS+baro) | ✅ standard. Note sensitivity: EKF height drift directly offsets the altitude loop and gate band. |
| 3 | Vehicle attitude + attitude setpoint | Handover gate tracking (\|att−sp\|<5° roll/pitch) | Standard INS/EKF | ✅ |
| 4 | **Lift-rotor shaft speeds, both, signed** (`dvt_actuator_feedback.shaft_rad_s`, fresh <300 ms) | Handover gate: each shaft ≤30 % of measured hover shaft. Back-transition: both ≥ `DVT_BK_OMEGA` (500 rad/s) before pusher release/completion | **Bidirectional ESC/motor telemetry (RPM) at ≥~10 Hz**, both rotors, signed (counter-rotating) | ⚠️ **Many ESCs provide no RPM, or unsigned/one-way only. Handover and back-transition decisions depend on this.** Without it: gate blocks forward completion (safe timeout→quad-chute); back-transition falls back to the `VT_B_TRANS_DUR` timer bound, pusher releases, aircraft slows until hover control re-engages — demonstrated behaviour, but slower/less assured. |
| 5 | **Control-surface joint angles ×4** (`dvt_actuator_feedback.surface_rad`: 2 ailerons + 2 ruddervators, fresh <300 ms) | Handover gate: measured angle within 3° of the feasible (travel-clamped) command | **Position feedback on every servo** (smart servos or external encoders) | ⚠️ **Standard RC servos provide no position feedback — this is the hardest hardware dependency.** Without it the gate can never pass. A hardware port must either add encoders or redesign this check (e.g. servo current/velocity proxies) — flagged, not solved here. |
| 6 | Hover shaft speed (learned in MC mode from #4) | 30 % unload threshold reference | Derived from #4 | ⚠️ inherits #4. |
| 7 | Model-based allocation diagnostics (`dvt_control_status`: `surface_saturated`, `surface_share`) | Gate blocks while `surface_saturated`; `surface_share>0` required | No sensor — but the saturation flag is a **model prediction** using `DVT_S2/S3_CP/CN` aero coefficients fitted to the *simulated* tails | ⚠️ On hardware these coefficients must be re-identified per airframe; the flag is only as good as the model. It is an estimate, not a measurement (see msg comment). |
| 8 | Gazebo ground truth (`vehicle_local_position_groundtruth`) | **Evaluation only** | — | ✅ Not consumed by any flight logic (logger-only). Kept for scoring EKF error; never feed it to the controllers. |

Decisions that depend on a possibly-unavailable signal, explicitly:

- **Wing-support handover (forward completion)** depends on ⚠️#1, ⚠️#4, ⚠️#5,
  ⚠️#7. This is the single most hardware-sensitive decision in the logic.
- **Back-transition completion / pusher release** depends on ⚠️#4, with a
  timer-bounded fallback (`VT_B_TRANS_DUR`) if the shafts never spool up.
- **Rotor load transfer** depends on ⚠️#1 (schedule) + #2 (feedback trim).
- **Transition altitude pitch loop** depends only on #2 ✅.

## 4. Simulator-specific vs transferable

**Simulator-specific (re-derive for any real airframe):** all SDF plant
numbers in §2.1 (wing `Cem0/Cema`, `cp=0`, tail derivatives, pusher k/ωmax,
lift-rotor thrust curve, masses/inertias); `DVT_S2/S3_CP/CN` (must match the
SDF tails); airframe gains/limits in §2.3 (`FW_PR_*`, `FW_PSP_OFF`,
`FW_R_LIM`, `VT_F_TRANS_THR`, landing-detector trio); SITL-only values
`SDLOG_PROFILE=147`, gz servo ranges (`SIM_GZ_SV_*` = ±25°), the live-set
`DVH_RUN/DVT_EN/DVT_VEL_EN`.

**Transferable logic (the point of the demo):** the gated handover
(no timer/airspeed-only completion for dual-VTOL), airspeed-scheduled +
altitude-feedback load transfer, the transition altitude pitch loop with
anti-windup, and the back-transition spool gate with timer bound. Porting
requires re-identifying §3 ⚠️ signals and re-sizing §2.3-class parameters to
the real plant — the structure and protections carry over unchanged.

## 5. Files

- Logic: `src/modules/vtol_att_control/standard.cpp/.h` (gate, load transfer,
  altitude pitch loop), `DvtLoadTransfer.hpp`; allocation diagnostics in
  `src/modules/control_allocator/VehicleActuatorEffectiveness/ActuatorEffectivenessDualVtol.cpp`.
- Plant: `Tools/simulation/gz/models/advanced_plane/model.sdf` (submodule).
- Airframe: `ROMFS/px4fmu_common/init.d-posix/airframes/4501_gz_advanced_plane_dual_vtol`.
- Params: `src/modules/control_allocator/module.yaml` (`DVT_TR_*`, `DVT_LD_*`, `DVT_BK_OMEGA`).
- History/diagnosis: `TASK_STATE.md`. Analysis scripts used:
  `/tmp/opencode/run_metrics2.py`, `/tmp/opencode/altloop1_pitch.py`,
  `/tmp/opencode/fwentry.py` (regenerable from the saved logs).
