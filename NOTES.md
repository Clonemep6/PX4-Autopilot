# Notes — agent work log

## Dual-VTOL SITL demonstration (2026-12-10, branch agent/transition-tuning)

Verified twice from fresh boots: takeoff → hover → forward transition
(state 1→4) → 20 s FW segment → back-transition → landing → normal disarm.
See DUAL_VTOL_DEMO.md for procedure, parameter rationale, and the
feedback-signal hardware flags; TASK_STATE.md for the full diagnosis history.

| Commit | Purpose |
|---|---|
| `242cf50` (submodule Tools/simulation/gz) | fix(gz_advanced_plane): trim wing moment (cp=0, Cem0=0.0478) and size V-tail authority (2 Nm pitch / 10 Nm yaw at 20 m/s, direction=+1) |
| `bb15aa8854` | feat(vtol): gated dual-VTOL transition with altitude pitch loop; airframe 4501 sizing (FW_PR_IMAX 0.9, FW_PSP_OFF 6, FW_R_LIM 20, VT_F_TRANS_THR 0.75, landing crawl tuning, pinned FW pitch baseline) |
| `58b9ff7802` | docs(vtol): DUAL_VTOL_DEMO.md + TASK_STATE.md |
| (this commit) | docs: record demonstration commit hashes in NOTES.md |

Not pushed (per standing instructions). Hardware port blockers: lift-rotor
shaft-speed telemetry, surface position feedback, pitot airspeed, and
re-identification of DVT_S2/S3 aero coefficients — see DUAL_VTOL_DEMO.md §3.

## Resume verification (2026-12-10, run 3 = 04_36_11.ulg)

- Code audit of pitch-loop signs/bounds/anti-windup/reset paths passed
  (see TASK_STATE.md). Fresh-boot run at HEAD d7da68abb3 repeated the full
  sequence: state 4 at dt 11.3 s, 22.3 s FW segment, MC recovery, landing
  with normal disarm at 121.83 s. No code change required; this docs
  commit records the audit and baseline-vs-new comparison.

## RTL-from-FW stall fix (2026-12-11)

- `8bfc29a0af` fix(airframe-4501): correct stall/min airspeed and TECS
  climb limits. FW_AIRSPD_STALL 7→14, FW_AIRSPD_MIN 12→15,
  FW_T_CLMB_R_SP 5→1.5, FW_T_CLMB_MAX 6→2, FW_P_LIM_MAX 32→20, RTL
  demo geometry pinned (20/15/50), DVT_BK_Z_P/V_P +25% (1.75/0.065).
  Root cause: RTL CLIMBING loiter-to-alt at default 60 m demanded
  5–6 m/s climb; TECS pitched to 28°, airspeed bled 19.9→10.3 m/s
  through the plant's real 14 m/s stall (underspeed protection was
  thresholded near 11 m/s from the generic-default stall param) and
  the aircraft dived/quad-chuted (run rtl2, 22_17_53.ulg).
- Verified rtl3 at full defaults 60/30/80: climb IAS ≥19.8 m/s,
  pitch_sp ≤11.2°, full sequence to normal disarm; demo regression
  runs clean (back-transition balloon +1.11 m after BK retune).
- Pushed to origin/agent/transition-tuning at user request
  (8bfc29a0af, ce735e6b29, eb647412d8). The same airframe file
  still carries uncommitted user hunks (DVT_EN/VEL_EN boot defaults,
  airspeed_selector removal) plus rcS/px4-rc.mavlink edits — left
  untouched for the user to commit separately.

## Speed-profile round (2026-12-12)

- `8ac3dfb842` fix(airframe-4501): 8 m/s MC cruise and shaped
  vertical speed profile. CRUISE 8 / VEL_MAX 10, ACC_HOR(_MAX) 2.0,
  JERK_AUTO 1.2, DVH_POS_TILT 8→14 (trajectory accel envelope for
  DVH airframes is min(MPC_ACC_HOR, g·tan(DVH_POS_TILT)));
  Z_VEL_MAX_UP 2.0 / DN 1.5, Z_V_AUTO_UP 2.0 / DN 1.5 (were persisted
  0.5 — flattened landing taper and starved transition altitude
  hold), TKO_SPEED 2.0, LAND_SPEED 0.5 with ALT1=10/ALT2=3 taper,
  WV_EN=0 (fixed RTL destination yaw). Also landed the user's
  airspeed_selector removal (shared hunk).
- Verified spd3: climb ≤2.1 m/s tapering ≤0.5 in last metre, zero
  overshoot; MC peak 7.31 m/s (~140 m leg, cruise param 8);
  descent 1.5→0.54 taper; yaw single rotation then ±1°;
  fwd transition 11.2 s ±0.3 m; disarm +2 s. Pushed at user request.

## Nacelle fold (2026-12-12)

- `4d3121e58b` feat(control_allocator): fold dual-VTOL nacelles to
  90 deg in forward flight. Allocator ramps fold state (in FW only,
  +4 s delay, 0.10 rad/s in / 1.0 rad/s out), fades MC tilt/yaw
  authority by fold fraction, holds lift motors off during
  back-transition untilt. Fixes the dead π/2 encoding in the MC
  yaw-torque slot being consumed as a yaw moment.
- Verified fold9: nacelles +90.0° in FW, neutral in MC; fwd
  transition unchanged; entry dip 0.53 m; back balloon +1.11 m
  (baseline) but sink −3.39 m (baseline −0.23 m) — serial
  untilt→spool vs pitch-blend timer. Low-altitude caution noted
  in TASK_STATE.md. Pushed at user request.
- `5ec10ff01c` fix(control_allocator): gentler nacelle untilt
  (0.5 rad/s + motor hold-off). Re-measurement showed the reported
  sink was landing-descent contamination past recovery; in-window
  troughs are ≥−0.70 m in all fold configs. fold11 final:
  excursion 1.77 m vs 1.35 m baseline, balloon +1.33 m, trough
  −0.44 m, entry loss 0.44 m. Pushed at user request.
- `11ebbf1185` fold direction flipped to −90° (aft). `95875bdccb`
  roll loop stiffened 0.5/0.20 → 0.6/0.24 (hard set): climb roll
  std 2.31°→0.92°, descent 0.42°, hover 0.13°; 0.7/0.28 was tested
  and rejected (fwd-transition balloon via allocation coupling).
  Verified fold13 full sequence clean. Pushed at user request.

## Wind toggle/gusts + gate fix (2026-12-12)

- PX4 `7a8b113769`: TakeoffGate dwell-mean horizontal speed +
  DVT_HOV_VXY=0.6 (transitions accepted in gusting wind; calm
  behavior unchanged). gz submodule `fe9cc8b`: wind world
  generator + gust modulator scripts (runtime Wind topic;
  WindEffects plugin unusable here — blocks scene/info).
- Caution recorded: per-link enable_wind breaks calm transitions
  (gz bounding-box drag in all worlds) — do not enable on links.
- Known limitation: ≥4 m/s headwind forward transition can trap
  below blend speed (pusher vs FF+drag equilibrium) → timeout
  quad-chute. Calm verified identical (calm5/calm6 at HEAD).
  Pusher-boost and FF-zero experiments were tried in wind and
  reverted (boost: pitch/alt chute; FF-zero: breaks calm).
  Shipped = HEAD with gate fix only. Pushed.
- `d519b9abb5` feat(vtol): max-acceleration transition mode.
  Opt-in latch (height-gated), FF ramp-down on stagnation,
  relaxed chute/gate altitude bands while active, faster untilt
  (1.0 rad/s, spool at 35% fold). Verified: calm ON = baseline;
  steady 7 m/s headwind and gusty 4±50% both complete transitions
  and landings (runtime DVT_HOV_VXY raise used for gate
  acceptance in wind; shipped default stays 0.6). Pushed.
