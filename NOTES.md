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
