# TPPC ON vs OFF: campaign plan (fixed before results)

Request of 2026-12-18. Simulation only, seed 0, two scenarios, no tuning, no redesign, no production-default change,
no commit. Evidence labels as in `00_INDEX.md` §2.

## 1. Frozen reference (D-8-5)

E0 of `minimal_architecture_20261218` is the reference architecture for the TPPC research: the REF of D-8-4
(audit `refactoring/TPPC_REF_ARCHITECTURE_AUDIT.md`).
- **Ten families:**
  - soft: obstacle, self-collision, joint-limit and singularity HOCBF, and the Link Speed Cap;
  - hard: acceleration bounds, velocity envelope (with the flat cap 0.7·q̇_max), position braking, slew rate
    (yielding to the state box), slack bounds.
- **Mechanisms:**
  - geometric term measured, obstacle-acceleration term off;
  - State Governor, Retreat Cap, PIECE, zone fade, go-around, lateral evasion, outrun and livelock escape off;
  - TPPC v0 on.
- **Settings:** d_safe 0.10 m, QP 100 Hz.

**Verified at runtime per cell** (R), by the live-parameter probe (`scripts/hc_cell.py` CHECK list) and the
filter's start-up lines. The record is in `manifests/P##.json`.

## 2. Configurations

| | B: HOCBF only | T: HOCBF + TPPC v0 |
|---|---|---|
| `tppc_enabled` | false | true (REF) |
| q̈_ref | q̈_nom | q̈_nom + b_T |
| everything else | REF | REF |
| `publish_task_preview` | true (the commander is identical; the preview is only published) | true |
| `tppc_study_shadow` | true: the v0 bias is computed on B's own state and **never added** | – |
| `tppc_study_log` | per-tick pickle | per-tick pickle |

**New experimental code** (default off, uncommitted):
- **`tppc_study_shadow`:** the builder then fills `tppc_geom` (geometry only), and the filter computes `tppc_step`
  without adding it.
- **`tppc_study_log`:** writes per tick:
  - q̈ before TPPC, b_T (applied or shadow), the TPPC geometry (h̄, J_p, n̂, label, p_cp, o, v_o, offset), J̇_p q̇,
    t̂, w, ĥ, v_t, the tangent source and the task preview;
  - the exact QP: G and h of the real rows, row families, both boxes, q, x, the duals y, status;
  - q and q̇.

**Isolation checks:**
- **(a) Unit test:** with the shadow, the builder's rows are bit-identical to TPPC off
  (`test/test_tppc_study.py`).
- **(b) B, every tick:** −q[:7] = q̈_nom exactly, and q̈_ref − q̈_nom = 0. The shadow bias is never in the QP.
- **(c) T, every tick:** −q[:7] = q̈_nom + b_T exactly.
- **(d) Live parameters:** equal in B and T except `tppc_enabled` and `tppc_study_shadow`.
- **(e) Start-up lines:** none of the legacy mechanisms (go-around, lateral evasion, outrun, livelock, governor,
  retreat cap) logs as active.

The shadow and the log cost CPU in both arms alike. Each cell is accepted only at ≥ 97 Hz QP and with the
episode completed.

## 3. Scenarios and reuse

- **Scenarios:** S1 `pentagon_on_path` (static) and M1 `pentagon_lateral_osc` (moving). Seed 0, 30 s, scene
  `diag`, RTF 0.3, harness identical to the previous campaigns.
- **T is re-simulated** (P02 S1, P04 M1): E0's recordings lack every per-tick quantity of §5–§7 (q̈_nom, b_T,
  J_p, n̂, t̂, the QP and its duals).
- **E0 (E001 / E002) is imported as reference rows R01 and R02.** T and E0 have the same configuration (except for
  the diagnostic log), so their difference is a direct measure of the run-to-run spread on this seed. Differences
  between B and T smaller than T − E0 are not interpreted.
- **Run order:** B1, T1, B2, T2.

## 4. Primary metrics

`scripts/hc_metrics.py`, unchanged:
- **Safety:** min truth clearance, time < d_safe, max and integrated violation, contacts, self-collision minimum.
- **Tracking:** RMS geometric distance, within 5 cm, on-path progress (counted only off the interior, so shortcuts
  earn nothing), coverage, on-path laps, rejoin mean and max, max retreat, unnecessary retreat (depth and duration).
- **Circumvention:** the existing encounter classifier (unsafe, stop, retreat with depth > 0.15 m, shortcut,
  circumvention, partial or censored), with tangential share, encounter progress and skipped degrees.
  - A circumvention with an inward dip > 0.10 m is labelled duck-and-pass, not clean.
  - Every class is checked on video frames before the report.

## 5. TPPC decomposition (closest point of TPPC's own geometry)

**Directions:**
- J_p, n̂ and t̂ are those of the row TPPC reads on that tick: the closest obstacle row (h̄ minimum).
- n̂ points from the obstacle to the control point (outward).
- t̂ is the TPPC tangent after the tick (T: applied; B: shadow).

**Mapped accelerations** (J_p q̈ only, "mapped"), for X ∈ {q̈_nom, b_T, q̈_ref, Δq̈_QP = q̈_safe − q̈_ref, q̈_safe}:
m_t(X) = t̂ᵀJ_p X and m_n(X) = n̂ᵀJ_p X.
- The Cartesian acceleration of the point adds J̇_p q̇ (logged) and is reported separately.
- q̈_exec is **not** used for the decomposition: it is a finite difference of the joint velocities, too noisy at
  100 Hz. It is reported only as a smoothed RMS against q̈_safe.

**Per-tick ratio:** on ticks with w ≥ 0.5 and |m_t(b_T)| ≥ 0.2 m/s² only, c = −m_t(Δq̈_QP) / m_t(b_T).
- Classes:
  - **survives:** c ≤ 0.25;
  - **attenuated:** 0.25 < c < 0.75;
  - **cancelled:** 0.75 ≤ c ≤ 1.25;
  - **reversed:** c > 1.25.
- Below these validity conditions no ratio is computed.
- c attributes the whole QP correction to TPPC, which is not causal. The causal estimate is §6b.

## 6. Constraint influence

**(a) Exact attribution of the QP correction by row.**
- Stationarity of the OSQP problem (P x + q + Aᵀy = 0, P = I on the q̈ block, checked from the logged P diagonal)
  gives Δq̈_QP = −Σ_i y_i A_i,q̈. That sum splits Δq̈_QP over rows: obstacle, self-collision, joint-limit,
  singularity and link-speed rows, plus the identity rows of the box.
- A box row is attributed to the **slew** when the active bound is the slew-tightened one (box bound ≠ state bound),
  otherwise to the **state bounds**.
- Each part is projected on t̂ and n̂. The residual of the identity is reported (KKT accuracy).

**(b) Paired offline solves.** At up to 12 ticks of T, chosen by rule (w ≥ 0.5 and |m_t(b_T)| ≥ 0.2 m/s², spread
over the encounters, largest |m_t(b_T)| per encounter first):
- the logged QP is solved twice with OSQP, with the same settings: once with q̈_ref = q̈_nom (OFF), once with
  q̈_ref = q̈_nom + b_T (ON);
- Δq̈_TPPC,eff = q̈_safe,ON − q̈_safe,OFF, reported against m_t(b_T);
- sanity check: the ON solve reproduces the logged q̈_safe;
- this is a local, fixed-state estimate, not a closed-loop prediction.

## 7. Predictive component

Per encounter (obstructing encounters of §4, B and T):
- **Timing:** first TPPC activation (w > 0.05) before the encounter, lead time to the closest approach, and w at
  the closest approach.
- **Prediction:** predicted conflict time τ_k* (recomputed offline with `tppc.predict_conflict` from the logged
  preview and geometry) and predicted minimum clearance ĥ + d_safe, against the actual truth minimum.
- **Tangent:** the source (goal / obstacle / fast), the number of side flips (t̂ₖ·t̂ₖ₋₁ < 0), and the tangential
  relative velocity v_t.
- **Direction consistency:**
  - task: the cosine between t̂ and the preview direction (P₁ − P₀);
  - base: the cosine between t̂ and the horizontal unit vector from the CP toward the robot base. Positive means
    toward the base.

In B these are the shadow's, i.e. what TPPC would have asked on B's trajectory.

## 8. Videos and plots

- **Main videos:** `main_S1`, `main_M1` (B | T), full length and a half-speed clip, with the strip of the previous
  campaigns: clearance vs d_safe, path error, progress, TPPC w, QP infeasible / fallback.
- **Arrows (n̂, t̂):** drawn only if they can be projected reliably into the render camera; otherwise this is stated.
- **Diagnostic plot per scenario:** clearance, tracking error, w, and m_t of q̈_nom, b_T, q̈_ref, Δq̈_QP and
  q̈_safe (T); B's shadow m_t(b_T) for comparison.
- **Finish:** the two main videos are opened in VLC.

## 9. Changes after the start

1. **(2026-12-18 19:48) P03 and P04 (M1, B and T) invalid.**
   - Both ran the QP at 67–68 Hz with the same median iterations (25), 1.6× solve time and RTF 0.298.
   - The host journal shows display-modeset events at 19:40 and 19:43; this is the F-8-213 class.
   - The S1 cells (99.6–99.7 Hz) are valid.
   - Both M1 cells are rerun as P03r1 and P04r1. The invalid metrics are kept in `metrics/invalid/`.
2. **(2026-12-18 19:56) The reruns P03r1 and P04r1 are invalid too** (93 and 71 Hz).
   - The host is **on battery**: `ACAD online=0`, BAT1 discharging at 87–89 %.
   - The M1 pair is rerun only on AC power, by a waiter that starts the runner when the AC adapter is online
     (`logs/ac_waiter.out`).
   - No gate is relaxed.

3. **(2026-12-18 20:05–20:15) Additions after the S1 results.** These are descriptive only: no class, threshold
   or ranking changes.
   - **`scripts/enc_geometry.py`:** per obstructing encounter, from ground truth:
     - whether the hand passed the ball's phase in the task direction, and on which side (base side x < 0.35,
       far side x > 0.45, in plane inside or outside the circle);
     - the max excursions away from and toward the base;
     - the min in-plane radius (a chord);
     - the arc not traversed on the path between leaving and rejoining it, less the arc the ball blocks.
     - **Why it was added:** the existing `skipped_deg` only counts sectors crossed **in the task plane**
       (|x − 0.4| < 0.10). B's chords run 11–15 cm behind the plane, so they are invisible to it, although the
       frames show them.
   - **Paired solves:** they also record the active G families of the OFF solve and the split
     m_t(Δ_eff) = m_t(b) + m_t(q̈_on − q̈_ref,on) − m_t(q̈_off − q̈_nom). This was needed to explain ratios < 1 when the
     ON solve has no active row.
   - **Arrows:**
     - Pinhole intrinsics fitted to the green nominal-path markers of one B frame (`scripts/calib.py`, fixed
       camera pose of `render_cell.sh`): median error 1.5 px, p90 5.6 px.
     - Drawn at TPPC's closest control point: n̂ in cyan (0.10 m), t̂·w in magenta (0.15 m·w), applied in T and
       shadow in B.
