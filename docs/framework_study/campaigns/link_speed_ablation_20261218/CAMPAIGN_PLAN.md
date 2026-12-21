# Isolated Link Speed Cap ablation: campaign plan (fixed before results)

Request of 2026-12-18. The rules: simulation only, seed 0, two new simulations, no tuning, no replacement for the
cap, no TPPC change, no production-default change, no commit. Evidence labels as in `00_INDEX.md` §2.

## 1. Configurations

| | REF (E0) | REF_NO_LINK_SPEED (L) |
|---|---|---|
| everything in the frozen REF (D-8-5): four soft HOCBF families, accel / velocity-envelope / position-braking / slew (state-box priority) / slack bounds, TPPC v0, measured geometric term, all legacy mechanisms off, d_safe 0.10 | yes | yes |
| `link_speed_rows_enabled` | true | **false** (the existing switch) |
| runs | reused: `hard_constraint_ablation_20261216` E001 (S1) and E002 (M1), as in the minimal campaign | **new:** L01 (S1) and L02 (M1) |

**What the switch removes (V, code):**
- `ConstraintBuilder` collects `spd_pts` only under `link_speed_rows_enabled`, from the accepted obstacle points.
- Each point gets **one** row, whose allowance is `min(obstacle term, self-collision term)`.
- So the switch removes both the obstacle-related and the self-collision-related contributions, and only those.
  The `iso_*` reduced-mode row also depends on `spd_pts`, but ISO is off in REF.
- The slack column `s_spd` stays allocated. With no row referencing it, it is decoupled, and its cost ½ρs² (ρ = 500)
  makes the optimum s_spd = 0.

**Diagnostics added for L only (no algorithmic effect):**
- the per-tick diagnostic CSV (E0 has it too);
- the `tppc_study` per-tick log (E0 lacks it). The log costs CPU, so every L cell must pass the 97 Hz gate.

**Matched second REF run:** `tppc_on_off_20261218` P02 (S1) and P04 (M1, if valid by the report) are REF runs on the
current build **with** the same study log.
- They are not part of the requested comparison.
- They give (i) the run-to-run spread of REF on this seed and (ii) a log-matched REF for the TPPC/cap
  interaction (§5).

## 2. Runtime verification (per L cell)

- **(a) Live parameters** (one `ros2 param dump`, saved as `live_param_dump.yaml` in the cell):
  - `link_speed_rows_enabled: False`;
  - all other REF keys equal to E0's launch arguments and to the yaml: TPPC (`tppc_*`), slew (`slew_box_enabled`,
    `slew_yields_to_state_box`, `max_qddot_delta`, `minimal_campaign_qp_slew`), envelope, gains (`k0_cbf`, `k1_cbf`),
    slack weights, `d_safe`, legacy flags.
- **(b) Diagnostic CSV:** `n_spd = 0` and `slack_spd = 0` on every tick, and `n_obs`, `n_sc`, `n_qlim`, `n_sing` > 0 on
  some ticks (the other families are present).
- **(c) Study log:** no G row of group `G_SPD`. The `s_spd` column of G is identically 0 (decoupled), and x[s_spd] = 0
  in every solution.
- **(d) Start-up lines:** the TPPC v0 line is identical to E0's.
- **(e) Validity:** QP ≥ 97 Hz (runner gate), episode complete.

## 3. Execution

- `scripts/campaign_runner.py`: a copy of the TPPC runner, plus a QP-rate gate. A cell below 97 Hz is set back to
  pending, and the runner stops.
- Simulations run **only on AC power**. On battery the QP fell to 71–93 Hz (F-8-219).
- They are queued after the two pending TPPC M1 cells, via `scripts/after_tppc_waiter.sh`.

## 4. Metrics (unchanged `hc_metrics.py`, plus descriptive additions)

- **Safety:**
  - min truth clearance, time below d_safe, max and integrated violation, contacts;
  - self-collision minimum, σ_min, joint-position margin, joint-velocity ratio, reflex verdict and trips.
- **Task:**
  - RMS geometric distance, within 5 cm, on-path forward progress, coverage, on-path laps;
  - rejoin mean and max, max inward retreat, unnecessary retreat duration.
- **Circumvention:**
  - encounter classes from `hc_metrics`, checked on video frames;
  - per-encounter geometry from `enc_geometry.py` (as in the TPPC campaign): passed or not, side, toward-base and
    away-from-base excursions, chord, arc left off-path.
- **QP and command:**
  - full-solve rate, fallback ticks;
  - rows mean and max, and per-family rows;
  - effective decision variables: q̈ (7) plus the slack columns with at least one G entry on a tick, as a mean and a
    range;
  - solve ms p50 and p99, QP Hz, obstacle slack max;
  - requested acceleration max and RMS, jerk p50 and p99, requested-vs-executed RMS and p99.
- **Link speed** (`vlink_series.py`): the fastest control point's truth speed; the cap formula on the filter's own
  gaps (enforced in E0, reference only in L); CBFDIAG's tightest row speed and cap (E0 only).

## 5. Interaction with TPPC (lightweight)

- **E0** (no study log): from CBFDIAG and the diagnostic CSV, the share of TPPC-active time (w > 0.05) with
  link-speed rows present (`n_spd > 0`) and with `slack_spd > 0`.
- **P02 / P04** (log-matched REF): exact duals. This gives the share of TPPC-valid ticks (w ≥ 0.5,
  |m_t(b)| ≥ 0.2 m/s²) with an active link-speed row, and its tangential contribution (TPPC campaign attribution).
- **L vs E0:** v_t (TPPC's tangential relative velocity) in encounters, from the L study log and the P02 / P04 log;
  forward progress; obstacle slack; obstacle HOCBF rows active.
- **Any d_safe violation in L:**
  - the perception error at the violation, as perceived minus truth clearance from the metrics;
  - the fastest control point's speed against the allowance the cap would have imposed.

## 6. Interpretation rules (before results)

- **Run-to-run spread δ** per metric: |P02 − E0| (S1), and |P04 − E0| (M1) if P04 is valid.
  - Without P04, M1 uses S1's relative spread as a proxy, stated as such.
  - An L − E0 difference within δ is "unchanged".
- **Safety deteriorated:** in either scenario where E0 has none of these, L shows any of
  - min truth clearance < 0.10 m;
  - a contact;
  - self-collision below its 0.02 m margin;
  - σ below its floor for longer than E0;
  - a joint-limit violation or a reflex trip.
- **Performance:**
  - tracking = RMS path distance, within 5 cm, on-path laps;
  - circumvention = encounter classes plus geometry (passes, retreat depth, arc skipped).
  - **Improved:** at least 2 of the 3 tracking metrics better beyond δ in some scenario, none worse beyond δ in the
    other, and the circumvention outcome no worse.
  - **Deteriorated** is the mirror image. Otherwise: unchanged.
- **Decision table (the request's):**

  | outcome | recommendation |
  |---|---|
  | safe and improved | remove |
  | safe and unchanged | remove for simplicity |
  | safety deteriorated | retain temporarily |
  | safe but deteriorated | assess |

  A recommendation only. REF is not changed without the user's decision.

## 7. Videos

**Main videos:** `main_S1_full`, `main_M1_full`.
- Layout: REF (Link Speed Cap ON, left) | L (OFF, right), 30 s at 1×, the fixed render camera, synchronised on sim
  time.
- Strip:
  - clearance vs d_safe;
  - contour and time tracking error;
  - on-path progress;
  - TPPC w;
  - QP / fallback;
  - link speed: the fastest control point, with the cap formula's allowance dashed where enforced and dotted
    "NOT enforced" in L.

**Half-speed clips** around the closest approach.

**Not used:** arrows. E0 has no per-tick TPPC log, and identical visualisation settings require both panels alike.

**Finish:** open the two main videos in VLC.

## 8. Already established before the runs (code and earlier logs)

- **Sign convention (V, code + runtime):**
  - Stored row: a = −v̂ᵀJ_p. The QP matrix G = [−A | −e] turns it into **+v̂ᵀJ_p q̈ − s_spd ≤ (v_allow − ‖J_p q̇‖)/T**,
    i.e. v̂ᵀJ_p(q̇ + T q̈) ≤ v_allow + T s_spd, with T = 0.10 s.
  - Runtime, P02: on 19 794 logged link-speed rows, G·q̇ > 0 always (= ‖ṗ‖, minimum 0.104 m/s), and the slack
    column is −1.
  - The technical guide (8.18) has this sign. The minimal campaign report (Table 4 and the formulation) writes
    **−v̂ᵀJ_p q̈**: a documentation error. No code change.
- **The allowance that binds is the self-collision term (R):**
  - In E001, E002 and P02, every CBFDIAG sample with link-speed rows has cap = min(1.3, d_sc / 0.20) (100 %, ±0.01).
  - The obstacle term (≥ d_min / 0.10) was never the tighter one.
  - In REF the "Link Speed Cap" acts as a speed limit of about 0.44–0.55 m/s set by the arm's own self-collision gap
    (0.09–0.10 m), applied to the control points that have obstacle rows.
