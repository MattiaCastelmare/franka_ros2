# R5 E0: offline decomposition of the retreat and stall (read-only). Report and updated plan

> **Record status.** Written 2026-12-02 (C-098) from the E0 report the user received. Numbers unchanged; the saved
> scripts were re-run from the evidence directory and reproduce them (§7). The F-E0-n findings are filed as
> F-8-155…F-8-164 (§6). Simulation-free, repository untouched by E0 itself. E1–E3 and the perception comparison
> are recorded in [R5_E123_EXPERIMENTS.md](R5_E123_EXPERIMENTS.md).

## Context

**What was approved.** E0 only, approved 2026-12-02: an offline decomposition of existing data, to find
out why the FR3 retreats instead of circumventing while preserving the task.
- No repository file was modified, nothing was simulated, nothing was committed.
- d_safe = 0.10 m throughout. Safety is judged on truth, with no tolerance.

**Data.** `~/franka_baseline_evidence/cbf_reactivity/wei_circulation_20261201/container_cells`, 27
cells:

| Scenario | Seeds | Arms |
|---|---|---|
| on-path, moving (`pentagon_lateral_osc`), combined | 0, 1, 2 | **A** (CBF only), **B** (`full`: existing mechanisms), **C** (A + go-around) |

Dh/Ds are kept as comparators, but not decomposed: the Wei solve path fails inside my replay harness
(F-8-158).

**Method.** Throw-away scripts in the session scratchpad. They run in the container and write only to
`/home/user/e0_20261202/out`.

1. `e0_replay.py`: open-loop replay of the real `CBFSafetyFilter` on the recorded bag.
   - Each cell's own `sets` and `stage5_set` are applied. The Stage-5 tool did not do this (F-8-155).
   - Captured per tick: received nominal, State Governor before/after, tangential, go-around bias, cut
     and side, evasion biases, QP target and solution, rows, boxes, slack and margins.
   - **The chain closes exactly**: received nominal + governor change + biases = QP target, residual 0.
   - Fidelity against the recorded `q̈_safe`: median relative error 0.1–1.7 % (A), 1.1–2.9 % (B) and
     1.9–3.6 % (C). p95 ≤ 0.25 rad/s² on-path and ≤ 1.0 rad/s² moving.
2. `e0_cmd.py`: exact decomposition of every commander nominal through pinocchio.
   - Terms: a_d, Kp·e_sat, Kd(v_d − v), −J⁺J̇q̇, orientation loop, null space, per-joint clip.
   - Residual about 1e-15.
   - Joined to the filter ticks by exact vector equality: 88–92 % of ticks.
3. Projections at the TCP: J·(term), along the path direction, along x̂ (−x = toward the base) and away
   from the ball. Go-around cells are also projected at the go-around CP onto its held side t̂.
4. **Withdrawal budget.** For each episode where the TCP moves more than 5 cm toward the base, the
   x-accelerations are integrated from 0.3 s before onset to peak speed.
   - Including J̇q̇, the model reproduces the measured Δv (−0.278 vs −0.282 m/s in moving A).
   - The plant follows `q̈_safe`: per-joint correlation 0.96–0.99 at zero lag.
5. **Open-loop counterfactuals** on the same states: `nomargin` (uncertainty, latency and standoff
   off) and `kappa` (curvature term on). These are first-order attributions only; closed-loop effects
   are not captured.
6. Perception: every `/cbf/per_link_distances` ball hit against `truth.npz`, about 40 k samples in 45
   cells.

**Labels:**

| Label | Meaning |
|---|---|
| V | Code |
| D | Derived |
| R | Recorded |
| R* | Computed in E0 from existing logs |
| I | Inferred |
| U | Unverified |

**Conventions.**
- "Near" means truth gap < 0.25 m.
- Values are m/s² at the TCP, means over near ticks of the 3 seeds pooled.
- **On-path seeds 0–2 are near-replicates**: per-seed spread ≤ 0.01. So on-path is effectively n = 1
  (F-8-164). Moving and combined seeds do vary.

---

## 1. Root cause in brief (R* unless labelled otherwise)

### Static obstacle on the path

1. **The forward task drive is removed whatever the arm.** Forward is into the ball.

   | Arm | What removes it (along the path) | Target, path component |
   |---|---|---|
   | A | QP correction −1.36 | +1.28 |
   | C | **push cut −1.40** | +0.04 left |

   This is unavoidable and not a defect by itself.
2. **What should carry the arm around is the tangential balance at the go-around CP, and it is zero.**
   Along the held side t̂, on engaged ticks (93 % of near ticks):

   | Term | Along t̂ |
   |---|---|
   | Go-around bias | **+0.73** |
   | Nominal after the governor | **−0.71** (Kp·e −0.41, Kd(v_d − v) −0.37, a_d −0.11, rest +0.18) |
   | QP | −0.015 |
   | Net | **+0.002** |

   - Measured tangential speed vt p50 −0.008 m/s against a 0.25 target.
   - **The nominal opposes go-around on 98.5 % of engaged ticks, and overpowers it on 47 %.**
   - The stall sits in the **objective**: task against go-around. The barrier is not involved: the QP
     correction is 0.08 rad/s² median.
3. **The opposition grows with the reference lead.** With the phase governor off, the reference runs
   ahead of the EE.

   | Reference lead | Share of engaged ticks | Nominal along t̂ |
   |---|---|---|
   | > 1 rad | 42 % | −1.13 |
   | < 0.5 rad | 27 % | −0.26 (the Kd(v_d − v) and a_d terms along the path) |
   | EE ahead | 12 % | Kp·e −1.35 (pulled back) |

4. **The held side disagrees with the side the task wants.**
   - All 5 engagements per run choose "up/outward": t̂·ẑ +0.35, t̂·x̂ +0.28.
   - The side is set from the instantaneous intent at engagement and never flips
     (`go_around.py`, V). The reference then continues past the ball, and its pull points around the
     other side.
5. **Not causes at the on-path stall:**

   | Candidate | Measured |
   |---|---|
   | State Governor | fades 0.1 % of near ticks |
   | Dynamic margins | h_unc + h_lat < 0.5 cm; counterfactual Δ ≤ 0.03 |
   | κ | counterfactual Δ along the path +0.01 |
   | Slew | box share 1 % |

### Moving obstacle (`pentagon_lateral_osc`)

1. **The withdrawal toward the base is unnecessary.**
   - 3–4 episodes per 30 s, each 0.26–0.35 m deep.
   - Each **starts at a truth gap of 0.33 m** (p10 0.19, p90 0.44), and the **minimum truth gap during
     the episode is 0.22–0.28 m**: more than 2 × d_safe.
2. **The only −x source is the QP's obstacle rows.** Budget (integrated, m/s):

   | Arm | QP | Task (Kp·e, Kd(v_d − v)) | Measured Δv |
   |---|---|---|---|
   | A | −1.65 | +1.96 (+0.66, +1.30) | −0.28 |
   | B | −1.84 | | −0.28 |

   - **The reference evolution restores; it does not cause the withdrawal.**
3. **About 60–67 % of the QP's −x push is the dynamic margins** (open loop):

   | Arm | Margins-off Δ (m/s) | κ-on Δ (m/s) |
   |---|---|---|
   | A | +1.11 of −1.65 | +0.06 (~4 %) |
   | B | +1.04 of −1.84 | +0.05 |

   - The rest is the barrier projection itself. The ball moves inside the task plane, the arm's CPs sit
     behind it, n̂·x̂ ≈ −0.9, and the minimum-norm projection acts along n̂ (D).
4. **Two task-side amplifiers:**
   - The commander's **per-joint q̈ clip** removes 0.59 (A) / 0.89 (C) m/s of the +x restoring pull. It
     is active on 73–75 % of onset ticks, mostly joints 2–4.
   - In C, the **push cut** cancels the plane-restoring pull, because returning to the plane means
     "into the ball": −0.50 m/s.
5. **In C the barrier cancels go-around.**
   - Along t̂: QP −0.37 against the bias +0.50; nominal −0.07.
   - Go-around is engaged on 73 % of near ticks, yet vt p50 is 0.02 m/s.

### Perception (item 6)

- The static offset (+3.9 cm) is the mask-dilation margin (+4.8 cm) minus visibility (−0.9 cm).
- On the moving ball, perception is **optimistic** in more than 10 % of near samples (−2.7 cm at p10),
  a visibility effect.

---

## 2. Decomposition results by item

### 2.1 Static on-path: who cancels whom (item 1)

TCP projection, mean over near ticks:

| Term | A path | A x̂ | A away | B path | B x̂ | C path | C x̂ | C away |
|---|---|---|---|---|---|---|---|---|
| a_d | −0.12 | 0 | +0.03 | −0.12 | 0 | −0.13 | 0 | +0.04 |
| Kp·e_sat | +0.79 | +0.43 | −1.11 | +0.74 | +0.54 | +0.72 | +0.13 | −1.21 |
| Kd(v_d − v) | +0.75 | +0.33 | −0.96 | +0.68 | +0.35 | +0.58 | +0.11 | −1.11 |
| other (J̇q̇ comp, rot, null, clip) | −0.14 | −0.14 | +0.27 | −0.15 | −0.18 | −0.13 | +0.04 | +0.30 |
| State Governor | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 |
| tangential bias (B) | – | – | – | +0.47 | +0.23 | – | – | – |
| go-around bias | – | – | – | – | – | +0.39 | +0.18 | −0.02 |
| push cut | – | – | – | – | – | **−1.40** | −0.33 | **+1.89** |
| QP correction | **−1.36** | −0.55 | **+1.80** | **−1.70** | −0.86 | −0.11 | −0.03 | +0.13 |
| **q̈_safe** | −0.08 | +0.08 | +0.02 | −0.07 | +0.07 | −0.07 | +0.09 | +0.04 |

**QP attribution on-path** (NNLS on the KKT columns of the active rows and boxes, R*):
- obstacle rows 98–100 %, boxes ≤ 2 %;
- the QP is non-zero on 82–84 % (A/B) and 56 % (C) of near ticks;
- median ‖correction‖: 3.48 (A), 4.73 (B), **0.08 (C)** rad/s².

**Reading.**
- In A and B, the barrier converts the task's forward push into zero progress.
- B's tangential bias (+0.47) is simply absorbed by a larger QP correction (−1.70). Its push is not
  tangential at the ball (F-8-141 consistent).
- In C, the cut does the barrier's job, and progress is decided by the tangential balance (§2.2).

**Combined scenario.** Same picture. A: QP −1.00 along the path; C: cut −0.88, go-around +0.19, QP −0.12.
- The NNLS split between obstacle and retreat-cap rows is ill-conditioned in combined A/B: the rows are
  near-collinear and opposite. Only their sum (about 1.2 × ‖δ‖) is meaningful. **Data insufficient** for
  a per-family split there.

### 2.2 Does the nominal counteract go-around? (item 2) Yes, almost always

Along t̂ at the go-around CP, on engaged ticks (w > 0.5):

| Scenario | Engaged / near | Bias | Nominal | of which Kp·e / Kd(v_d − v) / a_d / rest | QP | Net | Opposes | Overpowers | vt p50 |
|---|---|---|---|---|---|---|---|---|---|
| on-path | 93 % | +0.73 | **−0.71** | −0.41 / −0.37 / −0.11 / +0.18 | −0.02 | +0.00 | **98.5 %** | 47 % | −0.008 |
| combined | 75 % | +0.61 | −0.58 | −0.19 / −0.43 / −0.10 / +0.16 | −0.01 | +0.02 | 93 % | 47 % | +0.03 |
| moving | 73 % | +0.50 | −0.07 | −0.16 / −0.13 / −0.01 / +0.16 | **−0.37** | +0.05 | 60 % | 27 % | +0.02 |

**When it happens (on-path, by reference lead).**

| Reference lead | Share of ticks | Nominal along t̂ | Driven by |
|---|---|---|---|
| EE ahead of the reference | 12 % | −0.50 | Kp·e −1.35 (pulled back) |
| 0–0.5 rad | 27 % | −0.26 | Kd(v_d − v) −0.29, a_d −0.24 (reference velocity and feedforward along the path) |
| 0.5–1 rad | 19 % | −0.55 | Kd(v_d − v) −0.51 |
| > 1 rad | **42 %** | **−1.13** | Kd(v_d − v) −0.62, Kp·e −0.55 |

**Reading (R* + D).**
- At small lead, the opposition is the reference **velocity** term: v_d points along the circle and
  hence into or past the ball.
- At large lead, the **position** term adds to it, so the opposition doubles.
- The bias rises too (+1.06), because vt goes negative and the speed loop saturates toward 2.5. The two
  stay tied.
- **Increasing the gain alone breaks the tie only while the lead is small.** Hence "increase it
  gradually, and decouple the reference first".

### 2.3 Side choice, σ_min and the State Governor (item 3)

| Scenario | Engagements per run | Side | σ_min per episode | Governor fade, near ticks | Binding while fading | σ p10 near / far |
|---|---|---|---|---|---|---|
| on-path C | 5 (4.5 s each) | **all "up"** | 0.090 | **0.1 %** | – | 0.103 / **0.066** (A: 0.102 / 0.102) |
| combined C | 1 (28 s) | up | **0.058** | **18 %** | sing 48 %, vel 44 % | 0.092 / 0.084 (A: 0.111 / 0.101) |
| moving C | 4 (1.3 up, 2.7 down) | mixed | 0.087 | **32 %** | vel 67 %, sing 20 % | 0.097 / 0.100 (A 18 %: vel 55 %, sc 14 %) |

**Reading.**
- **On-path: the State Governor and singularity do not cause the stall** at the ball, where the fade is
  0.1 %.
  - This corrects the Phase-1 inference (F-8-163).
  - The low σ (p10 0.066 against A's 0.102) occurs **away** from the ball, during the return along the
    outer rim that the "up/outward" side produces.
- **Combined and moving: they do contribute.** The governor fades the task on 18–32 % of near ticks.
  In combined, the held "up" side drives σ to 0.058, 0.008 above the 0.05 floor.
- **Data insufficient:** the other side was never chosen on-path (5 of 5 episodes "up", every seed).
  Whether the "down/inner" side would avoid the σ problem and agree with the task cannot be measured
  offline. It needs E4a in simulation.

### 2.4 Moving obstacle: where the −x withdrawal comes from (item 4)

Integrated TCP x-acceleration in m/s, from 0.3 s before onset to peak withdrawal speed. Model-consistent:
the reconstructed Δv matches the measured Δv.

| Arm | n | Depth | Truth gap at onset p10 / 50 / 90 | Min truth gap during episode | Kp·e | Kd(v_d − v) | Commander clip | Go-around + cut | QP | J̇q̇ + its compensation | Δv | **Margins-off Δ** | **κ-on Δ** |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| A | 11 | 0.33 m | 0.19 / **0.33** / 0.44 | **0.28** | +0.66 | +1.30 | −0.59 | – | **−1.65** | 0.00 | −0.28 | **+1.11** | +0.06 |
| B | 12 | 0.26 m | 0.17 / 0.33 / 0.45 | 0.24 | +0.63 | +1.13 | −0.52 | (tangential +0.32) | **−1.84** | 0.00 | −0.28 | **+1.04** | +0.05 |
| C | 11 | 0.35 m | 0.20 / 0.33 / 0.44 | 0.22 | +0.33 | +1.37 | −0.89 | **−0.50** | −0.61 | 0.00 | −0.30 | +0.72 | +0.06 |

Reading each candidate cause separately:

**QP projection** (V + R*).
- It is the sole −x source in A and B. The obstacle rows carry 94 % of the correction; joint-limit,
  speed and box rows the rest.
- Mean x-component of the obstacle rows over near ticks: −0.68 (A), −0.87 (B).

**Dynamic safety margins** (R*, open loop).
- Removing them takes away 1.0–1.1 m/s of the QP's −1.65 to −1.84: **about 60–67 % of the withdrawal
  push.**
- The withdrawals begin at truth 0.33 m. Below 0.25 m the margins average only h_unc 1.6 cm and
  h_lat 1.6 cm (p90 3.3 cm); the velocity standoff is ≈ 0 there.
- So the push is applied **before** "near". This is consistent with approach-gated, speed-scaled
  margins acting at range (I, from the timing).

**Missing curvature term** (R*, open loop). About 4 %: +0.05–0.06 m/s.

**Nominal reference evolution** (R*).
- Kp·e and Kd(v_d − v) push **+x**: +2.0 m/s in A. The reference lies in the plane x = 0.40 and never
  asks for −x.
- The reference does not cause the withdrawal. It is weakened by:
  - the commander's per-joint clip (joint 2 at 2.585 rad/s² and joints 3–4; 15–23 % of all ticks,
    73–75 % of onset ticks), which distorts the direction;
  - in C, the push cut.

**Geometry** (D + R*). The ball moves inside the task plane, so for the arm's CPs (behind the plane) the
normal is about −x (n̂·x̂ −0.84 to −0.95, Phase 1). A minimum-norm projection can only answer along n̂,
i.e. backward. In-plane circulation would need a tangential objective that the barrier does not
cancel, and in C the barrier does cancel it (§2.2, QP −0.37 along t̂).

**Data limits.**
- The counterfactuals are open-loop, on the same states. Removing the margins changes the trajectory
  and the active set, so the 60–67 % is a first-order attribution, not a closed-loop prediction.
- The closed-loop safety cost of removing them (truth gap ≥ 0.10) **cannot be estimated offline.**

### 2.5 The missing curvature term (item 5)

**Mathematics (D; code `cbf_state_rows.py` L3204–3291, V).**

For a sphere of radius R (or a point, R = 0) with centre c, take the CP sphere of radius r at p, gap
h = ‖p − c‖ − R − r, n̂ = (p − c)/‖p − c‖, and v_rel = ṗ − ċ.

- ḣ = n̂ᵀv_rel.
- ḧ = n̂ᵀ(p̈ − c̈) + n̂̇ᵀv_rel, with n̂̇ = (I − n̂n̂ᵀ)v_rel/‖p − c‖.
- Hence ḧ = aᵀq̈ + n̂ᵀJ̇q̇ − n̂ᵀa_o + **κ, with κ = ‖v⊥‖²/ρ** and the exact ρ = ‖p − c‖ (centre to
  centre).

**The code's version.** κ = ‖v⊥‖²/ρ_c, with ρ_c = d_ctr + `curvature_obstacle_radius` (0.30).
- ρ_c ≥ ‖p − c‖ whenever R ≤ 0.30, so the code's κ ≤ the true κ for convex obstacles. With the ball it is
  about half the true value.
- It is gated on a confirmed track with a velocity vector, clamped at 2.0, and frozen at the 50 Hz
  rebuild.

**Effect of omitting it (D).**
- A steady orbit at constant clearance needs n̂ᵀp̈ = −‖v⊥‖²/ρ.
- Without κ, the row pays for it only through k0·h̄, so the orbit needs **h̄ ≥ ‖v⊥‖²/(ρk0)**:
  1.0 cm at 0.25 m/s, 0.36 cm at 0.15 m/s (ρ = 0.25, k0 = 25).
- That is an outward bias of about 1 cm. It removes no equilibrium and adds no task authority.

**Measured offline (R*).**
- κ p50 / p90 in the near window: 0.05–0.11 / 0.09–0.26 m/s².
- Open-loop effect on `q̈_safe`:
  - along the path: +0.01 to +0.04 m/s² on-path and combined;
  - in the withdrawal budget: +0.05–0.06 m/s, against margins of +1.0–1.1.
- **κ is a second-order factor in both failure modes.**

**Safety assumptions, each violated somewhere in practice (D).**

| # | Assumption | What breaks it |
|---|---|---|
| 1 | Locally **convex** geometry with curvature radius ≤ the parameter | Furniture is flat (true κ = 0) or concave (true κ < 0), so a positive κ there is **unsafe** |
| 2 | n̂ is the true gradient | Pixel-argmin jumps; v⊥ enters squared, so velocity noise of 0.19–0.25 m/s p90 alone gives 0.08–0.14 m/s² of false relaxation |
| 3 | κ is fresh | Stale at 50 Hz |
| 4 | −n̂ᵀa_o can be ignored | Peak 0.24 m/s² on the oscillating ball, the same order as κ |

**Near-miss evidence, retrieved and recomputed from `truth.npz`** (R*).
- Scenario `pentagon_wander_close`, diag scene, commit `03ef58c`, 2026-11-06.
- κ arms: clamp 1.0, radius 0.06 applied to **every** row, furniture included.

| Run | κ | Min true gap | Time below 0.10 m |
|---|---|---|---|
| `173729_…curv_s0` | on | **2.2 mm** (link8#1, t = 39.65 s) | 4.36 s |
| `174342_…curv_s0` | on | **−89.6 mm, a contact** (link7#0, t = 42.14 s) | 4.30 s |
| `182039_…curv_rho_s0` | on, ρ measured from the normal | −3.4 mm, a contact | 3.43 s |
| `173928` / `183502` / `184423` | off | 45.4 / 48.4 / 7.7 mm | 1.98 / 2.52 / 5.43 s |

- `RESULTS.md` reports only `173729`. **`174342` is not mentioned anywhere I found.** Its reflex verdict
  is PASS, and it carries the same RTF flag as the baselines (F-8-156).
- 3 of 3 κ-on runs are ≤ 2.2 mm, against 3 of 3 κ-off runs ≥ 7.7 mm. Rank test one-sided p = 0.05,
  n = 3 vs 3, documented σ 2.27 cm. This is a **signal, not a result**.
- Nov-05 campaign (6 seeds, older stack, every arm already below d_safe) on `lateral_osc`: radius 0.30
  (today's default) was better on **0 of 6** seeds, min h −11.9 vs −6.5 cm (p = 0.031).

**Verdict.**
- κ would buy about 1 cm, and its constant-radius form is unsafe on non-spherical rows (V by
  construction).
- **Not a candidate for the baseline phase.**
- Only with ρ from a fitted sphere of a confirmed track and κ = 0 on everything else, and only after the
  baseline gate.

### 2.6 The ~4 cm perceived-versus-truth offset (item 6)

**Method (R*).** For every ball hit, with both CP radii 0.05, the gap splits exactly into three terms:

  truth − d_perc = **dilation** (|cp − hit| − 0.05 − d) + **visibility** (|cp − c| − R − |cp − hit|) + **CP/TF** (|cp_truth − c| − |cp_perc − c|)

Truth is taken at the image stamp; latency is computed separately as truth(receipt) − truth(stamp).

| Scenario | n | Total, mean (p10 / p50 / p90) | Dilation | Visibility | Depth noise | CP/TF | Latency (21–24 ms) |
|---|---|---|---|---|---|---|---|
| on-path | 13.9 k | **+3.9 cm** (3.1 / 4.0 / 4.5) | **+4.8** (12 px at 1.68 m) | −0.9 | 0.0 | 0.0 | 0.0 ± 0.3 |
| combined | 19.6 k | +3.4 (1.6 / 3.7 / 4.5) | +5.3 | −1.9 | 0.0 | 0.0 | 0.0 ± 0.3 |
| moving | 6.3 k | **+1.6 (−2.7 / 2.3 / 4.7)** | +7.3 (EE pixels 24 px ≈ 9.1 cm) | **−5.8** | 0.0 | +0.1 | 0.0 ± 0.3 |

**Reading.**
- The static ~4 cm is **entirely the mask-dilation margin** (`distance_engine.py` L560–591, V). It is
  12 px × Z/fx, so it depends on range.
- On the moving ball, the closest surface point is not visible to the camera: −5.8 cm. That outweighs the
  larger EE dilation, and **perception is optimistic in more than 10 % of near samples**, in all 15
  moving cells (F-8-157).

**Data insufficient.**
- Gazebo depth is noise-free, so the "depth noise ≈ 0" result says nothing about the real D4xx camera.
- At 0.38 m/s, latency is negligible. Faster obstacles are untested.

---

## 3. Prioritised table of verified problems

| # | Problem | Impact | Evidence (label) | Candidate solutions |
|---|---|---|---|---|
| **P1** | **The go-around side conflicts with the task.** The side is set from the instantaneous intent and held. The nominal opposes it on 93–98.5 % of engaged ticks with equal magnitude (−0.71 vs +0.73), so tangential speed ≈ 0 | On-path and combined stall; the main reason C makes about 0 net laps | R* §2.2; V `go_around.py` | (a) score both tangents against the **reference ahead**: the task-consistent side; (b) re-evaluate with hysteresis while h̄ is large, and commit near contact; (c) while engaged, remove the task's tangential component that opposes t̂ (a "tangential cut", the counterpart of the normal cut) |
| **P2** | **The reference runs away** (time-indexed, phase governor off) | It doubles the opposition: lead > 1 rad on 42 % of engaged ticks gives −1.13. It also causes the backward motion of Phase 1 | R* §2.2; V commander L979–982 | Diagnostic run with the phase governor (diagnostic only, per your instruction). Then a progress-coupled reference that keeps a bounded lead near obstacles, as a separate baseline change |
| **P3** | **Unnecessary withdrawal from a moving obstacle**: 0.26–0.35 m toward the base, starting at a truth gap of 0.33 m, minimum truth gap 0.22–0.28 m | Task error (p95 0.55–0.58 m, Phase 1); lost laps | R* §2.4 | Gate the speed-scaled margins on the **predicted closest approach** (time to CPA, miss distance), not on distance and approach alone; give the barrier an in-plane escape |
| **P4** | **Dynamic margins ≈ 60–67 % of the QP's −x push** (open loop) | The main lever of P3 | R* §2.4 (counterfactual) | Same as P3. Their closed-loop safety value must be measured before any change (E3) |
| **P5** | **Perception optimistic on the moving ball**: p10 −2.7 cm, from the invisible closest surface point | Safety: the d_safe 0.10 truth criterion can be broken while the filter believes it is respected | R* §2.6 | A visibility-aware bound for tracked compact obstacles: fitted-sphere centre and radius from the cluster, or a margin equal to the unseen half-extent |
| **P6** | **The commander's per-joint q̈ clip** (15–23 % of ticks, joints 2–4) distorts the task direction | Removes 0.12–0.89 m/s of +x restoring pull in withdrawals; possibly contributes to P1 | R* §2.4; V `qddot_max` | Uniform scaling of the whole vector instead of a per-joint clip (a baseline change) |
| **P7** | **The push cut is task-blind**: on-path it is correct (it replaces the QP), but in the moving case it cancels the plane-restoring pull | −0.50 m/s of −x in moving C | R* §2.1, §2.4 | Cut only the inward task component that is also closing (ḣ < 0), or scale it with proximity |
| **P8** | **In the moving case the barrier cancels go-around** (QP −0.37 along t̂) | Go-around is useless against perpendicular approaches | R* §2.2 | Choose t̂ consistent with the obstacle's motion (escape the swept volume), not only with the task |
| **P9** | **The side drives σ down**: combined σ_min 0.058; governor fades 18–32 % of near ticks (combined, moving C) | Loss of task authority, jerk | R* §2.3 | σ look-ahead in the side score (as in P1a) |
| **P10** | **Static dilation pessimism**: +4.8 cm, range-dependent | The true equilibrium is 0.14 m, not 0.10: the detour is longer than needed | R* §2.6; V | Decide what "0.10" refers to (truth, recommended), then study an emulated or halo-only margin. Do not remove the margin blindly |
| **P11** | **κ with a constant radius is unsafe on non-spherical rows**, and the near-miss signal (3 vs 3) | Low benefit (~1 cm; ≤ 4 % of the withdrawal) | D + R* §2.5 | Deferred. Only a fitted-sphere ρ on confirmed tracks |
| **P12** | **Replay-tool parameter bug** (F-8-155) | Earlier replay-based attributions may be off | V | Use the E0 replay recipe for all future replays |

---

## 4. Updated experimental plan

Each step needs its own approval and is one factor at a time. Code changes go on their own branch.

**Fixed rules.**
- d_safe = 0.10 m on **truth**, with **no tolerance**.
- Comparators kept in every batch: **A, B, C (shipped), C-optimised, Dh, Ds.**
- On-path seeds replicate, so n comes from scenario variants: ball position jitter, the mirror
  `pentagon_ball_left`, the combined scenario. At least 5 independent cells per claim.

**Metrics** (as in Phase 1, plus three new ones).
- Signed progress, backward fraction, passage success, time-to-pass, detour.
- Truth safety: minimum gap; time and samples below 0.10 m (must be 0); contacts.
- Jerk p95.
- **New:**
  - **unnecessary-withdrawal depth**: Δx toward the base while the truth gap stays > 0.20 m;
  - **tangential balance**: nominal versus bias along t̂;
  - **perception-optimism rate**: perceived gap above the truth gap.

| Step | What | Type | Purpose | Stop / accept |
|---|---|---|---|---|
| **E1** | C ± phase governor (**diagnostic only**), on-path, combined, moving | sim, code-free | How much of P1's opposition is reference lead (P2). Expect the > 1 rad bin to vanish and the residual −0.26 (velocity term) to stay | No adoption. It informs E4b |
| **E2** | Go-around gain 3 → 4.5 → 6 (**gradual**), shipped otherwise | sim, code-free | Is a modest push margin enough at small lead? | Stop at the first sign of oscillation: vt sign-flip rate above C, or jerk p95 > 1.5 × A. Never accept any truth sample below 0.10 |
| **E3** | Moving: C with `velocity_standoff` off, then `uncertainty_margin` off (one each) | sim, code-free, diagnostic | Closed-loop confirmation of P4 (60–67 %) and its **safety cost**, under the strict truth criterion and with P5 in mind | Diagnostic only. It decides whether P3 needs margin gating or geometry |
| **E4a** | Code: task-consistent side selection: both tangents scored on the reference ahead, σ look-ahead and obstacle motion; hysteresis, commit near contact (P1, P8, P9) | code + sim | The key baseline fix | Progress, passage, backward fraction; no truth violation |
| **E4b** | Code: progress-coupled reference near obstacles, as a bounded lead, replacing the diagnostic phase governor (P2) | code + sim | Removes the runaway | Same |
| **E4c** | Code: uniform clip scaling (P6); cut gated on closing (P7) | code + sim, each separate | Stops the task-side amplifiers | Same |
| **E5** | Perception: visibility-aware bound for compact tracked obstacles (P5) | code + sim | **A prerequisite** for any claim of d_safe = 0.10 on truth with moving obstacles | Optimism rate → about 0; no loss of static behaviour |
| **E6** | Freeze "C-optimised" (E2 + E4 winners) and run the acceptance gate | sim | The strong baseline | Gate below |
| **E7** | Predictive circulation (§5), compared against all comparators | design, code, sim | The scientific step | After E6 |
| (old E1) | Emulated perception or `diag_bare` | sim | Separates geometry from the dilation pessimism (P10) | Run alongside E5 if useful |
| (old E4) | κ | – | **Deferred** (P11) | – |

**Acceptance gate for the strong baseline (revised: no 5 mm tolerance).**

| Criterion | Threshold |
|---|---|
| Truth safety | Minimum gap ≥ 0.10 m; **zero** samples below 0.10 m; no contact |
| Passage success | ≥ 90 % of encounters |
| Laps | ≥ 3 of 5 (on-path, combined) |
| Backward fraction | < 5 % |
| Unnecessary withdrawal (moving) | Depth < 0.05 m while truth > 0.20 m |
| Jerk p95 | ≤ 1.5 × A |
| QP rate | Holds 100 Hz |
| Sample | ≥ 5 independent cells per scenario |

---

## 5. Improvements to the baseline versus potential scientific contributions

**Improvements to the existing baseline** (engineering; needed for a fair comparator, not
publishable on their own):
- task-consistent side selection with hysteresis (E4a);
- a progress-coupled reference (E4b);
- uniform clip scaling and a cut gated on closing (E4c);
- gradual gain re-scaling (E2);
- the replay-tool fix (F-8-155).

**Potential scientific contributions.**

1. **Task-preserving predictive circulation.** The arm commits to a circulation direction proactively,
   before contact, from:
   - the **predicted** task reference (where the path goes next);
   - the obstacle's predicted closest approach (moving case);
   - reachability (σ look-ahead).

   It is enforced as a prioritised constraint orthogonal to the barrier normal, with the
   orthogonality and smooth-min of Wei et al., but with a **Cartesian, task-derived** direction instead
   of fixed joint pairs.

   E0 shows precisely why the existing approaches fail:
   - a reactive bias loses a tie against the task (P1), or against the barrier (P8);
   - Wei's stall-triggered activation does not match a motion-without-progress failure (Phase 1).

   The measurable claim: zero unnecessary withdrawal and zero task-bias tie, with truth safety at
   d_safe = 0.10.
2. **Visibility-aware distance bounds for depth-camera CBFs** (P5). It is a measured, reproducible failure
   (−5.8 cm visibility bias, optimistic > 10 %) with a principled fix. It is publishable as a robustness
   component, or as part of 1.
3. **Prediction-gated (CPA-based) margins** (P3/P4). They replace distance-and-approach gating, and target
   the measured 2/3 share of the unnecessary withdrawal. It may be folded into 1.
4. (Methodological, minor) The exact open-loop attribution of a CBF-QP closed loop: an exact objective
   chain, KKT/NNLS row attribution and kinematically consistent budgets. It is useful as the paper's
   analysis section.

---

## 6. New findings (filed in `PROGRESS.md` §4 and chapter 16; E0 working IDs F-E0-1…10 = F-8-155…F-8-164)

- **F-8-155.** `qp_replay_s5.py` calls `cond_mod.resolve(cond_name)` without the cell's `sets` or
  `stage5_set`, so the arm-A/C replays ran the `full` mechanisms. Earlier replay attributions may be
  affected (I; not re-checked).
- **F-8-156.** κ run `20261106/174342` (true contact, −9.0 cm) is absent from
  `evidence_trust_20261106/RESULTS.md`.
- **F-8-157.** On the moving ball, perception is optimistic in more than 10 % of near samples (−2.7 cm
  p10). The cause is visibility; latency and noise are ≈ 0.
- **F-8-158.** The Wei solve raises TypeError inside the offline replay harness (my harness; production
  not shown affected, U).
- **F-8-159.** The push cut removes the forward drive on-path, which is correct, but converts the
  plane-restoring pull into withdrawal on the moving obstacle (−0.50 m/s).
- **F-8-160.** The nominal opposes go-around on 98.5 % of engaged ticks with equal magnitude. The held side
  disagrees with the task's side.
- **F-8-161.** The moving withdrawal starts at a truth gap of 0.33 m. The margins are about 2/3 of the QP's
  −x push (open loop).
- **F-8-162.** The commander's per-joint clip (15–23 % of ticks) removes up to 0.89 m/s of restoring pull.
- **F-8-163.** Correction of the Phase-1 inference: the State Governor does not fade the task at the
  on-path stall (0.1 %). The low σ appears on the rim return, and the fade matters in combined and moving
  (18–32 %).
- **F-8-164.** On-path seeds 0–2 are near-replicates, so the effective n is 1.

## 7. Reproduction

Evidence directory (host): `~/franka_baseline_evidence/cbf_reactivity/r5_e0_decomposition_20261202/`
(README, SHA256SUMS).

| Item | Location |
|---|---|
| Scripts | `scripts/`: `e0_replay.py` (open-loop filter replay with the cell's own `sets` + `stage5_set`), `e0_cmd.py` (pinocchio commander decomposition), `e0_batch.sh` (all replays, 8 jobs), `e0_analyse.py` (§2.1–2.3, 2.5), `e0_withdrawal.py` (§2.4), `e0_perception.py` (§2.6), `e0_tracking_clip.py` (plant tracking, clip), `e0_aggregate.py` (host table), `e0_kappa_nearmiss.py` (host, §2.5 table), `e0_rerun_analysis.sh` (all container passes), `diag_parse.py`, `retreat_decomp.py` |
| Replay outputs | `out/*__{base,nomargin,kappa,cmd}.npz` (146 files, 791 MB) |
| Analysis outputs | `results/{analyse,withdrawal,perception,tracking_clip}.txt` (+ `.err`), `analyse.json`, `analyse_table.txt`, `kappa_nearmiss.txt`, `batch_replay.log` |
| Input cells | `~/franka_baseline_evidence/cbf_reactivity/wei_circulation_20261201/container_cells` (27 A/B/C cells) and the κ runs of `evidence_trust_20261106` |

Re-run (2026-12-02): `docker exec franka_ros2 bash <container copy>/scripts/e0_rerun_analysis.sh` regenerated every
results file; the spot-checked values match §1–§2 exactly (on-path C cut −1.396, go-around +0.394, QP −0.111;
withdrawal moving A QP −1.65, Δv −0.282; perception on-path +3.92 cm, moving +1.65 cm, optimistic fraction 0.281).
