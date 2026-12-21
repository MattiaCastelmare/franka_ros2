# TPPC final campaign: focused literature review (plan §9)

Date: 2026-12-19. Scope: the topics of the campaign specification §9. This is a **focused** review, not a survey.

## 0. Method and access limits

- **Read in the primary text** (PDF obtained online, text extracted with `pdftotext` and read section by section):
  - Gonçalves et al. (arXiv 2307.09901, the preprint of the IEEE TCST paper);
  - Wei et al. (arXiv 2410.19159 v5), sections IV–VIII;
  - Flacco et al. (JIRS 2015), sections 3 and 5.
- **Checked only through the abstract, the publisher or arXiv listing, or citing papers:** everything else in §2. These
  entries say so.
- **Not done:** a systematic database search (Scopus, IEEE Xplore). The novelty assessment in §4 is therefore
  **provisional**: it says what we did not find, not what does not exist.
- Labels as in the framework study: **V** = read in the primary text; **S** = secondary (abstract, listing, citing
  paper); **I** = our inference.

## 1. The three key references

### 1.1 Gonçalves, Krishnamurthy, Tzes, Khorrami: CBFs with circulation inequalities (V)

- **Bibliographic record.** IEEE Transactions on Control Systems Technology, 2024, DOI 10.1109/TCST.2024.3372802.
  The preprint (arXiv 2307.09901) is titled "Using Circulation to Mitigate Spurious Equilibria in Control Barrier
  Function".
- **Problem.** A CBF-QP filter π(x) = argmin ‖u − u_n‖² s.t. aᵀu ≥ b creates **spurious equilibria** on the
  boundary of the safe set: points where the projection of the nominal command onto the constraint hyperplane is
  zero.
- **Mechanism: a circulation inequality.** In the preprint's velocity-level, configuration-space setting (q̇ = u):
  - The inequality is T(q)ᵀu ≥ β(D(q)), with T = Ω∇D and D a distance function.
  - Ω is a **fixed, user-chosen** skew-symmetric orthonormal matrix, so T ⟂ ∇D by construction.
  - A nonsingular skew-symmetric Ω exists only in even dimension. The odd case needs a workaround (hairy-ball
    argument), and the paper gives one.
- **Activation.** β is a decreasing function of the distance, so the inequality is trivial far from obstacles and
  demanding near them.
- **The constraint is hard.** The paper proves feasibility, continuity of the controller, and the absence of
  equilibria on the boundary under its assumptions.
- **Obstacles.** An analytic distance (softmin over obstacles), assumed known; static obstacles; no prediction.
- **Validation:** simulation only (a 4-DOF planar manipulator, five flying robots).

### 1.2 Wei, Khorrambakht, Krishnamurthy, Gonçalves, Khorrami: DiffOpt HOCBF for convex primitives (V)

- **Bibliographic record.** arXiv 2410.19159 v5, typeset as an IEEE journal paper. The final venue was **not
  verified**.
- **Obstacle representation and constraint:**
  - Robot links and obstacles are **convex primitives** (ellipsoids, polytopes) with scaling functions.
  - The barrier is the minimal scaling factor α⋆ from a differentiable optimisation, h = α⋆ − α₀.
  - It is a second-order HOCBF for the torque-controlled manipulator; the controller is written in joint
    accelerations and mapped to torque through M(q).
- **Spurious equilibria (Prop. 2).** At an equilibrium of the HOCBF-QP, either the nominal command itself vanishes,
  or h = 0: the robot is stuck on the boundary.
- **Circulation constraint (eq. 37, Algorithm 1):**

      c(x)ᵀ[u − ζ(P_Xe(x))] ≥ d(h(x), ‖x − P_Xe(x)‖)

  - c = Φa: the CBF row a rotated by a **fixed** skew-symmetric Φ, so c ⟂ a in joint space. On the FR3 they use
    the pairwise rotation c = [0, −a₃, a₂, −a₅, a₄, −a₇, a₆].
  - **d is the activation:** large when h is small **and** the state is near an equilibrium (q̇ small), e.g.
    d = d₁(1 − e^{d₂(h−d₃)}) + d₄(e^{−(‖q̇‖/d₅)²} − 1).
  - **Hard constraint.** Prop. 3 rules out boundary equilibria unless d(h, 0) = 0 and u_n is anti-parallel to c.
  - With several CBFs, a single circulation constraint is built on the log-sum-exp smooth minimum of all barriers.
  - The paper notes that slack variables can soften constraints, but its circulation row is hard.
- **Experiments.** FR3, OSQP plus Pinocchio. Pick-and-place and a second test in a **known** environment; a third
  test with a **Vicon-tracked** moving obstacle. Without circulation the robot gets stuck; with it, it moves on.
- **What it does not do:**
  - it does not predict the obstacle's motion;
  - the circulation direction is a fixed joint-space rotation, not chosen from the task;
  - activation is reactive (current h and current speed), not predictive.

### 1.3 Flacco, Kröger, De Luca, Khatib: depth-space distance and avoidance (V)

- **Bibliographic record:**
  - ICRA 2012, pp. 338–345, DOI 10.1109/ICRA.2012.6225245;
  - journal version: J. Intelligent & Robotic Systems 80 (suppl. 1), 2015, pp. 7–22, DOI 10.1007/s10846-014-0146-2.
- **Distance computation.** Distances between robot control points and obstacle points are computed **directly in
  the depth image**:
  - **Occluded points (§3.3):** when the obstacle pixel is in front of the control point (d_o < d_p), the obstacle
    is assumed to extend behind it (d_o := d_p). The occluded "gray area" is treated as possibly occupied: a
    conservative rule.
  - The pixel frustum is accounted for.
  - Worst-case cycle on an i7-2600 CPU: 1.46 ms for the depth-space method, against 70.6 ms for a Cartesian
    point-cloud approach.
- **Avoidance (§5):**
  - **End-effector:** repulsive velocity ẋ_c = ẋ_d + v(D)·V̂, with a sigmoid magnitude v(D) and a direction
    aggregated from **all** points in a surveillance region (smoother, multi-obstacle aware).
  - **Other control points:** joint-velocity limits reshaped by a collision-risk function.
  - Velocity level, no QP, no CBF, no circulation.
  - The authors accept that the robot "stops whenever it is not able to pass by the obstacles" (local minima).
- **Experiments.** KUKA LWR IV with a Microsoft Kinect, human obstacles.

## 2. Other related work (S unless stated)

| work | relevance | what it does (as far as checked) |
|---|---|---|
| Breeden & Panagou, *Predictive CBFs for online safety-critical control*, CDC 2022, arXiv 2204.00208 | predictive CBF | encode the future safety of a propagated nominal trajectory over a receding horizon into the barrier; less intervention than a standard CBF (S). Prediction of the **robot's** nominal trajectory, not of obstacle motion, and no circulation. |
| Wabersich & Zeilinger, predictive safety filters / predictive CBF (TAC 2022, cited by the above) | predictive safety | MPC-style predictive safety filters (S). |
| de Sa, Kotaru, Sreenath, *Point-cloud based CBF* (Depth-CBF), ICRA 2024 | perception-based CBF | a CBF from the closest point of a point cloud, handling the moving argmin (S). No circulation. |
| *Perception-Driven CBFs via Geometric Interaction Decomposition*, arXiv 2612.07820 | perception-based CBF rows | one CBF row per locally coherent interaction basin, avoiding nearest-point switching; tested on a fixed depth snapshot (S). |
| Becker et al., *Informed Circular Fields*, arXiv 2212.05815, Frontiers Robot. AI 2024, DOI 10.3389/frobt.2024.1447351 | circulation for whole-arm avoidance | local-minima-free circular fields plus global information from a configuration-space planner; Franka hardware with vision feedback (S). Uses a planner, which TPPC avoids. |
| Haddadin et al. 2011 (circular fields; cited by Becker et al.) | circular fields | a force perpendicular to the velocity avoids local minima (S, through citing papers only; the original was not located). |
| Ataka, Lam, Althoefer, *Magnetic-field-inspired navigation*, Frontiers Robot. AI 2022 | sensor-based circulation | an induced "current" on the obstacle surface steers around unknown obstacles without local minima (S). Point robots; arm use mentioned. |
| Schleich & Behnke, *Predictive angular potential field*, IROS 2022, arXiv 2208.05873 | predictive reactive avoidance from range images | UAV; trajectory prediction plus time-to-contact (S). |
| Mestres et al., arXiv 2501.09289; Xue & Figueroa, arXiv 2502.14238 | undesired equilibria of CBF filters | analysis of, or remedies for, CBF-induced equilibria (S, title or abstract level only). |

## 3. Comparison with TPPC v3

| | Gonçalves et al. | Wei et al. | Flacco et al. | Becker et al. (ICF) | **TPPC v3 (ours)** |
|---|---|---|---|---|---|
| obstacle prior knowledge | analytic distance, known | convex primitives, known shapes; Vicon pose for the moving one | none (depth pixels) | point cloud, but needs a C-space planner | **none:** depth points per control point, a local sphere used only for direction (r_o = 0.05 m) |
| perception | none (model) | none (model or Vicon) | depth camera, depth space | depth/vision | depth camera, depth-space distances (no occluded-point rule, F-8-238) |
| control level | velocity (q̇ = u) | joint acceleration / torque | velocity | velocity / force | joint acceleration, single QP at 100 Hz |
| safety constraint | CBF, hard | HOCBF, hard | repulsion and velocity limits, no QP | field | HOCBF, **soft** (price 1000), plus hard state bounds |
| circulation direction | fixed skew-symmetric Ω in configuration space | fixed skew-symmetric Φ in joint space | none | field rotation from the global plan | **Cartesian tangent t̂ ⟂ n̂ at the control point**, chosen toward the predicted exit point of the **task preview** (else opposite to the obstacle velocity, else the fastest direction) |
| circulation demand | β(D) ≥ 0 on Tᵀu | d(h, ‖q̇‖) on cᵀ(u − ζ) | n/a | n/a | relative tangential speed law a_des = k_c(v_c − v_t), row √w(cᵀq̈ − r) + s_c ≥ 0 |
| activation | distance (reactive) | barrier and low speed (reactive, near an equilibrium) | n/a | always | **predicted** task-preview conflict ĥ (constant-velocity obstacle) through a smoothstep, rate-limited |
| hard or soft circulation | hard | hard | n/a | n/a | soft (ρ_c = 100) |
| dynamic obstacles | no | yes (tracked, Vicon) | yes (humans) | partly | yes: tracked velocity from perception, used in v_t and in the prediction |
| QPs per tick | 1 | 1 | 0 | 0 | 1 |
| guarantees | feasibility, continuity, no boundary equilibria (assumptions) | forward invariance under feasibility; no boundary equilibria (Prop. 3) | none | minima-free (CF analysis) | **none claimed** (soft rows, sampled perception) |
| validation | simulation | FR3 hardware | KUKA LWR plus Kinect | Franka hardware | simulation only (this work) |

## 4. Established techniques and candidate contributions (I, provisional)

**Established (prior art exists):**
- Circulation constraints in CBF-QPs to avoid boundary equilibria: Gonçalves et al.; Wei et al. at the HOCBF and
  joint-acceleration level, on the FR3.
- Depth-space distance computation for manipulator avoidance: Flacco et al.
- Perception-based CBFs from point clouds: Depth-CBF and others.
- Predictive CBFs over a horizon: Breeden & Panagou; Wabersich & Zeilinger.
- Local circular fields for collision avoidance: Haddadin et al.; Becker et al.

**Combination not found in the sources checked here:**
1. A circulation term whose **activation is a predicted conflict between the task preview and the tracked obstacle
   motion**, rather than the current barrier value or the robot's speed.
2. A circulation **direction chosen in Cartesian space at the closest control point** from the predicted exit point
   of the task preview, then mapped to joint space (c = J_pᵀt̂), instead of a fixed skew-symmetric rotation of the
   barrier gradient.
3. All of this with **no obstacle model**: online depth distances per control point, inside a single soft HOCBF-QP
   at the acceleration level.

**Caveats, which bear on any claim:**
- (a) The search was not systematic.
- (b) Elements 1–2 are design choices without a theorem; Wei et al. have equilibrium results, we have none.
- (c) Our circulation row is soft and its direction is not orthogonal to the barrier rows in joint space (F-8-237).
  Wei et al.'s c = Φa is orthogonal to the barrier row by construction.
- (d) The experimental advantage of the predictive activation is the subject of this campaign (configurations R vs
  P). It is not established a priori.

**Relevant differences to check before a paper:**
- Whether Wei et al.'s journal version (or later work by the same group) adds prediction or perception.
- Whether the Depth-CBF line adds circulation.
- Whether the 2026 perception-CBF papers (e.g. arXiv 2612.07820) treat circulation or prediction.

## 5. Direct consequences for this project

1. **Occlusion.** Flacco et al.'s occluded-point rule would have prevented the 4.8 cm over-estimate of F-8-235 (I:
   the hidden back side would count as occupied up to the control point's depth). Our engine cites the method but
   omits the rule (F-8-238). This is the most concrete literature-derived correction, and it is a perception change,
   outside this campaign's scope.
2. **Joint-space orthogonality.** Wei et al.'s c = Φa is orthogonal to the barrier row by construction. Our c = J_pᵀt̂
   is not (F-8-237). A projection of c onto the null space of the active obstacle rows is the natural analogue. It
   would be an algorithm change, and this campaign only proposes it (report §9).
3. **Activation near equilibria.** Wei et al. activate at low speed near the boundary, exactly where a filter
   stalls. TPPC's predictive activation engages much earlier (≈ 3 s on S1, report §7) and stays on for 63–77 % of
   the episode. Whether that early, long engagement helps is the R vs P question.

## References (as verified)

- V. M. Gonçalves, P. Krishnamurthy, A. Tzes, F. Khorrami, "Control Barrier Functions With
  Circulation Inequalities", IEEE TCST, 2024, DOI 10.1109/TCST.2024.3372802; arXiv 2307.09901.
- S. Wei, R. Khorrambakht, P. Krishnamurthy, V. M. Gonçalves, F. Khorrami, "Collision Avoidance for Convex Primitives
  via Differentiable Optimization-Based High-Order Control Barrier Functions", arXiv 2410.19159 (v5).
- F. Flacco, T. Kröger, A. De Luca, O. Khatib, "A Depth Space Approach to Human-Robot Collision Avoidance", ICRA 2012,
  DOI 10.1109/ICRA.2012.6225245; "A Depth Space Approach for Evaluating Distance to Objects", JIRS 80(1) suppl.,
  2015, DOI 10.1007/s10846-014-0146-2.
- J. Breeden, D. Panagou, "Predictive Control Barrier Functions for Online Safety Critical Control", CDC 2022,
  arXiv 2204.00208.
- M. Becker et al., "Informed Circular Fields: a global reactive obstacle avoidance framework for robotic
  manipulators", Frontiers in Robotics and AI, 2024, DOI 10.3389/frobt.2024.1447351; arXiv 2212.05815.
- A. Ataka, H. K. Lam, K. Althoefer, "Magnetic-Field-Inspired Navigation for Robots in Complex and Unknown
  Environments", Frontiers in Robotics and AI, 2022, DOI 10.3389/frobt.2022.834177.
- M. Schleich, S. Behnke, "Predictive Angular Potential Field-based Obstacle Avoidance for Dynamic UAV Flights",
  IROS 2022, arXiv 2208.05873.
- M. de Sa, P. Kotaru, K. Sreenath, "Point Cloud-Based Control Barrier Function Regression for Safe and Efficient
  Vision-Based Control", ICRA 2024 (title as listed by the Hybrid Robotics group; authors from the search snippet,
  S).
- "Perception-Driven Control Barrier Functions via Geometric Interaction Decomposition", arXiv 2612.07820 (authors
  not verified).
