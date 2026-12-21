# Paper outline (preliminary)

**Working title:** *Perception-Driven Predictive Circulation for HOCBF-Based Obstacle Avoidance in Robotic
Manipulators*

**Status:** an outline for discussion with the advisor.
- No hardware results exist.
- The simulation evidence is one seed per scenario.
- The novelty assessment is provisional (`LITERATURE_REVIEW.md` §4).
- Sentences marked **[needs evidence]** cannot be written yet.

## 1. Research problem

A manipulator tracks a task (here a closed planar path). Unknown static or moving obstacles are sensed **online** by
a single depth camera:
- no obstacle model;
- no global planner;
- no motion capture.

A HOCBF safety filter keeps the perceived clearance above d_safe, but it is purely reactive. In front of an obstacle
on the path it brakes and turns back (a boundary equilibrium or stall). The question:

> Can a circulation term, activated by a **predicted** conflict between the task and the tracked obstacle and
> **integrated in the same QP**, make the arm pass the obstacle instead of stalling, using only local geometric
> information acquired online?

## 2. Candidate contributions (each to be checked against §3 before submission)

1. **Predictive circulation activation:**
   - the conflict is predicted between the task preview (the commander's own reference over 1.5 s) and the
     obstacle (tracked velocity, constant-velocity model);
   - the result drives the circulation weight w ∈ [0, 1] through a smoothstep, rate-limited.
   - *Evidence:* reactive vs predictive ablation, this campaign (configurations R, P).
2. **Task-informed Cartesian circulation direction at the closest control point:**
   - the tangent t̂ ⟂ n̂ points toward the predicted exit of the preview, then is mapped by c = J_pᵀt̂.
   - *Contrast:* the fixed skew-symmetric rotation of the barrier gradient in Gonçalves et al. and Wei et al.
3. **Single soft QP at the acceleration level:**
   - the circulation demand is a soft row √w(cᵀq̈ − r) + s_c ≥ 0 on the relative tangential speed (a first-order
     speed loop);
   - it sits beside the perception-driven HOCBF rows;
   - no extra QP and no obstacle model.
4. **An honest characterisation of the limits** (could be a contribution in its own right):
   - single-view occlusion bias (F-8-235/238);
   - joint-space coupling of the circulation direction with other barrier rows (F-8-237);
   - base-side passes and chord shortcuts (F-8-234).

**Not claimed:**
- formal safety guarantees (the rows are soft and perception is sampled);
- equilibrium-free behaviour;
- robustness (one seed);
- superiority over planners.

## 3. Related work (from `LITERATURE_REVIEW.md`)

- **CBF circulation:**
  - Gonçalves, Krishnamurthy, Tzes, Khorrami (TCST 2024): circulation inequalities, velocity level, hard, static,
    analytic distance;
  - Wei et al. (arXiv 2410.19159): HOCBF with convex primitives, a circulation constraint c = Φa against boundary
    equilibria, FR3 experiments, known shapes or Vicon.
- **Depth-space avoidance:** Flacco, Kröger, De Luca, Khatib (ICRA 2012, JIRS 2015), with their occluded-point rule
  (relevant to our limitation).
- **Perception-based CBFs:** Depth-CBF (ICRA 2024), and 2025–2026 point-cloud / RGB-D CBF work.
- **Predictive CBFs:** Breeden & Panagou (CDC 2022), Wabersich & Zeilinger. They predict the robot's nominal
  trajectory, not obstacle conflicts with a task preview.
- **Circular and magnetic fields:** Haddadin et al. (2011); Becker et al., Informed Circular Fields (Frontiers 2024,
  which uses a global planner); Ataka et al. (2022).
- **[needs evidence]** a systematic search (IEEE Xplore, Scopus) for "circulation" + "perception" + "predictive" +
  "manipulator" before claiming any combination is new.

## 4. Method (paper section 3)

1. **System and notation.**
   - Joint-acceleration control (torque through the inverse dynamics).
   - Control points on the links, their point Jacobians J_p, and the drift term J̇_p q̇.
2. **Perception model.**
   - Depth-space distances per control point (closest visible obstacle point, normal n̂, perceived gap d̂, tracked
     obstacle velocity v̂_o).
   - Assumptions: one camera, no occluded-point rule; this is stated as a limitation.
3. **HOCBF safety filter.**
   - Obstacle, self-collision, joint-limit and singularity HOCBF rows (soft, prices).
   - Hard joint acceleration, velocity-envelope and position-braking bounds, and the slew rate.
4. **Circulation.**
   - Relative tangential velocity v_t = t̂ᵀ(J_p q̇ − v̂_o).
   - Its dynamics under the frozen tangent and constant obstacle velocity.
   - The demand a_des = clip(k_c(v_c − v_t)).
   - The row √w(cᵀq̈ − r) + s_c ≥ 0.
   - Its equivalence to a weighted squared hinge penalty, ½ρ_c w [r − cᵀq̈]₊².
5. **Prediction and activation.**
   - Task preview carried to the control point.
   - Constant-velocity obstacle; predicted barrier ĥ; smoothstep; rate limit.
   - The reactive variant (current perceived gap) as the ablation.
6. **Direction selection.**
   - Exit point of the preview, projection on the tangent plane.
   - Fallbacks: obstacle velocity, the fastest direction.
   - Commitment near contact.
7. **Properties.**
   - Convex QP, always feasible (slacks), one solve per tick.
   - The row is inert at w = 0, so the filter reduces exactly to the HOCBF filter.
   - What a finite price means for priority.

## 5. Simulation experiments (paper section 4)

- **Setup:**
  - Gazebo; FR3 model; simulated D455 at 90 Hz; the real perception pipeline (depth → distances → tracking);
  - QP at 100 Hz; d_safe 0.10 m; seed 0; 30 s;
  - truth from the simulator, used for evaluation only.
- **Scenarios:**
  - S1 static ball on the path;
  - M1 ball crossing the path at about 0.38 m/s;
  - M2 the same crossing at 2× speed;
  - X1 an unknown static box on the path.
- **Arms:** HOCBF-only, reactive activation, predictive activation.
- **Metrics:**
  - truth safety;
  - side-neutral passage classes;
  - contour and temporal tracking, progress, coverage, rejoin time;
  - jerk; circulation diagnostics; QP timing.
- **Results:** `TPPC_FINAL_RESEARCH_REPORT.md` §7. **[needs evidence]** for any claim of advantage. The
  pre-registered decision rules of `CAMPAIGN_PLAN.md` §8 decide what may be claimed.
- **Mechanism analysis:**
  - fixed-state paired QP solves (what the row changes);
  - coupling κ;
  - an occlusion check of the violation.

## 6. Real-robot experiments (paper section 5; future)

The protocol is `TPPC_REAL_ROBOT_EXPERIMENTAL_PROTOCOL.md`:
- static obstacle beside, then on, the path;
- then mechanically guided dynamic obstacles;
- three arms with repetitions;
- touch-measured ground truth for static obstacles.

**[needs evidence]**: nothing can be written before the blockers B1–B4 are closed and the runs exist.

## 7. Discussion and limitations (paper section 6)

- **Occlusion bias of single-view distances.** It produced the only violations so far; this is a perception limit,
  not a circulation limit.
- **Soft priority.** ρ_c = 100 against obstacle 1000: the circulation can consume obstacle slack. The coupling with
  rows of other control points was measured (F-8-237).
- **What gets passed.**
  - Base-side passes and chord shortcuts: the circulation demand acts at the closest control point, while the task
    is at the end-effector.
  - The method passes the obstacle but does not preserve the path geometry during the pass.
- **One seed;** no comparison with planners or MPC.
- **Prediction.** A constant-velocity obstacle model over 1.5 s; the frozen tangent; a_o = 0.

## 8. Figures (candidates)

1. Architecture: perception → distances → HOCBF rows plus the circulation row → one QP → torque.
2. The circulation geometry at a control point: n̂, t̂, the preview, the exit point.
3. S1 top view: HOCBF-only turning back vs v3 passing (base side).
4. Clearance, w and v_t vs time for the three arms (M1 or M2).
5. The occlusion illustration of F-8-235.
6. QP timing.
