# twin — the FR3 in torque control, in Python

A digital twin of the real chain below the commanders, for closed-loop runs of the torque stack
(pick & place / MPC, CBF, human rows) without the robot and without Gazebo:

```
commander → /NS_1/qddot_nom → cbf_safety_filter → /NS_1/qddot_safe → qddot_to_torque → /NS_1/torque_cmd
  → torque_simulator (named rt_torque_controller) → /NS_1/franka/joint_states
```

```bash
ros2 launch franka_experiments easy_torque.launch.py real:=false simulator:=python
ros2 launch franka_experiments easy_torque.launch.py real:=false simulator:=python \
    commander:=mpc control_mode:=cbf human:=true human_source:=synthetic
ros2 launch franka_experiments easy_torque.launch.py real:=false simulator:=python \
    control_mode:=cbf human:=true human_bag:=/bags/cbf_final        # a recorded person
```

`simulator:=gazebo` (default) keeps the Gazebo plant with the C++ controller.

| File | What |
|---|---|
| `torque_law.py` | `rt_torque_controller.cpp` `update()` in Python: τ = s·τ_ff + Kp·p + Kd·e, the firmware velocity envelope, hold on a stale τ_ff |
| `arm.py` | `FR3Twin`: one 1 kHz cycle of the real chain (joint noise, the law, libfranka's rated torques, `limitRate` 1000 N·m/s, one-cycle delay, the dynamics without gravity, the `joint_velocity_violation` reflex) |
| `torque_simulator.py` | the node: τ_ff and q̈ in, `franka/joint_states` out (1 kHz cycles, published at 500 Hz), `~/reflex`, `~/error_recovery` |
| `synthetic_human.py` | a scripted person 1 m in front of the robot reaching next to the pick point, on the tracker's topics |

## What it models, and from where

- **The controller**: `rt_torque_controller`'s law, with the parameters of the controllers YAML that
  `easy_torque` generates for the **real** robot (the node has the controller's name), not Gazebo's
  `_SIM_D_GAINS`.
- **libfranka**: torque clipped to 87 / 12 N·m, `franka::limitRate` (1000 N·m/s), the command of cycle k
  applied at k + 1.
- **The firmware**: gravity (and, assumed, joint friction) compensated; a joint past q̇_max or outside the
  position envelope stops the robot (`joint_velocity_violation`, the arm brakes until `~/error_recovery`).
- **The arm**: `franka_description`'s URDF with the hand (fingers locked) **plus the motors' reflected
  inertia** (`armature` 0.195 / 0.074 kg·m², Franka Robotics' MJCF in `franka_sim/assets/franka_fr3`).
  `qddot_to_torque` does not know the armature, as on the real robot. Without it, Kd = 5 on joint 7 with
  the one-cycle delay is unstable (in Gazebo, which has no rotors either, joint 7 runs at Kd = 1).
- **The joint states**: noise of the real FR3 at 1 kHz.

The libfranka terms, the reflex and the joint noise come from Federico's MuJoCo FR3 twin
(branch `tesi_federico_urbini`, `grasp_sim/mujoco_world.py`), measured or read from the driver there.
That twin simulates the handover (MuJoCo world, cameras, grasp); this one only the arm under the torque
stack, with pinocchio and no extra dependencies.

Parameters on top of the controller's (`twin_params:=<yaml>`, `rt_torque_controller: ros__parameters:`):
`armature`, `viscous_friction`, `mass_scale` (model mismatch), `joint_noise`, `torque_rate_limit`,
`one_cycle_delay`, `reflex`, `initial_positions`, `publish_rate_hz`, `real_time_factor` (> 0: slower than
real time with `/clock`; the other nodes then need `use_sim_time`).

## Not modelled

The measured τ_J (`effort` is the torque sent), the collision reflexes on external torque/force
(`SetFullCollisionBehavior` thresholds), joint elasticity, the camera (the depth obstacles of
`real_time_distance` are off: no image).

Tests: `test/test_twin.py`.
