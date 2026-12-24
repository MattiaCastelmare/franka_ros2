#!/bin/bash
# uno.sh NAME RUN T0 SECONDS Q0 "follower+" : one follow of a real FR3 session (22-23/12) on the twin: the recorded hand, object and commands into
# the real brain and planner, the simulated arm at the real one's joints; settings of scripts/franka_voice.sh at the time of the run (inside the container)
source /opt/ros/humble/setup.bash; source /ros2_ws/install/setup.bash
W=/ros2_ws/src/risultati/rigioca; PR=/ros2_ws/install/franka_thales_experiments/share/franka_thales_experiments/config/params/profiles
export ROS_DOMAIN_ID=77 PYTHONPATH=/ros2_ws/src/franka_experiments/scripts:/ros2_ws/src/franka_experiments:$PYTHONPATH PYTHONDONTWRITEBYTECODE=1 ROS_LOG_DIR=/dev/shm/ros
export OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 GRASP_SIM_Q0=$5 GRASP_SIM_FLOOR_Z=-0.95 GRASP_SIM_FAKE_HAND=1 GRASP_SIM_DT=0.001 GRASP_SIM_JS_EVERY=1 GRASP_SIM_LOCKSTEP=1 GRASP_SIM_LOCKSTEP_FAST=1 \
  GRASP_SIM_TICK_MS=5 GRASP_SIM_COMPACT=1 GRASP_SIM_OUT=/dev/shm/gs
export FOLLOWER_ARGS="--params-file $PR/fast7_follower.yaml -p rate:=200.0 -p k_track:=3.0 -p max_joint_acceleration:=5.0 $6"
export BRAIN_ARGS="-p enabled:=false -p give_after_grasp:=true --params-file $PR/fast7_follow.yaml -p home_joints:=[-0.0101,-0.6979,0.0071,-2.3598,0.0022,1.5687,0.6939] -p inspect_min_z_m:=0.08 \
 -p confirm_fraction:=0.3 -p confirm_look_deg:=15.0 -p confirm_above_m:=0.20 -p follow_alone_kuka:=true -p still_band_m:=0.0 -p target_pd_omega:=6.0 -p target_pd_acc_max_m_s2:=0.8 -p max_target_speed_m_s:=0.35 \
 -p reoffer_below:=0.0 -p reoffer_score_s:=2.0 -p grasp_commit:=true -p grasp_commit_abs_pad:=true -p grasp_pad_track:=true -p grasp_descend_refine:=false -p hand_lateral_tol_m:=0.0 -p hand_descend_force_n:=0.0 \
 -p grasp_abort_on_retreat:=true -p grasp_descend_on_hold:=true -p grasp_standoff_goal:=true -p grasp_standoff_wait_s:=0.5 -p grasp_standoff_keep:=true -p grasp_standoff_tol_m:=0.015 -p grasp_standoff_deg:=15.0 \
 -p pregrasp_m:=0.10 -p rot_rate_deg_s:=120.0 -p hand_descend_time_s:=1.45 -p grasp_settle_s:=0.15 -p grasp_retry_grace_s:=4.0 -p grasp_heading_sticky_s:=3.0 -p grasp_heading_rare:=true \
 -p follow_goal_band_xy_m:=0.01 -p follow_goal_band_z_m:=0.015 -p grasp_descend_palm_deadband_m:=0.02 -p hand_grip_wide_m:=0.015 -p hand_block_close_m:=0.03 -p view_offset_prior_radial_m:=0.0 \
 -p camera_center:=1.0 -p view_m:=0.20 -p over_object_m:=0.08 -p grasp_camera_xy:=[0.059,-0.011] -p hand_service:=/fake_hand/set_gripper -p hand_joint_states_topic:=/handover/fake_hand/joint_states -p grasp_stop_short_m:=0.10"
timeout -s INT -k 5 600 ros2 launch /ros2_ws/src/gemello/gesto_registrato.launch.py out:=$W/esiti/$1.npz mode:=commands bag:=$W/$2.pkl t0:=$3 seconds:=$4 > $W/esiti/$1.log 2>&1
