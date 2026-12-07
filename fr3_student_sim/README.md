# fr3_student_sim

## Setup

From the host:

```bash
docker start franka_ros2
docker exec -it franka_ros2 bash
```

Inside the container:

```bash
cd /ros2_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select fr3_student_sim
source /ros2_ws/install/setup.bash
cd /ros2_ws/src/fr3_student_sim
```

## Experiments

**Circular baseline — two continuous laps:**

```bash
ros2 launch fr3_student_sim student.launch.py \
  controller:=baseline.py \
  task_config:=/ros2_ws/src/fr3_student_sim/config/circle_tracking_baseline.yaml \
  circle_experiment:=normal \
  run_name:=circle_baseline \
  log_dir:=/ros2_ws/src/fr3_student_sim/runs \
  wall:=true observer:=true stop_at_detachment:=false \
  control_rate:=1000 real_time_factor:=0.20 duration:=4.5
```

**Circular optimized — two continuous laps:**

```bash
ros2 launch fr3_student_sim student.launch.py \
  controller:=optimized_full_online_qp_circular.py \
  task_config:=/ros2_ws/src/fr3_student_sim/config/optimized_full_online_qp_circular.yaml \
  circle_experiment:=normal \
  run_name:=optimized_full_online_qp_circular \
  log_dir:=/ros2_ws/src/fr3_student_sim/runs \
  wall:=true observer:=true stop_at_detachment:=false \
  control_rate:=1000 real_time_factor:=0.20 duration:=4.5
```

**Perpendicular baseline — approach and hold:**

```bash
ros2 launch fr3_student_sim student.launch.py \
  controller:=baseline_perp.py \
  task_config:=/ros2_ws/src/fr3_student_sim/config/baseline_perp.yaml \
  run_name:=baseline_perp \
  log_dir:=/ros2_ws/src/fr3_student_sim/runs \
  wall:=true observer:=true stop_at_detachment:=false \
  control_rate:=1000 real_time_factor:=0.20 duration:=2
```

**Perpendicular optimized — approach and hold:**

```bash
ros2 launch fr3_student_sim student.launch.py \
  controller:=optimized_full_online_qp_perp.py \
  task_config:=/ros2_ws/src/fr3_student_sim/config/optimized_full_online_qp_perp.yaml \
  run_name:=optimized_full_online_qp_perp \
  log_dir:=/ros2_ws/src/fr3_student_sim/runs \
  wall:=true observer:=true stop_at_detachment:=false \
  control_rate:=1000 real_time_factor:=0.20 duration:=2
```

**Circular baseline from a singular configuration — two continuous laps:**

```bash
ros2 launch fr3_student_sim student.launch.py \
  controller:=baseline.py \
  task_config:=/ros2_ws/src/fr3_student_sim/config/circle_tracking_baseline.yaml \
  circle_experiment:=singular \
  run_name:=circle_baseline_singular \
  log_dir:=/ros2_ws/src/fr3_student_sim/runs \
  wall:=true observer:=true stop_at_detachment:=false \
  control_rate:=1000 real_time_factor:=0.20 duration:=4.5
```

**Circular optimized from a singular configuration — two continuous laps:**

```bash
ros2 launch fr3_student_sim student.launch.py \
  controller:=optimized_full_online_qp_circular.py \
  task_config:=/ros2_ws/src/fr3_student_sim/config/optimized_full_online_qp_circular.yaml \
  circle_experiment:=singular \
  run_name:=optimized_full_online_qp_circular_singular \
  log_dir:=/ros2_ws/src/fr3_student_sim/runs \
  wall:=true observer:=true stop_at_detachment:=false \
  control_rate:=1000 real_time_factor:=0.20 duration:=4.5
```

## Plots

In each new container shell:

```bash
source /ros2_ws/install/setup.bash
cd /ros2_ws/src/fr3_student_sim
```

**Latest circular baseline run:**

```bash
ros2 run fr3_student_sim plot_run "$(ls -t runs/circle_baseline_[0-9]*.npz 2>/dev/null | head -n 1)" --no-show
```

**Latest circular optimized run:**

```bash
ros2 run fr3_student_sim plot_run "$(ls -t runs/optimized_full_online_qp_circular_[0-9]*.npz 2>/dev/null | head -n 1)" --no-show
```

**Latest perpendicular baseline run:**

```bash
ros2 run fr3_student_sim plot_run "$(ls -t runs/baseline_perp_*.npz 2>/dev/null | head -n 1)" --no-show
```

**Latest perpendicular optimized run:**

```bash
ros2 run fr3_student_sim plot_run "$(ls -t runs/optimized_full_online_qp_perp_*.npz 2>/dev/null | head -n 1)" --no-show
```

**Latest circular baseline run from a singular configuration:**

```bash
ros2 run fr3_student_sim plot_run "$(ls -t runs/circle_baseline_singular_*.npz 2>/dev/null | head -n 1)" --no-show
```

**Latest circular optimized run from a singular configuration:**

```bash
ros2 run fr3_student_sim plot_run "$(ls -t runs/optimized_full_online_qp_circular_singular_*.npz 2>/dev/null | head -n 1)" --no-show
```
