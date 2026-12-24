#!/bin/bash
# FR3 handover with the Franka Hand and the D455 / D405 cameras.
# --check checks local dependencies only. --stop stops the lab stack. The script stays open (Ctrl-C stops everything); DETACH=1: it does
# not. --attach: follow the run already started.
# "Franka, follow" / "Franka, grasp" / "Franka, give it to me" / "Franka, stop"
# FAKE=1 uses mock joints. The full gripper simulation is tools/fr3_twin/gemello.sh.
# NOGRIPPER=1 (21/12/2026, the FR3 without its Franka Hand): no gripper; a fake hand (scripts/fake_franka_hand.py), the descent stopped STOP_SHORT_M (default 0.10 m) before the grasp point and
# the hand, D405 and support drawn on the robot in RViz (scripts/fr3_virtual_tool.launch.py; VIEWER=0: no RViz). Desk: end effector
# 'none' (no hand mass). D405=1 (default, 22/12: the camera taped to the flange): the wrist camera and the real grasp node, with the
# provisional calibration D405_EXT (config/d405_extrinsics.yaml stays the real mount, the twin reads it), its images recorded
# compressed (REC_D405=0: not). D405=0: no wrist camera, grasps on the D455 object (scripts/d455_grasp_finto.py). Checklist: report_handover/11_prove_in_laboratorio/checklist_FR3_senza_pinza_2026-12-22.md
# "Franka, go home" / "Franka, go work": poses of config/poses.yaml through the trajectory controller (POSES_ON=0: off).
# VIEWS=0: without the three windows (D455, D405, real time distance).
# The grasp profile exports POSE_ARGS, BRAIN_ARGS and HANDOVER_OBJ_CONF.
[ -f "$(dirname "$0")/pc_local.sh" ] && . "$(dirname "$0")/pc_local.sh"   # this PC's container, robot address ... (not in git)
C=${FR3_CONTAINER:-franka_ros2}
HERE=$(cd "$(dirname "$0")" && pwd)
R="source /opt/ros/humble/setup.bash && source /ros2_ws/install/setup.bash"
PAT='scripts/rec_d45[5]|[r]os2 launch franka_thales_experiments|lib/franka_thales_experiment[s]/|franka_thales_experiments/scripts/[g]rasp_pose|scripts/fake_franka_han[d]|scripts/d455_grasp_fint[o]|virtual_too[l]|scripts/lab_view[s]|[r]os2 bag record -o /ros2_ws/src/experiment_logs|ros2_control_nod[e]|[q]ddot_to_torque|nodes[.]d455_objec[t]'
stop_all() { docker exec $C bash -c "pkill -INT -f '$PAT'; sleep 3; pkill -9 -f '$PAT'; true" > /dev/null 2>&1
             [ -f "$HERE/../.voice_out/../.voice_player.pid" ] && kill "$(cat "$HERE/../.voice_out/../.voice_player.pid")" 2>/dev/null; }
if [ "$1" = --stop ]; then stop_all; echo "stopped"; exit 0; fi
# 22/12 (the user: "why does it close? the KUKA's does not"): as scripts/lab_voice.sh of the KUKA, the script stays open with one line per
# event and Ctrl-C stops everything. DETACH=1: back to the prompt, the nodes running. --attach: the events of the run already started.
running() { [ "$(docker exec $C bash -c "ps -eo args | grep -c '$1'" 2>/dev/null)" != 0 ]; }
stay_open() {
  local HL=$HERE/../experiment_logs/$(basename "$1") TAILP
  trap 'trap "" INT TERM; echo; echo "stopping ..."; kill $TAILP 2>/dev/null; stop_all; echo stopped; exit 0' INT TERM
  echo "say: 'Franka, follow me' | 'Franka, take it' | 'stop' | 'Franka, go home' | 'Franka, go work'. Ctrl-C stops everything."
  tail -n 0 -F "$HL/voice.log" "$HL/follow.log" "$HL/driver.log" "$HL/pose_server.log" 2>/dev/null > >(
    grep --line-buffered -aE 'heard: |robot: "|command: |cbf check: | -> |world state: gripper|User Stop pressed|libfranka: |Traceback|\[ERROR\]|process has died|pose [a-z]+: |gesture on|gesture mode stopped|gesture: reference point|inspect: ' \
    | $(command -v mawk > /dev/null && echo "mawk -W interactive" || echo awk) '
      function out(k, x) { print "[" t "] " k ": " substr(x, 1, 150); fflush() }
      { t = ""; if (match($0, /\[1[0-9]+\.[0-9]+\]/)) t = strftime("%H:%M:%S", substr($0, RSTART + 1, 10)); line = $0
        if (line ~ /world state: hand|leaked|what\(\)/) next
        if (line ~ /User Stop pressed/) { out("ROBOT   ", "PULSANTE ROSSO premuto: il driver si spegne. Riattiva il robot e rilancia lo script"); next }
        if (line ~ /cbf check: /) { sub(/.*cbf check: /, "", line); out("SAFETY  ", line); next }
        if (line ~ /heard: /) { sub(/.*heard: /, "", line); out("YOU     ", line); next }
        if (line ~ /robot: "/) { sub(/.*robot: /, "", line); out("ROBOT   ", line); next }
        if (line ~ /command: /) { sub(/.*command: /, "", line); out("COMMAND ", line); next }
        if (line ~ /pose [a-z]+: /) { sub(/.*\]: /, "", line); out("POSE    ", line); next }
        if (line ~ /gesture on|gesture mode stopped|gesture: reference point|inspect: /) { sub(/.*\]: /, "", line); out("GESTURE ", line); next }
        if (line ~ /world state: gripper/) { sub(/.*world state: gripper /, "", line); out("GRIPPER ", line); next }
        if (line ~ / -> / && line !~ /ERROR/) { sub(/.*\]: /, "", line); out("PHASE   ", line); next }
        if (line ~ /ERROR|Traceback|died|libfranka: /) { sub(/^\[[a-z0-9_-]+\] /, "", line); out("ERROR   ", line) } }') &
  TAILP=$!
  while running '[s]tack:=commander'; do
    if ! running '[r]os2_control_node'; then
      echo "THE ROBOT DRIVER IS OFF: stopping the rest. Last errors ($(basename "$1")/driver.log):"
      grep -aE 'FATAL|\[ERROR\].*libfranka' "$HL/driver.log" | tail -2 | sed 's/.*\]: //' | cut -c1-200
      break
    fi
    sleep 2
  done
  kill $TAILP 2>/dev/null; stop_all; echo stopped
}
if [ "$1" = --attach ]; then
  running '[s]tack:=commander' || { echo "nothing is running in $C"; exit 1; }
  stay_open "$(ls -td "$HERE"/../experiment_logs/franka_voice_*/ | head -1)"; exit 0
fi
docker start $C > /dev/null || { echo "no $C container: tools/fr3_twin/installa.sh"; exit 1; }
# An override for the manager must not switch the grasp node back to its older model.
custom_pose=$POSE_ARGS
custom_brain=${EXEC_ARGS:-$BRAIN_ARGS}
custom_conf=$HANDOVER_OBJ_CONF
source "$HERE/../franka_thales_experiments/config/grasp_fr3_finale.sh" || exit 1
POSE_ARGS=${custom_pose:-$POSE_ARGS}
EXEC_ARGS=${custom_brain:-$BRAIN_ARGS}
HANDOVER_OBJ_CONF=${custom_conf:-$HANDOVER_OBJ_CONF}
ASSETS=/ros2_ws/src/.fr3_assets
MODELS=${HANDOVER_MODELS_ROOT:-$ASSETS/models}
VOICE=${FRANKA_VOICE_ENV:-$ASSETS/voice}
# Before stopping any processes or opening the driver, check the installed stack.
docker exec -e HANDOVER_MODELS_ROOT="$MODELS" -e FRANKA_VOICE_ENV="$VOICE" -e POSE_ARGS="$POSE_ARGS" \
  -e ASR="${ASR:-whisper}" "$C" bash -c "$R && python3 /ros2_ws/src/scripts/check_fr3.py" || exit 1
echo "Lab defaults: no CBF, descent contact stop and pinch threshold disabled. Hardware validation required."
if [ "$1" = --check ]; then exit 0; fi
case "${FAKE:-0}" in 0|1) ;; *) echo "FAKE must be 0 or 1" >&2; exit 2 ;; esac
case "${NOGRIPPER:-0}" in 0|1) ;; *) echo "NOGRIPPER must be 0 or 1" >&2; exit 2 ;; esac
NG=${NOGRIPPER:-0}; WRIST=1; D405_ENV=()
if [ "$NG" = 1 ]; then
  WRIST=${D405:-1}
  case "$WRIST" in 0|1) ;; *) echo "D405 must be 0 or 1" >&2; exit 2 ;; esac
  STOP_SHORT_M=${STOP_SHORT_M:-0.10}
  awk -v s="$STOP_SHORT_M" 'BEGIN { exit !(s >= 0.05) }' || { echo "STOP_SHORT_M must be >= 0.05 m without the hand" >&2; exit 2; }
  EXEC_ARGS="$EXEC_ARGS -p hand_joint_states_topic:=/handover/fake_hand/joint_states -p grasp_stop_short_m:=$STOP_SHORT_M"
  if [ "$WRIST" = 1 ]; then
    D405_EXT=${D405_EXT:-/ros2_ws/src/franka_thales_experiments/config/d405_extrinsics.yaml}   # 23/12: back on its real mount, calibrated (1.4 mm)
    docker exec "$C" test -f "$D405_EXT" || { echo "no D405 calibration $D405_EXT" >&2; exit 2; }
    D405_ENV=(-e "FR3_D405_EXTRINSICS=$D405_EXT")
    echo "NOGRIPPER: no Franka Hand; D405 on with $(basename "$D405_EXT"), fake hand, real grasp node, descent stopped $STOP_SHORT_M m before the grasp"
  else
    echo "NOGRIPPER: no Franka Hand, no D405; fake hand, grasps on the D455 object, descent stopped $STOP_SHORT_M m before the grasp"
  fi
fi
# GESTURE_RTD=0 (22/12): the gesture without the real time distance (no stop near obstacles)
if [ "${GESTURE_RTD:-1}" = 0 ]; then
  EXEC_ARGS="$EXEC_ARGS -p gesture_safety:=false -p gesture_obstacle_margin_m:=0.0 -p gesture_obstacle_stop_m:=0.0"
  echo "GESTURE_RTD=0: the gesture does NOT stop near obstacles"
fi
if docker exec "$C" pgrep -f '[g]rasp_sim/mujoco_world.py' >/dev/null; then
  echo "The FR3 twin is running. Lab startup cancelled." >&2
  exit 1
fi
if [ -n "$1" ]; then echo "usage: $0 [--check|--stop|--attach]" >&2; exit 2; fi
RUN=franka_voice_$(date +%Y%m%d_%H%M%S); LOG=/ros2_ws/src/experiment_logs/$RUN
docker exec $C bash -c "mkdir -p $LOG"
echo "0/6 stopping what is left of a previous run ..."
stop_all
# 23/12: the D455 object network in a process of its own, on every frame, as on the KUKA (21 -> 60 Hz); D455_PROCESS=false: as before
echo "1/6 perception (cameras, tracker, object in hand, grasp pose, obstacle distance) ..."
CAM_ARGS="d455_profile:=${D455_PROFILE:-848x480x60} d405_res:=640x480 d405_fps:=30 ${D455_SERIAL:+camera_serial:=$D455_SERIAL} ${D405_SERIAL:+d405_serial:=$D405_SERIAL}"
[ "${VIEWS:-1}" = 1 ] && CAM_ARGS="$CAM_ARGS rt_distance_overlay:=true"
docker exec -d "${D405_ENV[@]}" -e OBSERVER_MIN_REACH_M="${OBSERVER_MIN_REACH_M-0.30}" -e HANDOVER_MODELS_ROOT="$MODELS" -e HANDOVER_OBJ_CONF="${HANDOVER_OBJ_CONF:-0.3}" -e POSE_ARGS="$POSE_ARGS" $C bash -c "$R && setsid ros2 launch franka_thales_experiments handover.launch.py stack:=perception d455_process:=${D455_PROCESS:-true} start_grasp:=true start_grasp_pose:=$([ "$WRIST" = 0 ] && echo false || echo true) $([ "$WRIST" = 0 ] && echo "d405:=false gripper_camera:=false") grasp_method:=rl gesture_hand_model:=$([ -n "$GESTURES" ] && echo true || echo false) $CAM_ARGS > $LOG/perception.log 2>&1"
if [ "${RECORD:-1}" != 0 ]; then
  TOPICS="/handover/observer /handover/end_effector_state /cbf/per_link_distances /handover/grasp_result /NS_1/joint_states /NS_1/franka/joint_states /NS_1/franka_gripper/joint_states
  /ruckig_follower/joint_states /NS_1/qddot_nom /NS_1/torque_cmd /handover/tcp_target /handover/tcp_target_twist /handover/grasp_phase /handover/follow_debug
  /handover/command /handover/hand_tracking_raw /handover/hand_state /handover/hand_tracking_filtered /handover/hand_object /handover/d455_object
  /handover/d455_hold /handover/d405_hold /handover/d405_object /handover/d405_hand /handover/grasp_pose /handover/gesture /handover/distance
  /handover/world_state /handover/gripper_state /NS_1/franka_robot_state_broadcaster/external_wrench_in_base_frame /handover/fake_hand/joint_states /voice/transcription /voice/say /voice/recording /handover/gesture_mode /handover/inspect_target /handover/gesture_reference
  /camera/camera/color/camera_info /d405/d405/color/camera_info /tf /tf_static"
  # REC_IMAGES=1: also the raw D455 images, for scripts/calib_from_bags.sh
  [ "${REC_IMAGES:-0}" = 1 ] && TOPICS="$TOPICS /camera/camera/color/image_raw /camera/camera/aligned_depth_to_color/image_raw"
  # 22/12: the D405 images of the runs without the hand (real masks and depth for the twin's error models): JPEG colour, lossless PNG depth
  [ "$NG" = 1 ] && [ "$WRIST" = 1 ] && [ "${REC_D405:-1}" = 1 ] && TOPICS="$TOPICS /d405/d405/color/image_raw/compressed /d405/d405/aligned_depth_to_color/image_raw/compressedDepth"
  docker exec $C bash -c "cp ${D405_EXT:-/ros2_ws/src/franka_thales_experiments/config/d405_extrinsics.yaml} $LOG/d405_extrinsics.yaml; cp /ros2_ws/src/franka_thales_experiments/config/camera_extrinsics.yaml $LOG/"
  docker exec -d $C bash -c "$R && setsid ros2 bag record -o $LOG/bag --compression-mode message --compression-format zstd --compression-queue-size 5000 --compression-threads 4 $(echo $TOPICS) > $LOG/record.log 2>&1"
  echo "   recording: experiment_logs/$RUN/bag"
fi
# 23/12: REC_VIDEO=1 (scripts/franka_video.sh): the D455 colour as JPEG and the whole audio of the microphone, for a video with sound
MIC_REC=()
if [ "${REC_VIDEO:-0}" = 1 ]; then
  MIC_REC=(-e "FRANKA_MIC_RECORD=$LOG/mic.pcm")
  docker exec -d $C bash -c "$R && setsid python3 /ros2_ws/src/scripts/rec_d455.py $LOG > $LOG/rec_d455.log 2>&1"
  echo "   video: experiment_logs/$RUN/d455.mjpeg and mic.pcm"
fi
echo "1b/6 microphone check, then the voice loading in the background ..."
if arecord -l 2>/dev/null | grep -q UMM-6; then
  MIC=UMM-6; CARD=$(arecord -l | awk '/UMM-6/ {sub(":", "", $2); print $2; exit}')
  amixer -c "$CARD" sset Mic $((3 + ${MIC_GAIN_DB:-26})) > /dev/null
else
  MIC=ALC287; amixer -c 1 sset Capture 34 > /dev/null; amixer -c 1 sset 'Internal Mic Boost' 2 > /dev/null
fi
echo "   $MIC"
MCARD=${CARD:-1}; MW=/tmp/franka_voice_mic_check.wav
if arecord -D plughw:$MCARD,0 -f S16_LE -r 16000 -c 1 -d 1 -q $MW 2>/dev/null; then
  MDB=$(python3 -c "import wave,array,math,sys; w=wave.open(sys.argv[1]); a=array.array('h',w.readframes(w.getnframes())); r=math.sqrt(sum(x*x for x in a)/max(len(a),1)); print(round(20*math.log10(max(r,1e-3)/32768)))" $MW 2>/dev/null)
  if [ -z "$MDB" ] || [ "$MDB" -lt -85 ]; then
    echo "   FAIL  the microphone gives only silence (${MDB:-?} dBFS): unplugged, muted or the wrong card. Nothing started of the voice"
    [ "${FORCE:-0}" = 1 ] || { stop_all; exit 1; }
  else echo "   ok    microphone hears: room noise ${MDB} dBFS"; fi
else
  echo "   WARN  microphone level not measured (card $MCARD busy?)"
fi
G=false; [ -n "$GESTURES" ] && G=true
# the robot's answers: WAV files in .voice_out (the repo, /ros2_ws/src/.voice_out in the container), played here through PulseAudio
VOUT=$HERE/../.voice_out; mkdir -p "$VOUT"; rm -f "$VOUT"/*.wav
OUT="output_dir:=/ros2_ws/src/.voice_out"; [ -n "$SPEAKER" ] && OUT="output_device:=$SPEAKER"
if [ -z "$SPEAKER" ]; then
  [ -f "$VOUT/../.voice_player.pid" ] && kill "$(cat "$VOUT/../.voice_player.pid")" 2>/dev/null
  ( while true; do for f in "$VOUT"/*.wav; do [ -f "$f" ] && { paplay "$f" 2>/dev/null || pw-play "$f" 2>/dev/null || aplay -q "$f" 2>/dev/null; rm -f "$f"; }; done; sleep 0.05; done ) &
  PLAYER=$!; echo $PLAYER > "$VOUT/../.voice_player.pid"
fi
RW=true; [ "${WAKE:-1}" = 0 ] && RW=false
RTD=true; [ "${GESTURE_RTD:-1}" = 0 ] && RTD=false
# 22/12 (the user: as the KUKA): "Franka, go home" / "Franka, go work" through pose_server and the trajectory controller; POSES_ON=0: off
POSES=true; [ "${POSES_ON:-1}" = 0 ] && POSES=false
docker exec -d "${MIC_REC[@]}" -e FRANKA_VOICE_ENV="$VOICE" $C bash -c "$R && setsid ros2 launch franka_thales_experiments voice.launch.py mic:=true mic_device:=$MIC asr:=${ASR:-whisper} min_dbfs:=${MIC_MIN_DBFS:--48} speak:=true $OUT require_wake:=$RW poses:=$POSES gestures:=$G gesture_rtd:=$RTD $VOICE_ARGS > $LOG/voice.log 2>&1"
echo "2/6 driver: fr3_robot.launch.py (rt_torque_controller 1 kHz on /NS_1/qddot_nom, qddot_to_torque; no CBF) ..."
docker exec -d $C bash -c "$R && setsid ros2 launch franka_thales_experiments fr3_robot.launch.py ${ROBOT_IP:+robot_ip:=$ROBOT_IP} $([ "${FAKE:-0}" = 1 ] && echo use_fake_hardware:=true) $([ "$NG" = 1 ] && echo load_gripper:=false) poses:=$POSES > $LOG/driver.log 2>&1"
if [ "$NG" = 1 ]; then
  docker exec -d "${D405_ENV[@]}" -e DISPLAY="${DISPLAY:-:0}" $C bash -c "$R && setsid ros2 launch /ros2_ws/src/scripts/fr3_virtual_tool.launch.py fake_grasp:=$([ "$WRIST" = 1 ] && echo false || echo true) rviz:=$([ "${VIEWER:-1}" = 1 ] && echo true || echo false) > $LOG/virtual_tool.log 2>&1"
fi
# 22/12 (the user: "exactly as the KUKA"): the two cameras (left) and the real time distance (bottom right), scripts/lab_views.py; VIEWS=0: off
if [ "${VIEWS:-1}" = 1 ]; then
  xhost +local: > /dev/null 2>&1
  SCR=$(xdpyinfo 2>/dev/null | awk '/dimensions/{print $2}' | tr x ' '); [ -z "$SCR" ] && SCR="1920 1080"
  VREC=(); [ "${REC_VIDEO:-0}" = 1 ] && VREC=(-e "VIEWS_REC=$LOG/views")   # 23/12: also the window as shown, for its own video
  docker exec -d "${VREC[@]}" "${D405_ENV[@]}" -e VIEW_FAKE_HAND="${VIEW_FAKE_HAND:-0}" -e DISPLAY="${DISPLAY:-:0}" -e QT_AUTO_SCREEN_SCALE_FACTOR=0 -e QT_ENABLE_HIGHDPI_SCALING=0 -e QT_SCALE_FACTOR=1 $C \
    bash -c "$R && setsid python3 /ros2_ws/src/scripts/lab_views.py $SCR > $LOG/lab_views.log 2>&1"
fi
driver_ready() {
  docker exec "$C" grep -qaE 'Configured and activated .*rt_torque_controller' "$LOG/driver.log" || return 1
  [ "${FAKE:-0}" = 1 ] || [ "$NG" = 1 ] || docker exec "$C" grep -qaE 'Configured and activated .*gripper_controller' "$LOG/driver.log"
}
for i in $(seq 1 80); do sleep 0.5; driver_ready && break; done
if [ "$POSES" = true ]; then
  docker exec -d $C bash -c "$R && setsid ros2 run franka_thales_experiments pose_server --ros-args -p poses_file:=/ros2_ws/install/franka_thales_experiments/share/franka_thales_experiments/config/poses.yaml $([ "$NG" = 1 ] && echo "-p tip_link:=fr3_link8") -p direct_max_rad:=0.7 -p min_phase_time:=2.0 $([ "$NG" = 1 ] && [ "$WRIST" = 1 ] && [ "${FLANGE:-1}" != 1 ] && echo "-p keep_joint7:=true") > $LOG/pose_server.log 2>&1"
fi
driver_ready || { echo "FR3 arm or gripper controller inactive: experiment_logs/$RUN/driver.log"; stop_all; exit 1; }
echo "3/6 home: the brain brings the arm to its home pose at the first command"
PROFILE_DIR=/ros2_ws/install/franka_thales_experiments/share/franka_thales_experiments/config/params/profiles
P=${FOLLOW_PROFILE:-fast7}
# 22/12 (two red buttons; tested on the twin, gemello/gesto_registrato.launch.py): the gesture starts with the hand still 0.4 s within 30 cm of
# the reference point, moves at most at 0.20 m/s with 0.6 m/s2; inspect never under 8 cm (the FR3's table is at its base, the KUKA's 9 cm lower)
SAFE="-p gesture_ref_radius_m:=0.30 -p gesture_ref_still_s:=0.4 -p gesture_max_target_acc_m_s2:=1.0 -p gesture_max_target_speed_m_s:=0.25 -p inspect_min_z_m:=0.08"
# 23/12 (the user: "the gesture stops often for the hand too fast"): 1.5 m/s instead of 1.0 (5 of the 8 KUKA stops were at 1.0-1.5; a tracker
# jump is at 2 and more and still stops it). The arm's own speed (0.25 m/s) and the stop near obstacles stay
SAFE="$SAFE -p gesture_max_hand_speed_m_s:=${GESTURE_HAND_V:-1.5}"
# 22/12 (the user: as the KUKA): 30 % of the way, the object confirmed by the wrist camera (which on the FR3 must also rise and tilt), then the
# rest; a plain "follow" over the hand, vertical, without dead band
SAFE="$SAFE -p confirm_fraction:=${CONFIRM_FRACTION:-0.3} -p confirm_look_deg:=15.0 -p confirm_above_m:=0.20 -p follow_alone_kuka:=true"
# 22/12 (the user: "the follow is not smooth"; the last run replayed on the twin): the target softer (no hold-then-go band, slower turns) and
# the joints quick enough for it: the arm 1 cm from its target instead of 3-6, half the acceleration peaks, +0.05-0.1 s of delay
SAFE="$SAFE -p still_band_m:=0.0 -p target_pd_omega:=6.0 -p target_pd_acc_max_m_s2:=0.8 -p max_target_speed_m_s:=0.35"
# 22/12 (lab 16:44: the shoulder shook at 25 Hz): half the planner's feedback, low-passed: the torque controller has its own (old: 20, 100, 0)
FOL_ARGS="-p k_track:=3.0 -p max_joint_acceleration:=5.0 -p kd_ref:=10.0 -p kp_ref:=50.0 -p fb_lowpass_hz:=15.0 $FOL_ARGS"
# 22/12 (the user: "very wide and quick motions for some grasps"): wide joint motions penalised (the base turned 60-100 deg for 10 cm of the
# gripper once the elbow was at its limit; the 5 replayed grasps: 3-14 deg)
FOL_ARGS="-p posture_penalty:=${POSTURE_PENALTY:-0.2} -p joint4_low_margin_free:=true $FOL_ARGS"
# 22/12: the give released by the FORCE of the pull (5.5 N for 0.1 s, any direction with the palm at the gripper), from the joint torques.
# 24/12 (the user: "while I pull the robot comes gently towards me"): the hand's force with its right sign (the torques read its opposite), the
# arm gives way up to 5 cm, the object presented only once the arm is still. Twin: 86 hand-overs of 86; noise of the real torques, arm still: 0
# openings in 70 windows, at most 1.5 cm. GIVE_YIELD_M=0: stiff arm. GIVE_FORCE=0: as before, the hand still at the gripper opens it
[ "${GIVE_FORCE:-1}" = 1 ] && SAFE="$SAFE -p give_force_release:=true -p ext_wrench_topic:=torques -p give_down_if_touch:=true -p give_pull_n:=5.5 -p give_tau_sign:=-1.0 -p give_adm_yield_m:=${GIVE_YIELD_M:-0.05} -p give_still_rad_s:=0.08"
# 22/12 (the user): the D405 is taped to the flange and joint 7 pulled its cable with 7.8 Nm: the flange does not turn. 23/12: on its real mount, free again; FLANGE=0: locked
LOCK7=
if [ "$NG" = 1 ] && [ "$WRIST" = 1 ] && [ "${FLANGE:-1}" != 1 ]; then
  SAFE="$SAFE -p grasp_keep_heading:=true -p inspect_scan_deg:=0.0"; LOCK7="-p lock_joint7_rad:=0.6939"
  echo "flange locked (the D405 is taped to it); FLANGE=1 ./scripts/franka_voice.sh to free it"
fi
FAST="$([ "$P" != none ] && echo "--params-file $PROFILE_DIR/${P}_follow.yaml")"; FASTF="$([ "$P" != none ] && echo "--params-file $PROFILE_DIR/${P}_follower.yaml")"
echo "follow: profile $P"
echo "4/6 follow stack, waiting for a command ..."
docker exec -d "${D405_ENV[@]}" $C bash -c "$R && setsid ros2 launch franka_thales_experiments handover.launch.py stack:=commander behavior:=follow exec_args:='-p enabled:=false -p give_after_grasp:=true -p home_joints:=[-0.0101,-0.6979,0.0071,-2.3598,0.0022,1.5687,0.6939] $FAST $SAFE $EXEC_ARGS' follower_args:='$FASTF $LOCK7 $FOL_ARGS' > $LOG/follow.log 2>&1"
echo "6/6 voice checks (it has been loading since step 1b) ..."
for i in $(seq 1 80); do sleep 0.5; docker exec $C bash -c "grep -qa 'microphone ready' $LOG/voice.log 2>/dev/null" && break; done
VOK=1
docker exec $C bash -c "grep -qa 'microphone ready' $LOG/voice.log" && echo "   ok    microphone node ready" || { VOK=0; echo "   FAIL  microphone node not ready after 40 s (voice.log)"; }
for i in $(seq 1 30); do docker exec $C bash -c "grep -qaE 'speaker ready|speaker: text only' $LOG/voice.log" && break; sleep 0.5; done
if docker exec $C bash -c "grep -qa 'speaker ready' $LOG/voice.log"; then echo "   ok    robot voice ready"
elif [ -n "$SPEAK_OFF_OK" ]; then echo "   WARN  robot voice off (SPEAK_OFF_OK)"
else VOK=0; echo "   FAIL  robot voice not ready (voice.log)"; fi
for i in $(seq 1 20); do docker exec $C bash -c "grep -qa 'mic level rms' $LOG/voice.log" && break; sleep 0.5; done
MRMS=$(docker exec $C bash -c "grep -aoE 'mic level rms -?[0-9]+' $LOG/voice.log | tail -1 | grep -oE -- '-?[0-9]+$'")
if [ -z "$MRMS" ]; then VOK=0; echo "   FAIL  the microphone node reports no level (voice.log)"
elif [ "$MRMS" -lt -95 ]; then VOK=0; echo "   FAIL  the microphone node gets digital silence (${MRMS} dBFS)"
else echo "   ok    microphone node hears: ${MRMS} dBFS"; fi
if [ "${ASR:-whisper}" = whisper ]; then
  for i in $(seq 1 40); do docker exec $C bash -c "grep -qaE 'recognition ready \(whisper|voice_whisper.*(Error|died|Traceback)' $LOG/voice.log" && break; sleep 0.5; done
  if docker exec $C bash -c "grep -qa 'recognition ready (whisper' $LOG/voice.log"; then echo "   ok    speech recognition: Whisper large-v3-turbo (GPU), background voices under ${MIC_MIN_DBFS:--48} dBFS ignored"
  else echo "   WARN  Whisper did not start: Moonshine recognises (voice.log)"; fi
fi
if [ "$VOK" = 0 ] && [ "${FORCE:-0}" != 1 ]; then
  echo "NOT STARTED: the voice is not working (FORCE=1 to run anyway). Stopping everything ..."; stop_all; exit 1
fi
for i in $(seq 1 60); do sleep 0.5; docker exec $C bash -c "grep -qa 'handover_manager ready' $LOG/follow.log 2>/dev/null" && break; done
GB='perception:grasp backend: RL policy'; FH=(); [ "$NG" = 1 ] && FH=('virtual_tool:fake Franka Hand ready')
[ "$WRIST" = 0 ] && GB=${FH[0]}
for check in "${FH[@]}" 'follow:handover_manager ready' 'follow:ruckig_follower ready' "$GB" 'perception:object detector:' 'perception:Human hand tracker:' 'perception:RealTimeDistance ready'; do
  if ! docker exec "$C" grep -qa "${check#*:}" "$LOG/${check%%:*}.log"; then
    echo "Missing ${check#*:}. Check experiment_logs/$RUN/${check%%:*}.log"
    stop_all
    exit 1
  fi
done
if docker exec "$C" grep -qaE 'process has died|Traceback' "$LOG/perception.log" "$LOG/follow.log" "$LOG/driver.log"; then
  echo "Node failure. Check experiment_logs/$RUN"
  stop_all
  exit 1
fi
echo "FR3 nodes started after $SECONDS s. Logs: experiment_logs/$RUN"
# 22/12 (the user: "after the checks it does not say ready"): as the KUKA's lab_voice.sh, the robot says it through the whole speech chain
if [ -z "$SPEAKER" ]; then
  READY='Ready.'
  if [ "$WRIST" = 1 ] && ! lsusb -d 8086:0b5b > /dev/null 2>&1; then
    READY='Ready. The gripper camera is not connected: no follow and no grasping. Gesture works.'
    echo "   WARN  the D405 is not connected: follow and grasp refused until it is"
  fi
  docker exec $C bash -c "$R && timeout 12 ros2 topic pub --once -w 1 /voice/say std_msgs/msg/String \"{data: '$READY'}\"" > /dev/null 2>&1 &
  SAID=0; for i in $(seq 1 30); do sleep 0.5; docker exec $C bash -c "grep -qa 'robot: \"Ready' $LOG/voice.log" && SAID=1 && break; done
  for i in $(seq 1 10); do [ -z "$(ls "$VOUT"/*.wav 2>/dev/null)" ] && break; sleep 0.5; done
  if [ "$SAID" = 1 ] && [ -z "$(ls "$VOUT"/*.wav 2>/dev/null)" ]; then echo "   ok    the robot said \"Ready\""
  else echo "   WARN  \"Ready\" was not played (speaker? voice.log): the commands work, the answers may be silent"; fi
fi
[ "${DETACH:-0}" = 1 ] || stay_open "$LOG"
