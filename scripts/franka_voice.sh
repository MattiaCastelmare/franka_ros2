#!/bin/bash
# Lab run of the FR3 with the voice: the KUKA's scripts/lab_voice.sh (repo kuka-thales) for the Franka FR3, the same steps, order,
# voice pipeline and checks (1/12/2026). Everything in the single franka_ros2 container (tools/fr3_twin/installa.sh).
#   ./scripts/franka_voice.sh            run;   ./scripts/franka_voice.sh --stop   stop everything
#   "Franka, follow" / "Franka, grasp" / "Franka, give it to me" / "Franka, stop" (as "kuka, ..." on the KUKA)
# Steps (as lab_voice.sh):
#   0   stop what is left of a previous run
#   1   perception: handover.launch.py stack:=perception (D455 848x480x60, D405 640x480x30; hand_tracker, object_in_hand, grasp pose rl,
#       obstacle_distance)                                    1a recording (the KUKA's topics + the FR3's /NS_1/...)
#   1b  microphone check (UMM-6 or the laptop's), then the voice: voice.launch.py with the KUKA's arguments and model (Whisper
#       large-v3-turbo from the KUKA repo's models/), the robot's voice as WAV files played on the host (.voice_out)
#   2   driver: fr3_robot.launch.py (franka_bringup + rt_torque_controller 1 kHz on /NS_1/qddot_nom + qddot_to_torque; NO CBF filter)
#   3   home: the brain's HOME (the KUKA uses pose_server with its trajectory controller; the FR3's torque stack has none)
#   4   commander: stack:=commander (handover_manager + ruckig_follower 1 kHz), follow profile fast7
#   6   voice checks (microphone node, level, robot voice, Whisper), as lab_voice.sh
# Variables as lab_voice.sh: RECORD=0, REC_IMAGES=1, GESTURES=1, ASR, MIC_MIN_DBFS, MIC_GAIN_DB, SPEAKER, WAKE=0, VOICE_ARGS, EXEC_ARGS, FOL_ARGS,
# POSE_ARGS, FOLLOW_PROFILE, FORCE=1, D455_SERIAL / D405_SERIAL; FR3: ROBOT_IP, FAKE=1 (use_fake_hardware, no robot).
C=${FR3_CONTAINER:-franka_ros2}
HERE=$(cd "$(dirname "$0")" && pwd)
R="source /opt/ros/humble/setup.bash && source /ros2_ws/install/setup.bash"
PAT='[r]os2 launch franka_thales_experiments|lib/franka_thales_experiment[s]/|franka_thales_experiments/scripts/[g]rasp_pose|[r]os2 bag record -o /ros2_ws/src/experiment_logs|ros2_control_nod[e]|[q]ddot_to_torque'
stop_all() { docker exec $C bash -c "pkill -INT -f '$PAT'; sleep 3; pkill -9 -f '$PAT'; true" > /dev/null 2>&1
             [ -f "$HERE/../.voice_out/../.voice_player.pid" ] && kill "$(cat "$HERE/../.voice_out/../.voice_player.pid")" 2>/dev/null; }
if [ "$1" = --stop ]; then stop_all; echo "stopped"; exit 0; fi
docker start $C > /dev/null || { echo "no $C container: tools/fr3_twin/installa.sh"; exit 1; }
RUN=franka_voice_$(date +%Y%m%d_%H%M%S); LOG=/ros2_ws/src/experiment_logs/$RUN
docker exec $C bash -c "mkdir -p $LOG"
echo "0/6 stopping what is left of a previous run ..."
stop_all
echo "1/6 perception (cameras, tracker, object in hand, grasp pose, obstacle distance) ..."
CAM_ARGS="d455_profile:=${D455_PROFILE:-848x480x60} d405_res:=640x480 d405_fps:=30 ${D455_SERIAL:+camera_serial:=$D455_SERIAL} ${D405_SERIAL:+d405_serial:=$D405_SERIAL}"
docker exec -d -e POSE_ARGS="$POSE_ARGS" $C bash -c "$R && setsid ros2 launch franka_thales_experiments handover.launch.py stack:=perception start_grasp:=true start_grasp_pose:=true grasp_method:=rl gesture_hand_model:=$([ -n "$GESTURES" ] && echo true || echo false) $CAM_ARGS > $LOG/perception.log 2>&1"
if [ "${RECORD:-1}" != 0 ]; then
  TOPICS="/handover/observer /handover/end_effector_state /cbf/per_link_distances /handover/grasp_result /NS_1/joint_states /NS_1/franka/joint_states
  /ruckig_follower/joint_states /NS_1/qddot_nom /NS_1/torque_cmd /handover/tcp_target /handover/tcp_target_twist /handover/grasp_phase /handover/follow_debug
  /handover/command /handover/hand_tracking_raw /handover/hand_state /handover/hand_tracking_filtered /handover/hand_object /handover/d455_object
  /handover/d455_hold /handover/d405_hold /handover/d405_object /handover/d405_hand /handover/grasp_pose /handover/gesture /handover/distance
  /handover/world_state /handover/gripper_state /voice/transcription /voice/say /voice/recording /handover/gesture_mode
  /camera/camera/color/camera_info /d405/d405/color/camera_info /tf /tf_static"
  # REC_IMAGES=1 (as lab_voice.sh): also the raw D455 images, for scripts/calib_from_bags.sh
  [ "${REC_IMAGES:-0}" = 1 ] && TOPICS="$TOPICS /camera/camera/color/image_raw /camera/camera/aligned_depth_to_color/image_raw"
  docker exec -d $C bash -c "$R && setsid ros2 bag record -o $LOG/bag --compression-mode message --compression-format zstd $(echo $TOPICS) > $LOG/record.log 2>&1"
  echo "   recording: experiment_logs/$RUN/bag"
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
docker exec -d $C bash -c "$R && setsid ros2 launch franka_thales_experiments voice.launch.py mic:=true mic_device:=$MIC asr:=${ASR:-whisper} min_dbfs:=${MIC_MIN_DBFS:--48} speak:=true $OUT require_wake:=$RW poses:=false gestures:=$G $VOICE_ARGS > $LOG/voice.log 2>&1"
echo "2/6 driver: fr3_robot.launch.py (rt_torque_controller 1 kHz on /NS_1/qddot_nom, qddot_to_torque; no CBF) ..."
docker exec -d $C bash -c "$R && setsid ros2 launch franka_thales_experiments fr3_robot.launch.py ${ROBOT_IP:+robot_ip:=$ROBOT_IP} $([ "${FAKE:-0}" = 1 ] && echo use_fake_hardware:=true) > $LOG/driver.log 2>&1"
for i in $(seq 1 80); do sleep 0.5; docker exec $C bash -c "grep -qa 'Configured and activated' $LOG/driver.log 2>/dev/null" && break; done
docker exec $C bash -c "grep -qa 'Configured and activated' $LOG/driver.log" || { echo "driver not active (robot on, FCI on, brakes open?): experiment_logs/$RUN/driver.log"; stop_all; exit 1; }
echo "3/6 home: the brain brings the arm to its home pose at the first command"
PROFILE_DIR=/ros2_ws/install/franka_thales_experiments/share/franka_thales_experiments/config/params/profiles
P=${FOLLOW_PROFILE:-fast7}
FAST="$([ "$P" != none ] && echo "--params-file $PROFILE_DIR/${P}_follow.yaml")"; FASTF="$([ "$P" != none ] && echo "--params-file $PROFILE_DIR/${P}_follower.yaml")"
echo "follow: profile $P"
echo "4/6 follow stack, waiting for a command ..."
docker exec -d $C bash -c "$R && setsid ros2 launch franka_thales_experiments handover.launch.py stack:=commander behavior:=follow exec_args:='-p enabled:=false -p give_after_grasp:=true -p home_joints:=[-0.0101,-0.6979,0.0071,-2.3598,0.0022,1.5687,0.6939] $FAST $EXEC_ARGS' follower_args:='$FASTF $FOL_ARGS' > $LOG/follow.log 2>&1"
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
docker exec $C bash -c "grep -qa 'handover_manager ready' $LOG/follow.log" && echo "ready after $SECONDS s: say \"Franka, follow\" / \"Franka, grasp\". Logs: experiment_logs/$RUN" \
  || echo "the brain did not start: experiment_logs/$RUN/follow.log"
