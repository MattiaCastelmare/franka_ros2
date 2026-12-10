#!/usr/bin/env python3
"""Una simulazione del gemello FR3 (sul PC, non nel container: lancia il container fr3_twin di installa.sh).

  ./simula.py <etichetta> <prove per oggetto> [seme]        es. ./simula.py prova 1

Configurazione di riferimento (la migliore misurata sul laptop, 10-11/11/2026): politica RL + valutatore gq5n2, aggancio della presa
a punteggio >= 0.9, avvicinamento stretto (TIGHT) e feedforward di rotazione (ROT). Fisica e controllore in coppia a 1 kHz.
Risultati in risultati/<etichetta>.log / .json / .jsonl. Variabili d'ambiente principali (tutte opzionali):
  OGGETTI=mouse,ball,...    oggetti (default gli 11 del banco)        CELLA=franka|kuka   dove sta il robot (kuka = cella del KUKA)
  LAUNCH_EXTRA="..."        argomenti in piu' del launch (es. hand_replay:=... hand_replay_windows:=...)
  GIUNTI=1                  registra i giunti in risultati/joints_<etichetta>.npz (per le metriche di moto)
  VIEWER=true               finestra MuJoCo           DT=0.001  passo della fisica (0.002 = vecchio 500 Hz)
  BAG=1                     bag di tutti i topic (senza le immagini simulate) in risultati/bag_<etichetta>
  POSE_EXTRA / EXEC_EXTRA   parametri ROS in piu' per il nodo della presa / per l'esecutore
Le variabili GRASP_SIM_* gia' impostate passano al simulatore."""
import json
import os
import re
import subprocess
import sys
import threading
import time
from pathlib import Path

B = Path(__file__).resolve().parent
# 1/12: in franka_ros2 the workspace is the repo itself (tools/fr3_twin/ -> ../..), mounted as /ros2_ws/src; FR3_WS to change it
WS = Path(os.environ.get('FR3_WS', B.parents[1])).resolve()
OUT = WS / 'risultati'
# 10/12/2026 (the user: "use the whole PC"): DOMINIO=<n> runs this twin on its own ROS domain, so several run side by side (88, 89, ...)
DOMAIN = os.environ.get('DOMINIO', '87')
NAME = os.environ.get('FR3_CONTAINER', 'franka_ros2')
if len(sys.argv) < 3:
    sys.exit(__doc__)
label, trials = sys.argv[1], sys.argv[2]
seed = sys.argv[3] if len(sys.argv) > 3 else '0'
OUT.mkdir(parents=True, exist_ok=True)
e = os.environ.get
S = '/ros2_ws/src/franka_experiments/scripts'

pose = ' '.join([
    '-p propagate_s:=3.0 -p reject_s:=4.0 -p approach_thresh_deg:=85.0 -p cuda_graph:=true',
    '-p fuse_s:=0.5 -p executor_overshoot_m:=0.0 -p gq5_dir:=/ros2_ws/src/franka_experiments/models/rl_grasp/gq5n2 -p gq5_trt:=none',
    '-p cut_fallback_s:=1.0 -p rim_v2:=true -p palm_top_deg:=20.0 -p rim_bonus:=0.3 -p wake_on_detection:=true',
    e('POSE_EXTRA', '')])
executor = ' '.join([
    '-p max_joint_change_rad:=1.6 -p grasp_wait_s:=1.5 -p reach_tol_m:=0.015 -p approach_overshoot_m:=0.01 -p phase_timeout_s:=10.0',
    '-p contact_force_n:=0.0 -p width_tolerance:=true', (WS / 'gemello' / 'exec_args.txt').read_text().strip(),
    '-p log_dir:=/dev/null/nolog -p view_m:=0.38',
    '-p lock_min_score:=0.9 -p relock_s:=0.3 -p relock_min_m:=0.12 -p lock_snap_approach:=false -p snap_score_drop:=0.1',   # aggancio
    '-p approach_tol_m:=0.006 -p close_dwell_s:=0.4 -p palm_tol_m:=0.004 -p palm_dwell_s:=0.4',                               # TIGHT
    '-p rot_feedforward:=true -p rot_track_deg:=6.0',                                                                        # ROT
    e('EXEC_EXTRA', '')])
env = {
    'POSE_SCRIPT': f"{S}/{e('POSE_SCRIPT', 'handover_grasp_rl.py')}", 'EXEC_SCRIPT': f'{S}/handover_grasp_wait.py',
    'POSE_ARGS': pose, 'EXEC_ARGS': executor,
    'GS_MULTI_PIECE': '1', 'GS_PRESERVE_HOLES': '1', 'OMP_NUM_THREADS': '1', 'OPENBLAS_NUM_THREADS': '1', 'MKL_NUM_THREADS': '1',
    'ROS_DOMAIN_ID': DOMAIN, 'ROS_LOCALHOST_ONLY': '1',
    # 9/12 (lab Alienware: the D455 depth reached the tracker emulation 170-320 ms late over UDP, half the tracker frames lost):
    # FR3_DDS=shm (default; FR3_DDS=udp the old transport) -> Fast DDS shared memory with 64 MB segments (fastdds_shm.xml of the repo, as on the real robot)
    **({'FASTRTPS_DEFAULT_PROFILES_FILE': '/ros2_ws/src/fastdds_shm.xml'} if os.environ.get('FR3_DDS', 'shm') == 'shm' else {}),
    # 2/12: the PC's time zone in the container (the viewer's clock matches the screenshots' names): POSIX form, no tzdata needed
    'TZ': 'UTC%+03d:%02d' % (-(time.localtime().tm_gmtoff // 3600), abs(time.localtime().tm_gmtoff) % 3600 // 60),
    'GRASP_SIM_DT': e('DT', '0.001'), 'GRASP_SIM_JS_EVERY': e('GRASP_SIM_JS_EVERY', '1'),
    'GRASP_SIM_OUT': '/ros2_ws/src/risultati/sim', 'GRASP_SIM_MAIN_EXTRINSICS': '/ros2_ws/src/gemello/kuka_camera_extrinsics.yaml',
    'GRASP_SIM_CELL': e('CELLA', 'franka'), 'GRASP_SIM_FORCE_N': e('GRASP_SIM_FORCE_N', '40.0'),
    'GRASP_SIM_SWAY_SPREAD': '0.7', 'GRASP_SIM_FR3_LIMITS': '1',   # limiti di velocita' e riflesso del firmware FR3: accesi
    'GRASP_SIM_REPLAY_ANCHOR': 'start', 'GRASP_SIM_REPLAY_PATIENCE': '2.0', 'GRASP_SIM_TRACKER_FROM_BAG': '0',
}
env.update({k: v for k, v in os.environ.items() if k.startswith('GRASP_SIM_') and k not in ('GRASP_SIM_DT', 'GRASP_SIM_OUT')})
# 8/12: PIPELINE=franka, the brain's and the planner's settings (sim_franka.launch.py reads them)
env.update({k: os.environ[k] for k in ('BRAIN_ARGS', 'FOLLOWER_ARGS') if os.environ.get(k)})
objects = e('OGGETTI', 'mouse,ball,screwdriver,pen,cup,hammer,watch,cube,box,can,bottle')
# PIPELINE=franka (1/12): franka_thales_experiments, the KUKA's structure (gemello/sim_franka.launch.py); default the FR3 executor
LAUNCH = 'sim_franka.launch.py' if e('PIPELINE', '') == 'franka' else 'sim.launch.py'
launch = (f"ros2 launch /ros2_ws/src/gemello/{LAUNCH} viewer:={e('VIEWER', 'false')} rviz:=false grasps:={e('GRASPS', 'hggd')} "
          f"sway_m:={e('SWAY_M', '0.0015')} sway_hz:=0.5 trials:={trials} objects:={objects} seed:={seed} "
          f"detect_s:=0.03 detect_lag_s:=0.02 {e('LAUNCH_EXTRA', '')}")
inner = ('ulimit -c 0 && source /opt/ros/humble/setup.bash && source /ros2_ws/install/setup.bash && '
         f'export PYTHONPATH={S}:/ros2_ws/src/franka_experiments:$PYTHONPATH && '
         f'{("taskset -c " + os.environ["FR3_CPUS"] + " ") if os.environ.get("FR3_CPUS") else ""}'   # 9/12: the twin on its own cores (Alienware: bench beside it)
         f'timeout --signal=INT --kill-after=20 {e("TIMEOUT_S", "3600")} {launch}')
cmd = ['docker', 'exec'] + [a for k, v in env.items() for a in ('-e', f'{k}={v}')] + [NAME, 'bash', '-lc', inner]
meta = {'label': label, 'trials': trials, 'seed': seed, 'objects': objects, 'env': env, 'start': time.time()}
subprocess.run(['docker', 'start', NAME], check=True, stdout=subprocess.DEVNULL)

logger = None
if e('GIUNTI', '0') == '1':   # joint logger nel container: /NS_1/joint_states + fasi -> risultati/joints_<etichetta>.npz
    def run_logger():
        global logger
        time.sleep(5)
        logger = subprocess.Popen(['docker', 'exec', '-e', f'ROS_DOMAIN_ID={DOMAIN}', '-e', 'ROS_LOCALHOST_ONLY=1', NAME, 'bash', '-lc',
                                   'source /opt/ros/humble/setup.bash && cd /ros2_ws/src/gemello && '
                                   f'exec python3 joint_logger.py /ros2_ws/src/risultati/joints_{label}.npz'],
                                  stdout=open(OUT / f'joints_{label}.out', 'w'), stderr=subprocess.STDOUT)
    threading.Thread(target=run_logger, daemon=True).start()

# 1/12 (the user: "a bag of the Franka after the run too, to work on the twin"): BAG=1 records every topic of the twin but the
# rendered images (heavy, made again by running it) in risultati/bag_<label>, zstd per message
bagger = None
TASKSET = ('taskset -c ' + os.environ['FR3_CPUS'] + ' ') if os.environ.get('FR3_CPUS') else ''
BAG_TOPICS = ['/handover/grasp_phase', '/handover/hand_state', '/handover/grasp_pose', '/handover/d405_hold', '/handover/d405_object',
              '/handover/d455_object', '/handover/hand_object', '/tf', '/tf_static', '/grasp_sim/offer', '/grasp_sim/held',
              '/grasp_sim/hand_actual', '/grasp_sim/hand_force', '/grasp_sim/gripper', '/grasp_sim/reflex',
              '/franka_robot_state_broadcaster/external_wrench_in_base_frame', '/NS_1/franka/joint_states', '/NS_1/joint_states',
              '/camera/camera/color/camera_info', '/d405/d405/color/camera_info', '/handover/command', '/rosout']
if e('BAG_FRAMI', '0') == '1':   # 10/12 evening: the grasp node's inputs too, for prova_prese.sh (the grasp rules replayed offline)
    BAG_TOPICS += ['/d405/d405/color/image_raw', '/d405/d405/aligned_depth_to_color/image_raw', '/d405/d405/aligned_depth_to_color/camera_info',
                   '/handover/hand_tracking_raw', '/handover/hand_tracking_filtered', '/handover/distance', '/handover/grasp_extent',
                   '/handover/grasp_rejected', '/camera/camera/aligned_depth_to_color/camera_info']
BAG_SEL = ("-a --compression-mode message --compression-format zstd -x '.*(image_raw|object_mask|depth|points|compressed).*'"
           if e('BAG_TUTTO', '0') == '1' else ('--compression-mode message --compression-format zstd ' if e('BAG_FRAMI', '0') == '1' else '') + ' '.join(BAG_TOPICS))
if e('BAG', '0') == '1':
    bagger = subprocess.Popen(['docker', 'exec', '-e', f'ROS_DOMAIN_ID={DOMAIN}', '-e', 'ROS_LOCALHOST_ONLY=1', NAME, 'bash', '-lc',
                               'source /opt/ros/humble/setup.bash && source /ros2_ws/install/setup.bash && cd /ros2_ws/src/risultati && '
                               f'rm -rf bag_{label} && exec {TASKSET}ros2 bag record -o bag_{label} ' + BAG_SEL],
                              # 10/12/2026 (4 twins side by side: each recorder of -a took ~1.1 cores, off the twins' cores, load 55 on 32):
                              # BAG_TUTTO=1 = everything but the images, as before; default the analysis topics only, uncompressed
                              stdout=open(OUT / f'bag_{label}.out', 'w'), stderr=subprocess.STDOUT)
log_path = OUT / f'{label}.log'
with log_path.open('w') as log:
    rc = subprocess.run(cmd, stdout=log, stderr=subprocess.STDOUT).returncode
if bagger is not None:
    subprocess.run(['docker', 'exec', NAME, 'bash', '-c', f"pkill -INT -f '[r]os2 bag record.* -o bag_{label} '; true"])
    bagger.wait(timeout=30)
if logger is not None:
    subprocess.run(['docker', 'exec', NAME, 'bash', '-c', f'pkill -INT -f "[j]oint_logger.py /ros2_ws/src/risultati/joints_{label}.npz"; true'])
    time.sleep(3)
meta.update(exit_code=rc, end=time.time())
text = log_path.read_text(errors='replace')
paths = re.findall(r'results in (/ros2_ws/src/[^\s]+)', text)
if paths:
    src = Path(paths[-1].replace('/ros2_ws/src', str(WS))) / 'trials.jsonl'
    if src.exists():
        (OUT / f'{label}.jsonl').write_bytes(src.read_bytes())
        rows = [json.loads(line) for line in src.read_text().splitlines()]
        meta['summary'] = {'n': len(rows), 'held': sum(r['success'] for r in rows)}
rtf = [float(x) for x in re.findall(r'real-time factor ([0-9.]+)', text)]
if rtf:
    meta['real_time_factor'] = round(sum(rtf) / len(rtf), 2)
(OUT / f'{label}.json').write_text(json.dumps(meta, indent=2))
print(json.dumps({k: meta.get(k) for k in ('summary', 'real_time_factor', 'exit_code')}), flush=True)
