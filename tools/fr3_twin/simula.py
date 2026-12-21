#!/usr/bin/env python3
"""Runs one FR3 twin simulation in the franka_ros2 container (gemello.sh sets the configuration and calls it).

  ./simula.py LABEL TRIALS_PER_OBJECT [SEED]

Flow: the container environment (the twin's GRASP_SIM_* variables, the grasp node's POSE_ARGS, the brain's BRAIN_ARGS, the planner's
FOLLOWER_ARGS) -> ros2 launch gemello/sim_franka.launch.py (world, tracker, grasp node, brain, planner, scenario) -> the joint logger
beside it (GIUNTI=1) -> results in risultati/LABEL.{log,json,jsonl}, risultati/joints_LABEL.npz.
Other variables: DOMINIO (ROS domain, default 87), FR3_CPUS (cores, taskset), OGGETTI (objects), VIEWER=true (MuJoCo window),
TIMEOUT_S, LAUNCH_EXTRA (more launch arguments)."""
import json
import os
import re
import subprocess
import sys
import threading
import time
from pathlib import Path

WS = Path(os.environ.get('FR3_WS', Path(__file__).resolve().parents[2])).resolve()   # the repo, mounted as /ros2_ws/src
OUT = WS / 'risultati'
NAME = os.environ.get('FR3_CONTAINER', 'franka_ros2')
e = os.environ.get


def container_env(domain):
    """Everything the twin, the grasp node, the brain and the planner read, for docker exec -e."""
    env = {
        'POSE_ARGS': e('POSE_EXTRA', ''), 'GS_MULTI_PIECE': '1', 'GS_PRESERVE_HOLES': '1',
        'OMP_NUM_THREADS': '1', 'OPENBLAS_NUM_THREADS': '1', 'MKL_NUM_THREADS': '1', 'ROS_DOMAIN_ID': domain, 'ROS_LOCALHOST_ONLY': '1',
        'FASTRTPS_DEFAULT_PROFILES_FILE': '/ros2_ws/src/fastdds_shm.xml',   # Fast DDS shared memory, as on the real robot
        'TZ': 'UTC%+03d:%02d' % (-(time.localtime().tm_gmtoff // 3600), abs(time.localtime().tm_gmtoff) % 3600 // 60),
        'GRASP_SIM_DT': '0.001', 'GRASP_SIM_JS_EVERY': '1', 'GRASP_SIM_OUT': f'/ros2_ws/src/risultati/sim/{NAME}', 'GRASP_SIM_SWAY_SPREAD': '0.7',
    }
    env.update({k: v for k, v in os.environ.items() if k.startswith('GRASP_SIM_') and k not in ('GRASP_SIM_DT', 'GRASP_SIM_OUT')})
    env.update({k: os.environ[k] for k in ('BRAIN_ARGS', 'FOLLOWER_ARGS', 'FR3_D405_EXTRINSICS') if os.environ.get(k)})
    if e('VIEWER', 'false') == 'true' and os.environ.get('DISPLAY'):
        env['DISPLAY'] = os.environ['DISPLAY']
    return env


def launch_command(trials, seed):
    objects = e('OGGETTI', 'mouse,ball,screwdriver,pen,cup,hammer,watch,cube,box,can,bottle')
    launch = (f"ros2 launch /ros2_ws/src/gemello/sim_franka.launch.py viewer:={e('VIEWER', 'false')} "
              f"sway_m:=0.0015 sway_hz:=0.5 trials:={trials} objects:={objects} seed:={seed} detect_s:=0.03 detect_lag_s:=0.02 "
              f"{e('LAUNCH_EXTRA', '')}")
    taskset = f"taskset -c {os.environ['FR3_CPUS']} " if os.environ.get('FR3_CPUS') else ''
    return ('ulimit -c 0 && source /opt/ros/humble/setup.bash && source /ros2_ws/install/setup.bash && '
            'export PYTHONPATH=/ros2_ws/src/franka_experiments/scripts:/ros2_ws/src/franka_experiments:$PYTHONPATH && '
            f'{taskset}timeout --signal=INT --kill-after=20 {e("TIMEOUT_S", "3600")} {launch}'), objects


def start_joint_logger(label, domain, holder):
    """The FR3 joints and the brain's phases -> risultati/joints_LABEL.npz (motion metrics), started once the launch is up."""
    time.sleep(5)
    holder.append(subprocess.Popen(
        ['docker', 'exec', '-e', f'ROS_DOMAIN_ID={domain}', '-e', 'ROS_LOCALHOST_ONLY=1', NAME, 'bash', '-lc',
         'source /opt/ros/humble/setup.bash && cd /ros2_ws/src/gemello && '
         f'exec python3 joint_logger.py /ros2_ws/src/risultati/joints_{label}.npz'],
        stdout=open(OUT / f'joints_{label}.out', 'w'), stderr=subprocess.STDOUT))


def summarise(label, meta):
    """Copies the trials (trials.jsonl of the run) next to the log and writes LABEL.json with the summary."""
    text = (OUT / f'{label}.log').read_text(errors='replace')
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


def main():
    if len(sys.argv) < 3:
        sys.exit(__doc__)
    label, trials = sys.argv[1], sys.argv[2]
    seed = sys.argv[3] if len(sys.argv) > 3 else '0'
    domain = e('DOMINIO', '87')
    OUT.mkdir(parents=True, exist_ok=True)
    env = container_env(domain)
    inner, objects = launch_command(trials, seed)
    cmd = ['docker', 'exec'] + [a for k, v in env.items() for a in ('-e', f'{k}={v}')] + [NAME, 'bash', '-lc', inner]
    meta = {'label': label, 'trials': trials, 'seed': seed, 'objects': objects, 'env': env, 'start': time.time()}
    subprocess.run(['docker', 'start', NAME], check=True, stdout=subprocess.DEVNULL)
    logger = []
    if e('GIUNTI', '0') == '1':
        threading.Thread(target=start_joint_logger, args=(label, domain, logger), daemon=True).start()
    with (OUT / f'{label}.log').open('w') as log:
        rc = subprocess.run(cmd, stdout=log, stderr=subprocess.STDOUT).returncode
    if logger:
        subprocess.run(['docker', 'exec', NAME, 'bash', '-c', f'pkill -INT -f "[j]oint_logger.py /ros2_ws/src/risultati/joints_{label}.npz"; true'])
        try:
            logger[0].wait(timeout=3)
        except subprocess.TimeoutExpired:
            print(f'Joint log still being written for {label}', file=sys.stderr)
    meta.update(exit_code=rc, end=time.time())
    summarise(label, meta)


if __name__ == '__main__':
    main()
