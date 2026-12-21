#!/usr/bin/env python3
"""TPPC final campaign runner (2026-12-19, SIMULATION ONLY). Runs on the HOST.

Copy of the unified campaign's runner. Configurations A (HOCBF only), R (v3 reactive activation), P (v3 predictive).
Scenarios S1, M1, M2, X1. A and P on S1 / M1 are IMPORTED from tppc_unified_20261218 (B01, B02, V301, V302r1; never
re-simulated). New: R-S1, R-M1, then A, R, P on M2, then on X1. QP-rate validity gate 97 Hz: a cell below it is set
back to pending and the runner stops (exit 4). ON BATTERY the runner waits for AC (+120 s to settle) before each cell.
Resumable: EXPERIMENT_MATRIX.csv + CHECKPOINT.json; 'done' is never re-simulated.

  python3 -I campaign_runner.py init | run | metrics [--all] | status
Stop cleanly after the current experiment: create the file STOP in the campaign directory.
"""
import csv, datetime, hashlib, itertools, json, os, subprocess, sys, time

DOC = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
EV = os.path.expanduser('~/franka_baseline_evidence/cbf_reactivity/tppc_final_20261219')
CR = '/home/user/tppc_final_20261219'               # container root
CT = 'franka_ros2'
MATRIX = os.path.join(DOC, 'EXPERIMENT_MATRIX.csv')
RESULTS = os.path.join(DOC, 'RESULTS.csv')
CKPT = os.path.join(DOC, 'CHECKPOINT.json')
LOG = os.path.join(DOC, 'logs', 'runner.log')
SCEN = ['S1', 'M1', 'M2', 'X1']
DESC = {'A': 'HOCBF only (TPPC off, shadow v0 logged)', 'R': 'TPPC v3, reactive activation',
        'P': 'TPPC v3, predictive activation'}
QP_GATE_HZ = 97.0
OLD_CR = '/home/user/tppc_unified_20261218'
REUSE = {('A', 'S1'): 'B01_S1_s0_B', ('A', 'M1'): 'B02_M1_s0_B', ('P', 'S1'): 'V301_S1_s0_V3',
         ('P', 'M1'): 'V302r1_M1_s0_V3'}
COLS = ['exp_id', 'order', 'phase', 'config', 'scenario', 'seed', 'removed', 'n_removed', 'status', 'attempts',
        'cell', 'started', 'finished', 'sim_ok', 'metrics_status', 'note']
PHASE_ORDER = 'UNV'   # V: recording reruns for the videos (plan §11 change 4)
ORPHAN = 'gz_cbf_stack|r5_wrap|ign gazebo|cbf_safety_filter|parameter_bridge'
FINGERPRINT_FILES = [
    '/ros2_ws/install/franka_experiments/lib/python3.10/site-packages/franka_experiments/nodes/cbf_safety_filter.py',
    '/ros2_ws/install/franka_experiments/lib/python3.10/site-packages/franka_experiments/utils/cbf_hard_limits.py',
    '/ros2_ws/install/franka_experiments/lib/python3.10/site-packages/franka_experiments/utils/cbf_state_rows.py',
    '/ros2_ws/install/franka_experiments/lib/python3.10/site-packages/franka_experiments/utils/tppc.py',
    '/ros2_ws/install/franka_experiments/lib/python3.10/site-packages/franka_experiments/utils/tppc_qp.py',
    '/ros2_ws/install/franka_experiments/share/franka_experiments/config/fr3_control.yaml',
    '/ros2_ws/install/franka_simulation_experiments/share/franka_simulation_experiments/config/scenarios.yaml',
    '/ros2_ws/install/franka_simulation_experiments/lib/franka_simulation_experiments/simexp/truth_geometry.py']


def now():
    return datetime.datetime.now().isoformat(timespec='seconds')


def log(msg):
    os.makedirs(os.path.dirname(LOG), exist_ok=True)
    line = f'{now()} {msg}'
    print(line, flush=True)
    with open(LOG, 'a') as f:
        f.write(line + '\n')


def sh(cmd, timeout=None):
    return subprocess.run(cmd, shell=True, capture_output=True, text=True, timeout=timeout)


def dex(cmd, timeout=None):
    return subprocess.run(['docker', 'exec', CT, 'bash', '-c', cmd], capture_output=True, text=True,
                          timeout=timeout)


def order():
    """(phase, config, scenario): U = reused, N = new, in run order."""
    reused = [('U', c, sk) for (c, sk) in REUSE]
    new = [('N', 'R', 'S1'), ('N', 'R', 'M1')] + [('N', c, sk) for sk in ('M2', 'X1') for c in ('A', 'R', 'P')]
    return reused + new


def read_matrix():
    with open(MATRIX) as f:
        return list(csv.DictReader(f))


def write_matrix(rows):
    tmp = MATRIX + '.tmp'
    with open(tmp, 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=COLS)
        w.writeheader()
        w.writerows(rows)
    os.replace(tmp, MATRIX)


def row(k, phase, cfg, sk, seed):
    return dict(exp_id=f'{cfg}{sk}', order=k, phase=phase, config=cfg, scenario=sk, seed=seed, removed=DESC[cfg],
                n_removed=0, status='pending', attempts=0, cell='', started='', finished='', sim_ok='',
                metrics_status='', note='')


def cmd_init():
    if os.path.exists(MATRIX):
        log('init: matrix exists, unchanged')
        return
    rows = []
    for k, (ph, cfg, sk) in enumerate(order(), 1):
        r = row(k, ph, cfg, sk, 0)
        if ph == 'U':                                   # reuse: copy the unified cell and its recording, never rerun
            src = REUSE[(cfg, sk)]; eid = src.split('_')[0]
            dex(f'mkdir -p {CR}/cells {CR}/rec && cp -a {OLD_CR}/cells/{src} {CR}/cells/ && '
                f'(cp -a {OLD_CR}/rec/{eid} {CR}/rec/ 2>/dev/null || true)')
            r.update(status='done', cell=eid, sim_ok='True',
                     note=f'reused: tppc_unified_20261218 {eid} (identical configuration, plan §4)')
        rows.append(r)
    write_matrix(rows)
    save_ckpt(dict(created=now(), n_experiments=len(rows)))
    log(f'init: {len(rows)} experiments ({sum(r["status"] == "done" for r in rows)} reused)')


def on_ac():
    try:
        return open('/sys/class/power_supply/ACAD/online').read().strip() == '1'
    except OSError:
        return True


def wait_ac():
    if on_ac():
        return
    log('on battery: waiting for AC power before the next cell (plan §4 validity)')
    save_ckpt(dict(waiting_for_ac=now()))
    while not on_ac():
        if os.path.exists(os.path.join(DOC, 'STOP')):
            return
        time.sleep(20)
    log('AC power back: 120 s to settle')
    time.sleep(120)
    save_ckpt(dict(waiting_for_ac=None))


def load_ckpt():
    return json.load(open(CKPT)) if os.path.exists(CKPT) else {}


def save_ckpt(upd):
    c = load_ckpt()
    c.update(upd)
    rows = read_matrix() if os.path.exists(MATRIX) else []
    c['counts'] = {s: sum(r['status'] == s for r in rows) for s in ('pending', 'running', 'done', 'failed')}
    nxt = next((r for r in rows if r['status'] in ('pending', 'running')), None)
    c['next_experiment'] = (None if nxt is None else
                            {k: nxt[k] for k in ('exp_id', 'phase', 'config', 'scenario', 'seed')})
    c['last_written'] = now()
    c['resume_command'] = ('cd ' + os.path.dirname(os.path.abspath(__file__)) +
                           ' && nohup python3 -I campaign_runner.py run >> ../logs/runner.out 2>&1 &')
    tmp = CKPT + '.tmp'
    json.dump(c, open(tmp, 'w'), indent=1)
    os.replace(tmp, CKPT)


def fingerprint():
    r = dex('sha256sum ' + ' '.join(FINGERPRINT_FILES))
    return {l.split()[1].split('/')[-1]: l.split()[0][:16] for l in r.stdout.strip().splitlines()}


def push_scripts():
    here = os.path.dirname(os.path.abspath(__file__))
    dex(f'mkdir -p {CR}/scripts {CR}/cells {CR}/rec')
    sh(f'docker cp -q {here}/. {CT}:{CR}/scripts/')


def run_one(r):
    aid = r['exp_id'] if int(r['attempts']) == 0 else f"{r['exp_id']}r{r['attempts']}"
    if dex(f'pgrep -f "{ORPHAN}"').stdout.strip():
        log(f'{aid}: other Gazebo/stack processes running in the container: runner stops, nothing killed')
        return 'blocked', aid, None
    rec = f'{CR}/rec/{aid}'
    cmd = (f'cd /tmp; source /ros2_ws/install/setup.bash; export PATH={CR}/scripts/bin:$PATH; '
           f'python3 -B {CR}/scripts/hc_cell.py {CR}/cells {aid} {r["scenario"]} {r["seed"]} {r["config"]} '
           f'> {CR}/out_{aid}.txt 2>&1')
    subprocess.run(['docker', 'exec', '-d', '-e', f'VIZ_REC_DIR={rec}', CT, 'bash', '-c', cmd])
    t0 = time.time(); started = False
    time.sleep(15)
    while dex(f'pgrep -f "hc_cell.py {CR}/cells {aid} "').stdout.strip():
        if not started:
            started = dex(f"grep -q 'SIM episode START at' {CR}/cells/{aid}_*/launch.log 2>/dev/null").returncode == 0
            if not started and time.time() - t0 > 330:
                log(f'{aid}: watchdog, no START after 330 s, SIGINT')
                dex(f'pkill -INT -f "launch.py.*run_dir:={CR}/cells/{aid}_"')
        if time.time() - t0 > 1500:
            log(f'{aid}: hard wall limit 1500 s, SIGINT')
            dex(f'pkill -INT -f "launch.py.*run_dir:={CR}/cells/{aid}_"')
        time.sleep(5)
    res = dex(f'tail -1 {CR}/out_{aid}.txt').stdout.strip()
    try:
        res = json.loads(res)
    except Exception:                                   # noqa: BLE001
        res = {'raw': res[-300:]}
    log(f'{aid}: {r["config"]} {r["scenario"]} s{r["seed"]} started={started} wall={time.time() - t0:.0f} {res}')
    return ('started' if started else 'nostart'), aid, res


def cell_dir(aid):
    return dex(f'ls -d {CR}/cells/{aid}_* 2>/dev/null | tail -1').stdout.strip()


def metrics_for(r):
    d = cell_dir(r['cell'])
    if not d:
        return 'nocell'
    m = dex(f'cd /tmp; source /ros2_ws/install/setup.bash; python3 -B {CR}/scripts/hc_metrics.py {d}', timeout=900)
    try:
        js = json.loads(m.stdout.strip().splitlines()[-1])
    except Exception:                                   # noqa: BLE001
        os.makedirs(os.path.join(DOC, 'metrics'), exist_ok=True)
        open(os.path.join(DOC, 'metrics', f"{r['exp_id']}.err"), 'w').write(m.stdout[-4000:] + m.stderr[-8000:])
        return 'error'
    js.update(exp_id=r['exp_id'], config=r['config'], scenario=r['scenario'], seed=int(r['seed']),
              phase=r['phase'], removed=r['removed'], n_removed=0)
    os.makedirs(os.path.join(DOC, 'metrics'), exist_ok=True)
    json.dump(js, open(os.path.join(DOC, 'metrics', f"{r['exp_id']}.json"), 'w'), indent=1)
    err = os.path.join(DOC, 'metrics', f"{r['exp_id']}.err")
    if os.path.exists(err):
        os.remove(err)
    return 'ok'


def pull(r):
    d = cell_dir(r['cell'])
    if not d:
        return
    os.makedirs(f'{EV}/cells', exist_ok=True); os.makedirs(f'{EV}/rec', exist_ok=True)
    sh(f'docker cp -q {CT}:{d} {EV}/cells/')
    sh(f'docker cp -q {CT}:{CR}/rec/{r["cell"]} {EV}/rec/')
    # manifest: the effective configuration and the run's own record, small
    try:
        c = json.load(open(f'{EV}/cells/{os.path.basename(d)}/cell_result.json'))
        man = {k: c.get(k) for k in ('cell', 'scenario_key', 'config', 'config_desc', 'extra_args', 'sets',
                                     'filter_params', 'duration_s', 'scene', 'wall_s', 'timed_out', 'returncode',
                                     'rtf_control', 'live_params', 'ok', 'error')}
        man['closed_loop'] = {k: v for k, v in (c.get('closed_loop') or {}).items() if k != 'pentagon'}
        man['exp_id'], man['cell_dir_host'] = r['exp_id'], f'{EV}/cells/{os.path.basename(d)}'
        man['build_fingerprint'] = load_ckpt().get('build_fingerprint')
        os.makedirs(os.path.join(DOC, 'manifests'), exist_ok=True)
        json.dump(man, open(os.path.join(DOC, 'manifests', f"{r['exp_id']}.json"), 'w'), indent=1)
    except Exception as e:                              # noqa: BLE001
        log(f"{r['exp_id']}: manifest failed {e!r}")


def flat(d, pre=''):
    out = {}
    for k, v in d.items():
        if isinstance(v, dict):
            out.update(flat(v, f'{pre}{k}.'))
        elif isinstance(v, list):
            continue                                    # per-encounter lists stay in metrics/<id>.json
        else:
            out[pre + k] = v
    return out


def rebuild_results():
    rows = []
    for r in read_matrix():
        p = os.path.join(DOC, 'metrics', f"{r['exp_id']}.json")
        if r['status'] == 'done' and os.path.exists(p):
            rows.append(flat(json.load(open(p))))
    if not rows:
        return
    first = ['exp_id', 'phase', 'config', 'scenario', 'seed', 'removed', 'n_removed']
    keys = first + sorted({k for x in rows for k in x} - set(first))
    with open(RESULTS + '.tmp', 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=keys)
        w.writeheader()
        w.writerows(rows)
    os.replace(RESULTS + '.tmp', RESULTS)


def cmd_run(until='N'):
    fp = fingerprint()
    ck = load_ckpt()
    if ck.get('build_fingerprint') and ck['build_fingerprint'] != fp:
        log(f'build fingerprint changed {ck["build_fingerprint"]} -> {fp}: refusing to mix builds')
        sys.exit(2)
    save_ckpt(dict(build_fingerprint=fp, runner_pid=os.getpid(), runner_started=now()))
    push_scripts()
    log(f'run: until phase {until}, fingerprint {fp}')
    while True:
        if os.path.exists(os.path.join(DOC, 'STOP')):
            log('STOP file present: runner exits cleanly')
            break
        rows = read_matrix()
        todo = [r for r in rows if r['status'] in ('pending', 'running')
                and PHASE_ORDER.index(r['phase']) <= PHASE_ORDER.index(until)]
        if not todo:
            log('run: nothing left to run')
            break
        r = todo[0]
        wait_ac()
        if os.path.exists(os.path.join(DOC, 'STOP')):
            log('STOP file present: runner exits cleanly')
            break
        if r['status'] == 'running':                    # interrupted earlier: rerun under a new attempt suffix
            r['attempts'] = str(int(r['attempts']) + 1)
            r['note'] = (r['note'] + ' resumed-after-interrupt').strip()
        r['status'], r['started'] = 'running', now()
        write_matrix(rows); save_ckpt(dict(current=r['exp_id']))
        for _ in range(3):
            state, aid, res = run_one(r)
            if state == 'blocked':
                r['status'] = 'pending'; write_matrix(rows); save_ckpt(dict(current=None, blocked=now()))
                sys.exit(3)
            r['cell'] = aid
            if state == 'started':
                break
            r['attempts'] = str(int(r['attempts']) + 1)
            r['note'] = (r['note'] + f' {aid}:nostart').strip()
        r['finished'] = now()
        r['sim_ok'] = str(bool(res and res.get('ok')))
        qhz = None
        if state == 'started':
            try:
                qhz = json.loads(dex(f'cat {cell_dir(aid)}/cell_result.json').stdout)['closed_loop']['qp_rate_hz']
            except Exception:                           # noqa: BLE001
                qhz = None
        if state == 'started' and (qhz is None or qhz < QP_GATE_HZ):
            r['status'] = 'pending'; r['attempts'] = str(int(r['attempts']) + 1)
            r['note'] = (r['note'] + f' {aid}: INVALID QP {qhz} Hz < {QP_GATE_HZ} (cell kept, not used);').strip()
            write_matrix(rows); pull(r)
            log(f'{aid}: QP {qhz} Hz below the gate: set back to pending, runner stops (check the host: AC power, '
                f'modeset events)')
            save_ckpt(dict(current=None, gate_stop=now()))
            sys.exit(4)
        r['status'] = 'done' if state == 'started' else 'failed'
        write_matrix(rows)
        pull(r)
        if r['status'] == 'done':
            r['metrics_status'] = metrics_for(r)
        write_matrix(rows)
        rebuild_results()
        save_ckpt(dict(current=None, last_completed=r['exp_id'], last_completed_at=now()))
    save_ckpt(dict(current=None, runner_pid=None))


def cmd_metrics(all_=False):
    push_scripts()                                      # the container runs the campaign's own hc_metrics
    rows = read_matrix()
    for r in rows:
        if r['status'] == 'done' and (all_ or r['metrics_status'] != 'ok'):
            r['metrics_status'] = metrics_for(r)
            print(r['exp_id'], r['metrics_status'], flush=True)
            write_matrix(rows)
    rebuild_results()


if __name__ == '__main__':
    a = sys.argv[1:]
    if not a or a[0] == 'status':
        c = load_ckpt(); print(json.dumps({k: c.get(k) for k in ('counts', 'next_experiment', 'last_completed',
                                                                 'last_completed_at', 'runner_pid')}, indent=1))
    elif a[0] == 'init':
        cmd_init()
    elif a[0] == 'run':
        cmd_run(a[a.index('--until') + 1] if '--until' in a else 'N')
    elif a[0] == 'metrics':
        cmd_metrics('--all' in a)
    else:
        sys.exit(__doc__)
