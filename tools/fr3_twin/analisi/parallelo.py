"""Runs FR3 twin variants on several isolated containers at once (lab PC, 21/12). Same protocol, labels and seeds as screening.py /
generalizzazione.py; a job = one gemello.sh run. Lockstep: the load does not change the results.

Containers fr3_g1.. from the franka_ros2 image with --network none (on the docker bridge the twins hear each other) and this repo on
/ros2_ws/src; settings: source tools/fr3_twin/profili/parallelo_env.sh. ~3 GB of RAM each; GEMELLI=1-10 picks the containers.

  parallelo.py CODA.json      [{"v": "L164", "sets": ["ref", "146"], "pose": "...", "brain": "...", "env": {...}}, ...]
Sets: ref (seeds 0-1, 20 offers), ab (the 22 a + b offers of the 48 sample), 146, noti21 (known objects, seeds 21-22: 60 offers),
or "LABEL:SEED:objects". Tuning only on known / development objects; the c groups only to judge a frozen variant.
"base": "L164" in a spec: paired with that version's finished jobs of the same name; the variant's remaining jobs are dropped after 24
offers when it is >= 4 grasps behind, or touches the hand on a known object where the base does not (the user, 21/12).
Results: risultati/<label>.jsonl, summary in risultati/tempo7/<v>/riassunto.json and tempo7/parallelo.log."""
import fcntl
import json
import os
import queue
import statistics
import subprocess
import sys
import threading
import time
from pathlib import Path

from generalizzazione import GROUPS, ROOT, SIX, fingerprint
from obiettivo import R, held_times

T = R / 'tempo7'
_A, _B = map(int, os.environ.get('GEMELLI', '1-12').split('-'))   # which containers (a second queue beside a running one: GEMELLI=7-12)
WORKERS = {f'fr3_g{i}': '0-31' for i in range(_A, _B + 1)}
CHUNK = 6   # objects per job: a trial's scenario depends on (seed, object, repetition) only, so long runs are split
BAD = ('lockstep: TIMEOUT', 'received more than sent')
lock = threading.Lock()


def say(*a):
    line = time.strftime('%d/%m %H:%M:%S ') + ' '.join(map(str, a))
    with lock:
        print(line, flush=True)
        with (T / 'parallelo.log').open('a') as f:
            f.write(line + '\n')


def jobs(v, name):
    if name == 'ref':
        return [('ref', f'{v}_ref_0', 0, 'mouse,box,can,cube'), ('ref', f'{v}_ref_1', 1, SIX)]
    if name == '146':
        return [(g, f'{v}_146_{g}_{s}', s, o) for g, o in GROUPS.items() for s in (range(2, 6) if g == 'a' else [0])]
    if name == 'ab':
        from campione import sample_plan
        return [(g, f'{v}_48_{g}_{s}', s, o) for g, s, o in sample_plan() if g in 'ab']
    if name == 'noti21':
        return [(f'noti{s}', f'{v}_noti_{g}_{s}', s, GROUPS[g]) for s in (21, 22) for g in 'ab']
    label, seed, objects = name.split(':')
    return [(label, f'{v}_{label}_{seed}', int(seed), objects)]


def rows(label):
    rr = [json.loads(x) for x in (R / f'{label}.jsonl').read_text().splitlines()]
    v = R / f'{label}.verifica.json'
    if v.exists():   # 21/12: only the valid trials (verifica_offerte.py)
        ok = [x['valid'] for x in json.loads(v.read_text())]
        if len(ok) == len(rr):
            rr = [r for r, k in zip(rr, ok) if k]
    return rr


def summary(v, plan):
    groups = {}
    for g, label, _, objects in plan:
        if (R / f'{label}.jsonl').exists() and (R / f'{label}.json').exists():
            groups.setdefault(g, []).extend(rows(label))
    out = {}
    for g, rr in groups.items():
        lifts = [held_times(r)[1] for r in rr if r['success']]
        out[g] = dict(held=len(lifts), n=len(rr), hand=[round(r['hand_force_max_n'], 1) for r in rr if r['hand_force_max_n'] > 0],
                      lift_med=round(statistics.median(lifts), 2) if lifts else None, lift_max=round(max(lifts), 2) if lifts else None)
    (T / v).mkdir(exist_ok=True, parents=True)
    (T / v / 'riassunto.json').write_text(json.dumps(out, indent=1))
    return out


def losing(v, base, plan):
    """Why the variant is to be stopped, from its finished jobs that the base also has; None = go on."""
    mine, ref = [], []
    for g, label, _, _ in plan:
        other = label.replace(v, base, 1)
        if g[0] != 'c' and all((R / f'{x}.json').exists() and (R / f'{x}.jsonl').exists() for x in (label, other)):
            mine += rows(label)
            ref += rows(other)
    if len(mine) < 24:
        return None
    a, b = (sum(r['success'] for r in x) for x in (mine, ref))
    ha, hb = (sum(r['hand_force_max_n'] > 0 for r in x) for x in (mine, ref))
    return f'{a}/{len(mine)} against {b} of {base}, hand contacts {ha} against {hb}' if a <= b - 4 or ha > hb + 1 else None


def execute(box, v, job, env):
    g, label, seed, objects = job
    if (R / f'{label}.json').exists():
        return
    for attempt in (1, 2):
        e = dict(os.environ, **env, OGGETTI=objects, TIMEOUT_S='5400', FR3_CONTAINER=box)
        t = time.time()
        with (R / f'{label}.out').open('w') as f:
            rc = subprocess.run([ROOT / 'tools/fr3_twin/gemello.sh', label, str(seed), '92', WORKERS[box]], env=e, stdout=f,
                                stderr=subprocess.STDOUT).returncode
        log = (R / f'{label}.log').read_text(errors='replace')
        bad = [b for b in BAD if b in log]
        n = 2 * len(objects.split(','))
        got = rows(label) if (R / f'{label}.jsonl').exists() else []
        if not bad and rc == 0 and len(got) == n:
            try:   # 21/12: every trial checked (object in the hand, no reflex); the invalid ones are left out of the counts
                from verifica_offerte import check
                inv = [f"{x['object']} {x['side']}: {', '.join(x['why'])}" for x in check(label) if not x['valid']]
            except Exception as err:   # noqa: BLE001
                inv = [f'check failed: {err!r}']
            say(f'{label}: {sum(r["success"] for r in got)}/{n} in {time.time() - t:.0f} s ({box})' + (f' | NOT VALID: {inv}' if inv else ''))
            return
        say(f'{label}: INVALID (attempt {attempt}, rc {rc}, {len(got)}/{n} trials, {bad})')
        for ext in ('log', 'json', 'jsonl'):
            p = R / f'{label}.{ext}'
            if p.exists():
                p.rename(R / f'{label}.invalid{attempt}.{ext}')
        subprocess.run(['docker', 'restart', '-t', '2', box], stdout=subprocess.DEVNULL)


def main():
    todo = json.loads(Path(sys.argv[1]).read_text())
    marks = fingerprint()
    q, left, plans, bases, stopped = queue.Queue(), {}, {}, {}, set()
    for spec in todo:
        v = spec['v']
        plan = plans[v] = []
        bases[v] = spec.get('base')
        for g, label, seed, objects in (j for s in spec['sets'] for j in jobs(v, s)):
            o = objects.split(',')
            parts = [o[k::-(-len(o) // CHUNK)] for k in range(-(-len(o) // CHUNK))]
            plan += [(g, label + (f'_p{k}' if len(parts) > 1 else ''), seed, ','.join(x)) for k, x in enumerate(parts)]
        env = {k: str(x) for k, x in spec.get('env', {}).items()}
        env['POSE_PLUS'] = os.environ['POSE_PLUS'] + ' ' + spec.get('pose', '')
        env['BRAIN_PLUS'] = os.environ['BRAIN_PLUS'] + ' ' + spec.get('brain', '')
        frozen = json.dumps(dict(spec=spec, env=env, hashes=marks), indent=1)
        (T / v).mkdir(exist_ok=True, parents=True)
        p = T / v / 'profilo_parallelo.json'
        if p.exists() and json.loads(p.read_text())['hashes'] != marks:
            sys.exit(f'{v}: sources changed since its first run: new version name required')
        p.write_text(frozen)
        left[v] = len(plan)
        for j in sorted(plan, key=lambda j: -len(j[3].split(','))):   # longest first
            q.put((v, j, env))

    def worker(box):
        while True:
            try:
                v, j, env = q.get_nowait()
            except queue.Empty:
                return
            if fingerprint() != marks:
                say('sources changed: stop'); return
            try:
                if v not in stopped:
                    execute(box, v, j, env)
                    why = bases[v] and v not in stopped and losing(v, bases[v], plans[v])
                    if why:
                        stopped.add(v)
                        say(f'{v}: STOPPED, no gain: {why}')
            except Exception as err:   # noqa: BLE001 (one failed job must not stop the queue)
                say(f'{j[1]}: ERROR {err!r}')
            with lock:
                left[v] -= 1
                done = left[v] == 0
            if done:
                s = summary(v, plans[v])
                say(f'== {v}: ' + ' | '.join(f'{g} {x["held"]}/{x["n"]} hand {x["hand"]} lift {x["lift_med"]}/{x["lift_max"]}' for g, x in s.items()))

    threads = [threading.Thread(target=worker, args=(b,)) for b in WORKERS]
    [t.start() for t in threads]
    [t.join() for t in threads]
    say('queue over')


if __name__ == '__main__':
    T.mkdir(exist_ok=True, parents=True)
    with (T / f'lock_{_A}').open('a') as f:
        fcntl.flock(f, fcntl.LOCK_EX)
        main()
