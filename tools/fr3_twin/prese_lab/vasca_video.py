#!/usr/bin/env python3
"""22/12/2026: a pool of twins always full: jobs = variant x object, a free slot takes the next one (no waiting for the slowest of a
variant).   python3 vasca.py SLOTS variants.json [variants2.json ...]   (on the host, not in the container)

22/12 evening, so that the twins never disturb each other or the PC's other users:
- a slot is free only if no running twin, of this pool or of any other, uses its ROS domain (two pools once gave the same domain to
  two twins: each read the other's topics);
- each slot has 2 cores of its own; the isolated cores (isolcpus, the robot's real-time loop) are never used and HOST_FREE_CORES are
  left to the others; the twin's percepito.py runs on its own slot's cores;
- a twin starts only with room under the container's memory limit AND in the whole PC (MemAvailable, HOST_RESERVE_GB kept free);
- a variant may carry "set" (insiemi_video.json: lab = the 22 lab offers, default; 42; 146, only for a frozen variant) and "seed" (added to the
  set's own seeds); the results are risultati/ID_J (lab, seed 0), ID_sSEED_J, ID_SET_J;
- every minute a line with the done / running / waiting twins, the mean minutes per twin and the expected end."""
import json, os, subprocess, sys, time
W = os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))); os.chdir(W)
C = os.environ.get('FR3_CONTAINER', 'franka_labs009')
N = int(sys.argv[1])
V = [v for f in sys.argv[2:] for v in json.load(open(f))]
SETS = json.load(open(os.path.join(os.path.dirname(os.path.abspath(__file__)), 'insiemi_video.json')))
B = ('-p confirm_fraction:=0.3 -p confirm_look_deg:=15.0 -p confirm_above_m:=0.20 -p follow_alone_kuka:=true -p still_band_m:=0.0 -p target_pd_omega:=6.0 '
     '-p target_pd_acc_max_m_s2:=0.8 -p max_target_speed_m_s:=0.35 ')
K = ('-p k_track:=3.0 -p max_joint_acceleration:=5.0 -p kd_ref:=10.0 -p kp_ref:=50.0 -p fb_lowpass_hz:=15.0 -p posture_penalty:=0.2 '
     '-p joint4_low_margin_free:=true ')
HOST_RESERVE = float(os.environ.get('HOST_RESERVE_GB', '12'))
CONT_RESERVE = float(os.environ.get('CONTAINER_RESERVE_GB', '9'))
TWIN_GB = 3.4


def cpu_set(text):
    out = set()
    for part in filter(None, text.strip().split(',')):
        a, _, b = part.partition('-')
        out |= set(range(int(a), int(b or a) + 1))
    return out


ISOLATED = cpu_set(open('/sys/devices/system/cpu/isolated').read())
FREE = sorted(set(range(os.cpu_count())) - ISOLATED)[:-int(os.environ.get('HOST_FREE_CORES', '2'))]
CPU = [f'{FREE[2 * i]},{FREE[2 * i + 1]}' for i in range(len(FREE) // 2)]
if N > len(CPU):
    print(f'{N} posti chiesti, {len(CPU)} possibili con 2 core ciascuno: uso {len(CPU)}'); N = len(CPU)
DOMAIN0 = 41


def jobs_of(v):
    """[(variant, label, group, seed, objects)] of a variant."""
    kind, more = v.get('set', 'lab'), int(v.get('seed', 0))
    head = v['id'] + ('' if kind == 'lab' else f'_{kind}') + (f'_s{more}' if more else '')
    return [(v, f'{head}_{k}', g, s + more, o) for k, (g, s, o) in enumerate(SETS[kind])]


jobs = [x for v in V for x in jobs_of(v)]


def running():
    """{label: ROS domain} of every twin running now, whatever pool started it (the domain from the simula.py environment)."""
    out = {}
    for p in subprocess.run(['pgrep', '-f', '[s]imula.py '], capture_output=True, text=True).stdout.split():
        try:
            args = open(f'/proc/{p}/cmdline').read().split('\0')
            env = dict(x.split('=', 1) for x in open(f'/proc/{p}/environ').read().split('\0') if '=' in x)
        except OSError:
            continue
        if 'simula.py' in ' '.join(args):
            lab = args[[i for i, a in enumerate(args) if a.endswith('simula.py')][0] + 1]
            out[lab] = int(env.get('DOMINIO', '-1'))
    return out


def done_ok(lab):
    """A result to keep: written, and no process of that twin killed (else both files go: to be done again)."""
    f, g = f'risultati/{lab}.jsonl', f'risultati/{lab}.log'
    if not os.path.exists(f): return False
    if 'exit code -9' in open(g, errors='replace').read(): os.remove(f); return False
    return True


def container_free():
    """GB left under the container's limit (the file cache not counted)."""
    a = subprocess.run(['docker', 'exec', C, 'bash', '-c', 'cat /sys/fs/cgroup/memory.max; cat /sys/fs/cgroup/memory.stat'], capture_output=True, text=True).stdout.split('\n')
    m = dict(x.split() for x in a[1:] if ' ' in x)
    return (float(a[0]) - int(m['anon']) - int(m['shmem']) - int(m.get('kernel', 0))) / 1e9


def host_free():
    """GB the whole PC can still give (MemAvailable), for everybody."""
    m = dict(l.split(':') for l in open('/proc/meminfo'))
    return int(m['MemAvailable'].split()[0]) / 1e6


all_jobs = list(jobs)
alive0 = running()
jobs = [x for x in jobs if x[1] not in alive0 and not done_ok(x[1])]
old = [x[1] for x in all_jobs if x[1] not in [y[1] for y in jobs] and x[1] not in alive0]
if old: print(f'ATTENZIONE: {len(old)} risultati esistono gia e non si rifanno (nome gia usato?): {" ".join(old[:12])}')
slots, t0, done, last, took, shown = [None] * N, time.time(), 0, 0.0, [], 0.0
stat = lambda: [int(x) for x in open('/proc/stat').readline().split()[1:]]
s0 = stat()
print(f'{len(jobs)} gemelli in coda su {N} posti (core {CPU[:N]}, isolati {sorted(ISOLATED)} esclusi), riserva PC {HOST_RESERVE:.0f} GB', flush=True)
while True:
    if not jobs and not any(slots):
        jobs = [x for x in all_jobs if x[1] not in running() and not done_ok(x[1])]   # what another pool left broken
        if not jobs and not [1 for x in all_jobs if x[1] in running()]: break
    for i in range(N):
        if slots[i] and slots[i][0].poll() is not None:
            done += 1; lab_ = slots[i][1]; took.append((time.time() - slots[i][2]) / 60)
            if not done_ok(lab_): jobs.append(slots[i][3]); print('  da rifare:', lab_, flush=True)
            print(f'{(time.time() - t0) / 60:5.1f} min  finito {lab_} ({took[-1]:.1f} min), restano {len(jobs)} + {sum(map(bool, slots)) - 1}', flush=True)
            slots[i] = None
        if slots[i] is None and jobs and time.time() - last > 12:
            alive = running()
            if DOMAIN0 + i in alive.values() or len(alive) >= N:   # the domain taken by a twin of another pool, or the PC full
                continue
            pending = sum(max(0.0, TWIN_GB - 0.05 * (time.time() - x[2])) for x in slots if x)   # twins still growing to their size
            if container_free() - pending < CONT_RESERVE or host_free() - pending - TWIN_GB < HOST_RESERVE:
                continue
            job = jobs.pop(0); v, lab, _g, seed, o = job
            e = dict(os.environ, GRASP_SIM_LAB_OFFERS='/ros2_ws/src/tools/fr3_twin/prese_lab/offerte_lab_165731.json', GRASP_SIM_FLOOR_Z='-0.95', GRASP_SIM_OFFER_AT_TAKE='1',
                     EXTRA=('' if v.get('nudo') else B) + v.get('brain', ''), FOLLOWER_EXTRA=('' if v.get('nudo') else K) + v.get('follower', ''), POSE_PLUS=v.get('pose', ''), SEME=str(seed), **{k: x.replace('{lab}', lab) for k, x in v.get('env', {}).items()})
            slots[i] = (subprocess.Popen(['tools/fr3_twin/prova_lab.sh', lab, str(DOMAIN0 + i), CPU[i], 'base', o], env=e, stdout=open(f'/tmp/{lab}.log', 'w'),
                                         stderr=subprocess.STDOUT, start_new_session=True), lab, time.time(), job)
            last = time.time()
            subprocess.Popen(['docker', 'exec', '-d', '-e', f'ROS_DOMAIN_ID={DOMAIN0 + i}', '-e', 'ROS_LOCALHOST_ONLY=1', '-e', 'FASTRTPS_DEFAULT_PROFILES_FILE=/ros2_ws/src/fastdds_shm.xml',
                              C, 'bash', '-c', 'sleep 9; source /opt/ros/humble/setup.bash; source /ros2_ws/install/setup.bash; '
                              f'taskset -c {CPU[i]} timeout 420 nice -n 5 python3 /ros2_ws/src/grasp_sim/percepito.py /ros2_ws/src/risultati/perc_{lab}.npz'])
    if time.time() - shown > 60:
        shown = time.time(); mean = sum(took) / len(took) if took else 4.0; busy = sum(map(bool, slots))
        eta = mean * (len(jobs) / max(1, N) + (0.5 if busy else 0.0))
        print(f'{(time.time() - t0) / 60:5.1f} min  stato: {done} finiti, {busy} in corso, {len(jobs)} in attesa | {mean:.1f} min a gemello | '
              f'fine tra ~{eta:.0f} min | PC libero {host_free():.0f} GB, container {container_free():.0f} GB', flush=True)
    time.sleep(1)
s1 = stat(); d = [b - a for a, b in zip(s0, s1)]; m = (time.time() - t0) / 60
print(f'FINE: {done} gemelli in {m:.1f} min, processore occupato in media {100 * (1 - (d[3] + d[4]) / sum(d)):.0f} %')
print('variante | presi | completi con mano <= 0.5 / 10 N (urto < 30 N, chiusi entro 7 s, zero riofferte) | per oggetto (V completo a 10 N, p preso, - no)')
for v in V:
    D, G, tot = {}, {}, [0, 0, 0, 0]
    for _, lab, grp, _s, objs in jobs_of(v):
        try: L = [json.loads(x) for x in open(f'risultati/{lab}.jsonl')]
        except FileNotFoundError: print('  manca', lab, objs); continue
        for r in L:
            a = r['success']; b = a and r['bump_n'] < 30 and (r.get('close_s') or 99) <= 7 and not r.get('reoffers', 0)
            k = (1, a, b and r['hand_force_max_n'] <= .5, b and r['hand_force_max_n'] <= 10)
            tot = [x + y for x, y in zip(tot, k)]; G[grp] = [x + y for x, y in zip(G.get(grp, [0] * 4), k)]
            D.setdefault((r.get('offer') or r['object']).replace('lab_', '', 1) if grp == 'lab' else r['object'], []).append('V' if k[3] else 'p' if a else '-')
    print(f"{v['id']} {v['nome']} | {tot[1]}/{tot[0]} | {tot[2]} / {tot[3]} | " + ' '.join(a + ':' + ''.join(b) for a, b in sorted(D.items())))
    if len(G) > 1: print('   gruppi (completi a 10 N / prove): ' + ', '.join(f'{g} {x[3]}/{x[0]}' for g, x in G.items()))
