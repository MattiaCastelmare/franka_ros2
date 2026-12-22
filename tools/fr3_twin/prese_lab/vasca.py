#!/usr/bin/env python3
"""22/12/2026: a pool of twins always full: jobs = variant x object, the longest first, a free slot takes the next one (no waiting for the slowest of
a variant). 8 slots on a fast core (0-7) + a light one, the others on two light cores. python3 vasca.py SLOTS variants.json   (on the host)"""
import json, os, subprocess, sys, time
W = os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))); os.chdir(W)
N, V = int(sys.argv[1]), json.load(open(sys.argv[2]))
OBJ = ['l_tazza,l_tazza', 'l_airpods,l_airpods', 'l_carte', 'l_cavalletto', 'l_bottiglia', 'l_nastro', 'l_telefono', 'l_penna', 'l_palla']
B = ('-p confirm_fraction:=0.3 -p confirm_look_deg:=15.0 -p confirm_above_m:=0.20 -p follow_alone_kuka:=true -p still_band_m:=0.0 -p target_pd_omega:=6.0 '
     '-p target_pd_acc_max_m_s2:=0.8 -p max_target_speed_m_s:=0.35 ')
K = ('-p k_track:=3.0 -p max_joint_acceleration:=5.0 -p kd_ref:=10.0 -p kp_ref:=50.0 -p fb_lowpass_hz:=15.0 -p posture_penalty:=0.2 '
     '-p joint4_low_margin_free:=true ')
CPU = [f'{i},{8 + i}' for i in range(8)] + ['16-19'] * 8   # 20-23 left to the user's own work
jobs = [(v, o) for v in V for o in OBJ]
lab_of = lambda v, o: f"{v['id']}_{OBJ.index(o)}"


def alive():
    """The labels of the twins running now, of this pool or left by another one."""
    a = subprocess.run(['pgrep', '-af', 'simula.py'], capture_output=True, text=True).stdout.split('\n')
    return {x.split('simula.py ')[1].split()[0] for x in a if 'simula.py ' in x}


def done_ok(lab):
    """A result to keep: written, and no process of that twin killed (else both files go: to be done again)."""
    f, g = f'risultati/{lab}.jsonl', f'risultati/{lab}.log'
    if not os.path.exists(f): return False
    if 'exit code -9' in open(g, errors='replace').read(): os.remove(f); return False
    return True


all_jobs = list(jobs)
jobs = [(v, o) for v, o in jobs if lab_of(v, o) not in alive() and not done_ok(lab_of(v, o))]
slots, t0, busy, done, last = [None] * N, time.time(), [], 0, 0.0
def memory_free():
    """GB left under the container's limit (the file cache not counted)."""
    a = subprocess.run(['docker', 'exec', os.environ.get('FR3_CONTAINER', 'franka_labs009'), 'bash', '-c', 'cat /sys/fs/cgroup/memory.max; cat /sys/fs/cgroup/memory.stat'], capture_output=True, text=True).stdout.split('\n')
    m = dict(x.split() for x in a[1:] if ' ' in x)
    return (float(a[0]) - int(m['anon']) - int(m['shmem']) - int(m.get('kernel', 0))) / 1e9


stat = lambda: [int(x) for x in open('/proc/stat').readline().split()[1:]]
s0 = stat()
print(len(jobs), 'gemelli in coda su', N, 'posti', flush=True)
while True:
    if not jobs and not any(slots):
        jobs = [(v, o) for v, o in all_jobs if lab_of(v, o) not in alive() and not done_ok(lab_of(v, o))]   # what another pool left broken
        if not jobs and not [1 for v, o in all_jobs if lab_of(v, o) in alive()]: break
    for i in range(N):
        if slots[i] and slots[i][0].poll() is not None:
            done += 1; lab_ = slots[i][1]
            if not done_ok(lab_): jobs.append((next(v for v in V if v['id'] == lab_.split('_')[0]), OBJ[int(lab_[-1])])); print('  da rifare:', lab_, flush=True)
            print(f'{(time.time() - t0) / 60:5.1f} min  finito {slots[i][1]} ({(time.time() - slots[i][2]) / 60:.1f} min), restano {len(jobs)} + {sum(map(bool, slots)) - 1}', flush=True)
            slots[i] = None
        if (slots[i] is None and jobs and time.time() - last > 12 and len(alive()) < N   # the twins' own places, whatever pool started them
                and memory_free() - sum(max(0.0, 3.4 - 0.05 * (time.time() - x[2])) for x in slots if x) > 9.0):
            v, o = jobs.pop(0); lab = f"{v['id']}_{OBJ.index(o)}"
            e = dict(os.environ, GRASP_SIM_LAB_OFFERS='/ros2_ws/src/tools/fr3_twin/prese_lab/offerte_lab_165731.json', GRASP_SIM_FLOOR_Z='-0.95', GRASP_SIM_OFFER_AT_TAKE='1',
                     EXTRA=B + v.get('brain', ''), FOLLOWER_EXTRA=K + v.get('follower', ''), POSE_PLUS=v.get('pose', ''), **v.get('env', {}))
            slots[i] = (subprocess.Popen(['tools/fr3_twin/prova_lab.sh', lab, str(41 + i), CPU[i], 'base', o], env=e, stdout=open(f'/tmp/{lab}.log', 'w'), stderr=subprocess.STDOUT,
                                         start_new_session=True), lab, time.time())
            last = time.time()
            subprocess.Popen(['docker', 'exec', '-d', '-e', f'ROS_DOMAIN_ID={41 + i}', '-e', 'ROS_LOCALHOST_ONLY=1', '-e', 'FASTRTPS_DEFAULT_PROFILES_FILE=/ros2_ws/src/fastdds_shm.xml',
                              os.environ.get('FR3_CONTAINER', 'franka_labs009'), 'bash', '-c', 'sleep 9; source /opt/ros/humble/setup.bash; source /ros2_ws/install/setup.bash; taskset -c 16-19 timeout 420 python3 '
                              f'/ros2_ws/src/grasp_sim/percepito.py /ros2_ws/src/risultati/perc_{lab}.npz'])
    time.sleep(1)
s1 = stat(); d = [b - a for a, b in zip(s0, s1)]; m = (time.time() - t0) / 60
print(f'FINE: {done} gemelli in {m:.1f} min, processore occupato in media {100 * (1 - (d[3] + d[4]) / sum(d)):.0f} %')
print('variante | presi | validi (mano <= 0.5 N, urto < 30 N) | validi e chiusi entro 7 s | per offerta (V valido, p preso toccando, - no)')
for v in V:
    n = g = k = s = 0; D = {}
    for j in range(len(OBJ)):
        try: L = [json.loads(x) for x in open(f"risultati/{v['id']}_{j}.jsonl")]
        except FileNotFoundError: print('  manca', v['id'], OBJ[j]); continue
        for r in L:
            a = r['success']; b = a and r['hand_force_max_n'] <= .5 and r['bump_n'] < 30
            n += 1; g += a; k += b; s += bool(b and (r.get('close_s') or 99) <= 7); D.setdefault(r['offer'][4:], []).append('V' if b else 'p' if a else '-')
    print(f"{v['id']} {v['nome']} | {g}/{n} | {k} | {s} | " + ' '.join(a + ':' + ''.join(b) for a, b in sorted(D.items())))
