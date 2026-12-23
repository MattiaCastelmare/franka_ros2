#!/usr/bin/env python3
"""23/12/2026 (the user: "set up all the runs and go on until 16:00/16:30 on the lab PC, without this laptop"): the ladder by itself.
  0  wait for round R3 (RV3, RW3 on the 76 offers of the 42 at seeds 2 and 3); the best is X
  0b X + the evaluator gives the go (120 descents: published at >= 0.3 just before the descent 48/49 complete, under it 73 %); the best is X
  1  X >= 76 % there -> the 22 lab offers at two seeds -> both >= 17: X is frozen and judged on the 146
  2  four changes of X, one at a time, on the 76; those worth >= 2 offers joined in one variant; the best is Y
  3  Y (if not X) up the same ladder; then what time is left: the reference SP3 and a second seed on the 146
The 146 never choose anything. Before and during every round: the real robot off (else this pool and its twins stop and wait for it to be off
for 5 minutes), no new round that would end after STOP, everything of ours stopped at STOP. All in risultati/PILOTA_2026-12-23.md.
python3 pilota.py [--prova]   (--prova: the decisions alone, on invented results)"""
import json
import os
import re
import shutil
import subprocess
import sys
import time

W = os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))
os.chdir(W)
P, R, C, DAY = 'tools/fr3_twin/prese_lab/', 'risultati/', os.environ.get('FR3_CONTAINER', 'franka_labs009'), time.strftime('%Y-%m-%d')
TRY = '--prova' in sys.argv
STOP = time.mktime(time.strptime(f'{DAY} {os.environ.get("FINE", "16:28")}', '%Y-%m-%d %H:%M'))
LOG = '/tmp/pilota_prova.md' if TRY else f'{R}PILOTA_{DAY}.md'
GATE72, GATE22, MIN_TWIN = 0.76, 17, 4.7
SETS = json.load(open(P + 'insiemi.json'))
sizes = {k: len(v) for k, v in SETS.items()}


def say(text):
    line = f'- {time.strftime("%H:%M")} {text}'
    print(line, flush=True)
    with open(LOG, 'a') as f:
        f.write(line + '\n')


def out(*a):
    return subprocess.run(a, capture_output=True, text=True).stdout


def robot_on():
    """The real robot's programs themselves, not a command line that only names them (13:03: the text of another shell stopped a round)."""
    for p in out('pgrep', '-f', 'ros2_control_node|franka_voice.sh').split():
        try:
            a = open(f'/proc/{p}/cmdline').read().split('\0')
        except OSError:
            continue
        name = [os.path.basename(x) for x in a[:3]]
        if name[0] in ('ros2_control_node', 'franka_voice.sh') or (name[0] in ('bash', 'sh', 'dash') and '-c' not in a[:3] and 'franka_voice.sh' in name[1:]):
            return True
    return False


def code():
    """{file: (size, time)} of the code, parameters and models the twins read: other sessions work in the same folder."""
    D = {}
    for top in ('franka_thales_experiments', 'franka_experiments/franka_experiments', 'franka_experiments/models/rl_grasp', 'franka_experiments/config', 'grasp_sim', 'gemello', 'tools/fr3_twin'):
        for d, _s, F in os.walk(top):
            for f in F:
                p = os.path.join(d, f)
                if f.endswith(('.py', '.yaml', '.sh', '.xml', '.pt', '.xacro')) and '__pycache__' not in d and f != 'pilota.py' and os.path.exists(p):
                    D[p] = (os.path.getsize(p), int(os.path.getmtime(p)))
    return D


SEEN = {}


def same_code(when):
    now = code()
    bad = [p for p in {**SEEN, **now} if SEEN.get(p) != now.get(p)] if SEEN else []
    if bad:
        say(f'ATTENZIONE: codice cambiato da altri {when} ({len(bad)} file: {", ".join(bad[:6])}): risultati prima e dopo NON confrontabili')
    SEEN.clear()
    SEEN.update(now)


def twins(ids):
    """[(pid, label, domain)] of the running twins of these variants."""
    L = []
    for p in out('pgrep', '-f', 'python3 .*[s]imula.py ').split():
        try:
            args = open(f'/proc/{p}/cmdline').read().split('\0')
            env = dict(x.split('=', 1) for x in open(f'/proc/{p}/environ').read().split('\0') if '=' in x)
        except OSError:
            continue
        lab = next((a for a in args if a.split('_')[0] in ids and re.search(r'_\d+$', a)), None)
        if lab:
            L.append((p, lab, env.get('DOMINIO', '')))
    return L


def stop(name, ids):
    subprocess.run(['pkill', '-f', f'[v]asca.py 10 {P}giro{name}.json'])
    for _p, lab, dom in twins(ids):
        if dom:
            subprocess.run(['docker', 'exec', C, 'bash', '-c', "for q in $(pgrep -f 'timeout --signal=INT'); do tr '\\0' '\\n' < /proc/$q/environ 2>/dev/null "
                            f"| grep -qx ROS_DOMAIN_ID={dom} && kill -INT $q; done; true"])


def start(name):
    with open(f'{R}vasca_giro{name}_{DAY}.log', 'a') as f:
        return subprocess.Popen(['python3', P + 'vasca.py', '10', f'{P}giro{name}.json'], stdout=f, stderr=subprocess.STDOUT, start_new_session=True)


def follow(name, ids, proc=None):
    """Until the round ends. False: STOP came first."""
    alive = lambda: proc.poll() is None if proc is not None else going(name)
    while True:
        if not alive():
            return True
        if time.time() > STOP:
            say(f'ORA DI FINE: fermo il giro {name} e i miei gemelli')
            stop(name, ids)
            return False
        if robot_on():
            say(f'ROBOT VERO ACCESO: fermo il giro {name} e i miei gemelli, riprendo quando e spento da 5 minuti')
            stop(name, ids)
            off = time.time()
            while time.time() - off < 300:
                time.sleep(5)
                if robot_on():
                    off = time.time()
                if time.time() > STOP:
                    return False
            say(f'robot spento da 5 minuti: riprendo il giro {name}')
            proc = start(name)
        time.sleep(5)


def missing(V):
    """The twins of a round without a whole result; one stopped half way (fewer trials than its objects x 2) is put aside, to be done again."""
    L = []
    for v, s, k in V:
        for j, (_g, _s, o) in enumerate(SETS[s]):
            f = f"{R}{v['id']}{'' if s == 'lab' else '_' + s}{f'_s{k}' if k else ''}_{j}"
            try:
                if sum(1 for _ in open(f + '.jsonl')) >= 2 * len(o.split(',')):
                    continue
                os.makedirs(R + 'interrotti', exist_ok=True)
                os.replace(f + '.jsonl', f"{R}interrotti/{os.path.basename(f)}_{time.strftime('%H%M%S')}.jsonl")
            except OSError:
                pass
            L.append(f)
    return L


def going(name):
    return bool(out('pgrep', '-f', f'[v]asca.py 10 {P}giro{name}.json').strip())


def whole(name, V, proc=None):
    """Follow a round to its end and do again what it left out. False: STOP came first."""
    for _ in range(4):
        if proc is None and not going(name):
            proc = start(name)   # stopped before this program: the pool goes on from what is there
        same_code(f'prima del giro {name}')
        if not follow(name, {v['id'] for v, _s, _k in V}, proc):
            return False
        same_code(f'durante il giro {name}')
        L, proc = missing(V), None
        if not L:
            return True
        say(f'  mancano {len(L)} gemelli del giro {name}: li rilancio')
    return True


def run(name, V):
    """A round: [(variant, set, seed)]. False if there is no time for it."""
    if not TRY and going(name):   # this program started again in the middle of the round: one pool is enough
        say(f'il giro {name} e gia in corso: lo seguo')
        return whole(name, V)
    n = sum(sizes[s] for _v, s, _k in V) if TRY else len(missing(V))
    if not n:
        return True
    need = 60 * (n * MIN_TWIN / 10 + 4)
    if time.time() + need > STOP:
        say(f'giro {name} non lanciato: servono ~{need / 60:.0f} min, ne restano {(STOP - time.time()) / 60:.0f}')
        return False
    say(f'lancio il giro {name}: ' + ', '.join(f"{v['id']} su {s}" + (f' seme {k}' if k else '') for v, s, k in V) + f' ({n} gemelli, ~{need / 60:.0f} min)')
    json.dump([dict({a: b for a, b in v.items() if a not in ('set', 'seed')}, set=s, **({'seed': k} if k else {})) for v, s, k in V],
              open(('/tmp/' if TRY else P) + f'giro{name}.json', 'w'), indent=1, ensure_ascii=False)
    if TRY:
        return True
    while robot_on():
        time.sleep(10)
        if time.time() + need > STOP:
            say('robot vero acceso fino a tardi: non lancio')
            return False
    if shutil.disk_usage('.').free < 6e9:
        say('disco quasi pieno (meno di 6 GB): non lancio')
        return False
    return whole(name, V, start(name))


def complete(r):
    return bool(r['success']) and (r.get('close_s') or 99) <= 7 and r['bump_n'] < 30 and r['hand_force_max_n'] <= 10 and not r.get('reoffers')


def judge(i, sets, seed=0):
    """(complete, trials, held, bumps, complete with <= 0.5 N on the hand) of variant i."""
    if TRY:
        return FAKE(i, sets, seed)
    L = []
    for s in sets:
        head = i + ('' if s == 'lab' else f'_{s}') + (f'_s{seed}' if seed else '')
        for k in range(sizes[s]):
            try:
                L += [json.loads(x) for x in open(f'{R}{head}_{k}.jsonl')]
            except OSError:
                pass
    return (sum(map(complete, L)), len(L), sum(bool(r['success']) for r in L), sum(r['bump_n'] >= 30 for r in L),
            sum(complete(r) and r['hand_force_max_n'] <= .5 for r in L))


def tell(what, j):
    say(f'  {what}: complete {j[0]}/{j[1]} ({100 * j[0] / max(j[1], 1):.0f} %), con mano <= 0,5 N {j[4]}, prese {j[2]}, urti {j[3]}')
    return j


BIG = ('42duri3', '42resto')
rate = lambda j: j[0] / max(j[1], 1)
best = lambda D: max(D, key=lambda i: (round(rate(D[i]), 4), D[i][2], -D[i][3]))


def ladder(v, j):
    """The 22 at two seeds, then the 146. True if judged on the 146."""
    i = v['id']
    if j[1] < 70 or rate(j) < GATE72:
        say(f'{i} non arriva al 76 % sulle 76 offerte: niente 146')
        return False
    if not run(f'22_{i}', [(v, 'lab', 0), (v, 'lab', 1)]):
        return False
    a, b = tell(f'{i} sulle 22, seme 0', judge(i, ['lab'])), tell(f'{i} sulle 22, seme 1', judge(i, ['lab'], 1))
    if min(a[0], b[0]) < GATE22:
        say(f'{i} sotto 17 su 22 in uno dei due semi: niente 146')
        return False
    say(f'{i} CONGELATA')
    if not run(f'146_{i}', [(v, '146', 0)]):
        return False
    c = tell(f'{i} SULLE 146', judge(i, ['146']))
    say('  obiettivo 110 (75 %): ' + ('RAGGIUNTO' if c[0] >= 110 else f'mancano {110 - c[0]}'))
    return True


def change(v, i, name, brain='', pose='', drop=()):
    w = dict(v, id=i, nome=name)
    for k, p in (('brain', brain), ('pose', pose)):
        s = w[k]
        for q in re.findall(r'-p ([\w.]+):=', p) + list(drop):
            s = re.sub(rf'-p {re.escape(q)}:=\S+ ?', '', s)
        w[k] = s + ' ' + p
    return w


# one change each, from the 83 configurations of 22-23/12 on the same offers (points of complete): what helped, or what may be of no use
JUDGE = ' -p rules_good_score:=0.3 -p rules_good_any:=true -p rules_true_score:=true -p rules_bad_s:=0.3 '
WAIT = ' -p grasp_descend_sure_score:=0.3 -p grasp_descend_sure_s:=1.2 '
# F, the wait alone (13:33): 58/76 against 60, 5 offers gained and 6 lost, 0.5 s later: waiting does not make the grasp better, so G goes without
IDEAS = [('G', 'davanti le prese che la rete approva, da chiunque vengano', dict(pose=JUDGE)),
         ('H', 'G + ricalcola quando la rete non ne approva nessuna, con attesa fino a 1,2 s', dict(pose=JUDGE + ' -p rules_redo_bad:=true ', brain=WAIT)),
         ('B', 'piu aria attorno alle dita', dict(pose=' -p rules_hand_prefer_m:=0.012 -p rules_margin_w:=0.5 ')),
         ('C', 'contatto morbido fermato a 15 N', dict(brain=' -p hand_soft_stop_n:=15.0 '))]
GO = ('F', 'la rete da il via alla discesa', dict(brain=WAIT))
NO_SHIFT = ('D', 'senza la rete che sposta la presa', dict(drop=('rules_shift_net', 'rules_shift_max_m')))   # last: only to know what that net is worth


def update():
    """My own new code (off by default), put in place only between two rounds."""
    new = '/tmp/pacchetto_pilota.tgz'
    if TRY or not os.path.exists(new):
        return
    same_code('prima del mio aggiornamento')
    subprocess.run(['tar', 'xzf', new], check=True)   # no pull: the user does it at the end
    os.replace(new, new + '.messo')
    now = code()
    say('codice aggiornato da me tra due giri (tutto spento di default): ' + ', '.join(p for p in now if SEEN.get(p) != now[p]))
    SEEN.clear()
    SEEN.update(now)


def put_back(remote='origin/tesi_federico_urbini'):
    """At the end the lab folder goes back to its own commit, so that the user's pull finds nothing in its way: the files of update() that
    are, to the byte, what the pull will bring, and this program's own files (copied to risultati/pilota_file first). Nobody else's."""
    if TRY:
        return
    back, left = [], []
    for f in out('git', 'diff', '--name-only').split():
        if subprocess.run(['git', 'show', f'{remote}:{f}'], capture_output=True).stdout == open(f, 'rb').read():
            back.append(f)
        elif f.startswith(P):
            os.makedirs(R + 'pilota_file', exist_ok=True)
            shutil.copy2(f, R + 'pilota_file/')
            back.append(f)
        else:
            left.append(f)
    if back:
        subprocess.run(['git', 'checkout', '-q', '--'] + back)
    say(f'cartella pronta per il pull: {len(back)} file rimessi alla versione del commit locale (i miei cambiati sono in {R}pilota_file)'
        + (f'; modificati da altri, non toccati: {", ".join(left)}' if left else ''))


def control():
    """With every new parameter off the twins must do again exactly what they did (RV4 = RV3 with the new code, two twins)."""
    if TRY:
        return
    key = lambda x: [x[k] for k in ('object', 'outcome', 'close_s', 'bump_n', 'hand_force_max_n', 'phases') if k in x]
    try:
        for a, b in (('RV4_controllo_0', 'RV3_42duri3_10'), ('RV4_controllo_1', 'RV3_42duri3_8')):
            A, B = ([key(json.loads(x)) for x in open(f'{R}{f}.jsonl')] for f in (a, b))
            say(f'controllo del codice nuovo spento, {a} contro {b}: ' + ('identico' if A == B else 'DIVERSO: ATTENZIONE'))
    except OSError as e:
        say(f'controllo del codice nuovo: manca un risultato ({e})')


def main():
    say(f'PILOTA partito, fine alle {time.strftime("%H:%M", time.localtime(STOP))}')
    same_code('')
    copy = f'{R}PILOTA_codice_{DAY}.tgz'
    if not TRY and not os.path.exists(copy):   # nothing is committed: what these results were made with
        subprocess.run(['tar', 'czf', copy] + sorted(p for p in SEEN if not p.endswith('.pt')))
        say(f'copia del codice usato in {copy} ({os.path.getsize(copy) / 1e6:.1f} MB, {len(SEEN)} file controllati a ogni giro)')
    V = {v['id']: v for v in json.load(open(P + 'giroR3.json'))}
    if not TRY:
        R3 = [(v, v['set'], 0) for v in json.load(open(P + 'giroR3.json'))]
        if (going('R3') or missing(R3)) and not whole('R3', R3):
            return
    D = {i: tell(f'{i} sulle 76 offerte ({V[i]["nome"]})', judge(i, BIG)) for i in V}
    whole_ = lambda: {i: j for i, j in D.items() if j[1] >= 70} or D
    x = best(whole_())
    say(f'la migliore e {x}')
    f = x[:2] + GO[0]
    V[f] = change(V[x], f, f'{x} + {GO[1]}', **GO[2])
    if run('via_rete', [(V[f], s, 0) for s in BIG]):
        D[f] = tell(f'{f} sulle 76 ({V[f]["nome"]})', judge(f, BIG))
        x = best(whole_())
        say(f'la migliore e {x}')
    done = {x} if ladder(V[x], D[x]) else set()
    V0 = V['RV3']
    N = {x[:2] + k: change(V[x], x[:2] + k, f'{x} + {n}', **p) for k, n, p in IDEAS}
    todo = [i for i in N]
    update()
    while todo:   # as many as the time allows, the most promising first
        now, todo = todo[:2], todo[2:]
        name, extra = ''.join(i[-1] for i in now), [(dict(V0, id='RV4'), 'controllo', 0)] if now[0][-1] == 'G' else []
        if run(f'idee_{name}', extra + [(N[i], s, 0) for i in now for s in BIG]):
            if extra:
                control()
            D.update({i: tell(f'{i} sulle 76 ({N[i]["nome"]})', judge(i, BIG)) for i in now})
    V.update(N)
    good = [(k, n, p) for k, n, p in IDEAS if D.get(x[:2] + k, (0, 0))[1] >= 70 and D[x[:2] + k][0] >= D[x][0] + 2]
    if len(good) > 1:
        z = V[x]
        for k, n, p in good:
            z = change(z, x[:2] + 'Z', f'{x} + ' + ', '.join(n for _k, n, _p in good), **p)
        if run('insieme', [(z, s, 0) for s in BIG]):
            V[z['id']], D[z['id']] = z, tell(f'{z["id"]} sulle 76 ({z["nome"]})', judge(z['id'], BIG))
    y = best(whole_())
    say(f'dopo le prove, la migliore e {y}')
    if y not in done and ladder(V[y], D[y]):
        done.add(y)
    top = y if y in done else next(iter(done), None)
    ref = {v['id']: v for v in json.load(open(P + 'giroM3.json'))}['SP3']
    if top:
        if run('146_rif', [(ref, '146', 0)]):
            tell('riferimento SP3 sulle 146', judge('SP3', ['146']))
        if run(f'146_{top}_s1', [(V[top], '146', 1)]):
            tell(f'{top} sulle 146, secondo seme', judge(top, ['146'], 1))
    elif run(f'altri_semi_{y}', [(V[y], '42', 4), (V[y], '42', 5)]):
        for k in (4, 5):
            tell(f'{y} su altre 42, seme {k}', judge(y, ['42'], k))
    k, n, p = NO_SHIFT
    d = change(V[y], y[:2] + k, f'{y} + {n}', **p)
    if run('idea_D', [(d, s, 0) for s in BIG]):
        tell(f'{d["id"]} sulle 76 ({d["nome"]}), contro {D[y][0]}/{D[y][1]} di {y}', judge(d['id'], BIG))
    say('PILOTA finito')


if TRY:
    import random
    kind = sys.argv[-1]

    def FAKE(i, sets, seed):
        n = sum({'lab': 22, '146': 146, '42': 42, '42duri3': 36, '42resto': 40}[s] for s in sets)
        p = {'alta': .80, 'media': .74, 'bassa': .68}[kind] + (.05 if i[-1] in 'BC' else 0)
        c = min(n, round(n * p + random.uniform(-1, 1)))
        return c, n, c + 3, 2, c - 1
try:
    main()
finally:
    MINE = {'RV3', 'RV4', 'SP3'} | {f'RV{k}' for k in 'FGHBCZD'}
    for _ in range(20):   # the twins just stopped need some seconds to end
        if TRY or not twins(MINE):
            put_back()
            break
        time.sleep(4)
