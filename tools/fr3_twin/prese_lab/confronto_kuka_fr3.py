"""22/12/2026: the same measures, by the same code, on the real KUKA (final sessions 10, 14, 21 Dec) and the real FR3 (22 Dec, the two good runs).
The tool: /handover/end_effector_state (60 Hz on both), the hand: /handover/hand_state. python3 confronto_kuka_fr3.py"""
import glob, os, sys, json
import numpy as np
from scipy.signal import savgol_filter
H = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', '..', 'experiment_logs'); sys.path.insert(0, H + '/dati_run_kuka')
FS = 60.0


class R:
    def __init__(s, f):
        s.z = np.load(f); s.n = os.path.basename(f)[:-4]
    def g(s, t, *k):
        if f'{t}|t' not in s.z.files: return None
        return (s.z[f'{t}|t'],) + tuple(s.z[f'{t}|{x}'] for x in k)


def grid(t, X, s):
    return np.c_[[np.interp(s, t, X[:, i]) for i in range(X.shape[1])]].T


def deriv(X):
    n = 13                                      # 0.22 s, 3rd order: the same on both robots
    return [savgol_filter(X, n, 3, d, 1 / FS, axis=0) for d in (1, 2, 3)]


def run(r):
    out = {k: [] for k in ('fd', 'fe', 'fj', 'fs', 'fv', 'gd', 'gr', 'gj', 't_desc', 'd_desc', 'l_desc', 'v_desc', 't_ret', 'j_ret', 'v_ret', 'p_ret', 't_off', 't_rel', 'v_all')}
    e = r.g('/handover/end_effector_state', 'valid', 'position.x', 'position.y', 'position.z'); h = r.g('/handover/hand_state', 'position_valid', 'palm_position.x', 'palm_position.y', 'palm_position.z')
    p = r.g('/handover/grasp_phase', 'data')
    if e is None or h is None or p is None: return out
    ok = e[1].astype(bool) & np.isfinite(e[2]); te, E = e[0][ok], np.c_[e[2], e[3], e[4]][ok]; ok = h[1].astype(bool); th, P = h[0][ok], np.c_[h[2], h[3], h[4]][ok]
    ph = [(t, str(x).split('|')[0]) for t, x in zip(p[0], p[1])] + [(te[-1], 'END')]
    c = r.g('/handover/command', 'data'); cm = [] if c is None else list(zip(c[0], [str(x) for x in c[1]]))
    for i, (t, n) in enumerate(ph[:-1]):
        t1 = ph[i + 1][0]
        if n in ('FOLLOW', 'GESTURE') and t1 - t > 5.0:
            a = t + 2.0; s = np.arange(a, t1 - .1, 1 / FS)
            if len(s) < 150: continue
            k = np.clip(np.searchsorted(th, s), 1, len(th) - 1); seen = np.minimum(abs(s - th[k - 1]), abs(th[k] - s)) < .1
            X, Y = grid(te, E, s), savgol_filter(grid(th, P, s), 13, 2, axis=0); v, ac, j = deriv(X); vh = np.linalg.norm(deriv(Y)[0], axis=1); sp = np.linalg.norm(v, axis=1)
            q = 'f' if n == 'FOLLOW' else 'g'
            # windows of 4 s where the hand moves at least 8 cm: the delay with the smallest shape error (gesture: the hand's motion in the person's axes, speeds only)
            for w in range(0, len(s) - 240, 120):
                z = slice(w, w + 240)
                if not seen[z].all() or np.ptp(Y[z], axis=0).max() < .08: continue
                best = []
                for d in range(0, 60):
                    if w + 240 + d > len(s): break
                    if n == 'FOLLOW':
                        D = X[w + d:w + 240 + d] - Y[z]; best.append(np.median(np.linalg.norm(D - np.median(D, 0), axis=1)))
                    else: best.append(-np.corrcoef(vh[z], sp[w + d:w + 240 + d])[0, 1])
                if len(best) < 40: continue
                d = int(np.argmin(best))
                if n == 'FOLLOW': out['fd'].append(d / FS); out['fe'].append(100 * best[d])
                elif -best[d] > .6: out['gd'].append(d / FS); out['gr'].append(np.linalg.norm(np.ptp(X[w + d:w + 240 + d], axis=0)) / np.linalg.norm(np.ptp(Y[z], axis=0)))
            out[q + 'j'] += list(np.linalg.norm(j, axis=1)[10:-10])
            if n == 'FOLLOW':
                out['fv'] += list(sp[10:-10]); st = (np.convolve(vh > .03, np.ones(30), 'same') < 1) & seen; out['fs'] += list(100 * sp[st])
        if n == 'DESCEND' and ph[i + 1][1] in ('PUSH', 'GRIP'):
            s = np.arange(t, t1, 1 / FS)
            if len(s) > 14:
                X = grid(te, E, s); v = np.linalg.norm(deriv(X)[0], axis=1); out['d_desc'].append(t1 - t); out['l_desc'].append(100 * v.sum() / FS); out['v_desc'].append(v.max())
            # the time from the command (or from the offer, if later) to the descent, with a plain grasp
            cf = [q for q, x in ph[:i] if x == 'CONFIRM'][-1:]; g = [q for q, x in cm if x.startswith('grasp') and q <= t][-1:]
            if cf and g and not any(x == 'DESCEND' and cf[0] < q < t for q, x in ph): out['t_desc'].append(t - max(cf[0], g[0]))
        if n == 'RETURN' and ph[i + 1][1] == 'HOME':
            s = np.arange(t, t1 + .6, 1 / FS); X = grid(te, E, s); v, a_, j = deriv(X); d = np.linalg.norm(X[-1] - X[0])
            if d > .08: L = np.linalg.norm(v, axis=1).sum() / FS; out['t_ret'].append(t1 - t); out['v_ret'].append(np.linalg.norm(v, axis=1).max()); out['j_ret'].append(np.percentile(np.linalg.norm(j, axis=1), 95)); out['p_ret'].append(L / d)
        if n == 'OFFER' and ph[i + 1][1] == 'PRESENT': out['t_off'].append(t1 - t)
        if n == 'PRESENT' and ph[i + 1][1] == 'RELEASED': out['t_rel'].append(t1 - t)
    s = np.arange(te[0] + 1, te[-1] - 1, 1 / FS)
    return out


def main():
    K = sorted(f for d in ('20261210', '20261214', '20261221') for f in glob.glob(f'{H}/dati_run_kuka/segnali/*{d}*.npz')); F = sorted(glob.glob(H + '/dati_run_fr3/segnali/*.npz')); A = {}
    for nm, L in (('KUKA', K), ('FR3', F)):
        O, rates = {}, {}
        for f in L:
            r = R(f)
            for k, v in run(r).items(): O.setdefault(k, []).extend(v)
            for lab, ts in (('mano', ['/handover/hand_state']), ('D455', ['/camera/camera/color/camera_info']), ('D405', ['/d405/d405/color/camera_info']), ('oggetto D405', ['/handover/d405_hold']), ('oggetto D455', ['/handover/d455_hold']), ('obiettivo', ['/handover/tcp_target']), ('presa', ['/handover/grasp_pose'])):
                for t in ts:
                    if t + '|t' in r.z.files and len(r.z[t + '|t']) > 100: rates.setdefault(lab, []).append(1 / np.median(np.diff(r.z[t + '|t'])))
        A[nm] = (O, {k: np.median(v) for k, v in rates.items()}, len(L))
    rows = [('Follow: ritardo [s]', 'fd', 50), ('Follow: scarto dalla mano, tolto il ritardo [cm]', 'fe', 50), ('Follow: strappo p95 [m/s3]', 'fj', 95), ('Follow: velocita pinza con mano ferma p90 [cm/s]', 'fs', 90),
            ('Gesto: ritardo [s]', 'gd', 50), ('Gesto: ampiezza robot / mano', 'gr', 50), ('Gesto: strappo p95 [m/s3]', 'gj', 95), ('Dal comando alla discesa [s]', 't_desc', 50), ('Discesa: durata [s]', 'd_desc', 50), ('Discesa: corsa [cm]', 'l_desc', 50), ('Discesa: velocita max [m/s]', 'v_desc', 50),
            ('Ritorno: velocita max [m/s]', 'v_ret', 50), ('Ritorno: strappo p95 [m/s3]', 'j_ret', 50), ('Ritorno: percorso / linea retta', 'p_ret', 50), ('Riconsegna: da mano vuota a pronta [s]', 't_off', 50), ('Riconsegna: da pronta a rilascio [s]', 't_rel', 50)]
    print('sessioni KUKA %d, FR3 %d' % (A['KUKA'][2], A['FR3'][2])); print('%-52s %22s %22s' % ('misura', 'KUKA (n)', 'FR3 (n)'))
    for lab, k, q in rows: print('%-52s' % lab, *['%15s (%d)' % ('%.2f' % np.percentile(A[n][0][k], q) if A[n][0].get(k) else '-', len(A[n][0].get(k, []))) for n in ('KUKA', 'FR3')])
    for k in A['KUKA'][1]: print('%-52s %15.1f %21.1f' % ('Frequenza ' + k + ' [Hz]', A['KUKA'][1][k], A['FR3'][1].get(k, np.nan)))
    json.dump({n: {k: [float(x) for x in v] for k, v in A[n][0].items() if len(v) < 5000} for n in A}, open(H + '/confronto_kuka_fr3.json', 'w'))


if __name__ == '__main__': main()
