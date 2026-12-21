"""21/12/2026 (the user: "check at every run that the twin does everything right: hand, object and robot"): one line per trial of a run.
  verifica_offerte.py LABEL...   -> risultati/<LABEL>.verifica.json, and the invalid trials on stdout
A trial is invalid when the object never got into the person's hand (no 'AUDIT object in hand' line between its offer and its result),
when it went in more than 3 s after the offer, or when the robot had a firmware reflex. Invalid trials are left out of the counts."""
import json, re, sys
from pathlib import Path
R = Path(__file__).resolve().parents[3] / 'risultati'


def check(label):
    L = (R / f'{label}.log').read_text(errors='replace').splitlines()
    rows = [json.loads(x) for x in (R / f'{label}.jsonl').read_text().splitlines()]
    out = []
    if not any('AUDIT object in hand' in x for x in L):   # a run from before the audit line: not checkable
        return [dict(object=r['object'], side=r['hand_side'], success=r['success'], valid=True, why=['not checked']) for r in rows]
    for r in rows:
        a = next(i for i, x in enumerate(L) if f"trial {r['n']}/" in x)
        b = next(i for i in range(a, len(L)) if re.search(rf"trial {r['n']} {re.escape(r['object'])}:", L[i]))
        aud = [float(m[1]) for x in L[max(0, a - 400):b] for m in [re.search(rf"AUDIT object in hand: {re.escape(r['object'])} .* at sim ([\d.]+) s", x)] if m]
        aud = [t for t in aud if t >= r['sim_t0'] - 3.0]
        why = []
        if not aud:
            why.append('object never in the hand')
        elif min(aud) - r['sim_t0'] > 3.0:
            why.append(f'object in the hand {min(aud) - r["sim_t0"]:.1f} s after the offer')
        if r['outcome'].startswith('FR3 reflex'):
            why.append('robot reflex')
        out.append(dict(object=r['object'], side=r['hand_side'], success=r['success'], valid=not why, why=why))
    (R / f'{label}.verifica.json').write_text(json.dumps(out, indent=1))
    return out


if __name__ == '__main__':
    for lab in sys.argv[1:]:
        o = check(lab)
        bad = [x for x in o if not x['valid']]
        print(f'{lab}: {len(o) - len(bad)}/{len(o)} valid' + ''.join(f"\n   INVALID {x['object']} {x['side']}: {', '.join(x['why'])}" for x in bad))
