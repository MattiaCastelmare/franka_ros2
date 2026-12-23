# outcome of each trial against who proposed the grasp of its last descent and the evaluator's score then (last origin line before it)
import json,re,sys,os,glob,collections
os.chdir(os.path.expanduser('~/Git/franka_ros2/risultati'))
ok=lambda r:bool(r["success"] and not r.get("reoffers") and r["hand_force_max_n"]<=10 and r["bump_n"]<30 and (r.get("close_s") or 99)<=7)
G=collections.defaultdict(list); Q=collections.defaultdict(list); N=collections.defaultdict(list)
for v in sys.argv[1:]:
    for f in glob.glob(v+'_*.jsonl'):
        if not re.fullmatch(re.escape(v)+r'_\d+\.jsonl',f): continue
        R=[json.loads(x) for x in open(f)]; R=[r for r in R if 'object' in r]
        cur=1; o=('?',0); D={}; nd=collections.Counter(); ch=collections.Counter(); C=[]; cm={}
        for l in open(f[:-1].replace('.json','.log'),errors='replace'):
            m=re.search(r'\]: trial (\d+)/\d+: ',l)
            if m: cur=int(m.group(1)); C=[]
            m=re.search(r'choice origin: (.*) \((-?[\d.]+)\)',l)
            if m: o=(m.group(1),float(m.group(2))); C.append(o[0].split()[-1].split(':')[-1])
            if 'FOLLOW -> DESCEND' in l: D[cur]=o; nd[cur]+=1; cm[cur]=len(C); C=[]
        for r in R:
            if r['n'] not in D: G['nessuna discesa'].append(ok(r)); continue
            k,s=D[r['n']]; g='regola' if 'rule' in k else 'policy' if 'policy' in k else 'geometria'
            G[g].append(ok(r)); Q[g if g=='regola' else 'altre',min(int(s*5)/5,.8)].append(ok(r)); N[min(nd[r['n']],3)].append(ok(r))
p=lambda d:{str(k):f'{sum(v)}/{len(v)}' for k,v in sorted(d.items(),key=str)}
print('chi:',p(G)); print('voto:',p(Q)); print('discese:',p(N))
