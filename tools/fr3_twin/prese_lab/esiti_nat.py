import json,glob,sys,os,re,collections
os.chdir(os.path.expanduser('~/Git/franka_ros2/risultati'))
ok=lambda r,n=10: r["success"] and not r.get("reoffers") and r["hand_force_max_n"]<=n and r["bump_n"]<30 and (r.get("close_s") or 99)<=7
det='-v' in sys.argv
for h in [a for a in sys.argv[1:] if a!='-v']:
    L=[]
    for f in sorted(glob.glob(h+'_*.jsonl')):
        if re.fullmatch(re.escape(h)+r'_\d+\.jsonl',f): L+=[dict(json.loads(x),run=f[:-6]) for x in open(f)]
    if not L: print(h,'nulla'); continue
    C=collections.Counter()
    print(f"{h}: {len(L)} prove, prese {sum(r['success'] for r in L)}, complete {sum(ok(r) for r in L)} ({100*sum(ok(r) for r in L)/len(L):.0f}%), a 0.5 N {sum(ok(r,.5) for r in L)}")
    G=collections.defaultdict(list)
    for r in L: G[(r['offer'] or '?').replace('lab_','')].append(ok(r)); G['mano '+r['hand_side']].append(ok(r))
    print('  ',' '.join(f'{k} {sum(v)}/{len(v)}' for k,v in sorted(G.items())))
    for r in L:
        if ok(r): continue
        c='persa' if not r['success'] else 'spinta' if r['bump_n']>=30 else 'mano' if r['hand_force_max_n']>10 else 'tardi' if (r.get('close_s') or 99)>7 else 'riofferta'; C[c]+=1
        if det: print('   ',r['run'],r['object'],r['offer'],r['hand_side'],c,'close',r.get('close_s'),'bump',r['bump_n'],'hand',r['hand_force_max_n'],'grasps',r['grasps'],'| '+re.sub(r'\(aborts.*','',r['outcome'])[:70],'|',' ; '.join(f"{p[0]} {p[1]}" for p in r['phases'])[:200])
    print('   cause',dict(C))
