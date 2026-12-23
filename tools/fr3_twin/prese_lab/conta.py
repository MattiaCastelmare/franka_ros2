import json,glob,re,sys,os
os.chdir(os.path.expanduser('~/Git/franka_ros2/risultati'))
ok=lambda r,n: r["success"] and not r.get("reoffers") and r["hand_force_max_n"]<=n and r["bump_n"]<30 and (r.get("close_s") or 99)<=7
for h in sys.argv[1:]:
    L=[]; D={}
    for f in sorted(glob.glob(h+"_*.jsonl")):
        if re.fullmatch(re.escape(h)+r"_\d+\.jsonl",f): L+=[json.loads(x) for x in open(f)]
    for r in L: D.setdefault((r.get('offer') or r['object']).replace('lab_',''),[]).append('V' if ok(r,10) else 'p' if r['success'] else '-')
    if L: print(f"{h}: n {len(L)} prese {sum(r['success'] for r in L)} complete 0.5N {sum(ok(r,.5) for r in L)} 10N {sum(ok(r,10) for r in L)} riofferte {sum(r.get('reoffers',0) for r in L)} |",' '.join(k+':'+''.join(v) for k,v in sorted(D.items())))
