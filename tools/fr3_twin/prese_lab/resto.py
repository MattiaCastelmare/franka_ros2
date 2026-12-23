# trials still failing if the force after the closing is ignored, with their reason (per variant, both seeds)
import json,glob,os,sys,collections
os.chdir(os.path.expanduser('~/Git/franka_ros2/risultati'))
for v in sys.argv[1:]:
    R=[]
    for h in (v,v+'_s1'):
        for j in range(9):
            f=f'{h}_{j}.jsonl'
            if not os.path.exists(f): continue
            for l in open(f):
                r=json.loads(l)
                if 'object' not in r: continue
                w=[]
                if not (r.get('success') or r.get('held')): w.append('non presa: '+str(r.get('why') or r.get('reason') or '')[:40])
                ct=r.get('close_s') or r.get('t_close') or 0
                if (r.get('hand_force_take_n') or 0)>10: w.append(f"mano prima {r['hand_force_take_n']:.0f}")
                R.append((h,j,r['object'],w,r))
    if v==sys.argv[1]: print(sorted(R[0][4].keys()) if R else 'niente')
    print(v,len(R),'ok senza forza dopo',sum(not x[3] for x in R)); 
    for x in R:
        if x[3]: print('   ',x[0],x[1],x[2],x[3])
