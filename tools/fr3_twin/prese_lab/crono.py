# the brain's own story of one trial, sim time from its start: python3 crono.py LAB:N ...
import json,re,sys,os
os.chdir(os.path.expanduser('~/Git/franka_ros2/risultati'))
for a in sys.argv[1:]:
    lab,n=a.split(':'); cur='1'; t0=None; last=''
    r=[json.loads(x) for x in open(lab+'.jsonl')][int(n)-1]
    print('=====',a,r['offer'],r['hand_side'],'pose',str(r.get('grasp_obj'))[:90],'larg',r.get('width_mm'),'pinch',r.get('pinch_n'))
    for l in open(lab+'.log',errors='replace'):
        m=re.search(r'\]: trial (\d+)/\d+: ',l)
        if m: cur=m.group(1)
        if cur!=n: continue
        t=re.search(r'\[(\d+\.\d+)\]',l); t=float(t.group(1)) if t else None
        if t0 is None: t0=t
        if re.search(r'->|abort|closing|closed|touch|contact|grasp commit|choice origin|vetoes|settled|bump|hand moved|refus|reject',l) and 'waits' not in l:
            k=re.sub(r'^.*?\]: ','',l.strip())
            k=re.sub(r'^\[[^]]*\] *(\[[^]]*\] *)*','',k)
            if k[:40]!=last: print(f'  {(t or 0)-t0:7.1f}',k[:190])
            last=k[:40]
        if re.search(r'trial '+n+r' l_\w+: (SUCC|FAIL)',l): break
