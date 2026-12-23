import json, sys, os, glob, re
os.chdir(os.path.expanduser('~/Git/franka_ros2/risultati'))
for h in sys.argv[1:]:
    print('==', h)
    for f in sorted(glob.glob(f'{h}_*.jsonl')):
        if not re.fullmatch(re.escape(h)+r'_\d+\.jsonl', f): continue
        for x in open(f):
            r=json.loads(x); c=r.get('close_s'); why=[]
            if not r['success']: why.append('NON PRESA: '+r['outcome'][:38])
            if r['hand_force_max_n']>10: why.append('mano %.0f N'%r['hand_force_max_n'])
            if r['bump_n']>=30: why.append('urto %.0f N'%r['bump_n'])
            if (c or 99)>7: why.append('chiude %s'%c)
            if r.get('reoffers'): why.append('riofferta')
            if why: print('  ',f[:-6],r['n'],r['offer'],'|',', '.join(why),'| mano %.1f urto %.0f'%(r['hand_force_max_n'],r['bump_n']))
