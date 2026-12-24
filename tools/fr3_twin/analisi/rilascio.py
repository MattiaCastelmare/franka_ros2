import json,glob,sys,collections,statistics as st
for p in sys.argv[1:]:
    R=[(f,i+1,json.loads(l)) for f in sorted(glob.glob(p+'_*.jsonl')) for i,l in enumerate(open(f))]
    T=[r for _,_,r in R if r.get('r2h_mode')=='take']; N=[r for _,_,r in R if r.get('r2h_mode')=='notake']
    q=lambda k:[round(v,2) for v in (lambda x:(st.median(x),max(x)))([r[k] for r in T if r.get('r2h_ok') and r.get(k) is not None] or [float('nan')])]
    print(p,'prese',len(R),'| tiri giusti',sum(bool(r['r2h_ok']) for r in T),'/',len(T),'| senza tiro tenuto',sum(bool(r['r2h_ok']) for r in N),'/',len(N),
          '| med,max: rilascio s',q('r2h_release_s'),'picco N',q('r2h_peak_n'),'cede prima cm',q('r2h_yield_cm'),'in tutto cm',q('r2h_with_cm'),'picco mentre apre N',q('r2h_peak_open_n'))
    for f,i,r in R:
        if r.get('r2h_ok') is False: print('   ',f,i,r['object'],r['r2h_mode'],'|',r['r2h'],r.get('r2h_release_s'),r.get('r2h_peak_n'))
