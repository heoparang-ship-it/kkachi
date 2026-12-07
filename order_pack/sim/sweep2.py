import numpy as np, json
from run_sim import simulate, report
W=(0.12,0)
out={}
for b in (1.0, 2.0, 3.0):
    r=simulate(cmd=W, secs=15, model_kw=dict(backlash_deg=b)); report(f"기어 유격 {b}°",r); r.pop('base'); out[f'backlash{b}']=r
for amp in (2.0, 4.0, 6.0):
    falls=0; res=[]
    for seed in range(8):
        rng=np.random.default_rng(seed)
        home=np.zeros(16); home[:10]=np.radians(rng.uniform(-amp,amp,10))
        r=simulate(cmd=W, secs=15, home=home)
        res.append((r['fell_at'], r.get('dx_mm'), r.get('yaw_deg'), r.get('max_tilt')))
        falls += r['fell_at'] is not None
    print(f"조립 영점 오차 ±{amp}° (다리 10개 무작위, 8번): 넘어짐 {falls}/8  ", [(None if f is None else round(f,1), round(dx), round(y), round(t,1)) for f,dx,y,t in res])
    out[f'home{amp}']=res
json.dump(out,open('sweep2.json','w'),ensure_ascii=False,indent=1,default=str)
