import numpy as np
from run_sim import simulate
W=(0.12,0)
def batch(label, amp, **kw):
    falls=0; dxs=[]; yaws=[]
    for seed in range(8):
        rng=np.random.default_rng(seed)
        home=np.zeros(16); home[:10]=np.radians(rng.uniform(-amp,amp,10))
        r=simulate(home=home, **kw)
        falls += r['fell_at'] is not None; dxs.append(r.get('dx_mm',0)); yaws.append(r.get('yaw_deg',0))
    print(f"{label} ±{amp}°: 넘어짐 {falls}/8, 전진 중앙값 {np.median(dxs):.0f}mm, 방향 틀어짐 최대 {np.max(np.abs(yaws)):.0f}°")
for a in (2.0,4.0): batch("서 있기", a, cmd=(0,0), secs=10)
for a in (1.0,): batch("걷기", a, cmd=W, secs=15)
for a in (2.0,4.0): batch("걷기+자세센서", a, cmd=W, secs=15, imu=True)
for a in (2.0,4.0): batch("천천히 0.06", a, cmd=(0.06,0), secs=15)
