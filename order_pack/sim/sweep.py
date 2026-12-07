import numpy as np, json, sys
from run_sim import simulate, report
from build_model import STALL_NM
W=(0.12,0)
cases = [
 ("기본 걷기 60초", dict(cmd=W, secs=60)),
 ("천천히 0.06", dict(cmd=(0.06,0), secs=15)),
 ("최대 0.16", dict(cmd=(0.16,0), secs=15)),
 ("뒤로 -0.08", dict(cmd=(-0.08,0), secs=15)),
 ("왼쪽 돌기", dict(cmd=(0.06,0.55), secs=15)),
 ("제자리 돌기", dict(cmd=(0.0,0.85), secs=15)),
 ("무겁게(출력물 1.5배+45g)", dict(cmd=W, secs=15, model_kw=dict(mass_scale=1.5, extra_torso_g=45))),
 ("미끄러운 책상 마찰0.5", dict(cmd=W, secs=15, model_kw=dict(friction=0.5))),
 ("아주 미끄러움 0.35", dict(cmd=W, secs=15, model_kw=dict(friction=0.35))),
 ("서보 무름 kp1", dict(cmd=W, secs=15, model_kw=dict(kp=1.0))),
 ("서보 단단 kp5", dict(cmd=W, secs=15, model_kw=dict(kp=5.0))),
 ("모터관성 작게", dict(cmd=W, secs=15, model_kw=dict(armature=1e-4))),
 ("모터관성 크게", dict(cmd=W, secs=15, model_kw=dict(armature=2e-3))),
 ("서보힘 70%", dict(cmd=W, secs=15, model_kw=dict(stall_nm=0.7*STALL_NM))),
 ("기어 마찰 3배", dict(cmd=W, secs=15, model_kw=dict(frictionloss=0.03))),
 ("명령 지연 60ms", dict(cmd=W, secs=15, latency_steps=3)),
 ("자세센서 켬(2단계)", dict(cmd=W, secs=15, imu=True)),
 ("무겁게+서보힘70%", dict(cmd=W, secs=15, model_kw=dict(mass_scale=1.5, extra_torso_g=45, stall_nm=0.7*STALL_NM))),
]
out={}
for n,kw in cases:
    r=simulate(**kw); report(n,r); r.pop('base'); out[n]=r
json.dump(out,open('sweep.json','w'),ensure_ascii=False,indent=1)
