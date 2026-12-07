import numpy as np, sys
from run_sim import simulate, report
r=simulate(cmd=(0.12,0), secs=8, video='out_walk_nominal.mp4'); report('기본',r)
rng=np.random.default_rng(3); home=np.zeros(16); home[:10]=np.radians(rng.uniform(-4,4,10))
r=simulate(cmd=(0.12,0), secs=6, home=home, video='out_walk_zero_error_4deg_fall.mp4'); report('영점오차4',r)
