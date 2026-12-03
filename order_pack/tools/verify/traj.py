import sys, numpy as np, json
sys.path[:0]=['hardware_runtime','rl','sim','cad','.']
import kkachi_real_daemon as K
dmn=K.KkachiRealDaemon(port='x', mock=True, dof=16)
trajs={}
def rec(name, setup, secs=5.0):
    setup(dmn); out=[]
    for i in range(int(secs*50)):
        dmn.step_once(0.02); out.append(dmn.last_targets.copy())
    trajs[name]=np.array(out)
def walk(d): d.cmd_vx,d.cmd_vy,d.cmd_vyaw=0.12,0,0
def turnl(d): d.cmd_vx,d.cmd_vy,d.cmd_vyaw=0.06,0,0.55
def back(d): d.cmd_vx,d.cmd_vy,d.cmd_vyaw=-0.08,0,0
def stop(d): d.cmd_vx,d.cmd_vy,d.cmd_vyaw=0,0,0
rec('stand',stop,2); rec('walk',walk); rec('turn_left',turnl); rec('back',back)
for a in ['sing','bow','pet']:
    rec(a, lambda d,a=a:(stop(d),d.trigger_action(a)), 3)
np.savez('/tmp/trajs.npz',**trajs)
for k,v in trajs.items(): print(k, v.shape, 'min',v.min(0).round(2).tolist()); print('   max',v.max(0).round(2).tolist())
