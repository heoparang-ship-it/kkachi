"""수정 후 전체 가동범위 검사: 정지/집 자세, 관절 하나씩 끝까지, 실제 동작 궤적, 좌우 발끝 동시 안쪽 회전."""
import sys, numpy as np, json, importlib
exec(open('emu/rom_check.py').read())
sys.path[:0]=['rl','sim','cad','.']
import kkachi_real_daemon as K
import feetech_bus as K_fb
TOL=0.5
home=np.array(K.HOME_QPOS,float)
rep={}
rep['rest']={str(k):v for k,v in clashes(np.zeros(16),TOL).items()}
rep['home']={str(k):v for k,v in clashes(home,TOL).items()}
print('rest',rep['rest']); print('home',rep['home'],flush=True)
w=sweep_single(home, 13)
rep['single']={str(k):v for k,v in w.items() if v[0]>TOL}
print('single-joint:'); [print('  ID',k[0],k[1:],v) for k,v in sorted(w.items()) if v[0]>TOL]
dmn=K.KkachiRealDaemon(port='x', mock=True, dof=16)
def rec(setup, secs):
    setup(dmn); out=[]
    for i in range(int(secs*50)):
        dmn.step_once(0.02); out.append(np.clip(K_fb.limit_hip_yaw_pair(dmn.last_targets.copy()),LO,HI))
    return np.array(out)
def cmd(vx,vyaw): return lambda d:(setattr(d,'cmd_vx',vx),setattr(d,'cmd_vy',0),setattr(d,'cmd_vyaw',vyaw))
tr={'stand':rec(cmd(0,0),2),'walk':rec(cmd(.16,0),5),'turn_left_full':rec(cmd(.06,.9),5),'turn_right_full':rec(cmd(.06,-.9),5),
    'turn_spot':rec(cmd(0,.9),4),'back':rec(cmd(-.1,0),5)}
for a in ['sing','bow','pet']:
    tr[a]=rec(lambda d,a=a:(cmd(0,0)(d),d.trigger_action(a)),3)
rep['traj']={}
for n,T in tr.items():
    worst={}
    for q in T[::2]:
        for k,v in clashes(q,TOL).items(): worst[str(k)]=max(worst.get(str(k),0),v)
    rep['traj'][n]=worst; print('traj',n,'yaw range L',T[:,0].min().round(2),T[:,0].max().round(2),worst,flush=True)
# 좌우 발끝 동시 안쪽 회전 (왼 q<0, 오른 q>0)
ti=[]
for a in np.linspace(0,0.2,21):
    q=home.copy(); q[0]=-a; q[5]=a
    c=clashes(q,TOL,only={'hip_roll_to_pitch_left','hip_roll_to_pitch_right','hip_yaw_to_roll_left','hip_yaw_to_roll_right','horn2','horn7','servo2','servo7','thigh_link_left','thigh_link_right','foot_base_left','foot_base_right','shin_link_left','shin_link_right','servo3','servo8','servo4','servo9','servo5','servo10','horn3','horn8','horn4','horn9','horn5','horn10'})
    ti.append((round(float(a),2),c))
    if c: break
rep['both_toe_in_first_clash']=str(ti[-1]); print('both toe-in:',ti[-1])
json.dump(rep,open('/tmp/claude-0/final_check.json','w'),ensure_ascii=False,indent=1)
