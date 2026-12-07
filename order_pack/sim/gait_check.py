import numpy as np, mujoco, math
from run_sim import *
# 발 높이·접촉 기록용으로 simulate 일부를 재현
def check(cmd=(0.12,0), kw={}, imu=False, home=None, secs=8):
    xml='_gen/gc.xml'; build(xml, write_meshes=False, **kw)
    m=mujoco.MjModel.from_xml_path(xml); d=mujoco.MjData(m)
    cpg=Cpg(np.zeros(16) if home is None else home)
    jq=[m.jnt_qposadr[mujoco.mj_name2id(m,mujoco.mjtObj.mjOBJ_JOINT,j)] for j in JOINT_ORDER]
    d.qpos[2]=0.0015; mujoco.mj_forward(m,d)
    lf=mujoco.mj_name2id(m,mujoco.mjtObj.mjOBJ_GEOM,'left_foot_sole'); rf=mujoco.mj_name2id(m,mujoco.mjtObj.mjOBJ_GEOM,'right_foot_sole')
    pend=[np.zeros(16)]; H=[]; C=[]; slip=[]
    n=int(0.02/m.opt.timestep)
    for k in range(int((1+secs)/0.02)):
        t=k*0.02
        if t>=1: cpg.cmd_vx,cpg.cmd_vyaw=cmd
        tgt=np.clip(limit_pair(cpg.targets(0.02,t,0,0,np.zeros(3))),SAFE_MIN,SAFE_MAX)
        pend.append(tgt); d.ctrl[:]=pend.pop(0)
        for _ in range(n): mujoco.mj_step(m,d)
        if t>=3:
            hl=d.geom_xpos[lf][2]-0.001; hr=d.geom_xpos[rf][2]-0.001
            cl=cr=False
            for i in range(d.ncon):
                g=(d.contact[i].geom1,d.contact[i].geom2)
                if lf in g: cl=True
                if rf in g: cr=True
            H.append((hl,hr)); C.append((cl,cr))
            # 발이 닿아있는 동안 미끄러짐 속도
            v=np.zeros(6); mujoco.mj_objectVelocity(m,d,mujoco.mjtObj.mjOBJ_GEOM,lf,v,0)
            if cl: slip.append(np.linalg.norm(v[3:5]))
    H=np.array(H)*1000; C=np.array(C)
    print('발 최대 들림 mm L/R', H.max(0).round(1), ' 한발 지지 비율 %.0f%%'%(100*np.mean(C[:,0]^C[:,1])), ' 두발 %.0f%%'%(100*np.mean(C[:,0]&C[:,1])), ' 공중 %.0f%%'%(100*np.mean(~C[:,0]&~C[:,1])))
    print('땅 닿은 왼발 미끄러짐 속도 평균 %.1f mm/s, 95%% %.1f mm/s'%(np.mean(slip)*1000, np.percentile(slip,95)*1000))
check()
check(kw=dict(friction=0.35))
