import sys, os, time, subprocess, threading, importlib
sys.path.insert(0,'emu'); from vbus import Bus
R=os.getcwd(); PY=sys.executable
def run(args, t=20):
    try: return subprocess.run([PY]+args, capture_output=True, text=True, timeout=t, cwd=R)
    except subprocess.TimeoutExpired as e: return e
# 1) provisioning: one factory servo (id 1) -> id 4
for echo in (False, True):
    b=Bus([1], echo=echo)
    r=run(['hardware_runtime/setup_servos.py','--port',b.path,'--target-id','4'])
    sv=b.servos[0]
    print(f'[setup echo={echo}] rc={r.returncode} id={sv.mem[5]} return_delay={sv.mem[7]} lock={sv.mem[48]} torque={sv.mem[40]} goal={sv.mem[42]<<8|sv.mem[43]}')
    print('   ', [l for l in b.log if l[0]!='SYNC'][:8])
# 2) knee load test reading telemetry from 6 servos
b=Bus([1,2,3,4,5,14], echo=True)
r=run(['hardware_runtime/knee_load_test.py','--port',b.path,'--minutes','0.05','--out','/tmp/kl.csv'],40)
print('[knee] rc', r.returncode); print('\n'.join(r.stdout.strip().splitlines()[-6:])); print(r.stderr[-500:])
# 3) daemon real-port mode for 4s with 6 servos
b=Bus([1,2,3,4,5,14], echo=False)
r=run(['hardware_runtime/kkachi_real_daemon.py','--port',b.path,'--dof','6','--http-port','8099'],6)
syncs=[l for l in b.log if l[0]=='SYNC']; print('[daemon] sync writes:',len(syncs), syncs[:1], 'torque:',[s.mem[40] for s in b.servos], 'goals:',[s.mem[42]<<8|s.mem[43] for s in b.servos])
out=(r.stdout if isinstance(r.stdout,str) else (r.stdout or b'').decode()); print(out[-600:])
