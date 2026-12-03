"""Virtual Feetech SCS bus on a pty: emulates SCS0009 servos per SCSCL register map."""
import os, pty, threading, time, sys, json, tty
class Servo:
    def __init__(s, sid):
        s.mem = bytearray(70); s.mem[5]=sid; s.mem[6]=0; s.mem[7]=250; s.mem[48]=1
        s.mem[56]=0x02; s.mem[57]=0x00; s.mem[62]=60; s.mem[63]=30
def chk(b): return (~sum(b)) & 0xFF
class Bus:
    def __init__(s, ids, echo=False):
        s.servos=[Servo(i) for i in ids]; s.echo=echo; s.log=[]
        s.m, sl = pty.openpty(); tty.setraw(s.m); tty.setraw(sl); s.path=os.ttyname(sl); s.buf=b''
        threading.Thread(target=s.run, daemon=True).start()
    def by_id(s, sid): return [x for x in s.servos if x.mem[5]==sid]
    def reply(s, sid, err, data=b''):
        body=bytes([sid, len(data)+2, err])+data; os.write(s.m, b'\xff\xff'+body+bytes([chk(body)]))
    def run(s):
        while True:
            s.buf += os.read(s.m, 512)
            while True:
                i=s.buf.find(b'\xff\xff')
                if i<0 or len(s.buf)<i+4: break
                sid,ln=s.buf[i+2],s.buf[i+3]
                if len(s.buf)<i+4+ln: break
                pkt=s.buf[i:i+4+ln]; s.buf=s.buf[i+4+ln:]
                if chk(pkt[2:-1])!=pkt[-1]: s.log.append(('BADCHK',pkt.hex())); continue
                if s.echo: os.write(s.m, pkt)
                s.handle(pkt)
    def handle(s, pkt):
        sid, inst, p = pkt[2], pkt[4], pkt[5:-1]
        tg = s.servos if sid==0xFE else s.by_id(sid)
        if inst==0x03:
            addr=p[0]
            for sv in tg:
                if addr in (5,6,7) and sv.mem[48]==1 and False: pass
                old=sv.mem[5]; sv.mem[addr:addr+len(p)-1]=p[1:]
                s.log.append(('WRITE',old,addr,list(p[1:])))
                if addr==42: sv.mem[56:58]=p[1:3]
            if sid!=0xFE and tg: s.reply(sid,0)
        elif inst==0x02:
            addr,n=p[0],p[1]
            for sv in tg: s.reply(sv.mem[5],0,bytes(sv.mem[addr:addr+n]))
        elif inst==0x01:
            for sv in tg: s.reply(sv.mem[5],0)
        elif inst==0x83:
            addr,n=p[0],p[1]; d=p[2:]
            for k in range(0,len(d),n+1):
                for sv in s.by_id(d[k]):
                    sv.mem[addr:addr+n]=d[k+1:k+1+n]
                    if addr==42: sv.mem[56:58]=d[k+1:k+3]
            s.log.append(('SYNC',addr,n,len(d)//(n+1)))
