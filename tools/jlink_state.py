#!/usr/bin/env python3
"""JLink 直读实车状态 (USB 不通时用). 只读, 不写任何控制量."""
import subprocess, struct, re, time, sys
CHASSIS=0x2400c5f8
OFF_STATE=0x510; OFF_IMU=0x28c; OFF_MODE=0x618; OFF_U=0x6fc
def snap():
    a1=CHASSIS+OFF_STATE; a2=CHASSIS+OFF_IMU; a3=CHASSIS+OFF_MODE; a4=CHASSIS+OFF_U
    script=f"mem32 0x{a1:x} 10\nmem32 0x{a2:x} 3\nmem32 0x{a3:x} 1\nmem32 0x{a4:x} 4\nexit\n"
    open('/tmp/js.jlink','w').write(script)
    out=subprocess.run(["JLinkExe","-device","STM32H723VG","-if","SWD","-speed","4000",
        "-autoconnect","1","-CommanderScript","/tmp/js.jlink"],
        capture_output=True,text=True,timeout=20).stdout
    v={}
    for line in out.splitlines():
        m=re.match(r'\s*([0-9A-Fa-f]{8}) = (.*)',line)
        if m:
            b=int(m.group(1),16)
            for i,h in enumerate(m.group(2).split()): v[b+4*i]=int(h,16)
    f=lambda a: struct.unpack('<f',struct.pack('<I',v.get(a,0)))[0]
    S=a1; I=a2
    return dict(thb=f(S+32)*57.2958, thbd=f(S+36), thL=f(S+16)*57.2958,
                thR=f(S+20)*57.2958, pitch=f(I+4)*57.2958, roll=f(I)*57.2958,
                s=f(S), sd=f(S+4), mode=v.get(a3,0)&0xFF,
                u=[f(a4+4*i) for i in range(4)])
if __name__=="__main__":
    n=int(sys.argv[1]) if len(sys.argv)>1 else 10
    print(" 时间   θb(°)  imu.pitch(°)  θL(°)   θR(°)   roll(°)  mode")
    for i in range(n):
        d=snap()
        print(f" {time.strftime('%H:%M:%S')} {d['thb']:+7.2f} {d['pitch']:+9.2f} {d['thL']:+8.2f} {d['thR']:+8.2f} {d['roll']:+8.2f}  {d['mode']}")
        time.sleep(0.4)
