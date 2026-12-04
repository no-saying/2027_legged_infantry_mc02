#!/usr/bin/env python3
"""实车 LQR 方向验证: 读 VOFA 通道, 对比仿真辨识 K 的预期符号.

用法: python3 tools/verify_direction.py [--port /dev/ttyACM0]
安全: 只发 L 命令(仅计算不输出力矩) 和 B,0(关平衡), 不发任何力矩指令.
"""
import argparse, time, sys
import serial

EXPECT = {
    "L,0,0":  ( 0.13,  0.13,  0.49,  0.49, "静止基准"),
    "L,5,0":  (-1.19, -1.19,  2.36,  2.36, "等效前倾5°: 轮后退/腿后摆"),
    "L,-5,0": ( 1.46,  1.46, -1.38, -1.38, "等效后仰5°: 轮前进/腿前摆"),
    "L,0,5":  ( 1.24,  1.24,  1.36,  0.79, "腿后摆参考: 轮前进"),
}

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default="/dev/ttyACM0")
    ap.add_argument("--baud", type=int, default=115200)
    a = ap.parse_args()
    ser = serial.Serial(a.port, a.baud, timeout=1)
    time.sleep(0.5)
    ser.reset_input_buffer()
    print("发送 B,0 (关闭平衡, 安全)")
    ser.write(b"B,0\n"); time.sleep(0.5)
    def latest(timeout=1.0):
        t0 = time.time(); last = None
        while time.time() - t0 < timeout:
            line = ser.readline().decode(errors="ignore").strip()
            parts = line.split(",")
            if len(parts) >= 26:
                try: last = [float(x) for x in parts]
                except ValueError: pass
        return last
    def state(f):
        return dict(pitch=f[4], len0=f[8], len1=f[9], sw0=f[10], sw1=f[11],
                    v=f[7], u=f[22:26])
    base = latest(1.0)
    if base is None:
        print("读不到 VOFA 数据, 检查 V,1 / 波特率"); return
    s = state(base)
    print(f"\n当前状态: 腿长 {s['len0']:.0f}/{s['len1']:.0f} mm  摆角 {s['sw0']:+.2f}/{s['sw1']:+.2f}°  "
          f"pitch(ch5)={s['pitch']:+.2f}  v={s['v']:+.3f}")
    print(f"{'命令':12s} {'实测 Twl/Twr/Tbl/Tbr':34s} {'预期':30s} 判定")
    ok = True
    for cmd, (e0, e1, e2, e3, desc) in EXPECT.items():
        ser.write((cmd + ",3000\n").encode()); time.sleep(0.6)
        f = latest(0.6); s = state(f)
        m = s["u"]; e = (e0, e1, e2, e3)
        good = all(abs(m[i] - e[i]) < max(0.6, 0.35 * abs(e[i])) for i in range(4))
        ok &= good
        print(f"{cmd:12s} {m[0]:+6.2f} {m[1]:+6.2f} {m[2]:+6.2f} {m[3]:+6.2f}      "
              f"{e[0]:+6.2f} {e[1]:+6.2f} {e[2]:+6.2f} {e[3]:+6.2f}    {'✅' if good else '❌'} {desc}")
    print("\n全部匹配 → 方向正确, 可发 B,1 使能" if ok else
          "\n存在不匹配 → 把不匹配的工况和实测值发我, 我定位是哪个符号反了")
    ser.write(b"L,0,0,1\n")

if __name__ == "__main__":
    main()
