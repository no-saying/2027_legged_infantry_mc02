#!/usr/bin/env python3
"""J-Link 直读腿长/摆角/参考/力 (只读, 不写任何控制量).

用法: python3 tools/jlink_leglen.py [次数] [周期ms]
地址从 ELF 的 DWARF 里解析, 重新编译后无需改脚本。
"""
import re
import struct
import subprocess
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
ELF = ROOT / 'build' / 'Basic_Framework_MC02.elf'
GDB = '/home/yeht/arm-gnu-toolchain-14.3.rel1-x86_64-arm-none-eabi/bin/arm-none-eabi-gdb'

EXPRS = {
    'len_l': "'chassis/chassis.c'::chassis.estimator.joints.leg[0].length",
    'len_r': "'chassis/chassis.c'::chassis.estimator.joints.leg[1].length",
    'ref_l': "'chassis/chassis.c'::chassis/chassis.ctx.ref.leg_len[0]",
    'ref_r': "'chassis/chassis.c'::chassis/chassis.ctx.ref.leg_len[1]",
    'force_l': "'chassis/chassis.c'::chassis.leg_ctrl.force[0]",
    'force_r': "'chassis/chassis.c'::chassis.leg_ctrl.force[1]",
}


def addresses():
    cmd = [GDB, '-batch']
    for e in EXPRS.values():
        cmd += ['-ex', f'p/x &{e}']
    cmd.append(str(ELF))
    out = subprocess.run(cmd, capture_output=True, text=True, check=True).stdout
    vals = re.findall(r'= (0x[0-9a-fA-F]+)', out)
    if len(vals) != len(EXPRS):
        raise RuntimeError('cannot resolve symbols from ELF, rebuild?')
    return {k: int(v, 16) for k, v in zip(EXPRS, vals)}


def read_words(addr, n):
    script = ''.join(f'mem32 0x{addr + 4 * i:x} 1\n' for i in range(n)) + 'g\nq\n'
    tmp = Path('/tmp/jlink_leglen.jlink')
    tmp.write_text(script)
    out = subprocess.run(
        ['JLinkExe', '-device', 'STM32H723VG', '-if', 'SWD', '-speed', '4000',
         '-autoconnect', '1', '-CommanderScript', str(tmp)],
        capture_output=True, text=True, timeout=30).stdout
    vals = []
    for line in out.splitlines():
        m = re.match(r'\s*[0-9A-Fa-f]{8} = ([0-9A-Fa-f]{8})', line)
        if m:
            vals.append(int(m.group(1), 16))
    if len(vals) != n:
        raise RuntimeError('J-Link read failed (target connected?)')
    return [struct.unpack('<f', struct.pack('<I', v))[0] for v in vals]


def snap(a):
    # 腿长和摆角相邻, 一次读两个字
    left = read_words(a['len_l'], 2)
    right = read_words(a['len_r'], 2)
    ref = read_words(a['ref_l'], 2)
    force = read_words(a['force_l'], 2)
    swing_l = read_words(a['len_l'] + 4, 1)[0]
    swing_r = read_words(a['len_r'] + 4, 1)[0]
    return left[0], right[0], swing_l, swing_r, ref[0], ref[1], force[0], force[1]


def main():
    n = int(sys.argv[1]) if len(sys.argv) > 1 else 10
    period = float(sys.argv[2]) / 1000.0 if len(sys.argv) > 2 else 0.3
    a = addresses()
    print(' lenL(mm) lenR(mm)  swL(°)  swR(°)  refL(mm) refR(mm)  FL(N)  FR(N)')
    for _ in range(n):
        try:
            l, r, sl, sr, rl, rr, fl, fr = snap(a)
        except Exception as exc:  # noqa: BLE001
            print(f'读取失败: {exc}')
            return 1
        print(f'{l * 1000:8.2f} {r * 1000:8.2f} {sl * 57.2958:7.2f} '
              f'{sr * 57.2958:7.2f} {rl * 1000:8.2f} {rr * 1000:8.2f} '
              f'{fl:6.1f} {fr:6.1f}')
        time.sleep(period)
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
