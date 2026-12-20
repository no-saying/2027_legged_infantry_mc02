#!/usr/bin/env python3
"""把 J-Link 导出的 wheel_ident RAM 缓冲转成 RTT 文本格式 (WI 行)。

固件 WiSample (14 字节, 小端):
    vref, vL, vR  int16 x1000  (rad/s)
    tauL, tauR    int16 x10000 (N·m)
    curL, curR    int16 x100        (A)

本脚本输出与固件 RTT 一致的定点格式:
    WI,<tick>,<mode>,<side>,vref*10000,vL*10000,vR*10000,tauL*10000,tauR*10000,curL*100,curR*100
这样 fit_stribeck.py / fit_speed_loop.py 可以直接解析。

用法:
    python3 tools/wheel_ident/dump_bin.py wi_buf.bin wi_buf_n.bin --mode 1 > /tmp/wi.txt
"""
import argparse
import struct
import sys

SAMPLE = struct.Struct('<7h')
SIZE = SAMPLE.size


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('buf', help='wi_buf.bin')
    ap.add_argument('n', help='wi_buf_n.bin (4 字节)')
    ap.add_argument('--mode', type=int, default=1,
                    help='填入 WI 行的 mode 字段 (1=STRIBECK, 2=SPEED_STEP)')
    ap.add_argument('--side', type=int, default=0)
    args = ap.parse_args()

    data = open(args.buf, 'rb').read()
    n = struct.unpack('<I', open(args.n, 'rb').read()[:4])[0]
    n = min(n, len(data) // SIZE)
    if n == 0:
        print('缓冲为空 (wi_buf_n=0), 检查辨识是否真的启动', file=sys.stderr)
        return 2

    for i in range(n):
        vref, vL, vR, tauL, tauR, curL, curR = SAMPLE.unpack_from(data, i * SIZE)
        # bin: v x1000 -> WI: x10000; tau 同为 x10000; cur x100
        print('WI,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d' % (
            i * 10, args.mode, args.side,
            vref * 10, vL * 10, vR * 10,
            tauL, tauR, curL, curR))
    return 0


if __name__ == '__main__':
    sys.exit(main())
