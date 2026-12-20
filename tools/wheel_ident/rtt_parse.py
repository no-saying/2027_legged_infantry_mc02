"""解析 wheel_ident 的 RTT 流式输出。

固件在 RTT channel 0 每 100 Hz 输出一行:
    WI,tick,mode,side,v_ref,v_L,v_R,tau_L,tau_R,cur_L,cur_R
mode: 0 IDLE, 1 STRIBECK, 2 SPEED_STEP.
RTT 日志里混有其它模块的 LOG 行、ANSI 颜色码和 `#` 注释, 这里只挑 WI 行。
"""
import re

# 固件用定点整数输出 (SEGGER_RTT_printf 不支持 %f):
#   v_ref/vL/vR/tauL/tauR x10000, curL/curR x100
_WI_RE = re.compile(
    r'^WI,(\d+),(\d+),(\d+),'
    r'(-?\d+),(-?\d+),(-?\d+),(-?\d+),(-?\d+),(-?\d+),(-?\d+)'
)


def strip_ansi(s: str) -> str:
    return re.sub(r'\x1b\[[0-9;]*[a-zA-Z]', '', s)


def parse_wheel_ident(path) -> list:
    """返回 [dict(tick,mode,side,v_ref,vL,vR,tauL,tauR,curL,curR), ...]"""
    rows = []
    with open(path, 'r', encoding='utf-8', errors='ignore') as f:
        for line in f:
            line = strip_ansi(line).strip()
            m = _WI_RE.match(line)
            if not m:
                continue
            g = m.groups()
            rows.append({
                'tick': int(g[0]), 'mode': int(g[1]), 'side': int(g[2]),
                'v_ref': int(g[3]) / 10000.0,
                'vL': int(g[4]) / 10000.0, 'vR': int(g[5]) / 10000.0,
                'tauL': int(g[6]) / 10000.0, 'tauR': int(g[7]) / 10000.0,
                'curL': int(g[8]) / 100.0, 'curR': int(g[9]) / 100.0,
            })
    return rows
