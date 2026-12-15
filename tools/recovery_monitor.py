#!/usr/bin/env python3
"""倒地恢复/在地上测试的 USB 遥测监视器 (只读, 不依赖 J-Link).

底盘以 VOFA FireWater 模式 (默认) 20 ms 一帧输出 26 个通道:
  mode, valid, fault, estop, pitch(deg), pitch_dot(deg/s), roll(deg), s_dot,
  len0/len1(mm), sw0/sw1(deg), lendot0/1(mm/s), trust, sup0/sup1, ltr,
  wspeed0/1, ripple0/1, u0..u3 (U=[TwL,TwR,ML,MR])

用法:
  python3 tools/recovery_monitor.py                     # 只读
  python3 tools/recovery_monitor.py --arm               # 先发 B,1, 退出时 B,0
  python3 tools/recovery_monitor.py --csv /tmp/fall.csv --duration 60

安全: 只发 B,0/B,1 两条命令; 默认退出时发 B,0, 让车回到失能待命.
"""
import argparse
import csv
import sys
import time

try:
    import serial
except ImportError:
    sys.exit("需要 pyserial: pip install pyserial")

MODES = {0: "DEAD", 1: "RESURRECT", 2: "MATURE", 3: "RECOVERY", 4: "JUMP", 5: "FLIGHT", 6: "STEP"}
FAULTS = {0: "stable", 1: "warn", 2: "dangerous", 3: "dead", 4: "over_turn", 5: "fallen"}


def parse(line):
    parts = line.strip().split(",")
    if len(parts) < 26:
        return None
    try:
        return [float(x) for x in parts]
    except ValueError:
        return None


def fmt(f):
    text = (f"t={time.strftime('%H:%M:%S')} "
            f"mode={MODES.get(int(f[0]), int(f[0]))} valid={int(f[1])} "
            f"fault={FAULTS.get(int(f[2]), int(f[2]))} estop={int(f[3])} "
            f"pitch={f[4]:+7.2f} roll={f[6]:+7.2f} v={f[7]:+6.2f} "
            f"len={f[8]:5.0f}/{f[9]:5.0f} sw={f[10]:+6.1f}/{f[11]:+6.1f} "
            f"sup={f[15]:5.0f}/{f[16]:5.0f} "
            f"u={f[22]:+5.2f},{f[23]:+5.2f},{f[24]:+5.1f},{f[25]:+5.1f}")
    if len(f) >= 38:  # 2026-12-12 追加的诊断通道
        text += (f" | fsm_estop={int(f[26])} abn={int(f[27])} hs={int(f[28])} "
                 f"pwr={int(f[29])} ready={int(f[30])} imu={int(f[31])} "
                 f"leg={int(f[32])} whl={int(f[33])} rx={int(f[34])} "
                 f"cmode={int(f[35])} age={f[36]:.0f} pt={f[37]:.0f}")
    if len(f) >= 40:
        text += f" | phase={int(f[38])} stop={int(f[39])}"
    if len(f) >= 42:
        text += f" | dt={f[40]/1000.0:.2f}ms loops={f[41]:.0f}"
    if len(f) >= 44:
        text += f" | oscL={f[42]:.0f}us oscR={f[43]:.0f}us"
    if len(f) >= 53:
        text += f" | exit=0x{int(f[52]):03x}"
    if len(f) >= 52:
        text += (f" | tau={f[48]:+.0f},{f[49]:+.0f},"
                 f"{f[50]:+.0f},{f[51]:+.0f}")
    if len(f) >= 65:
        text += (f" | F={f[53]:+.0f}/{f[54]:+.0f} pid={f[55]:+.0f}/{f[56]:+.0f}"
                 f" ff={f[57]:+.0f}/{f[58]:+.0f} brk={f[59]:+.0f}/{f[60]:+.0f}"
                 f" as={f[61]:+.0f}/{f[62]:+.0f} dmp={f[63]:+.0f}/{f[64]:+.0f}")
    return text


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default="/dev/ttyACM0")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--arm", action="store_true", help="启动时发 B,1 (上身使能)")
    ap.add_argument("--keep-armed", action="store_true", help="退出时不发 B,0")
    ap.add_argument("--csv", default=None)
    ap.add_argument("--duration", type=float, default=0.0, help="秒; 0=直到 Ctrl-C")
    a = ap.parse_args()

    ser = serial.Serial(a.port, a.baud, timeout=0.2)
    time.sleep(0.3)
    ser.reset_input_buffer()

    writer = None
    if a.csv:
        fh = open(a.csv, "w", newline="")
        writer = csv.writer(fh)
        writer.writerow(["host_s", "mode", "valid", "fault", "estop",
                         "pitch_deg", "pitch_dot_dps", "roll_deg", "s_dot",
                         "lenL_mm", "lenR_mm", "swL_deg", "swR_deg",
                         "lenLdot_mmps", "lenRdot_mmps", "trust",
                         "supL_N", "supR_N", "ltr",
                         "wsL", "wsR", "rippleL", "rippleR",
                         "u0", "u1", "u2", "u3",
                         "fsm_estop", "fsm_abnormal", "hard_stop", "power_state",
                         "power_ready", "imu_valid", "leg_online_mask",
                         "wheel_online_mask", "mode_rx_seen", "cmd_chassis_mode",
                         "cmd_age_ms", "power_timer_ms",
                         "recovery_phase", "fall_stop_reason",
                         "chassis_dt_us", "chassis_loops",
                         "osc_period_L_us", "osc_period_R_us",
                         "cyccnt", "dwt_us", "body_us", "tick_ms",
                         "tau0", "tau1", "tau2", "tau3", "exit_bits",
                         "leg_dbg_force_L", "leg_dbg_force_R",
                         "leg_dbg_pid_L", "leg_dbg_pid_R",
                         "leg_dbg_ff_L", "leg_dbg_ff_R",
                         "leg_dbg_brk_L", "leg_dbg_brk_R",
                         "leg_dbg_assist_L", "leg_dbg_assist_R",
                         "leg_dbg_damp_L", "leg_dbg_damp_R",
                         "motor_angle0", "motor_angle1", "motor_angle2", "motor_angle3",
                         "motor_torque0", "motor_torque1", "motor_torque2", "motor_torque3",
                         "mlen_L", "mlen_R", "mdes_L", "mdes_R",
                         "mlim_L", "mlim_R", "tau_front_L", "tau_front_R",
                         "tau_rear_L", "tau_rear_R"])

    if a.arm:
        # CDC 刚打开时首条命令可能丢, 连发三条覆盖
        for _ in range(3):
            ser.write(b"B,1\n")
            time.sleep(0.15)
        print("已发送 B,1 x3 (平衡使能/倒地恢复)")

    last_mode = None
    last_fault = None
    last_print = 0.0
    t0 = time.time()
    try:
        while True:
            if a.duration > 0 and time.time() - t0 >= a.duration:
                break
            raw = ser.readline().decode(errors="ignore")
            f = parse(raw)
            if f is None:
                continue
            now = time.time()
            if writer:
                writer.writerow([f"{now - t0:.3f}"] + [f"{x:.4f}" for x in f])
            mode, fault = int(f[0]), int(f[2])
            if mode != last_mode:
                print(f"-> mode {last_mode} => {MODES.get(mode, mode)}")
                last_mode = mode
            if fault != last_fault:
                if fault:
                    print(f"!! fault => {FAULTS.get(fault, fault)}")
                last_fault = fault
            if now - last_print >= 0.2:  # 5 Hz 屏幕刷新, 串口仍全量记录
                print(fmt(f))
                last_print = now
    except KeyboardInterrupt:
        pass
    finally:
        if writer:
            fh.close()
        if not a.keep_armed:
            ser.write(b"B,0\n")
            print("已发送 B,0 (失能待命)")
        ser.close()


if __name__ == "__main__":
    main()
