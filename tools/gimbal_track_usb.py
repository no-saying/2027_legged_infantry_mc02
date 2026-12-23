#!/usr/bin/env python3
"""Gimbal auto-aim-like trajectory tracking test over USB debug text protocol.

Sends sinusoidal (yaw,pitch,vel,acc) targets centered on current measured pose
to avoid a startup step, records GID telemetry, plots target vs measured, and
aborts immediately on offline/saturation/large-error symptoms.
"""
import argparse, csv, json, math, sys, time
from pathlib import Path
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from gimbal_ident_usb import open_port, parse_gid, GID_FIELDS, send


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--port', default=None)
    ap.add_argument('--yaw-amp', type=float, default=6.0, help='deg')
    ap.add_argument('--pitch-amp', type=float, default=1.5, help='deg')
    ap.add_argument('--freq', type=float, default=0.2, help='Hz')
    ap.add_argument('--seconds', type=float, default=6.0)
    ap.add_argument('--out', default='doc/gimbal/tracking_20261222_reinstall/track.csv')
    args = ap.parse_args()
    out = Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)

    ser = open_port(args.port)
    ser.timeout = 0.0
    buf = b''
    send(ser, 'GS')
    time.sleep(0.15)
    # read baseline
    t_end = time.monotonic() + 0.4
    base = None
    while time.monotonic() < t_end:
        data = ser.read(4096)
        if data:
            buf += data
            while b'\n' in buf:
                line, buf = buf.split(b'\n', 1)
                row = parse_gid(line.decode(errors='ignore'))
                if row:
                    base = row
        else:
            time.sleep(0.002)
    if base is None:
        ser.close(); raise SystemExit('no GID telemetry')
    y0, p0 = base['yaw_total_deg'], base['pitch_deg']
    w = 2.0 * math.pi * args.freq
    rows = []
    abort = None
    t0 = time.monotonic()
    next_tx = t0
    last_gid_ms = None
    sat_since = None
    err_since = None
    while time.monotonic() - t0 < args.seconds:
        now = time.monotonic()
        t = now - t0
        if now >= next_tx:
            # one full sine cycle wins; target yaw/pitch plus vel/acc feedforward
            y = args.yaw_amp * math.sin(w * t)
            yv = args.yaw_amp * w * math.cos(w * t)
            ya = -args.yaw_amp * w * w * math.sin(w * t)
            p = args.pitch_amp * math.sin(w * t)
            pv = args.pitch_amp * w * math.cos(w * t)
            pa = -args.pitch_amp * w * w * math.sin(w * t)
            send(ser, '%.4f,%.4f,0,%.5f,%.5f,%.5f,%.5f' % (
                y0 + y, p0 + p, yv, ya, pv, pa))
            ref_y, ref_dy = y0 + y, yv
            ref_p, ref_dp = p0 + p, pv
            next_tx = now + 0.01
        data = ser.read(4096)
        if data:
            buf += data
            while b'\n' in buf:
                line, buf = buf.split(b'\n', 1)
                row = parse_gid(line.decode(errors='ignore'))
                if row is None or row['ms'] == last_gid_ms:
                    continue
                last_gid_ms = row['ms']
                tt = time.monotonic() - t0
                # compute current reference for recorded telemetry
                yr = y0 + args.yaw_amp * math.sin(w * tt)
                pr = p0 + args.pitch_amp * math.sin(w * tt)
                ey = yr - row['yaw_total_deg']
                ep = pr - row['pitch_deg']
                rows.append(dict(t=tt, ref_yaw_deg=yr, yaw_deg=row['yaw_total_deg'],
                                 ref_pitch_deg=pr, pitch_deg=row['pitch_deg'],
                                 yaw_err_deg=ey, pitch_err_deg=ep,
                                 gz=row['gz_rads'], gy=row['gy_rads'],
                                 yaw_out=row['yaw_torque_out_nm'],
                                 pitch_out=row['pitch_torque_out_nm'],
                                 yaw_online=row['yaw_online'],
                                 pitch_online=row['pitch_online'], ms=row['ms']))
                if row['yaw_online'] < 0.5 or row['pitch_online'] < 0.5:
                    abort = 'motor offline'
                if abs(row['yaw_torque_out_nm']) >= 9.7 or abs(row['pitch_torque_out_nm']) >= 9.7:
                    if sat_since is None: sat_since = tt
                    if tt - sat_since > 0.08: abort = 'torque saturation'
                else:
                    sat_since = None
                if abs(ey) > 12.0 or abs(ep) > 8.0:
                    if err_since is None: err_since = tt
                    if tt - err_since > 0.15: abort = 'tracking error too large'
                else:
                    err_since = None
                if abs(row['gz_rads']) > 5.0 or abs(row['gy_rads']) > 5.0:
                    abort = 'excessive angular velocity'
        else:
            time.sleep(0.001)
        if abort:
            break
    send(ser, 'GS')
    time.sleep(0.15)
    # drain a few lines
    t_drain = time.monotonic() + 0.1
    while time.monotonic() < t_drain:
        data = ser.read(4096)
        if data: buf += data
        else: time.sleep(0.002)
    ser.close()

    fields = ['t', 'ref_yaw_deg', 'yaw_deg', 'ref_pitch_deg', 'pitch_deg',
              'yaw_err_deg', 'pitch_err_deg', 'gz', 'gy', 'yaw_out', 'pitch_out',
              'yaw_online', 'pitch_online', 'ms']
    with open(out, 'w', newline='') as f:
        wr = csv.DictWriter(f, fieldnames=fields)
        wr.writeheader(); wr.writerows(rows)
    if not rows:
        print('no data'); raise SystemExit(1)
    def stats(key, errkey):
        vals = np.array([r[key] for r in rows]); errs = np.array([r[errkey] for r in rows])
        # skip first 0.5 s for RMS/quantization
        sel = np.array([r['t'] for r in rows]) > 0.5
        return (float(np.sqrt(np.mean(errs[sel]**2))), float(np.max(np.abs(errs[sel]))),
                float(np.max(vals[sel]) - np.min(vals[sel])))
    y_rms, y_max, y_rng = stats('yaw_deg', 'yaw_err_deg')
    p_rms, p_max, p_rng = stats('pitch_deg', 'pitch_err_deg')
    meta = dict(abort=abort, seconds=float(rows[-1]['t']), samples=len(rows),
                yaw_amp_deg=args.yaw_amp, pitch_amp_deg=args.pitch_amp,
                freq_hz=args.freq, center_yaw_deg=y0, center_pitch_deg=p0,
                yaw_rms_err_deg=y_rms, yaw_max_err_deg=y_max, yaw_range_deg=y_rng,
                pitch_rms_err_deg=p_rms, pitch_max_err_deg=p_max, pitch_range_deg=p_rng,
                max_abs_yaw_torque=float(max(abs(r['yaw_out']) for r in rows)),
                max_abs_pitch_torque=float(max(abs(r['pitch_out']) for r in rows)))
    out.with_suffix('.json').write_text(json.dumps(meta, indent=2))
    print(json.dumps(meta, indent=2))

    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    t = np.array([r['t'] for r in rows])
    fig, axes = plt.subplots(4, 1, figsize=(12, 11), sharex=True, constrained_layout=True)
    ax = axes[0]
    ax.plot(t, [r['ref_yaw_deg'] for r in rows], 'k--', lw=1, label='yaw ref')
    ax.plot(t, [r['yaw_deg'] for r in rows], 'tab:blue', lw=1.4, label='yaw meas')
    ax.set_ylabel('yaw (deg)'); ax.grid(True); ax.legend(loc='upper right')
    ax.set_title(f'Gimbal USB angle-target tracking: yaw ±{args.yaw_amp}°, pitch ±{args.pitch_amp}°, {args.freq} Hz')
    ax = axes[1]
    ax.plot(t, [r['ref_pitch_deg'] for r in rows], 'k--', lw=1, label='pitch ref')
    ax.plot(t, [r['pitch_deg'] for r in rows], 'tab:orange', lw=1.4, label='pitch meas')
    ax.set_ylabel('pitch (deg)'); ax.grid(True); ax.legend(loc='upper right')
    ax = axes[2]
    ax.plot(t, [r['yaw_err_deg'] for r in rows], 'tab:blue', lw=1.2, label='yaw err')
    ax.plot(t, [r['pitch_err_deg'] for r in rows], 'tab:orange', lw=1.2, label='pitch err')
    ax.axhline(0, color='gray', lw=.8); ax.set_ylabel('err (deg)'); ax.grid(True); ax.legend()
    ax = axes[3]
    ax.plot(t, [r['yaw_out'] for r in rows], 'tab:blue', lw=1.2, label='yaw torque')
    ax.plot(t, [r['pitch_out'] for r in rows], 'tab:orange', lw=1.2, label='pitch torque')
    ax.set_ylabel('torque cmd (N·m)'); ax.set_xlabel('time (s)'); ax.grid(True); ax.legend()
    png = out.with_suffix('.png')
    fig.savefig(png, dpi=140)
    print('saved', out, png)


if __name__ == '__main__':
    main()
