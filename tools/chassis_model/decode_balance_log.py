"""Decode the 34-channel firmware diagnostic ring buffer into chronological CSV."""
import argparse
import csv
from pathlib import Path

import numpy as np

SAMPLES = 1400
COLUMNS = ('theta_b', 'theta_L', 'theta_R', 'len_L', 'len_R', 'F_L', 'F_R',
           's_dot', 'Tw_L', 'Tw_R', 's', 'speed_ref', 'wheel_v_L', 'wheel_v_R',
           'flags', 'leg_torque_L', 'leg_torque_R', 'leg_len_ref_L', 'leg_len_ref_R', 'pitch_ref',
           'speed_err_limit', 'theta_b_dot', 'theta_L_dot', 'theta_R_dot',
           'swing_ref_L', 'swing_ref_R', 'position_ref', 'yaw_err', 'yaw_rate_err',
           'u_wheel_L', 'u_wheel_R', 'u_leg_L', 'u_leg_R', 'handover_alpha')


def chronological(raw, count):
    """Discard unwritten slots or rotate the full ring to its oldest sample."""
    if count < 0 or count > 0xffffffff:
        raise ValueError('count must be a uint32 value')
    if raw.size != len(COLUMNS) * SAMPLES:
        raise ValueError('binary size does not match the 34 x 1400 layout')
    channels = raw.reshape(len(COLUMNS), SAMPLES)
    if count < SAMPLES:
        return channels[:, :count].T
    return np.roll(channels, -(count % SAMPLES), axis=1).T


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('binary', type=Path)
    parser.add_argument('--count', type=int, required=True, help='captured dbg_log_n')
    parser.add_argument('--output', type=Path, required=True, help='new CSV path')
    parser.add_argument('--dt', type=float, default=0.001, help='approximate sample period (s)')
    args = parser.parse_args()
    if not np.isfinite(args.dt) or args.dt <= 0:
        parser.error('--dt must be positive and finite')
    try:
        if args.binary.stat().st_size != len(COLUMNS) * SAMPLES * 4:
            raise ValueError('binary must be exactly 190400 bytes for this firmware layout')
        data = chronological(np.fromfile(args.binary, dtype='<f4'), args.count)
        with args.output.open('x', newline='') as f:
            writer = csv.writer(f)
            writer.writerow(('time_s',) + COLUMNS)
            for i, row in enumerate(data):
                writer.writerow((i * args.dt, *row))
    except (OSError, ValueError) as exc:
        parser.error(str(exc))
    print('Wrote %d samples to %s' % (len(data), args.output))


if __name__ == '__main__':
    main()
