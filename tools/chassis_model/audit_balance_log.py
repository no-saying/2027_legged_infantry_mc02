"""Audit observable LQR contributions in the historical 21-channel log10 layout.

This is a partial reconstruction using the currently compiled gain table. It
does not reconstruct unrecorded swing references, angular rates, handover or
final output mapping, and requires an explicit speed-reference assumption.
"""
import argparse
import sys

import numpy as np
import pandas as pd

from balance_host import FirmwareBalance


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('csv', help='21-channel CSV using the log10 layout')
    parser.add_argument('--speed-ref', type=float, required=True,
                        help='assumed speed reference in m/s (not in log10)')
    parser.add_argument('--times', type=float, nargs='+', default=[1.35, 1.5, 1.7, 1.9])
    args = parser.parse_args()
    data = pd.read_csv(args.csv)
    required = {'time_s', 's', 's_dot', 'ref_pos', 'speed_err_limit', 'pitch_ref',
                'theta_b', 'theta_L', 'theta_R', 'len_L', 'len_R', 'i_sd',
                'phi', 'phi_dot', 'Tw_L', 'Tw_R'}
    missing = required - set(data.columns)
    if missing:
        parser.error('missing log10 columns: ' + ', '.join(sorted(missing)))
    if not np.isfinite(args.speed_ref):
        parser.error('speed reference must be finite')
    controller = FirmwareBalance()
    print('Current gain table; assumed speed_ref = %.3f m/s. Values are N m per wheel.'
          % args.speed_ref)
    print('Unobserved terms include swing reference/rates and pitch rate; '
          'residual also includes output processing.')
    print('t(s)  v(m/s)  pitch   speed     pos    i_sd   known  cmd_avg  residual')
    times = data['time_s'].to_numpy()
    for requested in args.times:
        if requested < times[0] or requested > times[-1]:
            parser.error('requested time outside log: %s' % requested)
        row = data.iloc[int(np.abs(times - requested).argmin())]
        state = dict(s=row.s, s_d=row.s_dot, phi=row.phi, phi_d=row.phi_dot,
                     thL=row.theta_L, thR=row.theta_R, thLd=0., thRd=0.,
                     th_b=row.theta_b, pr=0., lL=row.len_L, lR=row.len_R)
        controller.command(state, row.ref_pos, row.pitch_ref, [0., 0.], False,
                           speed_err_limit=row.speed_err_limit, speed_ref=args.speed_ref)
        gain = np.asarray(controller.controller.K)
        err = np.asarray(controller.controller.x_err)
        pitch = np.mean(-gain[:2, 8] * err[8])
        speed = np.mean(-gain[:2, 1] * err[1])
        pos = np.mean(-gain[:2, 0] * err[0])
        integral = -3.0 * row.i_sd
        known = pitch + speed + pos + integral
        command = (row.Tw_L + row.Tw_R) / 2
        print('%4.2f  %+6.3f  %+6.2f  %+6.2f  %+6.2f  %+6.2f  %+6.2f  %+7.2f  %+8.2f'
              % (row.time_s, row.s_dot, pitch, speed, pos, integral, known,
                 command, command - known))


if __name__ == '__main__':
    sys.exit(main())
