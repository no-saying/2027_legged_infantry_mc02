#!/usr/bin/env python3
"""Default firmware command/stop audit after physical ground recovery.

Uses the six-DOF contact model and real C FSM/output map. The sensor boundary
is ideal; this does not model speed-KF convergence, CAN or actuator delays.
"""
import argparse
from concurrent.futures import ProcessPoolExecutor
import hashlib
import json
from pathlib import Path

import numpy as np

from fsm_host import FirmwareFsm, MODES
from recovery_scene import RecoveryScene
from validate_recovery_control import fingerprints


class CommandFsm(FirmwareFsm):
    def step(self):
        return super().step(speed=self.command)


def run_case(sign):
    scene = RecoveryScene(roll=np.pi/2, lengths=[.25, .25])
    for _ in range(3000):
        scene.step()
    fsm = CommandFsm('dead', fall_seq=True)
    fsm.use_fault_detect()
    fsm.command = 0.
    driven, tail = [], []
    saturated = active_ticks = 0
    takeover = stop_speed = None
    returned_to_recovery = False
    rows = []
    for tick in range(35000):
        t = tick*.001
        fsm.command = sign*.3 if 10. <= t < 12. else 0.
        values, result = scene.step(fsm)
        st = values[0]
        if result.mode == MODES['mature'] and takeover is None:
            takeover = t
            take_len = (float(st['lL']), float(st['lR']))
        if takeover is not None and result.mode != MODES['mature']:
            returned_to_recovery = True
        if 11.5 <= t < 12.:
            driven.append(st['s_d'])
        if tick == 12000:
            stop_speed = st['s_d']
        if t >= 10.:
            active_ticks += 1
            saturated += max(abs(x) for x in result.output[:2]) >= 2.999
        if t >= 34.:
            tail.append(result.mode == MODES['mature'] and result.output_valid and
                        not result.hard_stop and abs(st['s_d']) < .1 and
                        abs(st['th_b']) < .12 and abs(values[3]) < .1 and
                        abs(st['pr']) < .4 and all(values[7]) and
                        all(abs(st['l'+s]-take_len[0 if s=='L' else 1]) < .015 and abs(st['th'+s]) < .15
                            and abs(st['th'+s+'d']) < .5 for s in ('L','R')))
        if tick % 10 == 0:
            rows.append([t, fsm.command, st['s_d'], st['th_b'],
                         result.reference.speed_ref, result.reference.position_ref,
                         *result.output])
    mean_driven = float(np.mean(driven))
    return dict(sign=sign, passed=takeover is not None and not returned_to_recovery
                and sign*mean_driven > .15 and all(tail),
                takeover_s=takeover, returned_to_recovery=returned_to_recovery,
                mean_driven_speed_mps=mean_driven, speed_at_stop_mps=stop_speed,
                final_speed_mps=st['s_d'], final_pitch_rad=st['th_b'],
                stable_tail_fraction=float(np.mean(tail)),
                wheel_saturation_fraction_after_10s=saturated/active_ticks), rows


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    hashes = fingerprints()
    own_path = str(Path(__file__).resolve().relative_to(Path(__file__).resolve().parents[2]))
    hashes[own_path] = hashlib.sha256(Path(__file__).read_bytes()).hexdigest()
    with ProcessPoolExecutor(max_workers=2) as pool:
        runs = list(pool.map(run_case, (-1., 1.)))
    root = Path(__file__).resolve().parents[2]
    if any(hashlib.sha256((root/p).read_bytes()).hexdigest() != h for p,h in hashes.items()):
        raise RuntimeError('source changed during validation; rerun')
    args.output.parent.mkdir(parents=True, exist_ok=True)
    for result, rows in runs:
        np.savetxt(args.output.with_name(args.output.stem+f"_{result['sign']:+.0f}.csv"), rows,
                   delimiter=',', header='t,command,speed,pitch,speed_ref,position_ref,wL,wR,tL,tR')
        print(result)
    results = [r for r, _ in runs]
    args.output.write_text(json.dumps(dict(scope=__doc__, source_sha256=hashes,
        command='0.3 m/s in each direction at 10-12 s, then zero until 35 s',
        settled_on_floor_s=3., passed=sum(r['passed'] for r in results), total=2,
        results=results), indent=2, ensure_ascii=False)+'\n')
    return 0 if all(r['passed'] for r in results) else 1


if __name__ == '__main__':
    raise SystemExit(main())
