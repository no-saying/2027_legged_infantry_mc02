#!/usr/bin/env python3
"""Extend HEAD and Rwheel=4 whole-DARE push tests to 20 s."""
import json
from pathlib import Path

import numpy as np

from build_and_run import OUT, REPO, run_case, sha
from sim_balance import load_firmware_lqr_table


def main():
    report_path=OUT/'results.json'
    report=json.loads(report_path.read_text())
    grid,active_K,active_ud,active_trim,_=load_firmware_lqr_table()
    active_json=json.loads((REPO/'tools/chassis_model/lqr_gain_diagnostic.json').read_text())
    report['active_table_source_sha256']=sha(REPO/'application/chassis/model/lqr_ident_table.c')
    for sign,name in ((-1.,'minus20'),(1.,'plus20')):
        key=f'HEAD_push_{name}_20s'
        report['cases'][key]=run_case(key,active_K,active_ud,grid,active_trim,
            'firmware_c',None,((4.0,.1,20.*sign),),duration=20.)
        report_path.write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n')

    candidate=json.loads((OUT/'Q50_Qsd40_Rwheel4.json').read_text())
    table=(OUT/'table_Rwheel4'/'lqr_ident_table.c',
           OUT/'table_Rwheel4'/'lqr_ident_table.h')
    K=np.asarray(candidate['K'],dtype=float)
    ud=np.asarray(candidate['ud_wheel_then_hip'],dtype=float)
    cgrid=np.asarray(candidate['leg_length_grid_m'],dtype=float)
    trim=np.asarray(candidate['trim_force_moment_wheel_theta_pitch_dz'],dtype=float)[:,8]
    for sign,name in ((-1.,'minus20'),(1.,'plus20')):
        key=f'Rwheel4_push_{name}_20s'
        report['cases'][key]=run_case(key,K,ud,cgrid,trim,'candidate_c',table,
            ((4.0,.1,20.*sign),),duration=20.)
        report_path.write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n')
    print(json.dumps({key:value for key,value in report['cases'].items()
                      if key.endswith('_20s')},ensure_ascii=False,indent=2))


if __name__=='__main__':main()
