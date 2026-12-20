#!/usr/bin/env python3
"""Reproduce diagonal-Q/R speed-gain sensitivity on the archived 1 ms A/B set."""
import json
from pathlib import Path

import numpy as np
from scipy.linalg import solve_discrete_are


ROOT=Path(__file__).resolve().parent
data=np.load(ROOT/'identified_model_1ms.npz')
grid,As,Bs=data['grid'],data['A'],data['B']
base_q=np.array([50.,40.,100.,10.,100.,60.,100.,60.,2000.,200.])
leg_r=[3.,3.]


def solve(qspeed,rwheel):
    Q=np.diag(base_q.copy())
    Q[1,1]=qspeed
    R=np.diag([rwheel,rwheel,*leg_r])
    gains=[]; radii=[]
    for A,B in zip(As,Bs):
        P=solve_discrete_are(A,B,Q,R)
        K=np.linalg.solve(R+B.T@P@B,B.T@P@A)
        gains.append(K)
        radii.append(float(np.max(np.abs(np.linalg.eigvals(A-B@K)))))
    return np.asarray(gains),np.asarray(radii)


index=int(np.argmin(np.abs(grid-.1865)))
report={'base_Q':base_q.tolist(),'state_speed_index':1,
        'phase2_node_length_m':float(grid[index]),
        'equilibrium_valid_nodes':int(np.asarray(data['valid']).sum()),
        'linearization_limit':'Static trim validity is 0/21; these are diagnostics only.'}
report['Q_speed_sweep']=[]
for qspeed in (0.,.01,.1,1.,10.,40.,100.,1000.,10000.):
    K,rho=solve(qspeed,4.)
    report['Q_speed_sweep'].append({'Q_speed':qspeed,
        'K_wheel_speed':K[index,:2,1].tolist(),
        'phase2_max_rho':float(np.max(rho[5:8])),'all_nodes_max_rho':float(np.max(rho))})
report['R_wheel_sweep']=[]
for rwheel in (2.,4.,8.,16.,32.,64.,128.,256.):
    K,rho=solve(40.,rwheel)
    report['R_wheel_sweep'].append({'R_wheel':rwheel,
        'K_wheel_speed':K[index,:2,1].tolist(),
        'K_wheel_pitch':K[index,:2,8].tolist(),
        'K_hip_pitch':K[index,2:,8].tolist(),
        'phase2_max_rho':float(np.max(rho[5:8])),'all_nodes_max_rho':float(np.max(rho))})
out=ROOT/'weight_sensitivity.json'
out.write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n')
print(out)
print(json.dumps({'Q_speed':report['Q_speed_sweep'],'R_wheel':report['R_wheel_sweep']},indent=2))
