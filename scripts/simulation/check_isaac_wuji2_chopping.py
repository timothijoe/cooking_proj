#!/usr/bin/env python3
"""Independently check recorded native dynamics, contact integration and gates."""
import argparse
import hashlib
import json
from pathlib import Path

import numpy as np


def check(directory, expect_fault=False):
    record=json.loads((directory/'report.json').read_text());result=record['result'];steps=record['steps']
    with np.load(directory/'rollout.npz',allow_pickle=False) as saved:data=dict(saved)
    if not steps:raise ValueError('No native control steps; startup errors are not task outcomes')
    frames=len(steps);h=float(data['native_physics_dt']);window=float(data['dt'])
    substeps=round(window/h)
    raw=data['native_normal_force_samples']
    end=np.searchsorted(data['native_sensor_time'],np.array([s['time_s']-.5 for s in steps])+1e-9,side='right')
    start=np.r_[1,end[:-1]]
    completed=(end-start)==substeps
    if not np.all(completed if not expect_fault else completed[:-1]):
        raise ValueError('Raw contact samples do not cover complete control intervals')
    average=np.array([raw[a:b].mean(axis=0) for a,b in zip(start[completed],end[completed])])
    observed=np.array([s['hand']['loads_n'] for s in steps])
    error=average-observed[completed]
    if expect_fault:error=error[:,[0,2]]
    average_error=float(np.max(abs(error)))
    links=result['native_link_names'];knife=links.index('right_tool_body')
    cut_rows=np.array([s['phase'] in ('CUT_DOWN','CUT_UP') for s in steps])
    knife_motion=float(np.ptp(data['native_links'][cut_rows,knife,2])) if cut_rows.any() else 0.
    checks={'native_arrays_finite':bool(all(np.isfinite(data[n]).all() for n in ('qpos','qvel','native_links','targets'))),
            'instantaneous_load_limit':bool(np.max(raw)<=8.),
            'actual_knife_motion':knife_motion>.020,
            'nine_cuts':result.get('cuts')==9,
            'three_regrasps':result.get('hand',{}).get('completed')==3,
            'three_knife_follows':result.get('knife_follows')==3,
            'object_drift':result.get('hand',{}).get('max_drift_mm',float('inf'))<5.,
            'landing_error':result.get('final_landing_error_mm') is not None and result['final_landing_error_mm']<3.,
            'knife_hand_gap':result.get('min_knife_hand_y_gap_mm',0)>2.,
            'knife_contact':result.get('peak_knife_contact_n',float('inf'))<.1,
            'tactile_impulse_accounting':average_error<1e-8}
    if expect_fault:
        checks={'native_arrays_finite':checks['native_arrays_finite'],
                'feedback_fault_reported':result.get('phase')=='FAULT' and 'feedback_lost' in result.get('fault',''),
                'task_not_completed':not result.get('success',False) and result.get('cuts',9)<9,
                'controller_middle_feedback_missing':steps[-1]['hand']['instantaneous_finger_loads_n'][1]==0.,
                'physical_middle_contact_still_recorded':float(raw[-substeps:,1].mean())>.1}
    else:
        checks['reported_success']=bool(result.get('success'))
        moving=np.array([s['phase'] in ('CUT_DOWN','CUT_UP','FOLLOW_HAND') for s in steps])
        checks['knife_motion_has_measured_support']=bool(np.all(observed[moving]>.1) and np.all(observed[moving]<3.))
        metadata=json.loads((directory.parent/'source/metadata.json').read_text())
        right=[i for i,n in enumerate(metadata['actuator_joint_names']) if n.startswith('right_joint')]
        frozen=0;changed=0
        for i in range(1,frames):
            prev=steps[i-1]
            if prev['phase']=='WAIT_FOR_HAND' or (prev['phase']=='HAND' and prev['hand']['phase'] in ('PIP_ALIGN','RELEASE_MOVE','RESEAT','SETTLE')):
                frozen+=1;changed+=int(not np.array_equal(data['targets'][i,right],data['targets'][i-1,right]))
        checks['knife_targets_frozen_during_regrasp']=frozen>0 and changed==0
    summary={'passed':bool(all(checks.values())),'checks':checks,
             'control_frames':frames,'native_physics_dt_s':h,'tactile_window_s':window,
             'maximum_contact_average_error_n':average_error,
             'contact_average_checked_channels':['index','ring'] if expect_fault else ['index','middle','ring'],
             'native_knife_vertical_excursion_m':knife_motion,
             'raw_peak_fingertip_force_n':float(raw.max()),
             'sha256':{name:hashlib.sha256((directory/name).read_bytes()).hexdigest() for name in ('report.json','rollout.npz')}}
    (directory/'validation.json').write_text(json.dumps(summary,indent=2)+'\n')
    print(json.dumps(summary,indent=2));return summary['passed']


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directory',type=Path);parser.add_argument('--expect-fault',action='store_true')
    args=parser.parse_args()
    raise SystemExit(0 if check(args.directory,args.expect_fault) else 1)
