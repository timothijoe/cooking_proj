"""Post-run force audit. Never imported by the expert controller."""
import argparse
import csv
import hashlib
import json
from pathlib import Path
import numpy as np


def review(root):
    rows=[]
    for folder in sorted(root.iterdir()):
        if not folder.is_dir() or not (folder/'report.json').is_file():continue
        r=json.loads((folder/'report.json').read_text())
        a=dict(np.load(folder/'trace.npz'))
        walk=a['round']>0
        if not walk.any():r['walk_duration_s']=0.
        force=a['force'][:,:3];support=~a['moving']
        # False ready while designated to support, as distinct from the expected
        # hysteresis during a moving finger's intentional unloading.
        false=a['ready']&(force<.005)
        support_false=int(np.count_nonzero(false&support&walk[:,None]))
        cycles=[]
        for i in range(1,9):
            match=(a['round']==i)&(a['phase']==2)
            if not match.any():continue
            f=force[match];s=support[match]
            cycles.append(dict(round=i,min_support_N=float(np.where(s,f,np.inf).min()),peak_swing_N=float(np.where(s,0,f).max()),peak_N=float(a['peak'][a['round']==i,:3].max())))
        with (folder/'cycles.csv').open('w') as f:
            writer=csv.DictWriter(f,fieldnames=['round','min_support_N','peak_swing_N','peak_N']);writer.writeheader();writer.writerows(cycles)
        extra=dict(support_false_ready_samples=support_false,
                   wrist_walk_height_minmax_mm=(np.array([a['wrist'][walk,1].min(),a['wrist'][walk,1].max()])*1000).tolist() if walk.any() else None,
                   trace_sha256=hashlib.sha256((folder/'trace.npz').read_bytes()).hexdigest())
        (folder/'audit.json').write_text(json.dumps(extra,indent=2)+'\n')
        keys=['completed_rounds','terminal','reason','duration_s','walk_duration_s','all_lost_s','support_missing_s','support_weak_s','sustained_support_missing_s','substep_support_missing_s','drag_s','peak_N','shift_mm','final_hold_min_N']
        rows.append(dict(condition=folder.name,**{k:r[k] for k in keys},support_false_ready_samples=support_false))
    fields=list(rows[0])
    with (root/'comparison.csv').open('w') as f:
        writer=csv.DictWriter(f,fieldnames=fields);writer.writeheader();writer.writerows(rows)
    if (root/'nominal/trace.npz').is_file() and (root/'zero_audit/trace.npz').is_file():
        a=np.load(root/'nominal/trace.npz');b=np.load(root/'zero_audit/trace.npz')
        keys=('qpos','qvel','ctrl','wrist','goal','estimate','phase','round','half','ready')
        comparison={k:bool(np.array_equal(a[k],b[k])) for k in keys}
        if not all(comparison.values()):raise AssertionError(comparison)
        (root/'no_force_input_verification.json').write_text(json.dumps(comparison,indent=2)+'\n')
    print(json.dumps(rows,indent=2))


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('root',type=Path)
    review(p.parse_args().root)
