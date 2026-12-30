"""Audit every camera timestamp against the stored observations, including missing groups."""
import argparse
import csv
import json
from datetime import datetime
from pathlib import Path

import mujoco as mj
import numpy as np

from cooking.sim2real.feedback import JOINTS, JointMirror


def check(folder, require_dual=False):
    meta = json.loads((folder/"capture.json").read_text())
    model = mj.MjModel.from_xml_path(meta["scene"])
    mirror = JointMirror(model)
    if mirror.indices != meta["bindings"]:
        raise ValueError("Different joint layout")
    with np.load(folder/"live.npz") as src:
        rad, devices, names = src["rad"], src["devices"], src["names"]
    observations, age = {k:{} for k in JOINTS}, {k:[] for k in JOINTS}
    with (folder/"feedback.jsonl").open() as f:
        for line in f:
            key, ns, serial, q = json.loads(line)
            observations[key][ns] = (serial, q)
    right_frames = {serial:ns for ns,(serial,_) in observations["B"].items()}
    if len(rad) != len(meta["times"]):
        raise ValueError("Camera data missing")
    with (folder/"angles_deg.csv").open("w") as stream:
        w = csv.writer(stream)
        w.writerow(["frame","cameras","host_time","host_ns"]+
                   [s+k for s in JOINTS for k in ("_source","_age_ms")]+list(names))
        for j, pair in enumerate(meta["times"]):
            for i, dev in enumerate(devices):
                t, used = pair[dev]["ns"], pair[dev]["used"]
                row=[j,"Cam1+2" if dev=="D2" else "Cam3+4",datetime.fromtimestamp(t/1e9).astimezone().isoformat(),t]
                for side, ids in mirror.indices.items():
                    if side in used:
                        s = used[side]
                        serial, angles = observations[side][s["ns"]]
                        gap = (t-s["ns"])/1e6
                        if serial != s["seq"] or gap != s["age_ms"] or not 0<=gap<=meta["max_age_ms"]:
                            raise ValueError("Invalid time or serial")
                        if side=="A" and meta.get("rt_stdin") and abs(right_frames[serial]-s["ns"])>50_000_000:
                            raise ValueError("A sample without matching B serial")
                        row.extend(["feedback",gap])
                        age[side].append(gap)
                    else:
                        angles = mirror.prior[ids]
                        row.extend(["prior",""])
                    np.testing.assert_array_equal(rad[j,i,ids],angles)
                w.writerow(row+list(np.degrees(rad[j,i])))
    counts = {k:len(v) for k,v in age.items()}
    result = dict(views=len(rad)*len(devices),used=counts,
                  median_ms={k:float(np.median(v)) for k,v in age.items() if v})
    (folder/"audit.json").write_text(json.dumps(result,indent=2))
    print(result)
    if require_dual and (counts["left"] or not all(counts[k] for k in ("A","B","right"))):
        raise ValueError("Missing validated A/B/right feedback or unexpected Wuji 1 changes")


if __name__=="__main__":
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument("folder",type=Path)
    cli.add_argument("--require-dual",action="store_true")
    args=cli.parse_args()
    check(args.folder,args.require_dual)
