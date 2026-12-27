"""Offline joint refinement, single rigid camera array and symmetric geometry."""
import json
import cv2
from functools import lru_cache
import mujoco as mj
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation
from real2sim_geometry_v6 import (out as base, keys, K, anchors, floor, socket,
                                 shoulder, rim, features as points_v6)

out = base.with_name("real2sim-joint-v7")
rig = json.loads((base/"rig.json").read_text())["cameras"]
C0 = np.array([rig[k]["center_m"] for k in keys])
A0 = np.array([rig[k]["camera_to_world"] for k in keys])
pivot = C0[:2].mean(0)
geom = json.loads((base/"geometry.json").read_text())
initial = np.r_[geom["mm"], 32., np.zeros(6)]

def pose(x):
    rot=Rotation.from_rotvec(np.deg2rad(x[-3:])).as_matrix()
    return (C0-pivot)@rot.T+pivot+x[-6:-3]/1000, rot@A0

def features(x,i):
    f=points_v6(x[:14],i)
    for pt in f[2]:
        pt[2]=1210+x[14]
    return f

def uv(pts,i,C,A):
    r=(np.array(pts)*.001-C[i])@A[i]@K[i].T
    assert (r[:,2]>0).all()
    return r[:,:2]/r[:,2:]

def errors(x,i):
    C,A=pose(x)
    near,feet,slot,lip=[uv(f,i,C,A) for f in features(x,i)]
    obs,edges=rim[i]
    return dict(near=near-anchors[i][1], feet=feet-floor[i][1],
                slot=slot-socket[i] if i in socket else np.empty((0,2)),
                lip=np.r_[lip[0,1]-obs,lip[1:,0]-edges if edges else []])

@lru_cache
def shoulder_samples():
    # Use fixed V6 surface points only as a local approximation. Re-render for scoring.
    m=mj.MjModel.from_xml_path(str(base/'station.xml'))
    d=mj.MjData(m)
    mj.mj_forward(m,d)
    pts=[]
    with mj.Renderer(m,540,960) as ren:
        ren.enable_depth_rendering()
        for i in (0,1):
            ren.update_scene(d,camera=keys[i])
            depth=ren.render()
            ids=cv2.imread(str(base/f'{keys[i]}-after-ids.png'),-1).astype(int)-1
            cols,ys=shoulder[i]
            rows=np.array([np.flatnonzero(np.isin(ids[:,u],[0,1,7,8]))[0] for u in cols])
            rays=np.c_[cols,rows,np.ones(len(rows))]@np.linalg.inv(K[i]).T@A0[i].T
            pts.append((C0[i]+rays*depth[rows+2,cols,None])*1000)
    return pts

def residual(x):
    C,A=pose(x)
    terms=[]
    for i in range(4):
        e=errors(x,i)
        terms.extend([e['near'].ravel()/4,e['slot'].ravel()/5,e['feet'].ravel()/4,e['lip']/6])
    for i,pts in enumerate(shoulder_samples()):
        terms.append((uv(pts,i,C,A)[:,1]-shoulder[i][1])/5)
    scale=[3,2,4,4,4,1.3,2,4,4,1.5,12,12,12,12,4,4,4,4,1,1,1]
    terms.append((x-initial)/scale)
    return np.concatenate(terms)

def solve():
    bounds=np.array([4,2,8,5,5,2,3,5,5,2,25,25,25,25,7,8,8,8,2,2,2])
    fit=least_squares(residual,initial,bounds=(initial-bounds,initial+bounds),
                      loss='soft_l1',f_scale=2,x_scale='jac')
    assert fit.success
    x=fit.x
    assert x[7]-x[8]>7.2 and x[9]+3.6<16 and x[0]+12.5<x[3] and x[1]+12.5<x[4]
    return x

if __name__=="__main__":
    x=solve()
    print(x, x-initial)
    out.mkdir(exist_ok=True)
    C,A=pose(x)
    alignment=dict(views={k:dict(after=dict(center_m=C[i].tolist(),camera_to_world=A[i].tolist())) for i,k in enumerate(keys)},
                   pivot_m=pivot.tolist(),delta_mm=x[-6:-3].tolist(),rotvec_deg=x[-3:].tolist())
    (out/'alignment.json').write_text(json.dumps(alignment,indent=2))
    (out/'geometry.json').write_text(json.dumps(dict(geom,mm=x[:14].tolist(),baseline_mm=initial[:14].tolist(),socket_top_mm=x[14]),indent=2))
    (out/'pose.json').write_bytes((base/'pose.json').read_bytes())
