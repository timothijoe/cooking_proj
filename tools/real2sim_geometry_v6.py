"""Offline fit for the 20261227-200033 frames. Run from project root after V5 verification."""
import json
from pathlib import Path

import numpy as np
from scipy.optimize import least_squares

p = Path("local/research/experiments/real2sim-column-v5")
out = p.with_name("real2sim-geometry-v6")
out.mkdir(exist_ok=True)
source = Path("local/research/recordings/camera-preview/session_20261227-200033")
base=p.with_name("real2sim-align-v5")
cams = json.loads((base/"rig.json").read_text())["cameras"]
views = json.loads((p/"verification.json").read_text())["views"]
keys = [f"Cam{i}" for i in range(1,6)]
C = np.array([cams[k]["center_m"] for k in keys])
A = np.array([cams[k]["camera_to_world"] for k in keys])
K = np.array([views[k]["pinhole"] for k in keys])
K[:,:2] *= np.array([.5,.5,.5,.5,.75])[:,None,None]

# Manually picked on rectified frames at 960 x 540. Approximate V5 surface points, metres.
caps = [[.033,y,1.084] for y in (.035,-.035)]
bridge = [[.060,y,1.165] for y in (.040,-.040)]
feet = [[.265,y,.078] for y in (.24,-.24)]
anchors = [
    (caps+bridge, [[521,289],[611,289],[524,294],[678,294]]),
    (caps+bridge, [[380,325],[469,324],[310,326],[470,326]]),
    (caps, [[475,445],[752,445]]), (caps, [[200,504],[486,495]]),
    (bridge, [[356,239],[534,237]])]
floor = [(feet, [[370,39],[630,43]]), (feet, [[364,75],[625,78]]),
         ([[-.265,.24,.078]], [[145,426]]), ([[-.265,-.24,.078]], [[825,483]]),
         (feet, [[324,34],[610,34]])]
shoulder = {0: ([375,410,455,490,795,830,870],[342,341,341,342,339,339,341]),
            1: ([115,160,206,552,590,620],[375,374,374,372,372,374]),
            4: ([155,200,250,650,690,735],[290,288,288,282,282,283])}

screws = [[x,y,1.242] for x in (.043,.025) for y in (.009,-.009)]
socket = {0:[[641,429],[701,429],[643,457],[696,457]],
          1:[[285,461],[343,461],[289,490],[345,490]],
          4:[[397,346],[464,346],[400,382],[466,382]]}

# Millimetres. Use the V5 camera poses throughout. z of the foot adjusters is assumed.
initial=np.array([33.,35.,1084.,56.,61.,60.,45.,43.,25.,9.,265.,265.,240.,240.])
rim=[(261,[]),(294,[]),(360,[375,831]),(415,[124,586]),(229,[])]
# The slit midpoint lies about 5 mm inside the outer front edge.
def features(v,i):
    x,y,z,dx,dy,b,h,u,w,r,front,rear,fw,rw=v
    post=[[x,y,z],[x,-y,z]]
    seat=[[b,40,1210-h],[b,-40,1210-h]]
    feet=[[front,fw,78],[front,-fw,78]] if i in (0,1,4) else [[-rear,rw if i==2 else -rw,78]]
    slot=[[a,t,1242] for a in (u,w) for t in (r,-r)]
    lip=[[dx-5,0,z-25],[x,dy,z-25],[x,-dy,z-25]]
    return [(post+seat if i<2 else post if i<4 else seat),feet,slot,lip]

def project(v,i):
    def uv(x):
        rays=(np.array(x)/1000-C[i])@A[i]@K[i].T
        return rays[:,:2]/rays[:,2:]
    return [uv(f) for f in features(v,i)]

def errors(v,i):
    near,feet,slot,lip=project(v,i)
    obs,edges=rim[i]
    return dict(near=near-anchors[i][1],feet=feet-floor[i][1],
                slot=slot-socket[i] if i in socket else np.empty((0,2)),
                lip=np.r_[lip[0,1]-obs,lip[1:,0]-edges if edges else []])

def residual(v):
    res=[]
    for i in range(4):
        e=errors(v,i)
        res.extend([e['near'].ravel()/4,e['slot'].ravel()/5,e['feet'].ravel()/4,e['lip']/6])
    res.append((v-initial)/[4,5,7,7,8,1.5,2,5,5,2,200,200,200,200])
    return np.concatenate(res)
def fit_geometry():
    result = least_squares(residual,initial,loss='soft_l1',f_scale=2)
    assert result.success
    return result.x

if __name__ == '__main__':
    v=fit_geometry()
    names="bolt_x bolt_half_pitch bolt_top column_half_x column_half_y saddle_half_depth saddle_drop front_row rear_row socket_half_pitch foot_front foot_rear foot_front_half_pitch foot_rear_half_pitch".split()
    (out/'geometry.json').write_text(json.dumps(dict(names=names,mm=v.tolist(),baseline_mm=initial.tolist(),training=keys[:4],holdout='Cam5'),indent=2))
    (out/'alignment.json').write_bytes((base/'metrics.json').read_bytes())
    (out/'pose.json').write_bytes((p/'pose.json').read_bytes())
