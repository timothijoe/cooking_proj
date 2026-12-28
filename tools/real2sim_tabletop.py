"""Offline reconstruction of the 2026-12-28 16:17 tabletop. All fits in mm.

From the repository root, with the project OpenCV and SciPy dependencies:
    MUJOCO_GL=egl PYTHONPATH=local/runtime/real2sim_deps:local/runtime/learning/food_v2_deps \
        .venv/bin/python -m tools.real2sim_tabletop

Uses recorded snapshots only. Image annotations and object priors are specific
to this session. Re-running replaces this experiment's generated outputs.
"""
import json
import xml.etree.ElementTree as ET
from pathlib import Path

import cv2 as cv
import mujoco as mj
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parents[1]
LOCAL = ROOT / "local"
SOURCE = LOCAL / "research/recordings/camera-preview/session_20261228-161720"
OUT = LOCAL / "research/experiments/real2sim_tabletop_v1"
CAL = LOCAL / "essential/core/calibration/cameras/calib_261225/parameters.json"
cams = list(json.loads(CAL.read_text())["cameras"][f"Cam{i}"] for i in range(1, 6))
R = np.array([c["R"] for c in cams])
t = np.array([c["t"] for c in cams])
C = -np.einsum("nji,nj->ni", R, t)

# Raw D2 left, right and independent D455 annotations. Corners are extrapolated
# through radii. The two pads and the board are separately oriented rectangles.
marks = np.array([
    [1305,348,1251,418,829,222], [1501,304,1450,373,971,191],
    [1670,267,1620,336,1095,163], [1509,136,1472,205,983,72],
    [1009,68,976,138,619,27], [1360,34,1328,104,882,0],
    [1432,211,1389,281,924,124], [1044,253,999,323,644,159],
    [874,322,809,392,510,205], [1201,284,1138,354,747,176],
    [1273,571,1197,641,785,379], [894,612,805,682,518,409],
],float).reshape(-1,3,2)


def optics(i):
    k = cams[i]["intrinsics"]
    mat = np.array([[k["fx"],0,k["cx"]],[0,k["fy"],k["cy"]],[0,0,1.]])
    order = "k1 k2 k3 k4" if i < 2 else "k1 k2 p1 p2 k3"
    return mat, np.array([k[key] for key in order.split()])


def rays(i, xy):
    fn = cv.fisheye.undistortPoints if i < 2 else cv.undistortPoints
    return fn(np.ascontiguousarray(xy, float).reshape(-1,1,2),*optics(i)).reshape(-1,2)


def project(i, points):
    fn = cv.fisheye.projectPoints if i < 2 else cv.projectPoints
    xyz = (points @ R[i].T + t[i]).reshape(-1,1,3)
    return fn(xyz, np.zeros(3), np.zeros(3), *optics(i))[0].reshape(-1,2)


def stereo(i, left, right):
    j = i+1
    a,b = rays(i,left), rays(j,right)
    proj = np.concatenate((R,t[:,:,None]),axis=2)
    h = cv.triangulatePoints(proj[i],proj[j],a.T,b.T)
    xyz = (h[:3]/h[3]).T
    err = []
    for k, obs in [(i,a),(j,b)]:
        q = xyz @ R[k].T + t[k]
        e = np.linalg.norm(q[:,:2]/q[:,2:]-obs,axis=1)*optics(k)[0][0,0]
        err.append(np.where(q[:,2]>0,e,np.inf))
    return xyz, np.maximum(*err)


def matches(i):
    sift = cv.SIFT_create(nfeatures=4500)
    (a,x),(b,y) = [sift.detectAndCompute(cv.imread(str(SOURCE/f"Cam{j}.jpg"),0),None)
                   for j in (i+1,i+2)]
    good = [p for p,q in cv.BFMatcher().knnMatch(x,y,k=2) if p.distance < .72*q.distance]
    uv = np.array([[a[p.queryIdx].pt,b[p.trainIdx].pt] for p in good])
    xyz, err = stereo(i,*uv.transpose(1,0,2))
    return uv,xyz,err


def unit(v):
    return v / np.linalg.norm(v)


def rot(angle):
    return Rotation.from_euler("z",angle).as_matrix()


def corners(size):
    return np.array([[-1,1],[1,1],[1,-1],[-1,-1]]) * size / 2


def layout(x):
    board_xy = x[6:8] + corners(x[8:10])
    pad_xy = corners(x[11:13]) @ rot(x[14])[:2,:2].T
    return np.vstack((np.c_[x[15:].reshape(4,2),np.zeros(4)],
                      np.c_[board_xy,np.full(4,x[10])],
                      np.c_[pad_xy,np.full(4,x[13])]))


def fit_table():
    pts, _ = stereo(0,marks[:,0],marks[:,1])
    a,b,c,d = pts[4:8]
    u = unit(b-a+c-d)
    w = unit(np.cross(u,a-d+b-c))
    frame = np.stack((u,np.cross(w,u),w),axis=1)
    origin = pts[[9,11]].mean(0)-w*60
    seed = np.r_[origin,Rotation.from_matrix(frame).as_rotvec(),
                 ((pts[4:8].mean(0)-origin) @ frame)[:2],380,235,10,
                 280,260,60,0,((pts[:4]-origin)@frame)[:,:2].ravel()]
    obs = marks
    def residual(x):
        world = layout(x) @ Rotation.from_rotvec(x[3:6]).as_matrix().T + x[:3]
        err = np.stack([project(i,world)-obs[:,i] for i in (0,1)])
        # The arm hides the near right pad corner.
        err /= np.array([1]*4+[2]*4+[2,2,35,2])[None,:,None]
        return np.r_[err.ravel(),(x[10]-10)/5,(x[13]-60)/25]
    fit = least_squares(residual,seed,loss="soft_l1")
    assert fit.success
    x = fit.x
    return x, Rotation.from_rotvec(x[3:6]).as_matrix()


def at_height(i,px,z,x,frame):
    dirs = np.c_[rays(i,px),np.ones(len(px))] @ R[i] @ frame
    eye = (C[i]-x[:3])@frame
    return eye + dirs*((z-eye[2])/dirs[:,2:])


def skin(pose=None):
    from cooking.fastcut.retarget import NativeHand
    data = {}
    hand = NativeHand(True, data)
    key = hand.key + "_"
    q = json.loads((LOCAL/"baseline/wuji_right_v1/pose.json").read_text())["q_rad"]
    hand.d.qpos[:] = q if pose is None else pose
    mj.mj_forward(hand.m, hand.d)
    bind = data[key+"bind"]
    current = hand.pose(np.eye(3),np.zeros(3))
    delta = current[:,:,:3] @ bind[:,:,:3].transpose(0,2,1)
    offset = current[:,:,3] - np.einsum("bij,bj->bi",delta,bind[:,:,3])
    parts = {}
    for name in data[key+"parts"]:
        pref = key+name+"_"
        ids, weights = data[pref+"ids"], data[pref+"weights"]
        xyz = data[pref+"v"]
        pos = np.zeros_like(xyz,dtype=float)
        for idx, w in zip(ids.T,weights.T):
            pos += (np.einsum("bij,bj->bi",delta[idx],xyz)+offset[idx])*w[:,None]
        parts[name] = (pos*1000, data[pref+"f"].reshape(-1,3))
    return parts


# Alternate a rigid silhouette fit with a regularized fingertip fit.
PALM = np.array([[0,0,1],[-1,0,0],[0,-1,0.]])
def hand_rot(q):
    return Rotation.from_rotvec(q[3:]).as_matrix() @ PALM


def fit_digits(parts, x, frame, q, previous, obs=None):
    from cooking.fastcut.retarget import NativeHand
    hand = NativeHand(True,{})
    m,d = hand.m,hand.d
    home = np.array(json.loads((LOCAL/"baseline/wuji_right_v1/pose.json").read_text())["q_rad"])
    d.qpos[:] = home if previous is None else previous
    mj.mj_forward(m,d)
    bones = [m.body(n.removesuffix("_nail_cap")).id for n in parts if n.endswith("_nail_cap")]
    centers = np.stack([v.mean(0) for k,(v,f) in parts.items() if k.endswith("_nail_cap")])
    local = np.einsum("ni,nij->nj",centers-d.xpos[bones]*1000,d.xmat[bones].reshape(-1,3,3))
    # The index nail is occluded. Give it less weight than the visible caps.
    if obs is None:
        obs = np.array([[[862,565],[675,409],[653,337],[689,228],[789,138]],
                        [[630,680],[454,531],[446,458],[477,350],[580,258]]])
    def loss(v):
        d.qpos[:] = v
        mj.mj_kinematics(m,d)
        pos = d.xpos[bones]*1000+np.einsum("nj,nij->ni",local,d.xmat[bones].reshape(-1,3,3))
        xyz = (pos@hand_rot(q).T+q[:3])@frame.T+x[:3]
        err = np.stack([project(i,xyz) for i in (2,3)])-obs
        return np.r_[(err/np.array([10,22,10,10,10])[None,:,None]).ravel(),(v-home)/.13]
    return least_squares(loss,d.qpos.copy(),bounds=m.jnt_range.T).x


def fit_hand(parts, x, frame, initial=None, *, source=SOURCE, regions=None, seed=None,
             prior_scale=None):
    from scipy.spatial import cKDTree
    views = []
    sample = np.vstack([v[::18] for name,(v,_) in parts.items() if name != "r_mount"])
    if regions is None:
        regions = [(875,290,1158,535),(797,349,1043,594),
                   (605,45,1390,685),(401,164,1136,787)]
    for i,(l,b,r,h) in enumerate(regions):
        img = cv.imread(str(source/f"Cam{i+1}.jpg"),0)
        mask = (img[b:h,l:r]<85).astype("uint8")
        cnt = max(cv.findContours(mask,cv.RETR_EXTERNAL,cv.CHAIN_APPROX_NONE)[0],key=cv.contourArea)
        pts = cnt[:,0].astype(float)+[l,b]
        pts = pts[pts[:,0]<r-(28 if i<2 else 64)]
        views.append(pts[::max(1,len(pts)//300)])
    if seed is None:
        seed = np.array([56.,-26.,166.,0.,-.12,-.29])
    if prior_scale is None:
        prior_scale = [2,2,2,.02,.02,.02]
    q = seed.copy() if initial is None else initial
    for _ in range(16):
        pairs = []
        for i,obs in enumerate(views):
            uv = project(i,(sample@hand_rot(q).T + q[:3])@frame.T+x[:3])
            # Discrete outer silhouette, excluding the cable and wrist.
            scale = 1 if i<2 else 3
            mask = np.zeros((1100,1920),np.uint8)
            ip = np.rint(uv).astype(int)
            ip = ip[(ip[:,0]>=0)&(ip[:,0]<1920)&(ip[:,1]>=0)&(ip[:,1]<1080)]
            mask[ip[:,1],ip[:,0]] = 1
            radius = 3*scale
            mask = cv.morphologyEx(mask,cv.MORPH_CLOSE,np.ones((2*radius+1,)*2,np.uint8))
            contour = max(cv.findContours(mask,cv.RETR_EXTERNAL,cv.CHAIN_APPROX_NONE)[0],key=cv.contourArea)
            ids = cKDTree(uv).query(contour[:,0])[1]
            match = ids[cKDTree(uv[ids]).query(obs)[1]]
            pairs.append((sample[match],obs,scale))
        def loss(v):
            res = [(project(i,(s@hand_rot(v).T+v[:3])@frame.T+x[:3])-obs).ravel()/scale
                   for i,(s,obs,scale) in enumerate(pairs)]
            return np.concatenate(res+[(v-seed)/prior_scale])
        q = least_squares(loss,q,loss="soft_l1",f_scale=4).x
    return q


def arm_placement(q,x,frame,targets=(((1697,601),(1287,400)),((1590,672),(1174,470)))):
    from cooking.cutting.setup750 import KIT
    m = mj.MjModel.from_xml_path(str(KIT/"arms/right/mjcf/arm.xml"))
    d = mj.MjData(m)
    def fk(j):
        d.qpos[-4:] = j
        mj.mj_forward(m,d)
        tcp = d.body("TCP_Link_R")
        mat = hand_rot(q) @ rot(np.pi/2) @ np.diag([1,-1,-1]) @ tcp.xmat.reshape(3,3).T
        trans = q[:3] - mat @ tcp.xpos * 1000
        return mat,trans
    def residual(j):
        mat,trans = fk(j)
        shoulder,elbow,wrist = d.xpos[[2,5,7]] @ mat.T*1000+trans
        xyz = np.stack([elbow,wrist]) @ frame.T+x[:3]
        return np.r_[(project(0,xyz)-targets[0]).ravel()/14,
                     (project(1,xyz)-targets[1]).ravel()/14,
                     (shoulder-[188,-460,410])/65,(elbow[2]-200)/65,j[2:]]
    guesses = [[-1.5,a,b,c] for a in (-2,0,2) for b in (-.5,.5) for c in (-1.,1.)]
    best = min((least_squares(residual,j,bounds=m.jnt_range[-4:].T) for j in guesses),key=lambda f:f.cost)
    mat,trans = fk(best.x)
    print("Wrist fit",q,"arm angles",best.x,"arm landmarks",d.xpos[[2,5,7]]@mat.T*1000+trans)
    for i in range(m.ngeom):
        if m.geom(i).name.endswith("_visual") and m.geom_bodyid[i]>=3:
            mesh = m.mesh(m.geom_dataid[i])
            start = mesh.vertadr[0]
            v = m.mesh_vert[start:start+mesh.vertnum[0]] @ d.geom_xmat[i].reshape(3,3).T+d.geom_xpos[i]
            start = mesh.faceadr[0]
            yield mesh.name,v @ mat.T*1000+trans,m.mesh_face[start:start+mesh.facenum[0]]


def nums(v):
    return " ".join(f"{u:.10g}" for u in v)


def stl(path,v,f):
    tri = v[f]*.001
    a,b,c = tri.transpose(1,0,2)
    n = np.cross(b-a,c-a)
    length = np.linalg.norm(n,axis=1)
    keep = length>1e-13
    buf = np.zeros(keep.sum(),dtype=[("n","<3f4"),("v","<9f4"),("attr","<u2")])
    buf["v"] = tri[keep].reshape(-1,9)
    buf["n"] = n[keep]/length[keep,None]
    path.write_bytes(bytes(80)+len(buf).to_bytes(4,"little")+buf.tobytes())


def slab(size,r):
    # Rounded box in millimetres, centred on the local origin.
    w,h,d = np.array(size)/2
    a = np.linspace(0,np.pi/2,9)
    xy = np.stack([w-r+r*np.cos(a),h-r+r*np.sin(a)],axis=1)
    xy = np.vstack([xy,xy[::-1]*[-1,1],-xy,xy[::-1]*[1,-1]])
    n = len(xy)
    v = np.vstack([np.c_[xy,np.full(n,z)] for z in (-d,d)])
    f = []
    for i in range(n):
        j = (i+1)%n
        f.extend([[i,j,j+n],[i,j+n,i+n]])
        if 0<i<n-1:
            f.extend([[0,j,i],[n,n+i,n+j]])
    return v,np.array(f)


def build(x,frame,parts,q,*,out=OUT,objects=None,arm_targets=None):
    meshes = out/"meshes"
    meshes.mkdir(exist_ok=True,parents=True)
    root = ET.Element("mujoco",model="Tabletop optical reconstruction v1")
    sub = ET.SubElement
    sub(root,"compiler",meshdir="meshes",angle="radian")
    vis = sub(root,"visual")
    sub(vis,"global",offwidth="1920",offheight="1080")
    sub(vis,"map",znear=".005",zfar="8",shadowscale=".28")
    sub(vis,"quality",shadowsize="4096",offsamples="4")
    sub(vis,"headlight",ambient=".43 .44 .45",diffuse=".21 .21 .21",specular=".04 .04 .04")
    sub(sub(root,"default"),"geom",contype="0",conaffinity="0",density="0")
    assets = sub(root,"asset")
    world = sub(root,"worldbody")
    sub(world,"light",pos="-.1 .17 1.5",dir=".1 -.15 -1",type="spot",
        cutoff="43",exponent="1",attenuation="1 0 0",
        diffuse=".12 .12 .12",specular=".09 .09 .09")
    sub(world,"light",pos=".3 -.4 1.8",dir="-.3 .5 -1",type="directional",
        castshadow="false",diffuse=".25 .25 .24",specular=".16 .16 .16")
    def mesh(name,v,f,color):
        if len(f)>195000:
            for idx, faces in enumerate(np.array_split(f,(len(f)+194999)//195000)):
                mesh(f"{name}_{idx}",v,faces,color)
            return
        stl(meshes/(name+".stl"),v,f)
        sub(assets,"mesh",name=name,file=name+".stl",inertia="shell")
        sub(world,"geom",type="mesh",name=name,mesh=name,rgba=color+" 1")
    def rounded(name,center,size,r,color,angle=0.):
        v,f = slab(size,r)
        mesh(name,v@rot(angle).T+center,f,color)
    def box(name,center,size,color):
        sub(world,"geom",type="box",name=name,pos=nums(np.array(center)*.001),
            size=nums(np.array(size)*.0005),rgba=color+" 1")
    box("floor",[0,0,-810],[5800,5500,20],".17 .18 .16")
    rounded("desk",[33,158,-13],[1680,710,26],21,".75 .78 .78")
    for i,pos in enumerate(layout(x)[:4]):
        rounded(f"label{i}",pos+[0,0,.15],[25,15,.3],2,".57 .16 .12")
        rounded(f"inset{i}",pos+[0,0,.34],[22,12,.15],2,".88 .82 .74")
    if objects is None:
        original_objects(x,rounded)
    else:
        objects(root,rounded,mesh)
    arm_args = {} if arm_targets is None else {"targets":arm_targets}
    for name,(v,f) in parts.items():
        color = ".102 .119 .124" if name.startswith("Wuji") else (
            ".11 .12 .13" if name=="r_mount" else ".43 .45 .46")
        mesh(name,v@hand_rot(q).T+q[:3],f,color)
    for name,v,f in arm_placement(q,x,frame,**arm_args):
        mesh(name,v,f,".86 .89 .91" if name!="Link7_R" else ".64 .68 .7")
    for i in range(5):
        k,_ = optics(i)
        orient = frame.T@R[i].T
        res = np.array([1920,1080] if i<4 else [1280,720])
        sub(world,"camera",name=f"Cam{i+1}",pos=nums((C[i]-x[:3])@frame*.001),
            xyaxes=nums(np.r_[orient[:,0],-orient[:,1]]),resolution=nums(res),
            sensorsize="1 1",focalpixel=nums([k[0,0],k[1,1]]),
            principalpixel=nums(res/2-k[:2,2]))
    tree = ET.ElementTree(root)
    ET.indent(tree)
    tree.write(out/"station.xml")


def original_objects(x,rounded):
    height = x[13]
    for i in range(2):
        rounded("foam"+str(i),[0,0,height*(.25+.5*i)],
                [x[11]-10*(1-i),x[12]-10*(1-i),height/2],5,".91 .93 .92",x[14])
    bx,by,bw,bh,bz = x[6:11]
    rounded("board_rim",[bx,by,bz/2],[bw,bh,bz],26,".22 .24 .24")
    rounded("board",[bx-9,by,bz],[bw-37,bh-9,1.4],24,".84 .76 .62")
    rounded("board_slot_rim",[bx+bw/2-34,by,bz+1],[39,155,1],18,".26 .26 .25")
    rounded("board_slot_inset",[bx+bw/2-34,by,bz+1.6],[27,142,.6],13,".76 .78 .78")
    # Blade and handle are separate visual proxies. The handle sits above the board.
    rounded("blade",[265,383,bz+4],[91,187,5],5,".48 .52 .55",.087)
    rounded("edge",[222,387,bz+4.1],[5,177,5.2],2,".75 .78 .79",.087)
    rounded("tang",[293,258,bz+12],[32,130,12],4,".48 .48 .47",.087)
    rounded("grip",[293,258,bz+20],[32,130,14],5,".42 .18 .064",.087)


def render(x,frame,*,source=SOURCE,out=OUT,soft_light_samples=1):
    m = mj.MjModel.from_xml_path(str(out/"station.xml"))
    d = mj.MjData(m)
    mj.mj_forward(m,d)
    assert m.ncam==5 and m.nu==m.njnt==0 and not m.geom_contype.any()
    report = {}
    with mj.Renderer(m,540,960) as ren:
        for i in range(5):
            key = f"Cam{i+1}"
            orient = d.cam_xmat[i].reshape(3,3) @ np.diag([1,-1,-1])
            assert np.allclose(frame @ orient,R[i].T,atol=1e-6)
            assert np.allclose(d.cam_xpos[i]*1000,(C[i]-x[:3])@frame)
            ren.update_scene(d,camera=key)
            cam = ren.scene.camera[0]
            scale = 540/(cam.frustum_top-cam.frustum_bottom)
            f = cam.frustum_near*scale
            pin = np.array([[f,0,480-cam.frustum_center*scale],[0,f,cam.frustum_top*scale],[0,0,1]])
            if soft_light_samples == 1:
                sim = ren.render()[:,:,::-1].copy()
            else:
                # Integrate a circular softbox in the static scene. Keep the
                # camera and object transforms unchanged across all samples.
                origin = m.light_pos[0].copy()
                total = np.zeros((540,960,3),np.float32)
                for k in range(soft_light_samples):
                    angle = np.pi*(3-np.sqrt(5))*k
                    radius = .52*np.sqrt((k+.5)/soft_light_samples)
                    m.light_pos[0] = origin+radius*np.array([np.cos(angle),np.sin(angle),0])
                    m.light_dir[0] = -unit(m.light_pos[0])
                    mj.mj_forward(m,d)
                    ren.update_scene(d,camera=key)
                    total += ren.render()[:,:,::-1]
                m.light_pos[0] = origin
                sim = np.rint(total/soft_light_samples).astype(np.uint8)
            assert sim.std()>5
            im = cv.imread(str(source/(key+".jpg")))
            fn = cv.fisheye.initUndistortRectifyMap if i<2 else cv.initUndistortRectifyMap
            real = cv.remap(im,*fn(*optics(i),np.eye(3),pin,(960,540),cv.CV_32FC1),cv.INTER_LINEAR)
            for label,img in [("real",real),("sim",sim)]:
                assert cv.imwrite(str(out/f"{key}_{label}.jpg"),img,[cv.IMWRITE_JPEG_QUALITY,93])
            report[key] = dict(center_m=d.cam_xpos[i].tolist(),camera_to_world=orient.tolist(),
                               pinhole=pin.tolist())
    return report


def evaluate(x,frame,q,angles,parts,cameras):
    stereo_report = {}
    for i,label in [(0,"D2"),(2,"D1")]:
        uv,_,err = matches(i)
        stereo_report[label] = dict(ratio_test_matches=len(uv),under_one_px=int(sum(err<1)),
                                    median_normalized_error_times_fx_px=float(np.median(err)))
    # D455 is never used to estimate dimensions or poses. Exclude the clipped
    # board corner and the pad corner partly hidden by the forearm.
    pred = project(4,layout(x)@frame.T+x[:3])
    idx = [0,1,2,3,4,6,7,8,9,11]
    errors = np.linalg.norm(pred[idx]-marks[idx,2],axis=1)
    holdout = dict(camera="Cam5",raw_resolution=[1280,720],indices=idx,
                   annotated_px=marks[idx,2].tolist(),projected_px=pred[idx].tolist(),
                   mean_px=float(errors.mean()),median_px=float(np.median(errors)),max_px=float(errors.max()))
    for cam in cameras.values():
        cam["depression_deg"] = float(np.degrees(np.arcsin(-cam["camera_to_world"][2][2])))
    points = np.vstack([v for v,_ in parts.values()])@hand_rot(q).T+q[:3]
    report = dict(source=str(SOURCE.relative_to(ROOT)),calibration=str(CAL.relative_to(ROOT)),
        capture="D2 left/right, D1 left/right, D455 RGB in sequence. No cross-device sync.",
        assumptions=["Table extent and knife geometry approximated from images",
                     "Board thickness prior 10 mm, foam height prior 60 mm",
                     "Arm placement based on visible links; mount roll approximate",
                     "Wuji 2.2 finger pose fitted with prior local/baseline/wuji_right_v1/pose.json",
                     "Board handle recess is a visual inset. No cable or unrelated objects modelled."],
        scope="Static visual fit, assumed millimetres. No base registration, dynamics or hardware commands.",
        coordinate_frame="Origin on desk below pad centre, +X along long board edge, +Z up",
        world_to_reference=frame.tolist(),origin_in_reference_mm=x[:3].tolist(),
        board_center_xy_mm=x[6:8].tolist(),board_size_mm=x[8:11].tolist(),
        pad_size_mm=x[11:14].tolist(),pad_yaw_rad=float(x[14]),markers_mm=layout(x)[:4].tolist(),
        wrist_center_mm=q[:3].tolist(),mount_to_world=hand_rot(q).tolist(),finger_pose_rad=angles.tolist(),
        glove_min_z_above_pad_plane_mm=float(points[:,2].min()-x[13]),
        cameras=cameras,stereo=stereo_report,holdout=holdout)
    print(stereo_report,holdout,"apparent gap",report["glove_min_z_above_pad_plane_mm"])
    (OUT/"metrics.json").write_text(json.dumps(report,indent=2))


if __name__ == "__main__":
    x,frame = fit_table()
    parts = skin()
    q = fit_hand(parts,x,frame)
    angles = None
    for _ in range(2):
        angles = fit_digits(parts,x,frame,q,angles)
        parts = skin(angles)
        q = fit_hand(parts,x,frame,q)
    build(x,frame,parts,q)
    cameras = render(x,frame)
    evaluate(x,frame,q,angles,parts,cameras)
