"""2026-12-28 18:09 tabletop. Offline five-camera visual fit in mm.

MUJOCO_GL=egl PYTHONPATH=local/runtime/real2sim_deps:local/runtime/learning/food_v2_deps \
    .venv/bin/python -m tools.real2sim_tabletop_v2
"""
import json
import shutil
import xml.etree.ElementTree as ET

import cv2 as cv
import mujoco as mj
import numpy as np
from scipy.optimize import least_squares

from cooking.glove_visuals import glb
from tools import real2sim_tabletop as base

SOURCE = base.SOURCE.parent / "session_20261228-180927"
OUT = base.OUT.parent / "real2sim_tabletop_v2"
PLANE = base.OUT.parent / "real2sim_table_marker/session_20261228-164150/plane.json"
LIB = base.LOCAL / "essential/extended/meshes"

# Approximate visible intersections of straight edges in RAW images, ordered
# far left, far right, near right, near left. No D455 data in the fit.
TOP = {
    0: [[852,326],[1184,284],[1254,571],[879,617]],
    1: [[790,394],[1121,354],[1173,642],[792,688]],
    2: [[514,110],None,[1738,858],[574,1006]],
    3: [[338,234],[1364,87],[1549,951],None],
}
LOWER = {
    0: [[852,306],[1167,280],None,None],
    1: [[793,374],[1108,350],None,None],
    2: [[514,36],None,None,None],
    3: [[350,157],[1330,68],None,None],
}
SMALL = {
    0: [[1080,391],None,None,[1082,474]],
    1: [[998,461],None,None,[999,544]],
    2: [[1200,311],None,None,[1210,570]],
    3: [[997,416],None,None,[1002,676]],
}


def reference():
    # Keep the AprilTag plane, not its former XY position. The marker is now
    # occluded. Check for head movement on stationary background features.
    plane = json.loads(PLANE.read_text())["plane"]
    n = np.array(plane["normal_toward_cameras"])
    x, old = base.fit_table()
    y = base.unit(np.cross(n, old[:,0]))
    frame = np.column_stack([np.cross(y,n), y, n])
    x[:3] -= n * np.dot(x[:3]-plane["origin_mm"], n)
    x[15:] = base.at_height(0,base.marks[:4,0],0,x,frame)[:,:2].ravel()
    shifts = []
    for i in (1,2,5):
        old_img, new_img = [cv.imread(str(path/f"Cam{i}.jpg"),0) for path in
                            (SOURCE.parent/PLANE.parent.name, SOURCE)]
        pts = cv.goodFeaturesToTrack(old_img,300,.01,15)
        nxt,ok,err = cv.calcOpticalFlowPyrLK(old_img,new_img,pts,None)
        mask = (ok.ravel()>0) & (err.ravel()<5)
        if mask.sum()<20:
            raise ValueError("Not enough stationary reference features")
        shifts.append(float(np.median(np.linalg.norm(nxt-pts,axis=2)[mask])))
    if max(shifts)>2:
        raise ValueError("Recheck the desk plane before reusing camera calibration")
    return x,frame,shifts


def rectangle(q, size, height):
    xy = base.corners(size) @ base.rot(q[2])[:2,:2].T + q[:2]
    return np.c_[xy,np.full(4,height)]


def fit_rectangle(x,frame,seed,obs,size,height):
    def loss(q):
        points = rectangle(q,size,height) @ frame.T + x[:3]
        residuals = []
        for i,uv in obs.items():
            ids = [j for j,pt in enumerate(uv) if pt is not None]
            error = base.project(i,points[ids]) - np.array([uv[j] for j in ids])
            residuals.extend(error.ravel()/(3 if i>=2 else 1))
        return residuals
    fit = least_squares(loss,seed,loss="soft_l1",f_scale=3)
    assert fit.success
    return fit.x


def hand(x,frame):
    # Wrist initialized from the flange in D2. Cam3 cuts off the wrist.
    regions = [(1080,306,1398,540),(994,372,1272,603),
               (1250,75,1920,725),(1042,174,1850,812)]
    seed = np.array([208.,-49.,178.,-.20,-.20,-.33])
    nails = np.array([[[1548,603],[1326,470],[1307,404],[1353,317],[1440,220]],
                      [[1316,699],[1109,573],[1099,511],[1145,418],[1246,320]]])
    q = angles = None
    parts = base.skin()
    for step in range(3):
        if step:
            angles = base.fit_digits(parts,x,frame,q,angles,nails)
            parts = base.skin(angles)
        q = base.fit_hand(parts,x,frame,q,source=SOURCE,regions=regions,seed=seed,
                          prior_scale=[.13,.13,.038,.01,.004,.005])
    return q,angles,parts


def add_mesh(root,name,q,z,turn,flipped,tint):
    mat = base.rot(q[2]+turn)
    if flipped:
        mat = mat @ np.diag([1.,-1.,-1.])
    geom = ET.SubElement(root.find("worldbody"),"geom",name=name,type="mesh",mesh=name,
                         pos=base.nums(np.r_[q[:2],z]/1000),
                         xyaxes=base.nums(np.r_[mat[:,0],mat[:,1]]))
    if name=="sponge":
        fname = name+"_mm.stl"
        shutil.copyfile(LIB/(name+"_v1")/fname,OUT/"meshes"/fname)
        ET.SubElement(root.find("asset"),"mesh",name=name,file=fname,
                      scale=".001 .001 .001",inertia="shell")
        geom.set("rgba",tint+" 1")
        return
    # Convert original GLB to MuJoCo OBJ, retaining the UV seams. Y up to Z up.
    doc,raw,get = glb(base.LOCAL/"essential/core/meshes"/(name+"_v1")/(name+".glb"))
    prim, = doc["meshes"][0]["primitives"]
    attrs = prim["attributes"]
    with (OUT/"meshes"/(name+".obj")).open("w") as obj:
        for a,b,c in get(attrs["POSITION"]):
            print("v",a,-c,b,file=obj)
        for u,v in get(attrs["TEXCOORD_0"]):
            print("vt",u,1-v,file=obj)
        for a,b,c in get(attrs["NORMAL"]):
            print("vn",a,-c,b,file=obj)
        for face in get(prim["indices"]).reshape(-1,3)+1:
            print("f",*(f"{j}/{j}/{j}" for j in face),file=obj)
    ET.SubElement(root.find("asset"),"mesh",name=name,file=name+".obj",inertia="shell")
    tex = doc["materials"][0]["pbrMetallicRoughness"]["baseColorTexture"]["index"]
    image = doc["images"][doc["textures"][tex]["source"]]
    view = doc["bufferViews"][image["bufferView"]]
    start = view.get("byteOffset",0)
    (OUT/(name+".png")).write_bytes(raw[start:start+view["byteLength"]])
    ET.SubElement(root.find("asset"),"texture",name=name,type="2d",file=name+".png")
    ET.SubElement(root.find("asset"),"material",name=name,texture=name,
                  specular="0.02",rgba=tint+" 1")
    geom.set("material",name)


def add_knife(mesh):
    # The blade now rests directly on the right side of the desk, edge right.
    doc,_,get = glb(LIB/"mesh_assets_v5/cleaver/cleaver.glb")
    colors = [".53 .55 .56",".73 .76 .78",".46 .46 .45",".40 .17 .06",
              ".46 .43 .39",".14 .15 .16",".20 .09 .04"]
    rot = base.rot(-1.961) @ np.diag([1,-1,-1])
    rot = rot @ base.Rotation.from_euler("y",.030).as_matrix()
    items = []
    for i,prim in enumerate(doc["meshes"][0]["primitives"]):
        v = (get(prim["attributes"]["POSITION"])*1000) @ rot.T
        f = get(prim["indices"]).reshape(-1,3)
        items.append((f"cleaver_{i}",v,f,colors[prim["material"]]))
    z = -min(v[:,2].min() for _,v,_,_ in items)
    for name,v,f,color in items:
        mesh(name,v+[532,370,z],f,color)


def objects(root,rounded,mesh,lower,top,small):
    root.set("model","Tabletop v2 - foam trays")
    root.find("worldbody/light").set("diffuse",".24 .24 .24")
    root.find("visual/headlight").set("ambient",".36 .37 .38")
    # No recessed cells visible along the exposed rear strip of the lower tray.
    add_mesh(root,"foam_grid",lower,24,-np.pi/2,True,".88 .93 .93")
    add_mesh(root,"foam_round_slots",top,62,np.pi/2,True,".92 .97 .97")
    add_mesh(root,"sponge",small,62,0,False,".97 .98 .98")
    add_knife(mesh)
    # Visible lead sampled along the wrist to the table edge, in desk coordinates.
    world = root.find("worldbody")
    wire = [[196,-70,174],[180,-96,173],[161,-139,129],[143,-173,91],
            [131,-196,21],[119,-206,6],[90,-213,-57],[63,-217,-77],[48,-219,-75]]
    for i,(a,b) in enumerate(zip(wire,wire[1:])):
        ET.SubElement(world,"geom",name=f"lead{i}",type="capsule",size=".0036",
                      fromto=base.nums(np.r_[a,b]/1000),rgba=".045 .046 .052 1")
    rounded("paper",[394,3,.21],[295,210,.4],2,".82 .84 .85",-.25)


def main():
    x,frame,shifts = reference()
    lower = fit_rectangle(x,frame,[-14,52,-.04],LOWER,[288.588,244.557],24)
    top = fit_rectangle(x,frame,[-14,7,.02],TOP,[280.508,248.917],62)
    small = fit_rectangle(x,frame,[63,-13,-.11],SMALL,[101.059,70.995],92.5)
    q,angles,parts = hand(x,frame)
    print("Poses (mm,rad)",lower,top,small)
    targets = (((1940,653),(1554,421)),((1820,722),(1436,490)))
    base.build(x,frame,parts,q,out=OUT,arm_targets=targets,
               objects=lambda *args: objects(*args,lower,top,small))
    cams = base.render(x,frame,source=SOURCE,out=OUT,soft_light_samples=16)
    # Three visible corners of the upper tray and two of the sponge in D455.
    points = np.vstack([rectangle(top,[280.508,248.917],62)[[0,2,3]],
                        rectangle(small,[101.059,70.995],92.5)[[0,3]]])
    obs = np.array([[498,210],[782,378],[509,417],[654,252],[655,311]])
    predicted = base.project(4,points@frame.T+x[:3])
    errors = np.linalg.norm(predicted-obs,axis=1)
    m = mj.MjModel.from_xml_path(str(OUT/"station.xml"))
    d = mj.MjData(m)
    mj.mj_forward(m,d)
    bounds = {}
    for name,expected in [("foam_grid",[0,24]),("foam_round_slots",[24,62]),
                          ("sponge",[62,92.5])]:
        idx = m.geom(name).id
        mesh = m.mesh(m.geom_dataid[idx])
        start = mesh.vertadr[0]
        v = m.mesh_vert[start:start+mesh.vertnum[0]]@d.geom_xmat[idx].reshape(3,3).T
        z = (v[:,2]+d.geom_xpos[idx,2])*1000
        bounds[name] = [float(z.min()),float(z.max())]
        assert np.allclose(bounds[name],expected,atol=.01)
    report = dict(session=SOURCE.name,plane=str(PLANE.relative_to(base.ROOT)),
                  background_shift_cam125_px=shifts,cameras=cams,
                  frame_to_reference=frame.tolist(),origin_mm=x[:3].tolist(),
                  lower_grid_xy_mm_yaw_rad=lower.tolist(),upper_round_xy_mm_yaw_rad=top.tolist(),
                  sponge_xy_mm_yaw_rad=small.tolist(),z_bounds_mm=bounds,
                  wrist_xyz_mm_rotvec_rad=q.tolist(),finger_pose_rad=angles.tolist(),
                  cam5_observed_px=obs.tolist(),cam5_projected_px=predicted.tolist(),
                  cam5_error_px=errors.tolist(),cam5_mean_px=float(errors.mean()),
                  limitations="Visual only. Same rig assumed. Lower tray fitted to far edge only. "
                              "Both grooved faces assumed down. No encoder feedback or deformation.")
    (OUT/"metrics.json").write_text(json.dumps(report,indent=2)+"\n")
    print("Cam5",predicted.round(1),errors.round(1),errors.mean(),bounds)


if __name__ == "__main__":
    main()
