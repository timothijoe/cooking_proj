"""Apply a saved visual registration to a copy of the 750 workcell MJCF.

T_parent_child maps child coordinates into the parent, with translation in mm.
No robot APIs or feedback readers. Camera and actuator definitions are preserved.
"""
from copy import deepcopy
import xml.etree.ElementTree as ET

import mujoco as mj
import numpy as np


def _matrix(value):
    T = np.asarray(value, dtype=float)
    if T.shape != (4, 4) or not np.isfinite(T).all():
        raise ValueError("Expected a finite 4x4 rigid transform")
    R = T[:3, :3]
    if not (np.allclose(R.T @ R, np.eye(3), atol=1e-7, rtol=0) and
            np.linalg.det(R) > 0 and np.allclose(T[3], [0, 0, 0, 1])):
        raise ValueError("Invalid rigid transform")
    return T


def _values(v):
    return " ".join(f"{x:.15g}" for x in v)


def _pose(T):
    quat = np.empty(4)
    mj.mju_mat2Quat(quat, T[:3, :3].ravel())
    return dict(pos=_values(T[:3, 3] / 1000), quat=_values(quat))


def _rotation(q):
    R = np.empty(9)
    mj.mju_quat2Mat(R, q / np.linalg.norm(q))
    return R.reshape(3,3)


def _part(parent, name, kind, xyz, halfsize, rgb, R=np.eye(3)):
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = xyz
    ET.SubElement(parent, "geom", name=name, type=kind, group="0", contype="0",
                  conaffinity="0", density="0", size=_values(np.array(halfsize)/1000),
                  rgba=rgb+" 1", **_pose(T))


def _visual_coupling(flange, palm):
    # Simplified quick-release sleeve and clasps from the archived closeups.
    # Geometry is for display only. No change to contact or inertia.
    for i in range(5):
        g = flange.find(f"geom[@name='adapter_visual_{i}']")
        if g is None or g.get("contype") != "0" or g.get("conaffinity") != "0":
            raise ValueError("Unexpected flange geometry")
        flange.remove(g)
    silver, dark, black = ".66 .70 .71", ".17 .19 .20", ".105 .12 .13"
    for i,(rad,start,end,color) in enumerate([(31,0,1.5,dark),(31,1.5,15.5,silver),(30,15.5,17,dark)]):
        _part(flange, f"adapter_visual_{i}", "cylinder", [0,0,(start+end)/2], [rad,(end-start)/2], color)
    low = np.array([0., 0., 17.])
    high = palm[:3,3]-palm[:3,2]*2.4
    if high[2] < 19:
        raise ValueError("Palm behind the sleeve")
    delta = high-low
    q = np.empty(4)
    mj.mju_quatZ2Vec(q, delta / np.linalg.norm(delta))
    axis = _rotation(q)
    _part(flange, "adapter_visual_3", "cylinder", (low+high)/2, [19.5,np.linalg.norm(delta)/2+3], black, axis)
    _part(flange, "adapter_visual_4", "cylinder", high, [21,2.5], dark, palm[:3,:3])
    for j in range(4):
        rotation = _rotation(np.array([np.cos(j*np.pi/4),0,0,np.sin(j*np.pi/4)]))
        radial = rotation @ np.array([[0,0,1],[0,1,0],[-1,0,0]])
        for tag, kind, pos, size, col, frame in [
            ("socket","cylinder",[30.8,0,8.5],[4.9,0.7],dark,radial),
            ("bolt","cylinder",[31.6,0,8.5],[2.7,0.3],silver,radial),
            ("plate","box",[24,0,19],[4.7,9,2.3],silver,rotation),
            ("clip","box",[23.8,0,26],[2,2.5,6],silver,rotation),
            ("tab","box",[23.8,0,31],[2,5.5,1.8],silver,rotation),
        ]:
            _part(flange, f"coupling_{tag}_{j}", kind, rotation @ pos, size, col, frame)


def assemble(root, calibration, *, mount=True):
    """Keep right base fixed. No changes to joint angles, tool or finger frames."""
    root = deepcopy(root)
    R = root.find(".//body[@name='Base_R']")
    L = root.find(".//body[@name='Base_L']")
    tcp = L.find(".//body[@name='TCP_Link_L']")
    hand = tcp.find("body[@name='left_palm_link']")
    right = np.eye(4)
    right[:3,:3] = _rotation(np.fromstring(R.get("quat"),sep=" "))
    right[:3,3] = np.fromstring(R.get("pos"),sep=" ")*1000
    left = right @ _matrix(calibration["T_Base_R_Base_L_mm"])
    L.attrib.update(_pose(left))
    if mount:
        wrist = _matrix(calibration["T_TCP_Link_L_left_palm_link_mm"])
        hand.attrib.update(_pose(wrist))
        _visual_coupling(tcp, wrist)
    return root
