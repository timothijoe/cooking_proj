"""Run the original two-round coupled controller on the V2 foam stack.

Use local/runtime/sponge_v1/bin/python -m cooking.sponge.tabletop OUTPUT.
Positions in the trajectory use arm-bench coordinates. The V2 world pose is
stored under the fixed tabletop body, with the origin at the sponge base.
"""

import argparse
import json
from pathlib import Path
import xml.etree.ElementTree as ET

import mujoco as mj
import numpy as np

from . import OUTPUT
from . import right_hand, transfer
from ..cutting.setup750 import quat

STATION = OUTPUT.parent / "real2sim_tabletop_v2"


def numbers(values):
    return " ".join(map(str, values))


def transform():
    meta = json.loads((STATION/"metrics.json").read_text())
    x, y, yaw = meta["sponge_xy_mm_yaw_rad"]
    # Local +Y points along the negative long axis of the small sponge.
    a = yaw + np.pi/2
    c, s = np.cos(a), np.sin(a)
    return np.array([[c,-s,0.],[s,c,0.],[0.,0.,1.]]), np.array([x,y,62.])*.001


def scene():
    root = ET.fromstring(right_hand.scene())
    ref = ET.parse(STATION/"station.xml").getroot()
    root.set("model","Wuji right transfer on tabletop V2")
    root.remove(root.find("visual"))
    root.append(ref.find("visual"))
    root.find("visual/quality").set("shadowsize","2048")
    root.find("statistic").set("extent","1.6")
    world = root.find("worldbody")
    for node in world.findall("light")+world.findall("camera"):
        world.remove(node)
    rotation, offset = transform()
    station = ET.SubElement(world,"body",name="tabletop",pos=numbers(-rotation.T@offset),
                            quat=quat(rotation.T))
    keep = set()
    for node in ref.find("worldbody"):
        if node.tag == "geom":
            if node.get("name").startswith(("sponge","r_","Wuji","Link","lead")):
                continue
            node.attrib.update(contype="0",conaffinity="0",density="0")
            keep.add(node.get("mesh"))
        station.append(node)
    for item in ref.find("asset"):
        if item.get("name") not in keep:
            continue
        if "file" in item.attrib:
            directory = STATION/"meshes" if item.tag=="mesh" else STATION
            item.set("file",str(directory/item.get("file")))
        root.find("asset").append(item)
    # Only the flat, upward face of the fixed round-slot tray supports the
    # flex. Keep it geom 0 for the transfer controller's substep contact audit.
    top = station.find("geom[@name='foam_round_slots']")
    axes = np.fromstring(top.get("xyaxes"),sep=" ").reshape(2,3)
    center = np.fromstring(top.get("pos"),sep=" ") - [0,0,.019]
    world.find("geom[@name='table']").attrib.update(
        type="box",size=".12445863 .14025399 .019",rgba="0 0 0 0",
        pos=numbers(rotation.T@(center-offset)),xyaxes=numbers((axes@rotation).ravel()))
    # Rotate the grid 90 degrees while preserving material, dimensions and mass.
    flex = world.find("flexcomp")
    for attr in ("count","spacing"):
        a,b,c = flex.get(attr).split()
        flex.set(attr,f"{b} {a} {c}")
    return ET.tostring(root,encoding="unicode")


def verify(m,d):
    rot,offset = transform()
    original = mj.MjModel.from_xml_path(str(STATION/"station.xml"))
    ref = mj.MjData(original)
    mj.mj_forward(original,ref)
    assert m.ncam==5 and m.nu==27 and m.geom(0).name=="table"
    for i in range(5):
        name = f"Cam{i+1}"
        cam = d.cam(name)
        np.testing.assert_allclose(rot@cam.xpos+offset,ref.cam(name).xpos,atol=1e-7)
        np.testing.assert_allclose(rot@cam.xmat.reshape(3,3),ref.cam(name).xmat.reshape(3,3),atol=1e-7)
        np.testing.assert_allclose(m.cam_intrinsic[m.cam(name).id],original.cam_intrinsic[original.cam(name).id])
    for name in ("foam_round_slots","foam_grid","desk","cleaver_0"):
        np.testing.assert_allclose(rot@d.geom(name).xpos+offset,ref.geom(name).xpos,atol=1e-7)
    # The sponge must start on the tray and remain within its actual footprint.
    local = (d.flexvert_xpos-d.geom_xpos[0])@d.geom_xmat[0].reshape(3,3)
    assert np.all(np.max(abs(local[:,:2]),axis=0)+m.flex_radius[0]<m.geom_size[0,:2])
    np.testing.assert_allclose(d.flexvert_xpos[:,2].min(),m.flex_radius[0],atol=1e-7)


def simulate(folder):
    xml = scene()
    m = mj.MjModel.from_xml_string(xml)
    d = mj.MjData(m)
    mj.mj_forward(m,d)
    verify(m,d)
    transfer.run(folder,scene_xml=xml,profile="coupled")
    print((folder/"report.json").read_text())


if __name__=="__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output",type=Path)
    simulate(parser.parse_args().output)
