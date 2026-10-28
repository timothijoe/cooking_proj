#!/usr/bin/env python3
"""Export the existing Tianji/Hand2 scene and reference reset state for Isaac.

Run in .venv-cutting (MuJoCo 3.10 + SciPy). Generated meshes and reset data stay
under local/. The short MuJoCo settling here is an offline reset preparation;
the native Isaac task forbids MuJoCo physical stepping at runtime.
"""
import argparse
import hashlib
import json
from pathlib import Path
import xml.etree.ElementTree as ET

import mujoco
import numpy as np
from scipy.spatial import ConvexHull

from twin_sim.wuji2_chopping import Wuji2ChoppingDemo


def export(output):
    output.mkdir(parents=True,exist_ok=False)
    demo=Wuji2ChoppingDemo();m,d=demo.model,demo.data
    xml=output/'tianji_wuji2.xml';mujoco.mj_saveLastXML(str(xml),m)
    tree=ET.parse(xml)
    for mesh in tree.findall('./asset/mesh'):
        if mesh.get('vertex'):
            vertices=np.fromstring(mesh.get('vertex'),sep=' ').reshape(-1,3)
            faces=[]
            for face in ConvexHull(vertices).simplices:
                a,b,c=vertices[face]
                if np.dot(np.cross(b-a,c-a),vertices[face].mean(axis=0)-vertices.mean(axis=0))<0:
                    face=face[[0,2,1]]
                faces.append(face)
            path=(output/(mesh.get('name')+'.obj')).resolve()
            path.write_text(''.join('v '+' '.join(map(str,v))+'\n' for v in vertices)+
                            ''.join('f '+' '.join(str(i+1) for i in f)+'\n' for f in faces))
            del mesh.attrib['vertex'];mesh.set('file',str(path))
    tree.write(output/'tianji_wuji2_file_meshes.xml',encoding='unicode')
    controlled=m.actuator_trnid[:,0]
    metadata={
        'actuator_joint_names':[m.joint(int(j)).name for j in controlled],
        'actuator_names':[m.actuator(i).name for i in range(m.nu)],
        'qids':m.jnt_qposadr[controlled].tolist(),'dids':m.jnt_dofadr[controlled].tolist(),
        'kp':m.actuator_gainprm[:,0].tolist(),'kd':(-m.actuator_biasprm[:,2]).tolist(),
        'force_limits':m.actuator_forcerange.tolist(),
        'food_qposadr':int(m.jnt_qposadr[m.joint('potato_free').id]),
        'body_names':[m.body(i).name for i in range(m.nbody)],
        'body_mass':m.body_mass.tolist(),'body_ipos':m.body_ipos.tolist(),
        'body_iquat':m.body_iquat.tolist(),'body_inertia':m.body_inertia.tolist(),
        'body_parentid':m.body_parentid.tolist(),'body_weldid':m.body_weldid.tolist(),
        'exclude_pairs':[[int(v)>>16,int(v)&65535] for v in m.exclude_signature],
        'hand_model':'Wuji Hand 2 Beta 2 with official mount',
        'hand_asset_commit':'c2cd7f8d1ef8b6dc8cb907c17daa5a88b4442d95',
        'source_scope':'Existing rigid-food nine-stroke, three-regrasp reference demo',
        'mujoco_version':mujoco.__version__,
        'source_sha256':hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
    }
    (output/'metadata.json').write_text(json.dumps(metadata,indent=2)+'\n')
    np.savez_compressed(output/'initial_with_poses.npz',qpos=d.qpos,qvel=d.qvel,ctrl=d.ctrl,
                        body_position=d.xpos,body_quaternion=d.xquat,
                        geom_position=d.geom_xpos,geom_rotation=d.geom_xmat,
                        palm=demo.hand.palm,targets=demo.hand.targets,
                        armature=m.dof_armature[demo.hand.dids],passive_damping=m.dof_damping[demo.hand.dids])
    print('Exported 34 controlled joints and official Hand2 geometry:',output)


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',type=Path,required=True)
    export(parser.parse_args().output)
