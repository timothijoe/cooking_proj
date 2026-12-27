"""Convert a 43 rollout to a native Wuji 1 left / 2.2 right motion for Isaac.

Only forward kinematics and constrained fingertip fitting run in MuJoCo.
All mesh coordinates are in metres; Isaac origin is the cutting board surface.
"""
import argparse
from types import SimpleNamespace
from pathlib import Path
import numpy as np
import mujoco as mj

ORIGIN = np.array([.433, 0., .230])
FINGERS = ("thumb", "index_finger", "middle_finger", "ring_finger", "pinky")


def basis(body):
    return body.xmat.reshape(3, 3)


from xml.etree import ElementTree as ET
import json
import hashlib
from cooking.cutting.setup750 import KIT, GLOVE, glove_urdf, BASE, TORSO
from cooking.glove_visuals import glb, SOURCE, node_positions, CONV, skin_weights


class NativeHand:
    def __init__(self, right, payload):
        self.key = key = 'Wuji22_Right' if right else 'Wuji1_Left'
        path = GLOVE/'urdf/right_with_glove.urdf' if right else KIT/'wuji1/urdf/left.urdf'
        name = 'wuji2_2_right_glove' if right else 'wuji1_left_glove'
        self.m = m = mj.MjModel.from_xml_string(ET.tostring(glove_urdf(path), encoding='unicode'))
        self.d = d = mj.MjData(m)
        assert m.nq == m.nv == 20
        self.align = np.array([[0,1,0],[1,0,0],[0,0,-1.]]) if right else np.eye(3)
        assert np.linalg.det(self.align) == 1
        meta = json.loads((SOURCE/'docs/handedness.json').read_text())
        bind = meta['2' if right else '1'][name]['display_pose_rad']
        joints = [m.joint(i).name for i in range(20)]
        d.qpos[:] = [bind[j] for j in joints]
        mj.mj_forward(m,d)
        anchor = 'r_wrist' if right else 'left_palm_link'
        bones = [anchor]
        segments = []
        self.tips = []
        for i,f in enumerate(FINGERS,1):
            digit = (['r_'+f+s for s in ('_proximal_abd','_middle','_distal','_tip')]
                     if right else [f'left_finger{i}_link{j}' for j in (2,3,4)]+[f'left_finger{i}_tip_link'])
            self.tips.append(m.body(digit[-1]).id)
            bones.extend(digit[:3])
            for a,b in zip(digit,digit[1:]):
                segments.append((a,d.body(a).xpos.copy(),d.body(b).xpos.copy()))
        self.ids = [m.body(n).id for n in bones]
        self.frames=[]
        payload[key+'_bones'] = bones
        payload[key+'_joints'] = joints
        payload[key+'_bind'] = self.pose(np.eye(3),np.zeros(3))
        source=SOURCE/'models'/(name+'.glb')
        payload[key+'_source'] = json.dumps({x.name:hashlib.sha256(x.read_bytes()).hexdigest()
                                               for x in (path,source)})
        doc,raw,get=glb(source)
        parts=[]
        for node in doc['nodes']:
            part = node['name']
            prefix = key+'_'+part
            prim, = doc['meshes'][node['mesh']]['primitives']
            a=prim['attributes']
            xyz=node_positions(node,get(a['POSITION']).astype(float))@CONV.T
            xyz=xyz@basis(d.body(anchor)).T+d.body(anchor).xpos
            if part.endswith(('_knit','_grip')):
                w=skin_weights(xyz,segments)
            else:
                b=part.removesuffix('_nail_cap') if 'nail_cap' in part else anchor
                w=np.zeros((len(xyz),16),np.float32)
                w[:,bones.index(b)]=1
            ids=np.argpartition(-w,3,axis=1)[:,:4]
            w=np.take_along_axis(w,ids,axis=1)
            assert np.allclose(w.sum(axis=1),1)
            payload[prefix+'_ids']=ids.astype(np.int32)
            payload[prefix+'_weights']=w
            payload[prefix+'_v']=xyz.astype(np.float32)
            payload[prefix+'_f']=get(prim['indices']).ravel().astype(np.int32)
            mat=doc['materials'][prim['material']]['pbrMetallicRoughness']
            payload[prefix+'_mat']=json.dumps(mat)
            if 'baseColorTexture' in mat:
                tex=doc['textures'][mat['baseColorTexture']['index']]
                image=doc['images'][tex['source']]
                view=doc['bufferViews'][image['bufferView']]
                start=view.get('byteOffset',0)
                payload[prefix+'_png']=np.frombuffer(raw[start:start+view['byteLength']],dtype=np.uint8)
                uv=get(a['TEXCOORD_0'])
                uv[:,1]=1-uv[:,1]
                payload[prefix+'_uv']=uv
            parts.append(part)
        payload[key+'_parts']=parts

    def pose(self,r,p):
        a=r@self.d.xmat[self.ids].reshape(-1,3,3)
        b=self.d.xpos[self.ids]@r.T+p
        return np.concatenate((a,b[:,:,None]),axis=2)

    def fit(self,wrist,goals,seed):
        m,d=self.m,self.d
        r=basis(wrist)@self.align
        p=wrist.xpos
        targets=(goals-p)@r
        lo,hi=m.jnt_range.T
        d.qpos[:]=np.clip(seed,lo,hi)
        jac=np.zeros((3,20))
        for _ in range(18):
            mj.mj_kinematics(m,d)
            mj.mj_comPos(m,d)
            for i,tip in enumerate(self.tips):
                sl=slice(i*4,i*4+4)
                mj.mj_jacBody(m,d,jac,None,tip)
                j=jac[:,sl]
                dq=np.linalg.solve(j.T@j+.000025*np.eye(4),
                       j.T@(targets[i]-d.xpos[tip])+.000002*(seed[sl]-d.qpos[sl]))
                d.qpos[sl]+=np.clip(dq,-.15,.15)
            d.qpos[:]=np.clip(d.qpos,lo,hi)
        mj.mj_forward(m,d)
        self.frames.append(self.pose(r,p-ORIGIN))
        return d.xpos[self.tips]@r.T+p


def mesh(model, g):
    i = model.geom_dataid[g]
    v, f = model.mesh_vertadr[i], model.mesh_faceadr[i]
    return (model.mesh_vert[v:v+model.mesh_vertnum[i]].copy(),
            model.mesh_face[f:f+model.mesh_facenum[i]].copy())


def prepare(src, output):
    t = np.load(src/'rollout.npz')
    model = mj.MjModel.from_xml_path(str((src/'initial_scene.xml').resolve()))
    data = mj.MjData(model)
    def ids(names):
        return [model.body(n).id for n in names]
    left = ids(['l_'+f+'_tip' for f in FINGERS])
    right = ids([f'right_finger{i}_tip_link' for i in range(1,6)])
    # Reverse the workcell layout about the board midline. Both arms use
    # their own FK and both hands their native URDF (no reflected hand mesh).
    flip = np.diag([1., -1., 1.])
    yaw = TORSO.T @ TORSO.T
    arm_signs = np.array([-1, 1, -1, 1, -1, 1, -1])
    arm = mj.MjData(model)
    payload = dict(knife_hand='left',support_hand='right')
    def world(point):
        return yaw @ (point - BASE) + flip @ BASE
    wrist_errors = []
    mounts = {}
    right_mid = 8  # anchor + 3 joints per digit, middle finger middle
    lh,rh = NativeHand(False,payload), NativeHand(True,payload)
    assert payload['Wuji22_Right_bones'][right_mid] == 'r_middle_finger_middle'
    mj.mj_forward(model, data)
    food = model.geom('food').id
    v, f = mesh(model, food)
    payload['stock'] = v @ data.geom_xmat[food].reshape(3,3).T + data.geom_xpos[food]-ORIGIN
    payload['stock'] = payload['stock'] @ flip
    payload['faces'] = f[:,::-1]
    objects = []
    for g in range(model.ngeom):
        b = model.body(model.geom_bodyid[g]).name
        if model.geom_dataid[g]<0 or model.geom_rgba[g,3]<.1 or g==food:
            continue
        group = ('Guard' if b=='l_finger_guard' else 'Wuji22_Right' if b.startswith('l_')
                 else 'Wuji1_Left' if b.startswith('right_') and b!='right_link7'
                 else 'Cleaver' if b=='cleaver' else 'Arms')
        if group.startswith('Wuji'):
            continue
        v,f = mesh(model,g)
        if group in ('Cleaver','Guard'):
            # Keep asymmetric tool details on the opposite side with correct winding.
            v, f = v @ flip, f[:,::-1]
        key = f'{group}/g{g}'
        payload[key+'_v'],payload[key+'_f'] = v,f
        objects.append((g,key,group))
    payload['names'] = [obj[1] for obj in objects]
    payload['colors'] = [model.geom_rgba[g,:3] for g,_,_ in objects]
    fps = 24
    times = t['time_s']
    indices = np.searchsorted(times, np.arange(0,times[-1],1/fps))
    # Preserve the bottom of each stroke even when shorter than one video frame.
    for i in np.where(t['phase']=='SPLIT')[0]:
        indices[round(times[i]*fps)] = i
    assert np.all(np.diff(indices)>0)
    normal_indices=indices
    first=times[np.flatnonzero(t['phase']=='RELEASE_MOVE')[0]]
    detail_indices=np.flatnonzero((times>=first-.25-1e-6)&(times<=first+.67+1e-6))
    indices=np.union1d(normal_indices,detail_indices)
    payload.update(time=times[indices], phase=t['phase'][indices], fps=fps)
    poses, tips, errors, edge, joint, guard = [],[],[],[],[],[]
    for idx in indices:
        q=t['qpos'][idx]
        data.qpos[:54]=q
        mj.mj_forward(model,data)
        lgoal,rgoal = data.xpos[right] @ flip, data.xpos[left] @ flip
        arm.qpos[:7]=q[27:34]*arm_signs
        arm.qpos[27:34]=q[:7]*arm_signs
        mj.mj_forward(model,arm)
        wrists=[]
        for dst,src_side in [('left','right'),('right','left')]:
            b=arm.body(dst+'_link7')
            w=SimpleNamespace()
            w.xpos=world(b.xpos)
            w.xmat=yaw @ basis(b)
            ref=data.body(src_side+'_link7')
            wrist_errors.append(np.linalg.norm(w.xpos-flip@ref.xpos))
            assert np.max(np.abs(w.xmat-flip@basis(ref)@flip))<.001
            wrists.append(w)
        seed=q[34:54].copy()
        seed[5::4]*=-1
        l = lh.fit(wrists[0],lgoal,seed)
        r = rh.fit(wrists[1],rgoal,q[7:27])
        tips.append(np.stack([l,r])-ORIGIN)
        errors.append(np.linalg.norm(np.stack([l-lgoal,r-rgoal]),axis=2))
        joint.append(np.r_[arm.qpos[:7],lh.d.qpos,arm.qpos[27:34],rh.d.qpos])
        # Calibrate once at the initial pose. Subsequent blade/guard poses
        # depend only on the new left palm and right middle phalanx.
        palm=lh.frames[-1][0]
        if not poses:
            edge_local=palm[:,:3].T@(flip@data.site('edge').xpos-ORIGIN-palm[:,3])
        edge.append(palm[:,3]+palm[:,:3]@edge_local)
        frame=[]
        for g,key,group in objects:
            if group=='Arms':
                p=world(arm.geom_xpos[g])-ORIGIN
                a=yaw@arm.geom_xmat[g].reshape(3,3)
            else:
                parent=rh.frames[-1][right_mid] if group=='Guard' else palm
                rot, center=parent[:,:3],parent[:,3]
                if not poses:
                    mounts[g]=(rot.T@(flip@data.geom_xpos[g]-ORIGIN-center),
                               rot.T@flip@data.geom_xmat[g].reshape(3,3)@flip)
                offset,orient=mounts[g]
                p=center+rot@offset
                a=rot@orient
                if group=='Guard':
                    guard.append(p)
            frame.append(np.column_stack((a,p)))
        poses.append(frame)
    print('max arm wrist error mm', max(wrist_errors)*1000)
    assert max(wrist_errors)<.0001 and np.max(errors)<.002
    for sl in [slice(0,7),slice(27,34)]:
        lo,hi=model.jnt_range[sl].T
        assert np.all((np.array(joint)[:,sl]>=lo)&(np.array(joint)[:,sl]<=hi))
    payload.update(poses=poses,tips=tips,errors=errors,edge=edge,joints=joint,guard=guard)
    for hand in (lh,rh):
        payload[hand.key+'_poses']=hand.frames
    print('max tip errors mm',np.max(errors,0)*1000)
    for key in ('time','phase','poses','tips','errors','edge','joints','guard','Wuji1_Left_poses','Wuji22_Right_poses'):
        array=np.asarray(payload[key])
        payload['detail_'+key]=array[np.searchsorted(indices,detail_indices)]
        payload[key]=array[np.searchsorted(indices,normal_indices)]
    np.savez_compressed(output,**payload)
    print('stock',payload['stock'].min(0),payload['stock'].max(0))
    print('tip errors median mm',np.median(errors,0)*1000)
    print('blade at split',payload['edge'][payload['phase']=='SPLIT'])
    print('fingers at reseat',payload['tips'][payload['phase']=='HOLD',1,1:4,1]*1000)


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('source',type=Path)
    parser.add_argument('output',type=Path)
    args=parser.parse_args()
    prepare(args.source,args.output)
