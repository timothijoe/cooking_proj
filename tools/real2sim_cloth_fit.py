"""Fit a small smooth 3D displacement field to V2 glove contours, offline."""
import json
import argparse
from pathlib import Path
import cv2 as cv
import numpy as np
from scipy.ndimage import gaussian_filter
from scipy.spatial import cKDTree
from cooking.glove_visuals import SOURCE, glb


def contour(mask):
    return max(cv.findContours(mask,cv.RETR_EXTERNAL,cv.CHAIN_APPROX_NONE)[0],key=cv.contourArea)[:,0]


def prepare(src):
    out=src/'cloth'
    out.mkdir(exist_ok=True)
    doc,raw,_=glb(SOURCE/'models/wuji2_2_right_glove.glb')
    mat=next(m for m in doc['materials'] if 'normalTexture' in m)
    idx=doc['textures'][mat['normalTexture']['index']]['source']
    buf=doc['bufferViews'][doc['images'][idx]['bufferView']]
    start=buf.get('byteOffset',0)
    (out/'normal.png').write_bytes(raw[start:start+buf['byteLength']])
    cameras=json.loads((src/'metrics.json').read_text())['cameras']
    origin=np.array([-.08,-.22,0])
    step=.003
    grid=np.zeros((140,145,100,4),np.float32)
    for i in range(1,6):
        key=f'Cam{i}'
        cam=cameras[key]
        k=np.array(cam['pinhole'])
        r=np.array(cam['camera_to_world']) @ np.diag([1,-1,-1])
        with np.load(src/'textile'/f'{key}.npz') as a:
            sim=a['mask'].astype(np.uint8)
            depth=a['z']
        real=cv.imread(str(src/f'{key}_real.jpg'),0)
        # Segment dark cloth locally. Skip cropped borders and the mount/cable.
        valid=cv.dilate(cv.resize(sim,(960,540)),np.ones((41,41),np.uint8))
        target=cv.morphologyEx((real<85).astype(np.uint8)*valid,cv.MORPH_CLOSE,np.ones((5,5),np.uint8))
        ref=contour(target)
        cv.imwrite(str(out/f'{key}_mask.png'),255*target)
        if i==5:
            continue
        yx=contour(sim)[::3]
        xy=(yx+.5)/2-.5
        z=depth[yx[:,1],yx[:,0]]
        dist,ind=cKDTree(ref).query(xy)
        ray=(xy-k[:2,2])/k[0,0]
        xyz=np.column_stack([ray[:,0],-ray[:,1],-np.ones(len(z))])*z[:,None]@r.T+cam['center_m']
        delta=(ref[ind]-xy)*z[:,None]/k[0,0]
        dv=np.column_stack([delta[:,0],-delta[:,1],np.zeros(len(z))])@r.T
        good=(xy[:,0]<955)&(xyz[:,0]<.184)&(dist<19)&(z>.4)&(z<1.)
        dv*=np.minimum(1,.005/np.maximum(1e-8,np.linalg.norm(dv,axis=1)))[:,None]
        cells=np.rint((xyz-origin)/step).astype(int)
        good &= ((cells>0)&(cells<np.array(grid.shape[:3])-1)).all(1)
        np.add.at(grid,tuple(cells[good].T),np.column_stack([dv[good],np.ones(good.sum())]))
    smooth=gaussian_filter(grid,(3,3,3,0))
    shift=smooth[:,:,:,:3]/(smooth[:,:,:,3:]+.0015)
    print('Maximum displacement mm',1000*np.linalg.norm(shift,axis=3).max())
    np.savez(out/'field.npz',origin=origin,step=step,shift=shift)


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('scene',type=Path)
    prepare(p.parse_args().scene)
