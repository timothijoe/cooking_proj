"""Validate the static MJCF and compare against saved frames. No device access."""
import base64
import json
from pathlib import Path
import sys

import cv2 as cv
import mujoco as mj
import numpy as np

out = Path(sys.argv[1])
source = Path(sys.argv[2])
rig=json.loads((out/'rig.json').read_text())
raw=json.loads(Path('local/essential/core/calibration/cameras/calib_261225/parameters.json').read_text())['cameras']
m=mj.MjModel.from_xml_path(str(out/'station.xml'))
d=mj.MjData(m)
mj.mj_forward(m,d)
assert m.ncam==5 and not m.geom_contype.any() and not m.geom_conaffinity.any() and m.nu==m.njnt==0
report={'ngeom':m.ngeom,'ncam':m.ncam,'views':{}}
html=['''<!doctype html><meta charset="utf-8"><title>750 · 五机对照</title>
<style>body{max-width:1500px;margin:3% auto;padding:0 3%;background:#10171b;color:#eff3f5;font:16px/1.6 system-ui}
small,a{color:#79d9ce}section{display:grid;grid-template-columns:1fr 1fr;gap:12px}img{width:100%}
h2{border-top:1px solid #445159;padding-top:1em}a{margin-right:2em}p{color:#bfd0d7}</style>
<small>REAL2SIM　／　750　 ·　 V1</small><h1>固定头部 · 五路相机视角核对</h1>
<p>左侧为存档实拍，按候选畸变模型重映射到右侧 MuJoCo 针孔视口。黑边表示原图无覆盖。
两侧对照用于检查遮挡和构图。机架尺寸和相机组安装角均为估计，未做基座标定。</p>''']
html.extend(f'<a href="#{key}">{key}</a>' for key in rig['cameras'])
for key,cam in rig['cameras'].items():
    i=m.camera(key).id
    A=d.cam_xmat[i].reshape(3,3) @ np.diag([1,-1,-1])
    assert np.allclose(d.cam_xpos[i],cam['center_m'])
    assert np.allclose(A,cam['camera_to_world'],atol=1e-6)
    R=np.array(raw[key]['R'])
    t=np.array(raw[key]['t'])*.001
    ref_rotation=A@R
    ref_origin=d.cam_xpos[i]+A@t
    if i==0:
        U=ref_rotation
        O=ref_origin
        report.update(reference_to_world_rotation=U.tolist(),reference_origin_m=O.tolist())
    assert np.max(abs(U-ref_rotation))<1e-6 and np.linalg.norm(O-ref_origin)<1e-6
    k=cam['intrinsics']
    K=np.array([[k['fx'],0,k['cx']],[0,k['fy'],k['cy']],[0,0,1.]])
    orig=cv.imread(str(source/(key+'.jpg')))
    w,h=map(int,m.cam_resolution[i])
    assert orig.shape[:2]==(h,w)
    with mj.Renderer(m,h,w) as renderer:
        renderer.update_scene(d,camera=key)
        c=renderer.scene.camera[0]
        focal=h*c.frustum_near/(c.frustum_top-c.frustum_bottom)
        cx=w/2-focal*c.frustum_center/c.frustum_near
        cy=focal*c.frustum_top/c.frustum_near
        assert abs(cy-k['cy'])<.01 and abs(cx-k['cx'])<1.
        sim=renderer.render()[:,:,::-1].copy()
    assert sim.std()>3
    pin=np.array([[focal,0,cx],[0,focal,cy],[0,0,1.]])
    fish=i<2
    D=np.array([k[t] for t in ('k1 k2 k3 k4' if fish else 'k1 k2 p1 p2 k3').split()])
    fn=cv.fisheye.initUndistortRectifyMap if fish else cv.initUndistortRectifyMap
    maps=fn(K,D,np.eye(3),pin,(w,h),cv.CV_32FC1)
    real=cv.remap(orig,*maps,cv.INTER_LINEAR)
    assert cv.imwrite(str(out/(key+'-mj.png')),sim)
    report['views'][key]=dict(pinhole=pin.tolist(),projection='fisheye' if fish else 'pinhole + radial/tangential')
    html.append(f'<h2 id="{key}">{key}　<small>{w} × {h}</small></h2><section>')
    for title,image in [('实拍 · 去畸变',real),('仿真 · MuJoCo',sim)]:
        data=base64.b64encode(cv.imencode('.jpg',image)[1]).decode()
        html.append(f'<div>{title}<img src="data:image/jpeg;base64,{data}"></div>')
    html.append('</section>')
    print(key,round(cx,2),round(cy,2))
(out/'compare.html').write_text('\n'.join(html))
(out/'verification.json').write_text(json.dumps(report,indent=2))
