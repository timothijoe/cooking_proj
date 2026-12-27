"""Offline wrist-frame displacement review. No command output."""
import json
from .resources import POSE, RECORDINGS
from .wuji_right import MODEL, ET, np, rot, vec, Plan

tree=ET.parse(MODEL.with_name('right_with_mount.urdf'))
links={l.get('name'):l.find('inertial') for l in tree.findall('link')}
mass=sum(float(i.find('mass').get('value')) for i in links.values() if i is not None)
order=[j.get('name') for j in ET.parse(MODEL).findall('joint') if j.get('type')=='revolute']

def center(q):
    angles=dict(zip(order,q,strict=True))
    frames={'r_mount':(np.zeros(3),np.eye(3))}
    for j in tree.findall('joint'):
        p,R=frames[j.find('parent').get('link')]
        o=j.find('origin')
        a,b,c=vec(o,'rpy')
        t=p+R@vec(o,'xyz')
        R=R@rot([0,0,1],c)@rot([0,1,0],b)@rot([1,0,0],a)
        if j.get('type')!='fixed':
            R=R@rot(vec(j.find('axis'),'xyz'),angles[j.get('name')])
        frames[j.find('child').get('link')]=t,R
    moment=np.zeros(3)
    for name,body in links.items():
        if body is None:continue
        p,R=frames[name]
        moment+=float(body.find('mass').get('value'))*(p+R@vec(body.find('origin'),'xyz'))
    return frames['r_wrist'][1].T@moment*1000/mass

if __name__=='__main__':
    print('模型质量 kg',mass,'沿手腕 +Z，单位 mm。未读取机械臂位姿。')
    for path in sorted(RECORDINGS.glob('wuji-air-*.json')):
        for r in json.loads(path.read_text()):
            delta=center(r['after_rad'])-center(r['before_rad'])
            tips=np.asarray(r['wrist_delta_mm'])[:,2]
            print(path.name,r['step'],'指尖',tips.round(3),'整手质心相对腕部',delta.round(3))
    q=json.loads((POSE).read_text())['q_rad']
    plan=Plan(q)
    for k in range(2):
        before=center(plan.q.ravel())
        tips=plan.move(k)[:,2]
        dz=(center(plan.q.ravel())-before)[2]
        print('模拟法兰同向平移5mm',k+1,'指尖总位移',(tips+5).round(2),'质心总位移',round(5+dz,3))
