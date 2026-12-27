"""Offline comparison in an initial wrist-aligned, space-fixed frame. No device calls."""
from .wuji_shift_review import center,mass
from .wuji_right import Model, rot, np, json, Path, GROUPS
from .resources import POSE, RESULTS, REPORTS
N=60

def chain(m,i,q,z):
    p=np.array([0.,0.,z]); R=np.eye(3); pts=[]
    for k,(v,r,j) in enumerate(m.chain[i]):
        p=p+R@v; pts.append(p.copy()); R=R@r
        if j is not None:R=R@rot(j[0],q[k])
    return np.asarray(pts)

def simulate(q0,mode):
    m=Model(); q=q0.copy(); frames=[]
    for k,active in enumerate(GROUPS):
        start=q.copy()
        for n in range(int(k>0),N+1):
            t=n/N
            dz=5*t**3*(10-15*t+6*t*t)
            z=5*k+dz
            for i in (1,2,3):
                sign=1 if i in active else (-1 if mode=='B' else 0)
                if sign:
                    # Return exactly to the starting joint pose on B's second step.
                    if mode=='B' and k==1:
                        q[i]=m.step(i,q0[i],-sign*(5-dz))
                    else:q[i]=m.step(i,start[i],sign*dz)
                else: assert np.array_equal(q[i],start[i])
                for a,(_,_,spec) in zip(q[i],m.chain[i][:4]):
                    if not spec[1]<=a<=spec[2]: raise ValueError('超出关节限制')
            pts=np.array([chain(m,i,q[i],z) for i in (1,2,3)])
            if not frames:ref=pts[:,-1].copy()
            delta=pts[:,-1]-ref
            expected=[(0 if k==0 else (10 if i==1 else 5 if mode=='A' else 0))+
                      dz*(2 if i in active else int(mode=='A')) for i in (1,2,3)]
            if np.max(np.linalg.norm(delta-np.outer(expected,[0,0,1]),axis=1))>.025:
                raise ValueError('指尖路径误差过大')
            com=center(q.ravel())-center(q0.ravel())+[0,0,z]
            frames.append(dict(w=z,tip=delta[:,2].round(4).tolist(),com=com.round(4).tolist(),
                          pts=pts.round(4).tolist(),q=q.round(8).tolist()))
    return frames

if __name__=='__main__':
    data=json.loads((POSE).read_text())
    if data['side']!='right':raise ValueError('非右手姿态')
    q=np.array(data['q_rad']).reshape(5,4)
    result={k:simulate(q,k) for k in 'AB'}
    for k,frames in result.items():
        for f in (frames[N],frames[-1]):print(k,f['w'],f['tip'],f['com'])
    payload=json.dumps(result,separators=(',',':'))
    RESULTS.mkdir(parents=True,exist_ok=True)
    REPORTS.mkdir(parents=True,exist_ok=True)
    (RESULTS/'comparison.json').write_text(payload)
    html=Path(__file__).with_suffix('.html').read_text().replace('__FRAMES__',payload)
    (REPORTS/'comparison.html').write_text(html)
