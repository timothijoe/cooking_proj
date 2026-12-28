"""Independent, edge-triggered air jogs. No connection or motion on import."""
import numpy as np

ARM, INDEX, PAIR = 304,307,308
LEFT=305
DIRECTION={ARM:1,LEFT:-1}
LABEL={ARM:'A 手腕向右',LEFT:'B 手腕向左',INDEX:'X 食指',PAIR:'Y 中指和无名指'}
GROUP={INDEX:(1,),PAIR:(2,3)}
ARM_MM=10.

class Edges:
    def __init__(self):
        self.ready=False

    def read(self,held,pressed,busy):
        if not held and not pressed and not busy:
            self.ready=True
        if busy:
            self.ready=False
        if not pressed:
            return None
        if len(pressed)!=1 or not held<=pressed:
            raise RuntimeError('请一次只按一个动作键')
        accept=self.ready and not busy
        self.ready=False
        return next(iter(pressed)) if accept else None

def paths(q,planner):
    # Compute before enabling so inverse kinematics cannot block RB release.
    result={}
    for key,group in GROUP.items():
        x=q.copy()
        result[key]=[]
        for _ in range(2):
            try:
                plan=planner(x,'A',active=group)
            except (RuntimeError,ValueError) as exc:
                print(f'{LABEL[key]} 第 {len(result[key])+1} 步不可用，{exc}')
                break
            path=plan.table[100:].reshape(101,20)
            result[key].append(path)
            x=path[-1].copy()
        print(f'{LABEL[key]} 可寸动 {len(result[key])} 次，每次相对腕 5 mm')
    return result

def interpolate(target,key,path,elapsed):
    u=min(1.,max(0.,elapsed/1.5))
    f=100*u*u*(3-2*u)
    i=min(99,int(f))
    for finger in GROUP[key]:
        sl=slice(finger*4,finger*4+4)
        dest=path[i,sl]+(f-i)*(path[i+1,sl]-path[i,sl])
        target[sl]+=np.clip(dest-target[sl],-.0015,.0015)
    return u==1 and all(np.max(abs(target[4*j:4*j+4]-path[-1,4*j:4*j+4]))<1e-6 for j in GROUP[key])
