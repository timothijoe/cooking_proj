"""Proprioceptive eight-round expert. No object state or contact-force inputs.

All Cartesian units are mm; joint angles and wrist tilt are radians. Kinematics
contains the robot only. The controller receives measured wrist and hand state,
its own last command, and a fixed empty-hand calibration.
"""
from dataclasses import dataclass
import numpy as np
import mujoco as mj

DT = .005
PHASES = ('seek', 'lift', 'travel', 'land', 'hold', 'done', 'fault')


class HandKinematics:
    def __init__(self, robot_xml):
        self.model = m = mj.MjModel.from_xml_string(robot_xml)
        self.data = mj.MjData(m)
        self.geoms = [next(g for g in range(m.ngeom) if m.body(m.geom_bodyid[g]).name == f'r_{name}_finger_tip_sensor_frame') for name in ('index','middle','ring')]
        self.jac = np.empty((3, m.nv))
        assert m.nq == 24 and m.nu == 20

    def points(self, wrist, q):
        d = self.data
        d.qpos[:4] = wrist
        d.qpos[4:] = q
        mj.mj_kinematics(self.model,d)
        mj.mj_comPos(self.model,d)
        return d.geom_xpos[self.geoms].copy()*1000

    def solve(self, wrist, goals, seed):
        m,d = self.model,self.data
        q = seed.copy()
        for _ in range(7):
            p = self.points(wrist,q)
            if np.max(abs(goals-p)) < .008:
                break
            for i,g in enumerate(self.geoms):
                mj.mj_jac(m,d,self.jac,None,p[i]/1000,int(m.geom_bodyid[g]))
                sl = slice(8+4*i,12+4*i)
                J = self.jac[:,sl]*1000
                dq = J.T@np.linalg.solve(J@J.T+np.eye(3)*.15,goals[i]-p[i])
                q[4+4*i:8+4*i] += np.clip(dq,-.03,.03)
            q = np.clip(q,m.jnt_range[4:,0]+.015,m.jnt_range[4:,1]-.015)
        return q, float(np.max(abs(self.points(wrist,q)-goals)))


@dataclass(frozen=True)
class Settings:
    target_deflection_mm: float = .90
    enter_mm: float = .42
    exit_mm: float = .28
    lift_mm: float = 4.5
    stride_mm: float = 5.
    rounds: int = 8
    seek_speed_mm_s: float = 1.5
    max_seek_mm: float = 24.
    wrist_tilt_deg: float = 12.
    wrist_tilt_rate_deg_s: float = 2.
    settle_s: float = .15


class Expert:
    def __init__(self, kin, q0, wrist0, calibration, settings=Settings(), adaptive=True):
        self.kin,self.cfg = kin,settings
        self.q0,self.qcmd,self.wrist = q0.copy(),q0.copy(),wrist0.copy()
        self.offset = np.asarray(calibration).copy()
        self.origin = kin.points(wrist0,q0)
        self.goal = self.origin.copy()
        self.start_wrist = wrist0.copy()
        self.filtered = np.zeros(3)
        self.contact = np.zeros(3,bool)
        self.count = np.zeros(3)
        self.phase,self.half,self.round = 'seek',0,0
        self.age = self.total = 0.
        self.phase_start = self.goal.copy()
        self.move_start = 0.
        self.reason = ''
        self.events = []
        self.adaptive = adaptive
        self.walk_start = None
        self.last_all = None

    def transition(self, phase):
        self.events.append(dict(time=self.total,round=self.round,half=self.half,from_phase=self.phase,to=phase))
        self.phase,self.age = phase,0.
        self.phase_start = self.goal.copy()
        self.move_start = self.wrist[0]

    def update(self, q, velocity, measured_wrist):
        c = self.cfg
        previous_wrist,previous_command,previous_goal=self.wrist.copy(),self.qcmd.copy(),self.goal.copy()
        self.total += DT
        self.age += DT
        if not (np.isfinite(q).all() and np.isfinite(velocity).all() and np.isfinite(measured_wrist).all()):
            self.phase,self.reason = 'fault','invalid feedback'
        actual = self.kin.points(measured_wrist,q)
        expected = self.kin.points(measured_wrist,self.qcmd-self.offset)
        residual = actual[:,2]-expected[:,2]
        self.filtered += .12*(residual-self.filtered)
        self.contact = np.where(self.contact,self.filtered>c.exit_mm,self.filtered>c.enter_mm)
        self.count = np.where(self.contact,self.count+DT,0.)
        ready = self.count >= c.settle_s
        moving = np.array([self.half==0,self.half==1,self.half==1])
        support = ~moving
        if self.phase in ('done','fault'):
            return self.wrist.copy(),self.qcmd.copy(),self.info(actual,residual,moving)
        # Low-speed bounded Cartesian integral on a calibrated position residual.
        controlled = np.ones(3,bool) if self.phase in ('seek','land','hold') else support
        dz = np.clip(2.0*(self.filtered-c.target_deflection_mm),-c.seek_speed_mm_s,.8)*DT
        self.goal[controlled,2] += dz[controlled]
        if self.phase=='seek':
            if ready.all():
                self.walk_start=self.total
                self.last_all=actual.copy()
                self.round=1
                self.transition('lift')
        elif self.phase=='lift':
            u=np.clip(self.age/.65,0,1)
            e=u*u*(3-2*u)
            self.goal[moving,2]=self.phase_start[moving,2]+c.lift_mm*e
            if u>=1 and np.max(abs(self.filtered[moving]))<.13 and ready[support].all():
                self.transition('travel')
        elif self.phase=='travel':
            # No motion if the supporting group loses the calibrated cue.
            if ready[support].all():
                scale=float(np.clip((np.min(self.filtered[support])-.40)/.25,0,1))
                delta=min(.0035*DT*scale, (self.half+1)*c.stride_mm/2000+(self.round-1)*c.stride_mm/1000-self.wrist[0])
                self.wrist[0]+=max(0,delta)
            u=np.clip((self.wrist[0]-self.move_start)*2000/c.stride_mm,0,1)
            self.goal[moving,1]=self.phase_start[moving,1]+c.stride_mm*u
            if u>=1-1e-8:
                self.transition('land')
        elif self.phase=='land':
            if ready.all():
                self.transition('hold')
        elif self.phase=='hold':
            if ready.all() and self.age>=.25:
                self.last_all=actual.copy()
                if self.half==1:
                    if self.round==c.rounds:
                        self.transition('done')
                    else:
                        self.round+=1;self.half=0;self.transition('lift')
                else:
                    self.half=1;self.transition('lift')
        # Redistribution of finger reach into a wrist translation and tilt.
        # All heights come from commanded/observed robot points, not a surface map.
        if self.adaptive:
            reference = self.goal.copy()
            if self.phase in ('lift','travel','land'):
                reference[moving,2] = self.phase_start[moving,2] if self.phase=='lift' else self.phase_start[moving,2]-c.lift_mm
            diff=reference[:,2]-self.origin[:,2]
            centered=self.origin[:,:2]-self.origin[:,:2].mean(0)
            A=np.c_[np.ones(3),centered[:,1],-centered[:,0]]
            fit=np.linalg.solve(A.T@A+np.diag([.01,500.,300.]),A.T@diff)
            target=np.r_[self.start_wrist[1]+.70*fit[0]/1000, np.clip(.65*fit[1:],-np.radians(c.wrist_tilt_deg),np.radians(c.wrist_tilt_deg))]
            limits=np.array([.002,np.radians(c.wrist_tilt_rate_deg_s),np.radians(c.wrist_tilt_rate_deg_s)])*DT
            self.wrist[1:]+=np.clip(target-self.wrist[1:],-limits,limits)
        desired,ik_error=self.kin.solve(self.wrist,self.goal,self.qcmd-self.offset)
        self.qcmd += np.clip(desired+self.offset-self.qcmd,-.003,.003)
        if ik_error>.8:
            self.phase,self.reason='fault',f'IK error {ik_error:.3f} mm'
        elif np.min(self.goal[:,2]-self.origin[:,2]) < -c.max_seek_mm:
            self.phase,self.reason='fault','probe travel limit'
        elif self.age>(25 if self.phase=='seek' else 12):
            self.phase,self.reason='fault','phase timeout'
        if self.phase=='fault':
            self.wrist,self.qcmd,self.goal=previous_wrist,previous_command,previous_goal
        return self.wrist.copy(),self.qcmd.copy(),self.info(actual,residual,moving)

    def info(self,actual,residual,moving):
        return dict(phase=PHASES.index(self.phase),round=self.round,half=self.half,
                    estimate=self.filtered.copy(),residual=residual.copy(),ready=self.count>=self.cfg.settle_s,
                    goal=self.goal.copy(),tip=actual.copy(),moving=moving.copy())
