"""MuJoCo kinematic attribution and controller regression on archived V6 rollouts."""
import json
import numpy as np
import mujoco as mj

from cooking.real import flat_home as home
from .arm_tracking_replay import FILES, OUT, integrate, recording
from .retreat5_sim import load, pose


def attribution(m,d,kind):
    """Replace one joint at a time by echo change plus its initial encoder value."""
    rows = recording(kind)
    q,echo = (np.array([f[key] for f in rows]) for key in ('q_deg','controller_cmd_deg'))
    p,r = (np.array([f[key] for f in rows])[:,:3,3] for key in ('tcp_pose','reference_tcp_pose'))
    lag = (r-p)-(r-p)[0]
    i = int(np.argmax(np.linalg.norm(lag,axis=1)))
    def fk(target):
        d.qpos[:7] = np.radians(target)
        mj.mj_kinematics(m,d)
        return pose(d)[:3,3]
    raw = np.array([fk(x) for x in q])
    max_err = np.linalg.norm(raw-p,axis=1).max()
    assert max_err < .01
    ideal = q[0]+echo[i]-echo[0]
    cases = []
    for j in range(7):
        mixed = q[i].copy()
        mixed[j] = ideal[j]
        cases.append(lag[i]-(fk(mixed)-raw[i]))
    residuals = np.array(cases)
    assert np.argmin(abs(residuals[:,2]))==1
    return dict(peak_frame=i, max_fk_difference_mm=float(max_err),
                observed_xyz_mm=lag[i].tolist(),
                remaining_dz_by_replaced_joint_mm=residuals[:,2].tolist(),
                after_j2_xyz_mm=residuals[1].tolist(),
                after_j2_norm_mm=float(np.linalg.norm(residuals[1])),
                j2_z_reduction_fraction=float(1-abs(residuals[1,2]/lag[i,2])))


def replay_run(m,d,kind,suffix):
    folder = OUT/('mujoco_'+kind+suffix)
    with np.load(folder/'run.npz') as run:
        trajectory,commands = run['qpos'],run['increments']
    assert len(trajectory)==(len(commands)-1)*20
    ref = np.array(recording(kind)[0]['reference_tcp_pose'])
    task = (home.RoundTrip if kind=='trip' else home.Return)(pose(d),0.,reference=ref)
    for i, prior in enumerate(commands):
        if i:
            d.qpos[:54] = trajectory[i*20-1]
            mj.mj_kinematics(m,d)
        cmd = home.ZERO if i==0 else task.tick(pose(d),i/home.RATE,reference=ref)
        np.testing.assert_allclose(cmd,prior,atol=1e-8,rtol=0)
        ref = integrate(ref,cmd)
    assert task.done
    return len(commands)


def main():
    results = {}
    for kind in FILES:
        m,d,_ = load(kind)
        initial = d.qpos.copy()
        results[kind] = attribution(m,d,kind)
        for suffix in ('','_delay'):
            d.qpos[:] = initial
            mj.mj_forward(m,d)
            results[kind]['replayed_commands'+suffix] = replay_run(m,d,kind,suffix)
    (OUT/'response_sim.json').write_text(json.dumps(results,indent=2)+'\n')
    print(json.dumps(results,indent=2))


if __name__ == '__main__':
    main()
