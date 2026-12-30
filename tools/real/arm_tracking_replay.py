"""Read archived FK pairs, then exercise the controller against a delayed plant."""
from contextlib import redirect_stdout
import io
import json
from pathlib import Path

import numpy as np
from cooking.real import flat_home as home

ROOT = Path(__file__).resolve().parents[2]/'local/research'
OUT = ROOT/'experiments/flat_hover_tracking_01'
FILES = {'home':'flat_home_1798632413939226672.json', 'trip':'retreat5_1798632004919224562.json'}


def recording(kind):
    return json.loads((ROOT/'recordings/omi_right'/FILES[kind]).read_text())


def integrate(p, cmd):
    """Ideal SDK BASE increment, mm and XYZ Euler degrees."""
    x,y,z = np.radians(cmd[3:])
    cx,cy,cz = np.cos([x,y,z])
    sx,sy,sz = np.sin([x,y,z])
    rx = np.array([[1,0,0],[0,cx,-sx],[0,sx,cx]])
    ry = np.array([[cy,0,sy],[0,1,0],[-sy,0,cy]])
    rz = np.array([[cz,-sz,0],[sz,cz,0],[0,0,1]])
    result = p.copy()
    result[:3,3] += cmd[:3]
    result[:3,:3] = rz@ry@rx@p[:3,:3]
    return result


def replay(kind):
    rows = recording(kind)
    a,r = [np.array([row[k] for row in rows]) for k in ('tcp_pose','reference_tcp_pose')]
    t = np.array([row['host_ns']-rows[0]['host_ns'] for row in rows])*1e-9
    assert np.all(np.diff(t)>0) and np.all(np.diff([f['rt_frame'] for f in rows])>0)
    task = (home.Return if kind=='home' else home.RoundTrip)(a[0],0.,reference=r[0])
    report = dict(record=FILES[kind],frames=len(rows))
    gap = (r-a)[:,:3,3]
    report['peak_added_lag_mm'] = np.linalg.norm(gap-gap[0],axis=1).max()
    if kind == 'trip':
        def crossing(p,mm):
            z = p[:,2,3]-p[0,2,3]
            i = np.flatnonzero(z>=mm)[0]
            return np.interp(mm,z[i-1:i+1],t[i-1:i+1])
        report['delay_at_1_to_4_mm_s'] = [crossing(a,v)-crossing(r,v) for v in range(1,5)]
    for i in range(1,len(t)):
        leg = task if kind=='home' else task.leg
        try:
            cmd = task.tick(a[i],t[i],reference=r[i])
        except RuntimeError as exc:
            report.update(stop_s=t[i],reason=str(exc))
            break
        if leg.path.paused is not None:
            assert cmd == home.ZERO
            report.setdefault('pause_s',t[i])
    if kind == 'home':
        delta, mm, _ = home.error(a[-1])
        report['last_frame_forward_lead_mm'] = float(gap[-1]@delta[:3]/mm)
        try:
            home.Return(a[-1],0.,reference=r[-1])
        except RuntimeError as exc:
            report['retry_rejected'] = str(exc)
    return report


def delayed(kind, delay_ticks, *, stall=False):
    row = recording(kind)[0]
    a,r = (np.array(row[k]) for k in ('tcp_pose','reference_tcp_pose'))
    task = (home.Return if kind=='home' else home.RoundTrip)(a,0.,reference=r)
    start = a.copy()
    queue = [home.ZERO]*delay_ticks
    report = dict(delay_ticks=delay_ticks, stall=stall)
    peak = advance = 0.
    for i in range(1,302):
        now = i/home.RATE
        leg = task if kind=='home' else task.leg
        try:
            cmd = task.tick(a,now,reference=r)
        except RuntimeError as exc:
            report['reason'] = str(exc)
            break
        peak = max(peak,leg.path.lag)
        advance = max(advance,leg.path.sent)
        if kind=='trip' and not task.outbound and 'turn_s' not in report:
            report.update(turn_s=now,settled_retreat_mm=a[2,3]-start[2,3])
        if task.done:
            break
        r = integrate(r,cmd)
        if not stall:
            queue.append(cmd)
            a = integrate(a,queue.pop(0))
    report.update(completed=task.done,duration_s=now,peak_added_lag_mm=peak,
                  largest_leg_command_mm=advance,final_error_mm=home.error(a)[1])
    if task.done:
        # Delayed increments can still be in flight after the sender exits.
        for increment in queue:
            a = integrate(a,increment)
            _, mm, deg = home.error(a)
            assert mm <= leg.settle[0] and deg <= leg.settle[1]
        report['after_queue_mm'] = home.error(a)[1]
    return report


def main():
    OUT.mkdir(parents=True,exist_ok=True)
    audit = {k: replay(k) for k in FILES}
    (OUT/'replay.json').write_text(json.dumps(audit,indent=2,ensure_ascii=False)+'\n')
    print(audit)
    ticks = int(round(np.median(audit['trip']['delay_at_1_to_4_mm_s'])*home.RATE))
    with redirect_stdout(io.StringIO()):
        sweep = {i:{k:delayed(k,i) for k in FILES} for i in range(11,17)}
    (OUT/'sweep.json').write_text(json.dumps(sweep,indent=2,ensure_ascii=False)+'\n')
    cases = dict(sweep[ticks])
    cases['stall'] = delayed('home',0,stall=True)
    print(cases)
    (OUT/'delay.json').write_text(json.dumps(cases,indent=2,ensure_ascii=False)+'\n')
    assert not cases['stall']['completed'] and cases['stall']['largest_leg_command_mm'] <= .63
    assert all(cases[k]['completed'] for k in FILES)
    assert all(row['pause_s'] < row['stop_s'] for row in audit.values())
    assert 'retry_rejected' in audit['home']


if __name__ == '__main__':
    main()
