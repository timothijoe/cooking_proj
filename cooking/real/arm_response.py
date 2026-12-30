"""Offline analysis of B-arm frame pairs. No control, transport, or device imports."""
import numpy as np


FIELDS = ('host_ns', 'rt_frame', 'arm', 'controller_state', 'q_deg', 'reference_joint_deg',
          'controller_cmd_deg', 'servo_cmd_deg', 'controller_tool', 'jacobian',
          'jacobian_rows', 'tcp_pose', 'reference_tcp_pose', 'envelope_anchor_mm',
          'sensor_torque', 'gravity_torque', 'ext_torque', 'comp_offset_deg')


def feedback_snapshot(fb):
    """Keep all four joint signals from the same decoded ROS message."""
    return {k: fb.get(k) for k in FIELDS}


def _array(rows, key, width):
    data = np.array([r[key] for r in rows], dtype=float)
    if data.shape != (len(rows), width) or not np.isfinite(data).all():
        raise ValueError(f'{key} 格式无效')
    return data


def _xyz(rows, prefix):
    name = (prefix or 'actual_')+'xyz_mm'
    if name in rows[0]:
        return _array(rows, name, 3)
    p = np.array([row[prefix+'tcp_pose'] for row in rows], dtype=float)
    if p.shape != (len(rows),4,4) or not np.isfinite(p).all():
        raise ValueError('位姿格式无效')
    return p[:,:3,3]


def _crossing(command, measured, threshold):
    """Interpolate at the first crossing only. Never extrapolate."""
    hits = np.flatnonzero(abs(command) >= threshold)
    if not len(hits):
        return None
    i = hits[0]
    weight = (np.copysign(threshold,command[i])-command[i-1])/(command[i]-command[i-1])
    return float(measured[i-1]+weight*(measured[i]-measured[i-1]))


def response(rows, *, snapshot=None):
    """Separate FK reference, RT input echo, RT output command and encoder feedback.

    Archived short traces need a nearby Jacobian. New records carry the Jacobian,
    state and SG settings directly. Always report linearization residuals.
    """
    if len(rows) < 2:
        raise ValueError('至少需要两帧')
    for key in ('host_ns','rt_frame'):
        if not all(b[key] > a[key] for a,b in zip(rows,rows[1:])):
            raise ValueError(f'{key} 未递增')
    q, target, echo = (_array(rows,key,7) for key in
                       ('q_deg','reference_joint_deg','controller_cmd_deg'))
    actual, ref = _xyz(rows,''), _xyz(rows,'reference_')
    # One segment at a time. Static impedance offsets are not motion.
    lag = ref-actual-(ref[0]-actual[0])
    peak = int(np.argmax(np.linalg.norm(lag,axis=1)))
    dq, dc = q-q[0],echo-echo[0]
    result = dict(frames=len(rows), duration_s=(rows[-1]['host_ns']-rows[0]['host_ns'])*1e-9,
                  peak_s=(rows[peak]['host_ns']-rows[0]['host_ns'])*1e-9,
                  peak_added_xyz_mm=lag[peak].tolist(),
                  end_ref_dz_mm=float(ref[-1,2]-ref[0,2]),
                  end_measured_dz_mm=float(actual[-1,2]-actual[0,2]),
                  max_ref_echo_deg=float(abs(target-echo).max()),
                  end_echo_change_deg=dc[-1].tolist(),end_q_change_deg=dq[-1].tolist(),
                  j2_measured_at_0p075_deg=_crossing(dc[:,1],dq[:,1],.075))
    if rows[0].get('servo_cmd_deg') is not None:
        servo = _array(rows,'servo_cmd_deg',7)
        result.update(max_servo_measured_deg=float(abs(servo-q).max()),
                      j2_servo_change_deg=float(servo[-1,1]-servo[0,1]),
                      j2_peak_echo_servo_change_deg=float((dc-(servo-servo[0]))[peak,1]))
    src = snapshot if snapshot is not None else rows[0]
    if src.get('jacobian') is not None:
        jac = np.asarray(src['jacobian'],float)
        if (src.get('jacobian_rows') != 'v_m_per_rad,w_rad_per_rad' or
                jac.shape != (6,7) or not np.isfinite(jac).all()):
            raise ValueError('雅可比或单位不符')
        # Split the excess tracking error by joint, with a common local J.
        parts = np.radians(dc-dq)[:,None,:] * (1000*jac[:3])
        residual = np.linalg.norm(lag-parts.sum(axis=2),axis=1)
        z = parts[peak,2]
        result.update(peak_z_terms_mm=z.tolist(), dominant_z_joint=int(abs(z).argmax()+1),
                      jacobian_source_ns=src['host_ns'], max_residual_mm=float(residual.max()),
                      j2_mm_per_degree=float(1000*np.radians(jac[2,1])))
    tool = src.get('controller_tool') or {}
    if 'joint_k' in tool and 'joint_d' in tool:
        result.update(joint_k=tool['joint_k'], joint_d=tool['joint_d'],
                      controller_state=src.get('controller_state'), sg_frame=tool.get('sg_frame'))
    return result


def summary(r):
    text = (f"J2 控制器目标变化 {r['end_echo_change_deg'][1]:+.5f}°，"
            f"实测变化 {r['end_q_change_deg'][1]:+.5f}°。"
            f"参考与控制器目标最大差 {r['max_ref_echo_deg']:.6f}°。")
    if 'max_servo_measured_deg' in r:
        text += f"伺服指令反馈与实测最大差 {r['max_servo_measured_deg']:.6f}°。"
    if 'peak_z_terms_mm' in r and r['max_residual_mm'] < .05:
        j = r['dominant_z_joint']
        text += (f"新增三维偏差峰值时，Z 偏差 {r['peak_added_xyz_mm'][2]:+.3f} mm，"
                 f"其中 J{j} 约 {r['peak_z_terms_mm'][j-1]:+.3f} mm。")
    return text
