"""SDK04 boundary for the existing accepted-command receiver.

No vendor imports or device access at module import. Runtime joint/tool calls
are sent by SDK04 immediately; clear_set/send_cmd are compatibility no-ops.
The explicit legacy mode 3 means joint impedance, never SDK04 mode number 3.
"""
import hashlib
import importlib.util
import ipaddress
import json
import math
from pathlib import Path
import time

from .joint_impedance import validate_joint_impedance


def vector(values, count):
    values = [float(v) for v in values]
    if len(values) != count or not all(math.isfinite(v) for v in values):
        raise ValueError(f'expected {count} finite values')
    return values


def observed_arms_deg(snapshot):
    """Optional telemetry from the same SDK frame, never a command or reference.

    An absent, faulted or unpopulated peer slot must not block the selected
    arm's feedback. No second SDK request and no synthetic zero padding.
    """
    result = {}
    for index, side in enumerate(("A", "B")):
        try:
            arm = snapshot["arms"][index]
            if arm["state"]["err"] != 0:
                continue
            q = vector(arm["fb"]["fb_pos"], 7)
            if any(q):
                result[side] = q
        except (IndexError, KeyError, TypeError, ValueError, OverflowError):
            continue
    return result


def matrix(value):
    if not isinstance(value, (list, tuple)) or len(value) != 4:
        raise ValueError('SDK04 did not return a pose matrix')
    rows = [vector(row, 4) for row in value]
    if max(abs(v-e) for v,e in zip(rows[3], [0.,0.,0.,1.])) > 1e-6:
        raise ValueError('invalid homogeneous matrix')
    for i in range(3):
        for j in range(3):
            if abs(sum(rows[i][k]*rows[j][k] for k in range(3)) - (i==j)) > 1e-5:
                raise ValueError('nonrigid SDK04 pose')
    a,b,c = rows[:3]
    det = a[0]*(b[1]*c[2]-b[2]*c[1])-a[1]*(b[0]*c[2]-b[2]*c[0])+a[2]*(b[0]*c[1]-b[1]*c[0])
    if abs(det-1.) > 1e-5:
        raise ValueError('improper SDK04 rotation')
    return rows


def multiply(a, b):
    return [[sum(a[i][k]*b[k][j] for k in range(4)) for j in range(4)] for i in range(4)]


def inverse(a):
    a = matrix(a)
    return [[a[j][i] for j in range(3)]+[-sum(a[j][i]*a[j][3] for j in range(3))]
            for i in range(3)]+[[0.,0.,0.,1.]]


JACOBIAN_COND_LIMIT = 1e6


def tcp_wrench_from_joint_torque(jacobian, joint_torque, cond_limit=JACOBIAN_COND_LIMIT):
    """Least-squares w with J^T w = tau: [Fx,Fy,Fz N, Tx,Ty,Tz N·m] at TCP, BASE axes.

    An equivalent-load estimate from joint external-torque estimates, not a
    force-sensor reading. Returns (wrench or None, details); never fills zeros.
    """
    import numpy as np
    J = np.asarray(jacobian, dtype=float)
    tau = np.asarray(joint_torque, dtype=float)
    if J.shape != (6,7) or tau.shape != (7,):
        return None, dict(reason='bad_shape')
    if not (np.isfinite(J).all() and np.isfinite(tau).all()):
        return None, dict(reason='nonfinite_input')
    norms = np.linalg.norm(J, axis=1)
    if np.any(norms == 0):
        return None, dict(reason='zero_jacobian_row')
    cond = float(np.linalg.cond(J/norms[:,None]))
    wrench, *_ = np.linalg.lstsq(J.T, tau, rcond=None)
    residual = float(np.linalg.norm(J.T@wrench - tau))
    details = dict(jacobian_cond=cond, fit_residual_nm=residual)
    if not math.isfinite(cond) or cond > cond_limit:
        return None, dict(details, reason='ill_conditioned_jacobian')
    if not np.isfinite(wrench).all():
        return None, dict(details, reason='nonfinite_wrench')
    return wrench.tolist(), dict(details, reason='ok')


def load_sdk(root):
    root = Path(root).resolve()
    manifest = root/'manifest.json'
    if manifest.exists():
        hashes = json.loads(manifest.read_text())['files']
        for name in ('PYTHON_SDK/GentoRobot.py', 'PYTHON_SDK/libGentoSDKPY.so'):
            if hashlib.sha256((root/name).read_bytes()).hexdigest() != hashes[name]:
                raise RuntimeError('SDK04 file changed: '+name)
    path = root/'PYTHON_SDK/GentoRobot.py'
    spec = importlib.util.spec_from_file_location('_omi_vendor_sdk04', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module



def valid_feedback_format(callback):
    from functools import wraps
    @wraps(callback)
    def checked(*args,**kwargs):
        try:return callback(*args,**kwargs)
        except (KeyError,IndexError,TypeError,ValueError) as exc:
            raise RuntimeError('SDK04 malformed feedback: '+str(exc)) from exc
    return checked


def controller_state_fault(state):
    """RT state is authoritative, even if frames advance or a mode query lags."""
    if not isinstance(state, dict) or any(type(state.get(k)) is not int for k in ('cur', 'cmd', 'err')):
        return 'SDK04 malformed controller state'
    if state['err'] != 0:
        return f"SDK04 controller error {state['err']} (mode {state['cur']})"
    if state['cur'] not in (1, 2, 3, 11):
        return f"SDK04 controller mode {state['cur']} is not motion-ready"
    return None


class Robot04:
    """Normalize return codes and feedback for the selected receiver arm."""
    def __init__(self, module, *, native=None, clock=time.monotonic, feedback_timeout=.25):
        self.module = module
        self.native = native if native is not None else module.GentoRobot(precision=9)
        self.clock = clock
        self.timeout = feedback_timeout
        self.last_frame = None
        self.last_change = None
        self.connected = False
        self.last_return = None
        self.command_attempts = 0
        self.commands_accepted = 0
        self.last_target = None
        self.allow_targets = True
        self.required_mode = None
        self.blocked_command_attempts = 0
        self.qualification_feedback_unavailable = False
        self.zero_frame_retries = 0

    def connect(self, robot_ip):
        address = ipaddress.IPv4Address(robot_ip)
        self.last_return = self.native.link(*address.packed, log_level=self.module.FXLogMask.FX_LOG_ERROR_FLAG)
        if self.last_return < 0:
            raise RuntimeError(f'SDK04 link failed: {self.last_return}')
        self.connected = True
        self.sdk_version = self.native.get_sdk_version()
        self.controller_version = self.native.get_controller_version()
        sdk, controller = int(self.sdk_version,16), int(self.controller_version,16)
        if sdk>>16 != 4 or sdk>>8 != controller>>8:
            raise RuntimeError(f'SDK04 version mismatch: SDK {self.sdk_version}, controller {self.controller_version}')
        return True

    def _feedback_snapshot(self):
        if self.qualification_feedback_unavailable:
            raise RuntimeError('SDK04 feedback intentionally unavailable for static qualification')
        if not self.connected or self.native.check_link_state() != 1:
            raise RuntimeError('SDK04 feedback link unavailable')
        data = self.native.get_rt_dict()
        if 'error' in data:
            raise RuntimeError(str(data['error']))
        frame = int(data['frame_serial']);now = self.clock()
        # A transient zero has been observed at the RT counter wrap interval.
        # Never accept it as feedback. With an already fresh stream, make one
        # bounded reread for the next positive frame instead of latching a
        # fault on a single counter-boundary sample. Startup/persistent zeros,
        # link failures and the existing stale-frame deadline still fail shut.
        if (frame==0 and self.last_frame is not None and self.last_frame>0
                and 0<=now-self.last_change<=self.timeout):
            retry_start=now;self.zero_frame_retries+=1
            time.sleep(.002)
            if self.native.check_link_state()!=1:
                raise RuntimeError('SDK04 feedback link unavailable')
            data=self.native.get_rt_dict();now=self.clock()
            if now-retry_start>min(.01,self.timeout):
                raise RuntimeError('SDK04 zero-frame reread deadline exceeded')
            if 'error' in data:raise RuntimeError(str(data['error']))
            frame=int(data['frame_serial'])
        if frame <= 0:
            raise RuntimeError(f'SDK04 feedback has no valid frame (serial={frame})')
        if frame != self.last_frame:
            self.last_frame,self.last_change = frame,now
        elif now-self.last_change > self.timeout:
            raise RuntimeError('SDK04 feedback frame stale')
        return data

    @valid_feedback_format
    def subscribe(self, unused=None):
        data = self._feedback_snapshot()
        frame = int(data['frame_serial'])
        outputs,states = [],[]
        if len(data['arms']) != 2:
            raise RuntimeError('SDK04 feedback arm count mismatch')
        for i,arm in enumerate(data['arms']):
            fb = arm['fb'];mode = self.native.current_state(i)
            # Only the two receiver-supported modes receive legacy aliases.
            legacy = {0:0,1:1,2:3,11:4,3:5,100:100}.get(mode,1000+mode)
            states.append(dict(cur_state=legacy,cmd_state=arm['state']['cmd'],
                               err_code=arm['state']['err'],sdk04_mode=mode,raw_state=arm['state']))
            outputs.append(dict(frame_serial=frame,fb_joint_pos=vector(fb['fb_pos'],7),
                fb_joint_vel=vector(fb['fb_vel'],7),fb_joint_sToq=vector(fb['fb_sensor'],7),
                fb_joint_cmd=vector(fb['cmd_pos'],7)))
        return dict(outputs=outputs,states=states,sdk04_frame_serial=frame)

    @valid_feedback_format
    def load_feedback(self, arm_index):
        """Raw selected-arm RT values; one snapshot, unrounded beyond the SDK wrapper."""
        data = self._feedback_snapshot()
        fb = data['arms'][arm_index]['fb']
        received = (data['arms'][arm_index].get('cmd') or {}).get('joint_pos')
        return dict(rt_frame=int(data['frame_serial']),
            observed_arms_deg=observed_arms_deg(data),
            controller_state=dict(data['arms'][arm_index]['state']), **self._user_feedback(data),
            controller_cmd_deg=vector(received,7) if received is not None else None,
            q_deg=vector(fb['fb_pos'],7), qd=vector(fb['fb_vel'],7),
            servo_cmd_deg=vector(fb['cmd_pos'],7),
            ext_torque=vector(fb['fb_ext_torque'],7), sensor_torque=vector(fb['fb_sensor'],7),
            gravity_torque=vector(fb['fb_gravity_torque'],7),
            base_force_est=vector(fb['base_force'],6), flange_ft=vector(fb['flange_force'],6))

    @valid_feedback_format
    def require_motion_ready(self, arm_index):
        data = self._feedback_snapshot()
        state = data['arms'][arm_index]['state']
        reason = controller_state_fault(state)
        if reason:raise RuntimeError(reason)
        if self.required_mode is not None and (arm_index != 1 or
                state['cur'] != self.required_mode or state['cmd'] != self.required_mode):
            raise RuntimeError(f'右臂模式与接收端不符，停止下发 {state}')
        return dict(state)

    def load_tool(self, arm_index):
        """Controller-side tool configuration (SG); not synchronized with RT frames."""
        data = self.native.get_sg_dict()
        if 'error' in data:
            raise RuntimeError(str(data['error']))
        tool = data['arms'][arm_index]['set']
        result = dict(sg_frame=int(data['frame_serial']), tool_kine=vector(tool['tool_kine'],6),
                    tool_dyna=vector(tool['tool_dyna'],10))
        # SG set values, independent of RT feedback and ROS launch defaults.
        for name in ('joint_k', 'joint_d'):
            if name in tool:
                result[name] = vector(tool[name], 7)
        if self.required_mode == 1:
            for name in ('vel_ratio', 'acc_ratio'):
                result[name] = tool[name]
        return result

    @staticmethod
    def clear_set(): return True

    @staticmethod
    def send_cmd(): return True

    def set_joint_cmd_pose(self, arm, joints):
        if not self.allow_targets:
            self.blocked_command_attempts += 1
            self.last_return = 'static_qualification_targets_disabled'
            return False
        # Actual native call happens here, so receiver rejection checks see its
        # real result before updating the accepted target anchor.
        self.command_attempts += 1
        obj = {'A':0,'B':1}[arm]
        self.require_motion_ready(obj)
        state = self.native.current_state(obj)
        if self.required_mode is not None and state != self.required_mode:
            raise RuntimeError('发送前 SDK 模式发生变化，停止下发')
        if state not in (1,2,3,11):     # position, joint impedance, Cartesian impedance, PD
            self.last_return = 'unsupported_or_faulted_mode_'+str(state)
            return False
        target = vector(joints,7)
        # PD feed-forward mode (11) has its own command entry
        send = self.native.runtime_set_joint_pos_pd_cmd if state == 11 else self.native.runtime_set_joint_pos_cmd
        self.last_return = send(obj,target)
        if self.last_return == 0:
            self.commands_accepted += 1
            self.last_target = target
        return self.last_return == 0

    def enable_pd_diagnostics(self, arm_index):
        """Ask the controller to report its internal feed-forward torque and the PD gains it uses
        on user feedback channels 0-2 (feedback selection only; control is unchanged)."""
        base = 100 * (arm_index + 1)          # USER_FBK_ARM0_* = 100.., ARM1 = 200..
        self.user_fbk = {0: ('ffd_torque_nm', base), 1: ('pd_k_in_use', base + 7), 2: ('pd_d_in_use', base + 8)}
        return [self.native.system_set_user_fbk_type(ch, kind) for ch, (_, kind) in self.user_fbk.items()]

    def _user_feedback(self, data):
        fbk, out = data.get('system_user_fbk') or {}, {}
        for ch, (name, kind) in getattr(self, 'user_fbk', {}).items():
            if (fbk.get('types') or [None] * 4)[ch] == kind:
                out[name] = fbk['chn'][ch][:7]
        return out

    def diagnostics(self, arm):
        obj = {'A':0,'B':1}[arm]
        data = self.native.get_rt_dict()
        if 'error' in data:raise RuntimeError(str(data['error']))
        sg = self.native.get_sg_dict()
        sg_arm = (sg.get('arms') or [{}, {}])[obj] if 'error' not in sg else {}
        pd = dict(pd_cmd_quality=(sg_arm.get('get') or {}).get('pd_cmd_quality'),
                  pd_k_set=(sg_arm.get('set') or {}).get('pd_k'), pd_d_set=(sg_arm.get('set') or {}).get('pd_d'),
                  **self._user_feedback(data))
        current = data['arms'][obj]
        echoed = current.get('cmd',{}).get('joint_pos')
        actual = current['fb']['fb_pos']
        return dict(pd=pd,sdk_attempts=self.command_attempts,sdk_accepted=self.commands_accepted,
            feedback_zero_frame_rereads=self.zero_frame_retries,
            targets_enabled=self.allow_targets,qualification_blocked_targets=self.blocked_command_attempts,
            qualification_feedback_unavailable=self.qualification_feedback_unavailable,
            sdk_return=self.last_return,frame_serial=data['frame_serial'],
            mode=self.native.current_state(obj),state=current['state'],
            requested_joint_deg=self.last_target,controller_received_joint_deg=echoed,
            servo_joint_command_deg=current['fb']['cmd_pos'],feedback_joint_deg=actual,
            target_echo_max_error_deg=(max(abs(a-b) for a,b in zip(self.last_target,echoed))
                if self.last_target is not None and echoed is not None else None))

    def set_tool(self, arm, kineParams, dynamicParams):
        self.last_return = self.native.runtime_set_tool_kd({'A':0,'B':1}[arm],
            vector(kineParams,6),vector(dynamicParams,10))
        return self.last_return == 0

    def switch_mode(self, arm, legacy_mode, k, d, imp_vel_acc_pct=(10.,10.), pd_cycle_ms=None, pd_vel_acc_pct=(100.,100.),
                    cart=None):
        obj = {'A':0,'B':1}[arm]
        if legacy_mode == 5:
            # Cartesian impedance: joint targets are still sent; the controller springs the TCP pose
            if cart is None:
                raise ValueError('Cartesian impedance needs cart=dict(k, d, ref_type, vel_acc_pct)')
            vel, acc = map(float, cart['vel_acc_pct'])
            self.last_return = self.native.switch_to_imp_cart_mode(
                obj, 2000, int(cart['ref_type']), [0.,0.,0.], vel, acc, vector(cart['k'],7), vector(cart['d'],7))
            return self.last_return == 0 and self.native.current_state(obj) == 3
        if legacy_mode == 4:
            # PD feed-forward (vendor's teleop mode; needs JointPIDCtlType=1 in the controller robot.ini)
            if pd_cycle_ms is None:
                raise ValueError('PD mode needs the command cycle time in ms')
            self.last_return = self.native.config_set_pd_cmd_cycle_time(int(pd_cycle_ms))
            if self.last_return != 0:
                return False
            vel, acc = map(float, pd_vel_acc_pct)
            self.last_return = self.native.switch_to_pd_mode(obj,2000,vel,acc,vector(k,7),vector(d,7))
            return self.last_return == 0 and self.native.current_state(obj) == 11
        if legacy_mode == 1:
            self.last_return = self.native.switch_to_position_mode(obj,2000,30.,30.)
            expected = 1
        elif legacy_mode == 3:
            vel, acc = map(float, imp_vel_acc_pct)
            k, d = vector(k,7), vector(d,7)
            validate_joint_impedance(k, d)
            self.last_return = self.native.switch_to_imp_joint_mode(obj,2000,vel,acc,k,d)
            expected = 2
        else:
            raise ValueError('SDK04 receiver supports legacy modes 1, 3, 4 (PD) and 5 (Cartesian impedance) only')
        return self.last_return == 0 and self.native.current_state(obj) == expected

    def release_robot(self):
        try:
            self.native.unlink()
        finally:
            self.connected = False
            self.native.cleanup()


class Kinematics04:
    def __init__(self, robot, arm_index):
        self.robot,self.arm_index = robot,arm_index
        result = robot.native.init_single_arm_config(arm_index)
        if result != 0:
            raise RuntimeError(f'SDK04 kinematics initialization failed: {result}')

    def fk(self, joints):
        try:
            return matrix(self.robot.native.forward_kinematics(self.arm_index,vector(joints,7)))
        except (TypeError,ValueError):
            return None

    def jacobian(self, joints):
        """6x7 at the local-kinematics TCP, SDK BASE axes; rows v[m/rad], w[rad/rad]."""
        try:
            rows = self.robot.native.jacobian(self.arm_index,vector(joints,7))
            if not isinstance(rows,(list,tuple)) or len(rows) != 6:
                return None
            return [vector(row,7) for row in rows]
        except (TypeError,ValueError):
            return None

    def xyzabc_to_mat4x4(self, pose):
        return matrix(self.robot.native.xyzabc2matrix(vector(pose,6)))

    def set_tool_kine(self, tool):
        return self.robot.native.set_tool(self.arm_index,matrix(tool)) == 0

    def remove_tool_kine(self):
        return self.robot.native.remove_tool(self.arm_index) == 0


class Tcp04:
    """Same BASE/TCP incremental pose formulas as the existing TCP helper."""
    def __init__(self, kine):
        self.kine = kine
        self.tool = None

    def remove_tool_and_user_frame(self):
        # This owned SDK04 handle has no additional user-frame transformation.
        self.tool = None
        return self.kine.remove_tool_kine()

    def calibrate_tcp_tool(self, base_flange, base_tcp):
        tool = matrix(multiply(inverse(base_flange),matrix(base_tcp)))
        ok = self.kine.set_tool_kine(tool)
        if ok:self.tool = tool
        return ok,tool

    def solve_tcp_delta_ik(self, current_joints, delta_trans_mm, delta_rot_deg, frame):
        target = None
        try:
            if frame not in (0,1):return False,None,None
            q = vector(current_joints,7);delta = vector(delta_trans_mm,3)
            rot = self.kine.xyzabc_to_mat4x4([0.,0.,0.]+vector(delta_rot_deg,3))
            current = matrix(self.kine.fk(q))
            target = multiply(rot,current) if frame==0 else multiply(current,rot)
            for i in range(3):
                target[i][3] = current[i][3]+(delta[i] if frame==0 else
                    sum(current[i][j]*delta[j] for j in range(3)))
            target = matrix(target)
            robot = self.kine.robot
            params = robot.module.FX_InvKineSolverParams()
            for i,value in enumerate(q):params.m_Input_IK_RefJoint[i] = value
            for i,value in enumerate(sum(target,[])):params.m_Input_IK_TargetTCP[i] = value
            params.m_Input_IK_ZSPType = 0  # NEAR_REF, same as previous helper
            result = robot.native.inverse_kinematics(self.kine.arm_index,params)
            if not isinstance(result,robot.module.FX_InvKineSolverParams):return False,None,target
            if result.m_Output_IsOutRange or result.m_Output_IsJntExd:return False,None,target
            return True,vector(result.m_Output_RetJoint,7),target
        except (TypeError,ValueError,OverflowError):
            return False,None,target


class ArrivalProbe:
    """Diagnostic: when does the controller see each new joint target?

    A background thread polls the 1 kHz RT feedback and records the controller frame at which
    arms[i].cmd.joint_pos changes. Intervals between arrivals (in controller frames = ms) show
    whether UDP delivery is as regular as the receiver's sending. Off unless enabled.
    """

    def __init__(self, robot, arm_index, poll_s=.0002, csv_path=None):
        import threading
        self.robot, self.arm_index, self.poll_s = robot, arm_index, poll_s
        self.csv = None
        if csv_path:
            # every controller frame the thread sees: what the controller holds as target vs what the arm does
            self.csv = open(csv_path, 'w', buffering=1 << 16)
            joints = lambda name: ','.join(f'{name}_{j + 1}' for j in range(7))
            self.csv.write('rt_frame,host_ns,' + ','.join(joints(n) for n in (
                'cmd_received_deg', 'q_deg', 'qd_dps', 'servo_cmd_deg', 'ext_torque_nm')) + ',state,err\n')
        self.lock = threading.Lock()
        self.arrivals, self.polls, self.frames_seen = [], 0, set()
        self.stop_event = threading.Event()
        self.thread = threading.Thread(target=self._run, daemon=True)
        self.thread.start()

    def _run(self):
        import time
        last = None
        while not self.stop_event.is_set():
            try:
                data = self.robot.native.get_rt_dict()
                frame = int(data['frame_serial'])
                target = tuple((data['arms'][self.arm_index].get('cmd') or {}).get('joint_pos') or ())
            except Exception:
                time.sleep(.001)
                continue
            if self.csv is not None and frame != getattr(self, 'last_written', None):
                self.last_written = frame
                arm = data['arms'][self.arm_index]
                fb = arm['fb']
                row = [frame, time.time_ns()] + list(target or [float('nan')] * 7) + list(fb['fb_pos']) + \
                    list(fb['fb_vel']) + list(fb['cmd_pos']) + list(fb['fb_ext_torque']) + \
                    [arm['state']['cur'], arm['state']['err']]
                self.csv.write(','.join(map(str, row)) + '\n')
            with self.lock:
                self.polls += 1
                self.frames_seen.add(frame)
                if target and target != last:
                    if last is not None:
                        self.arrivals.append(frame)
                    last = target
            time.sleep(self.poll_s)

    def stats(self):
        """Arrival intervals since the last call, in controller frames (1 ms)."""
        with self.lock:
            arrivals, frames, polls = self.arrivals, self.frames_seen, self.polls
            self.arrivals, self.frames_seen, self.polls = arrivals[-1:], set(), 0
        if len(frames) > 1:
            span = max(frames) - min(frames) + 1
            coverage = len(frames) / span
        else:
            coverage = None
        gaps = sorted(b - a for a, b in zip(arrivals, arrivals[1:]) if 0 <= b - a < 100000)
        if not gaps:
            return dict(arrivals=0, frame_coverage=coverage)
        counts = {}
        for g in gaps:
            counts[g] = counts.get(g, 0) + 1
        return dict(arrivals=len(gaps), p50=gaps[len(gaps) // 2], p99=gaps[int(len(gaps) * .99)], max=gaps[-1],
                    min=gaps[0], histogram=dict(sorted(counts.items())[:12]), frame_coverage=round(coverage, 3) if coverage else None,
                    polls=polls)

    def close(self):
        self.stop_event.set()
        self.thread.join(timeout=1)
        if self.csv is not None:
            self.csv.close()
