"""Offline MuJoCo jog. One forward/back input moves the right wrist horizontally 3 mm."""
import argparse
import time

import mujoco as mj
import numpy as np

from cooking.real.gamepad_control import ABS_RY, BTN_TR, Mapping
from cooking.sim2real.wrist_frames import axes_for, scene, solve

STEP_MM = 3.
DURATION = .6
SAMPLES = 30


def step_vector(palm, direction):
    """World metres. r_mount already contains the Wuji mounting correction."""
    if direction not in (-1, 1) or not np.isfinite(palm).all():
        raise ValueError('Invalid direction or orientation')
    forward = axes_for('horizontal', None, palm)[:, 0]
    return direction * STEP_MM * .001 * forward


class Trigger:
    """One deflection per centre crossing. Never queue an input during a move."""
    def __init__(self):
        self.ready = False
        self.released = False
        self.mapping = Mapping()

    def tick(self, axis, busy):
        if not np.isfinite(axis) or busy:
            self.ready = False
        elif abs(axis) <= .15:
            self.ready = True
        elif self.ready and abs(axis) >= .65:
            self.ready = False
            return 1 if axis > 0 else -1
        return 0

    def gamepad(self, pad, busy):
        connected = pad.poll()
        rb = pad.buttons.get(BTN_TR, False)
        y = pad.axes.get(ABS_RY, 0.)
        other = {k: v for k, v in pad.axes.items() if k != ABS_RY}
        conflict = any(v and k != BTN_TR for k, v in pad.buttons.items())
        conflict |= any(k == BTN_TR and not down for k, down, _ in pad.button_events)
        if not connected or conflict or self.mapping.action(other).any():
            self.released = self.ready = False
            return 0, False
        if not rb:
            self.released = abs(y) <= .15
            self.ready = False
            return 0, False
        if not self.released:
            return 0, False
        return self.tick(-y, busy), True


class Jog:
    def __init__(self, tilted=False):
        self.m, self.d = scene()
        if tilted:
            from cooking.sim2real.wrist_pivots import initial
            initial(self.m, self.d)
        self.mount = self.d.body('r_mount')
        self.start = self.mount.xpos.copy()
        self.heading = step_vector(self.rotation, 1) / (STEP_MM * .001)
        self.planner = mj.MjData(self.m)
        right = {self.m.body('Base_R').id}
        for b in range(1, self.m.nbody):
            if self.m.body_parentid[b] in right:
                right.add(b)
        self.geoms = {i for i, b in enumerate(self.m.geom_bodyid) if b in right}
        self.path = None
        self.status = 'Ready'

    @property
    def rotation(self):
        return self.mount.xmat.reshape(3, 3).copy()

    @property
    def offset(self):
        return (self.mount.xpos - self.start) * 1000

    @property
    def busy(self):
        return self.path is not None

    def plan(self, direction):
        """Check the full path in a scratch simulation before changing the display."""
        p, rot = self.mount.xpos.copy(), self.rotation
        delta = step_vector(rot, direction)
        d = self.planner
        d.qpos[:] = self.d.qpos
        path = []
        for u in np.linspace(0., 1., SAMPLES+1):
            goal = p + delta * (u*u*(3 - 2*u))
            solve(self.m, d, goal, rot)
            mj.mj_forward(self.m, d)
            if any(int(g) in self.geoms for c in d.contact for g in c.geom):
                raise ValueError('Right arm or hand contact')
            if not np.isfinite(d.qpos[:7]).all() or np.linalg.norm(d.body('r_mount').xpos-goal) > 1e-8:
                raise ValueError('Invalid wrist position')
            path.append(d.qpos[:7].copy())
        return np.asarray(path)

    def update(self, now, direction=0, enabled=True):
        if not enabled:
            if self.busy:
                self.status = 'Stopped'
            self.path = None
            return
        if self.busy:
            fraction = np.clip((now-self.since)/DURATION, 0., 1.)
            self.d.qpos[:7] = self.path[round(fraction*SAMPLES)]
            mj.mj_forward(self.m, self.d)
            if fraction >= 1.:
                self.path = None
                self.status = 'Complete'
        elif direction:
            self.path = self.plan(direction)
            self.since = now
            self.status = 'Forward' if direction > 0 else 'Back'


def check():
    for tilted in [False, True]:
        jog, trigger = Jog(tilted), Trigger()
        q = jog.d.qpos[7:].copy()
        rot = jog.rotation
        print('下倾 20°' if tilted else '平掌悬停 01')
        for n, sign in enumerate([1, 1, -1, -1]):
            start = jog.mount.xpos.copy()
            trigger.tick(0, False)
            for t in np.linspace(n, n+.9, 46):
                jog.update(t, trigger.tick(sign, jog.busy))
            delta = (jog.mount.xpos-start)*1000
            np.testing.assert_allclose(delta, STEP_MM*sign*jog.heading, atol=.00001)
            np.testing.assert_allclose(jog.rotation, rot, atol=1e-7)
            np.testing.assert_array_equal(jog.d.qpos[7:], q)
            print(f'单步 {delta@jog.heading:+.4f} mm  相对起点 {jog.offset@jog.heading:+.4f} mm'
                  f'  高度变化 {jog.offset[2]:+.6f} mm')
        np.testing.assert_allclose(jog.offset, 0, atol=.00001)


def draw(jog, camera, view, options, context, size, controls):
    """Orthographic view with a forward arrow and measured wrist travel."""
    camera.lookat[:] = jog.start + .07*jog.heading - [0, 0, .04]
    camera.azimuth = np.degrees(np.arctan2(jog.heading[1], jog.heading[0])) + 90
    camera.elevation = -28
    camera.distance = .42
    camera.orthographic = 1
    mj.mjv_updateScene(jog.m, jog.d, options, None, camera, mj.mjtCatBit.mjCAT_ALL, view)
    arrow = view.geoms[view.ngeom]
    view.ngeom += 1
    point = jog.mount.xpos + [0, 0, .038]
    kind = mj.mjtGeom.mjGEOM_ARROW
    mj.mjv_initGeom(arrow, kind, np.zeros(3), point, np.eye(3).ravel(), np.array([.04,.86,.7,1.]))
    mj.mjv_connector(arrow, kind, .003, point, point + .060*jog.heading)
    rect = mj.MjrRect(0, 0, *size)
    mj.mjr_render(rect, view, context)
    label = (f'Wuji 2   /   SIM ONLY   /   3 mm\n{jog.status}\n'
             f'Travel  {jog.offset@jog.heading:+.3f} mm     Height  {jog.offset[2]:+.3f} mm')
    mj.mjr_overlay(mj.mjtFont.mjFONT_NORMAL, mj.mjtGridPos.mjGRID_TOPLEFT, rect,
                   label, '', context)
    mj.mjr_overlay(mj.mjtFont.mjFONT_NORMAL, mj.mjtGridPos.mjGRID_BOTTOMLEFT, rect,
                   controls, '', context)


def interactive(device, tilted):
    import glfw
    jog = Jog(tilted)
    jog.m.vis.global_.orthographic = 1
    jog.m.vis.global_.fovy = .29
    if not glfw.init():
        raise SystemExit('需要桌面环境，离线验证请用 --check')
    pad = context = None
    try:
        window = glfw.create_window(1100, 700, 'Wuji 2 | Horizontal 3 mm | Simulation', None, None)
        if not window:
            raise SystemExit('无法打开仿真窗口')
        glfw.make_context_current(window)
        glfw.swap_interval(1)
        camera, options = mj.MjvCamera(), mj.MjvOption()
        mj.mjv_defaultCamera(camera)
        view = mj.MjvScene(jog.m, maxgeom=10000)
        context = mj.MjrContext(jog.m, mj.mjtFontScale.mjFONTSCALE_150)
        trigger = Trigger()
        if device:
            from cooking.real.linux_gamepad import LinuxGamepad
            pad = LinuxGamepad(device)
            print('仿真手柄模式。先松开按键并回中，再按住 RB，右摇杆前推或后拉一次。')
        else:
            print('仿真键盘模式。上键前进，下键后退，松开再按走下一步。')
            glfw.set_input_mode(window, glfw.STICKY_KEYS, glfw.TRUE)
        while not glfw.window_should_close(window):
            glfw.poll_events()
            if glfw.get_key(window, glfw.KEY_ESCAPE):
                break
            if not glfw.get_window_attrib(window, glfw.FOCUSED):
                trigger.ready = trigger.released = False
                jog.update(time.monotonic(), enabled=False)
                glfw.wait_events_timeout(.05)
                continue
            if pad:
                direction, enabled = trigger.gamepad(pad, jog.busy)
                controls = ('Gamepad disconnected' if pad.error else
                            'RB + right stick up/down' if enabled else 'Center stick, release then hold RB')
            else:
                up = glfw.get_key(window, glfw.KEY_UP)
                down = glfw.get_key(window, glfw.KEY_DOWN)
                enabled = not (up and down)
                direction = trigger.tick(up-down, jog.busy or not enabled)
                controls = 'Up / Down   forward / back'
            try:
                jog.update(time.monotonic(), direction, enabled)
            except (ValueError, RuntimeError) as exc:
                jog.status = f'Blocked: {exc}'
                print(jog.status)
            draw(jog, camera, view, options, context, glfw.get_framebuffer_size(window),
                 controls+'      Esc   quit')
            glfw.swap_buffers(window)
            glfw.wait_events_timeout(.008 if jog.busy else .025)
    finally:
        if pad:
            pad.close()
        if context is not None:
            context.free()
        glfw.terminate()


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    group = parser.add_mutually_exclusive_group()
    group.add_argument('--check', action='store_true', help='Verify two poses without a window or input device')
    group.add_argument('--gamepad', nargs='?', const='/dev/input/js0', metavar='PATH')
    parser.add_argument('--tilted', action='store_true', help='Start from the 20 degree downward pose')
    args = parser.parse_args()
    if args.check:
        check()
    else:
        interactive(args.gamepad, args.tilted)
