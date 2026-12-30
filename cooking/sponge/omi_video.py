"""Side by side replay of two saved OMI sponge runs with synchronized contact traces."""
import argparse
from contextlib import ExitStack
import json
import os
from pathlib import Path
import shutil
import subprocess
from xml.etree import ElementTree as ET

os.environ.setdefault("MUJOCO_GL", "egl")
import mujoco as mj
import numpy as np
from PIL import Image, ImageDraw

from cooking.assets import LOCAL
from cooking.sim2real.omi_v3 import DIP, HZ, MAIN, TICKS
from .visualize import label
from .transfer_video import camera

BG, PANEL, TEXT, DIM = '#0b1421', '#152537', '#ecf3fb', '#a6bccf'
TEAL, GOLD, LILAC = '#4ce0cf', '#ffb864', '#bd9bff'
COLORS = (TEAL, GOLD, LILAC, '#bdd1e3')
W, H, FPS = 1600, 960, 25
PW, PH = 768, 452


class View:
    def __init__(self, folder, stack, prepared):
        self.data = dict(np.load(folder/'trajectory.npz', allow_pickle=False))
        self.report = json.loads((folder/'report.json').read_text())
        if self.report['prepared'] != prepared or self.report['air']:
            raise ValueError('Expected archived and prepared contact cases in that order')
        root = ET.parse(folder/'model.xml').getroot()
        ET.SubElement(root.find('asset'), 'texture', type='skybox', builtin='gradient',
                      rgb1='.21 .31 .41', rgb2='.36 .47 .56', width='128', height='768')
        # Frontal orthographic view. Left to right is ring, middle, index.
        el = np.deg2rad(5)
        ET.SubElement(root.find('worldbody'), 'camera', name='front', projection='orthographic',
                      fovy='.083', pos=f'0 {np.cos(el)} {np.sin(el)+.044}',
                      xyaxes=f'-1 0 0 0 {-np.sin(el)} {np.cos(el)}')
        root.find('visual/map').set('zfar', '60')
        root.find('visual/quality').set('shadowsize', '1024')
        self.m = m = mj.MjModel.from_xml_string(ET.tostring(root, encoding='unicode'))
        m.vis.rgba.haze[:] = [.2, .28, .35, 0.]
        m.vis.headlight.ambient[:] = [.46, .47, .51]
        m.vis.headlight.diffuse[:] = [.31, .31, .32]
        m.light_dir[0] = [.42, .38, -1.]
        m.light_diffuse[0] = [.36, .34, .32]
        m.geom('table').rgba[:3] = [.22, .28, .35]
        m.geom('table').size[:2] = 0
        self.d = mj.MjData(m)
        self.renderer = stack.enter_context(mj.Renderer(m, PH, PW))
        self.tips = [m.body(f'r_{s}_finger_tip').id for s in ('index', 'middle', 'ring')]

    def draw(self, frame, b, x, i, step):
        a, d = self.data, self.d
        d.qpos[:] = a['qpos'][i]
        mj.mj_forward(self.m, d)
        np.testing.assert_allclose(d.xpos[self.tips], a['tips'][i], atol=1e-8)
        view = 'front' if step < 2 else camera(-61, -22, .14, [0, -.003, .041])
        self.renderer.update_scene(d, camera=view)
        frame.paste(Image.fromarray(self.renderer.render()), (x, 155))
        prepared = self.report['prepared']
        b.rectangle((x, 92, x+PW-1, 154), fill=PANEL)
        label(b, (x+20, 122), 'B    三指调平起姿' if prepared else 'A    存档手型', 26, TEXT, True)
        drift = np.linalg.norm(a['drift'][i, :2])*1000
        label(b, (x+PW-18, 122), f'海绵水平偏移   {drift:.2f} mm', 21, DIM, anchor='rm')
        b.rectangle((x, 607, x+PW-1, 851), fill=PANEL)
        start = step*TICKS
        height = (a['tips'][i, :, 2]-a['tips'][start, :, 2])*1000
        loads = a['loads'][i]
        support = [1, 2] if step%2 == 0 else [0]
        for j, name in enumerate(['小指', '无名指', '中指', '食指']):
            finger = [3, 2, 1, 0][j]
            color = COLORS[finger]
            u = x+21+j*186
            label(b, (u, 638), name, 22, color, True)
            tag = '支撑' if finger in support else '换位' if finger != 3 else '监测'
            label(b, (u+144, 638), tag, 17, DIM, anchor='rm')
            label(b, (u, 679), f'{loads[finger]:.3f} N', 25, TEXT)
            b.rounded_rectangle((u, 704, u+143, 711), 3, fill='#364c60')
            w = round(143*min(loads[finger], 1))
            if w:
                b.rectangle((u, 704, u+w, 711), fill=color)
        b.line((x+20,735,x+PW-20,735), fill='#344b61')
        moving = [0] if step%2 == 0 else [1, 2]
        lift = '   /   '.join(f'{height[f]:+.2f}' for f in moving)
        label(b, (x+20, 767), '食指高度变化' if len(moving)==1 else '中指 / 无名指高度变化', 20, DIM)
        label(b, (x+PW-20, 767), lift+' mm', 24, TEXT, True, 'rm')
        weakest = loads[support].min()
        result = '未接触' if weakest < .0005 else '低于 0.08 N' if weakest <= .08 else '高于 0.08 N'
        label(b, (x+20, 815), '支撑指最小接触力', 20, DIM)
        label(b, (x+PW-20, 815), f'{weakest:.3f} N    {result}', 22,
              TEAL if weakest > .08 else GOLD, True, 'rm')


def frame_at(views, i):
    frame = Image.new('RGB', (W, H), BG)
    b = ImageDraw.Draw(frame)
    step = min(3, i//TICKS)
    k = i-step*TICKS
    phase = next(name for end, name in [(.3*MAIN, '抬起'), (.7*MAIN, '横移'), (MAIN, '落下'),
                 (MAIN+DIP, '下探'), (MAIN+2*DIP, '回位'), (TICKS+1, '稳定')] if k < end)
    label(b, (22, 43), 'Wuji 2   /   海绵交替倒手', 32, TEXT, True)
    key = 'X   食指' if step%2==0 else 'Y   中指与无名指'
    label(b, (800, 44), f'第 {step//2+1} 轮     {key}   ·   {phase}', 26, TEAL, True, 'mm')
    label(b, (1577, 43), f'MuJoCo     {i/HZ:05.2f}  /  {4*TICKS/HZ:.2f} s', 22, DIM, anchor='rm')
    for x, view in zip((22, 810), views):
        view.draw(frame, b, x, i, step)
    for j in range(4):
        x = 22+j*392
        b.rectangle((x,876,x+379,881), fill='#354c62')
        width = round(379*np.clip((i-j*TICKS)/TICKS,0,1))
        if width:
            b.rectangle((x,876,x+width,881), fill=TEAL)
    label(b, (22, 919), '同一套 OMI V3 轨迹算法    /    目标抬升 8 mm    /    高度相对每步起点', 20, DIM)
    label(b, (1578, 919), '仿真接触力  ·  5 ms 均值     |     1×', 20, DIM, anchor='rm')
    return frame


def long_frame(view, i):
    """Oblique and side views with a per-round record of landing loads."""
    frame = Image.new('RGB', (W, H-100), BG)
    b = ImageDraw.Draw(frame)
    a, d = view.data, view.d
    d.qpos[:] = a['qpos'][i]
    mj.mj_forward(view.m, d)
    np.testing.assert_allclose(d.xpos[view.tips], a['tips'][i], atol=1e-8)
    for x, az, title in [(22, -149, '三指换位'), (810, 178, '侧视   /   紫色为无名指')]:
        view.renderer.update_scene(d, camera=camera(az, -13, .159, [0, -.014, .037]))
        frame.paste(Image.fromarray(view.renderer.render()), (x, 148))
        b.rectangle((x, 88, x+PW-1, 147), fill=PANEL)
        label(b, (x+20, 116), title, 23, TEXT, True)
    j = min(i//TICKS, 19)
    label(b, (22, 43), 'Wuji 2   /   连续十轮倒手', 32, TEXT, True)
    key = 'X   食指' if j%2 == 0 else 'Y   中指与无名指'
    label(b, (800, 44), f'第 {j//2+1} 轮     {key}', 26, TEAL, True, 'mm')
    label(b, (1577, 43), f'MuJoCo      {i/HZ:05.2f}  /  65.00 s      4×', 22, DIM, anchor='rm')
    shift = np.linalg.norm(a['drift'][i, :2])*1000
    label(b, (768, 116), f'海绵偏移   {shift:.2f} mm', 20, DIM, anchor='rm')
    label(b, (1558, 116), f"无名指接触力   {a['loads'][i, 2]:.3f} N", 20, LILAC, anchor='rm')
    label(b, (24, 640), '轮末接触力   /   N', 21, DIM, True)
    for n in range(1, 11):
        u = 126+136*n
        label(b, (u, 640), f'第 {n} 轮', 19, DIM, anchor='mm')
    for f, name in enumerate(('食指', '中指', '无名指')):
        y = 692+53*f
        label(b, (24, y), name, 22, COLORS[f], True)
        for n in range(1, 11):
            k = 2*TICKS*n
            u = 126+136*n
            b.rounded_rectangle((u-63,y-22,u+63,y+22), 5, fill=PANEL)
            if i >= k:
                load = a['loads'][k-19:k+1, f].mean()
                label(b, (u, y), f'{load:.3f}', 22, COLORS[f] if load > .08 else '#ff8282', True, 'mm')
    label(b, (1576, 840), '调平起姿    /    每轮末 0.10 秒均值    /    红色数值 ≤ 0.08 N', 18, DIM, anchor='rm')
    return frame


def render(folder, preview=False, long=False):
    exe = shutil.which('ffmpeg') or LOCAL/'runtime/bin/ffmpeg'
    with ExitStack() as stack:
        if long:
            views = [View(folder/'long', stack, True)]
            name, height, steps, speed = 'wuji2_ten_rounds', H-100, 20, 4
        else:
            views = [View(folder/key, stack, j==1) for j, key in enumerate(('raw', 'level'))]
            name, height, steps, speed = 'wuji2_sponge', H, 4, 1
        for view in views:
            np.testing.assert_allclose(view.data['time'], np.arange(steps*TICKS+1)/HZ)

        def draw(i):
            return long_frame(views[0], i) if long else frame_at(views, i)

        if preview:
            for i in ((0, 7800, 13000) if long else (200, 1500, 2150)):
                draw(i).save(folder/f'{name}_{i}.png')
            return
        cmd = [exe, '-v', 'error', '-n', '-f', 'rawvideo', '-pix_fmt', 'rgb24', '-s', f'{W}x{height}',
               '-r', str(FPS), '-i', '-', '-an', '-c:v', 'libx264', '-crf', '16', '-pix_fmt',
               'yuv420p', '-movflags', '+faststart', folder/f'{name}.mp4']
        with subprocess.Popen(cmd, stdin=subprocess.PIPE) as enc:
            for i in range(0, steps*TICKS, speed*HZ//FPS):
                frame = draw(i)
                if not long and i in (0, 200, 848):
                    frame.save(folder/f'frame_{i}.png')
                enc.stdin.write(frame.tobytes())
            frame = draw(steps*TICKS)
            for _ in range(FPS):
                enc.stdin.write(frame.tobytes())
        if enc.returncode:
            raise RuntimeError('Unable to encode replay')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('folder', type=Path)
    parser.add_argument('--preview', action='store_true')
    parser.add_argument('--long', action='store_true')
    render(**vars(parser.parse_args()))
