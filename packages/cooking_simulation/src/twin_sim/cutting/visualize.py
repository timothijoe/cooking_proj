"""MuJoCo display of saved TLMPM states; never generates physics or cut motion."""
import json
from pathlib import Path
import time

import mujoco
import numpy as np

from twin_sim.cutting.score import components
from twin_sim.cutting.geometry import recorded_cut_geometry
from twin_sim.cutting.surface import LinkedVolumeSurface


def triangle(scene, vertices, color):
    a, b, c = vertices
    u, v = b-a, c-a
    lu, lv = np.linalg.norm(u), np.linalg.norm(v)
    normal = np.cross(u, v)
    length = np.linalg.norm(normal)
    if min(lu, lv, length) < 1e-14:
        return
    if scene.ngeom >= scene.maxgeom:
        raise RuntimeError('Cutting visualization geometry budget exceeded')
    geom = scene.geoms[scene.ngeom]
    # MuJoCo's display triangle has vertices (0,0), (size.x,0), (0,size.y).
    # This affine basis maps it exactly to the measured triangle, including shear.
    basis = np.column_stack((u/lu, v/lv, normal/length))
    mujoco.mjv_initGeom(geom, mujoco.mjtGeom.mjGEOM_TRIANGLE, np.array([lu, lv, 0.]),
                       a, basis.ravel(), np.asarray(color, dtype=np.float32))
    geom.specular = .15
    scene.ngeom += 1


def display_model(half_size):
    hx, hy, hz = half_size
    # Exactly the same beveled prism as the material contact query.
    section = [(0., -hz), (hx, -hz+.005), (hx, hz), (-hx, hz), (-hx, -hz+.005)]
    vertices = ' '.join(f'{x} {y} {z}' for y in (-hy, hy) for x, z in section)
    return mujoco.MjModel.from_xml_string(f'''<mujoco model="Physical food cutting | TLMPM">
      <visual><global offwidth="960" offheight="720"/><quality shadowsize="2048"/>
        <headlight ambient=".35 .35 .35" diffuse=".65 .65 .65"/></visual>
      <asset><mesh name="blade_mesh" vertex="{vertices}"/></asset>
      <worldbody><light pos="0 -.15 .4" diffuse=".8 .8 .8"/>
        <geom type="plane" size=".5 .5 .01" pos="0 0 -.018" rgba=".12 .16 .2 1"/>
        <geom type="box" size=".115 .085 .009" pos="0 0 -.009" rgba=".47 .29 .13 1"/>
        <body name="blade" mocap="true"><geom type="mesh" mesh="blade_mesh"
          rgba=".72 .78 .84 .82" contype="0" conaffinity="0"/>
          <geom type="box" pos="0 0 {hz+.012}" size=".004 .026 .012" rgba=".12 .16 .22 1"/>
        </body>
      </worldbody></mujoco>''')


class RecordedScene:
    def __init__(self, directory, particles=False):
        self.directory = Path(directory)
        manifest = json.loads((self.directory/'manifest.json').read_text())
        self.report = json.loads((self.directory/'report.json').read_text())
        self.config, self.task = manifest['config'], manifest['task']
        with np.load(self.directory/'states.npz', allow_pickle=False) as saved:
            self.states = dict(saved)
        self.model = display_model(self.config['blade_half_size'])
        self.data = mujoco.MjData(self.model)
        self.particles = particles
        with np.load(self.directory/'trace.npz', allow_pickle=False) as saved:
            trace = dict(saved)
        planes, axes = recorded_cut_geometry(trace, self.config['grid_spacing'])
        self.surface = LinkedVolumeSurface(self.states['reference'], planes, cut_axes=axes,
                                          size=self.config['size'], shape=self.task['food'],
                                          grid_spacing=self.config['grid_spacing'])
        self.camera = mujoco.MjvCamera()
        self.camera.lookat[:] = [0., 0., .018]
        self.camera.distance, self.camera.azimuth, self.camera.elevation = .24, 125, -28
        self._frame = None
        self._geometry = None

    def set_frame(self, i):
        self.data.mocap_pos[0] = self.states['blade_position'][i]
        self.data.time = self.states['time_s'][i]
        mujoco.mj_forward(self.model, self.data)

    def draw(self, scene, i):
        x, codes = self.states['position'][i], self.states['sides'][i]
        if self.particles:
            for point, code in zip(x, codes, strict=True):
                color = np.array([.84, .61, .24, 1.]) if code == 0 else np.array([.98, .82, .40, 1.])
                mujoco.mjv_initGeom(scene.geoms[scene.ngeom], mujoco.mjtGeom.mjGEOM_SPHERE,
                                   np.full(3, self.config['grid_spacing']/4), point,
                                   np.eye(3).ravel(), color)
                scene.ngeom += 1
            return
        if i != self._frame:
            labels, _ = components(self.states['nodes'], self.states['weights'], codes)
            self._geometry = self.surface.mesh(x, self.states['deformation'][i], codes, labels)
            self._frame = i
        vertices, faces, _, cut_vertices = self._geometry
        skin = [.72, .47, .20, 1.] if self.task['food'] == 'potato' else [.97, .78, .27, 1.]
        for face in faces:
            color = [.99, .87, .58, 1.] if cut_vertices[face].any() else skin
            triangle(scene, vertices[face], color)

    def text(self, i):
        s = self.states
        count = len(components(s['nodes'], s['weights'], s['sides'][i])[1])
        return (f"PHYSICAL CUTTING | {self.task['food'].upper()} | {s['phase'][i]}",
                f"t={s['time_s'][i]:.2f}s | mechanical pieces={count} | CPU TLMPM",
                'Saved physical states | SPACE pause | 1 overview | 2 cut face | R restart')


def visualize(directory, *, video=False, view=False, start_paused=False, particles=False):
    recorded = RecordedScene(directory, particles)
    m, d, states = recorded.model, recorded.data, recorded.states
    if video:
        import imageio.v2 as imageio
        from PIL import Image, ImageDraw
        path = Path(directory)/('particles.mp4' if particles else 'cutting.mp4')
        with mujoco.Renderer(m, height=720, width=960, max_geom=15000) as renderer, \
                imageio.get_writer(path, fps=25) as writer:
            for i in range(0, len(states['time_s']), 2):
                recorded.set_frame(i)
                renderer.update_scene(d, camera=recorded.camera)
                recorded.draw(renderer.scene, i)
                frame = Image.fromarray(renderer.render())
                draw = ImageDraw.Draw(frame)
                draw.rectangle((0, 0, 960, 76), fill=(15, 20, 25))
                for row, line in enumerate(recorded.text(i)):
                    draw.text((10, 7+22*row), line, fill='white')
                writer.append_data(np.asarray(frame))
                if i == 0:
                    frame.save(Path(directory)/'initial.png')
                if i >= len(states['time_s'])-2:
                    frame.save(Path(directory)/'final.png')
        print(f'Video: {path}', flush=True)
    if view:
        from mujoco import viewer
        control = {'paused': start_paused, 'restart': False, 'camera': None}
        def key(k):
            if k == 32:
                control['paused'] = not control['paused']
            elif k in (82, 114):
                control['restart'] = True
            elif k in (49, 50):
                control['camera'] = (125., -28.) if k == 49 else (90., -12.)
        recorded.set_frame(0)
        with viewer.launch_passive(m, d, key_callback=key, show_left_ui=False,
                                   show_right_ui=False) as window:
            window.cam.lookat[:] = recorded.camera.lookat
            window.cam.distance = recorded.camera.distance
            window.cam.azimuth, window.cam.elevation = 125., -28.
            play_time = 0.
            previous = time.monotonic()
            print('PHYSICAL_CUTTING_VIEWER_READY: SPACE pause; 1/2 camera; R restart; looping saved states', flush=True)
            while window.is_running():
                now = time.monotonic()
                if not control['paused']:
                    play_time += now-previous
                previous = now
                if control['restart'] or play_time > states['time_s'][-1]+1:
                    play_time, control['restart'] = 0., False
                i = min(np.searchsorted(states['time_s'], play_time), len(states['time_s'])-1)
                with window.lock():
                    recorded.set_frame(i)
                    window.user_scn.ngeom = 0
                    recorded.draw(window.user_scn, i)
                    if control['camera'] is not None:
                        window.cam.azimuth, window.cam.elevation = control['camera']
                        control['camera'] = None
                window.set_texts([(100, mujoco.mjtGridPos.mjGRID_TOPLEFT,
                                   '\n'.join(recorded.text(i)), 'PAUSED' if control['paused'] else 'RECORDED REPLAY')])
                window.sync()
                time.sleep(.01)
