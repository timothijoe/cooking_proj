"""Render saved coupled robot/material states; this module never steps physics."""
import json
from pathlib import Path

import imageio.v2 as imageio
import mujoco
import numpy as np
from PIL import Image, ImageDraw

from twin_sim.cutting.score import components
from twin_sim.cutting.surface import LinkedVolumeSurface
from twin_sim.cutting.visualize import triangle


def render_robot_slicing(directory):
    directory = Path(directory)
    manifest = json.loads((directory/'manifest.json').read_text())
    with np.load(directory/'states.npz', allow_pickle=False) as saved:
        states = dict(saved)
    mass = (len(states['reference'])*manifest['config']['density']*
            (manifest['config']['grid_spacing']/2)**3)
    m = mujoco.MjModel.from_xml_path(str(directory/'scene.xml'))
    m.vis.global_.offwidth, m.vis.global_.offheight = 960, 720
    d = mujoco.MjData(m)
    r, origin = states['material_rotation'], states['material_origin']
    planes = []
    for cut in range(manifest['cuts']):
        digit = (states['sides']//3**cut) % 3
        changed = np.any(digit[1:] != digit[:-1], axis=1)
        centers = states['blade_position'][1:][changed]
        planes.append(float(np.median(((centers-origin) @ r)[:, 0])) if len(centers)
                      else (-.026, -.013)[cut])
    surface = LinkedVolumeSurface(states['reference'], tuple(planes), cut_axes=(0,)*len(planes),
        size=manifest['config']['size'], shape='potato', grid_spacing=manifest['config']['grid_spacing'])
    close = mujoco.MjvCamera()
    close.lookat[:] = origin+[0., -.010, .045]
    close.distance, close.azimuth, close.elevation = .43, -140, -35
    overview = mujoco.MjvCamera()
    overview.lookat[:] = [.37, .03, .38]
    overview.distance, overview.azimuth, overview.elevation = 1.30, -130, -25
    outfile = directory/'robot_slicing.mp4'
    frames = list(range(0, len(states['time_s']), 2))
    if frames[-1] != len(states['time_s'])-1:
        frames.append(len(states['time_s'])-1)
    with mujoco.Renderer(m, height=720, width=960, max_geom=20000) as renderer, \
            imageio.get_writer(outfile, fps=25) as writer:
        for count, i in enumerate(frames):
            # Side view exposes hand/tool contact; after withdrawal, look at
            # the cut faces from the other side. Both use identical raw states.
            close.azimuth = 100 if str(states['phase'][i]) in ('WITHDRAW', 'COMPLETE') else -140
            d.qpos[:] = states['qpos'][i]
            mujoco.mj_forward(m, d)
            labels, sizes = components(states['nodes'], states['weights'], states['sides'][i])
            vertices, faces, _, cuts = surface.mesh(states['position'][i], states['deformation'][i],
                                                     states['sides'][i], labels)
            vertices = vertices @ r.T+origin
            panels = []
            for camera in (close, overview):
                renderer.update_scene(d, camera=camera)
                for face in faces:
                    color = [.99, .86, .53, 1.] if cuts[face].any() else [.66, .43, .19, 1.]
                    triangle(renderer.scene, vertices[face], color)
                panels.append(Image.fromarray(renderer.render()))
            image = panels[0]
            overview_image = panels[1].resize((320, 240))
            image.paste(overview_image, (640, 480))
            draw = ImageDraw.Draw(image)
            draw.rectangle((0, 0, 960, 65), fill=(16, 22, 28))
            draw.text((12, 8), 'Tianji + Wuji2 | MuJoCo <-> TLMPM | saved physical states', fill='white')
            draw.text((12, 28), f"t={states['time_s'][i]:.2f}s  {states['phase'][i]}  mechanical pieces={len(sizes)}  mass={mass:.3f} kg", fill='white')
            draw.text((12, 47), 'Synthetic food | real robot contact and reaction | parallel cuts', fill=(230, 208, 149))
            writer.append_data(np.asarray(image))
            if count == 0:
                image.save(directory/'initial.png')
            if states['phase'][i] == 'PUSH' and count % 8 == 0:
                image.save(directory/'pushing.png')
            if count == len(frames)-1:
                image.save(directory/'final.png')
            if count % 25 == 0:
                print(f'Render {count}/{len(frames)}', flush=True)
    print(f'Video: {outfile}', flush=True)
    return outfile
