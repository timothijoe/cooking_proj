#!/usr/bin/env python3
"""Run the separate Wuji2 dual-arm cutting/regrasp reference demo."""
import argparse
import json
from pathlib import Path
import time

import mujoco
import numpy as np

from robot_core.paths import local_root
from twin_sim.wuji2_chopping import Wuji2ChoppingDemo


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--view', action='store_true')
    parser.add_argument('--start-paused', action='store_true', help='with --view, wait for SPACE before starting')
    parser.add_argument('--view-steps', type=int, default=4,
                        help='physics steps per viewer frame (default: 4)')
    parser.add_argument('--video', action='store_true', help='headless video; set MUJOCO_GL=egl')
    parser.add_argument('--legacy-timed', action='store_true', help='retain the earlier time-triggered dual-arm baseline')
    parser.add_argument('--output', type=Path)
    args = parser.parse_args()
    if args.start_paused and not args.view:
        parser.error('--start-paused requires --view')
    if args.view_steps < 1:
        parser.error('--view-steps must be positive')
    if args.view and args.video:
        parser.error('use --view or --video separately')
    output = args.output or local_root()/'outputs/potato/wuji2_chopping'/time.strftime('%Y%m%d_%H%M%S')
    output.mkdir(parents=True, exist_ok=False)
    demo = Wuji2ChoppingDemo(pip_guided=not args.legacy_timed)
    m, d = demo.model, demo.data
    m.vis.global_.offwidth, m.vis.global_.offheight = 960, 720
    m.geom_rgba[m.geom('right_blade_visual').id, 3] = .3
    camera = mujoco.MjvCamera()
    camera.lookat[:] = [.43, -.005, .31]
    camera.distance, camera.azimuth, camera.elevation = .58, 135, -25
    option = mujoco.MjvOption()
    option.geomgroup[2] = 0
    renderer = writer = None
    records, positions, velocities = [], [], []

    def mark_middle_bones(scene):
        if args.legacy_timed:
            return
        for finger in demo.hand.fingers:
            a, b = d.xanchor[finger.pip], d.xanchor[finger.dip]
            geom = scene.geoms[scene.ngeom]
            mujoco.mjv_initGeom(geom, mujoco.mjtGeom.mjGEOM_CAPSULE, np.zeros(3), np.zeros(3),
                               np.eye(3).ravel(), np.array([1., .6, .05, 1.]))
            mujoco.mjv_connector(geom, mujoco.mjtGeom.mjGEOM_CAPSULE, .0015, a, b)
            scene.ngeom += 1
            for point, color in ((a, [1., .1, .1, 1.]), (b, [.1, 1., .3, 1.])):
                mujoco.mjv_initGeom(scene.geoms[scene.ngeom], mujoco.mjtGeom.mjGEOM_SPHERE,
                                   np.full(3, .0025), point, np.eye(3).ravel(), np.array(color))
                scene.ngeom += 1

    def geometry_label():
        if args.legacy_timed:
            return 'LEGACY TIMED REGRASP'
        return 'PIP lead mm: '+', '.join(f'{v:.2f}' for v in demo.hand.middle_leads()*1000)+' | gate +/-0.5 mm'

    def tick():
        report = demo.step()
        records.append(report)
        positions.append(d.qpos.copy())
        velocities.append(d.qvel.copy())
        return report

    try:
        if args.view:
            from mujoco import viewer
            paused = [args.start_paused]
            camera_choice = [None]
            def key(k):
                if k == 32:
                    paused[0] = not paused[0]
                if k in (49, 50):
                    camera_choice[0] = (135, -25) if k == 49 else (0, -5)
            with viewer.launch_passive(m, d, key_callback=key, show_left_ui=False,
                                       show_right_ui=False) as window:
                window.opt.geomgroup[2] = 0
                window.cam.lookat[:] = camera.lookat
                window.cam.distance, window.cam.azimuth, window.cam.elevation = .58, 135, -25
                print('WUJI2_CHOP_VIEWER_READY: SPACE pause; 1 overview; 2 side view; close to exit', flush=True)
                while window.is_running():
                    start = time.monotonic()
                    with window.lock():
                        if not paused[0] and not demo.done:
                            for _ in range(args.view_steps):
                                if demo.done:
                                    break
                                tick()
                        window.user_scn.ngeom = 0
                        mark_middle_bones(window.user_scn)
                        if camera_choice[0] is not None:
                            window.cam.azimuth, window.cam.elevation = camera_choice[0]
                            camera_choice[0] = None
                    r = demo.status()
                    window.set_texts([(100, mujoco.mjtGridPos.mjGRID_TOPLEFT,
                        'WUJI2 DUAL ARM | REFERENCE | RIGID POTATO\n'+r['phase'],
                        f"Cuts {r['cuts']}/9 | Regrasps {demo.hand.completed}/3\n"
                        f"Drift {demo.hand.max_drift*1000:.2f} mm | SPACE pause | 1/2 camera\n"
                        +geometry_label()+'\n'
                        +(r['fault'] if r['fault'] else 'Finished: frozen display' if demo.done
                          else 'PAUSED: press SPACE to start/resume' if paused[0] else 'RUNNING'))])
                    window.sync()
                    time.sleep(max(0, .02-(time.monotonic()-start)))
        else:
            if args.video:
                import imageio.v2 as imageio
                renderer = mujoco.Renderer(m, height=720, width=960)
                writer = imageio.get_writer(output/'demo.mp4', fps=25)
            for i in range(3000):
                r = tick()
                if writer is not None and i % 2 == 0:
                    from PIL import Image, ImageDraw
                    renderer.update_scene(d, camera=camera, scene_option=option)
                    mark_middle_bones(renderer.scene)
                    frame = Image.fromarray(renderer.render())
                    draw = ImageDraw.Draw(frame)
                    draw.rectangle((0, 0, 960, 76), fill=(15, 20, 25))
                    draw.text((10, 7), 'WUJI2 DUAL ARM | '+r['phase']+' | REFERENCE / RIGID FOOD', fill='white')
                    draw.text((10, 30), f"Cuts {r['cuts']}/9 | Regrasps {demo.hand.completed}/3 | "
                              f"drift {demo.hand.max_drift*1000:.2f} mm | hand gap {r['min_knife_hand_y_gap_mm']:.1f} mm", fill='white')
                    draw.text((10, 53), geometry_label(), fill='white')
                    writer.append_data(np.asarray(frame))
                    if r['phase'] == 'CUT_DOWN' and not (output/'preview.png').exists():
                        frame.save(output/'preview.png')
                if demo.done:
                    break
    finally:
        if writer is not None:
            writer.close()
            renderer.close()
        report = {'result': demo.status(), 'events': demo.events,
                  'hand_model': demo.hand.model_metadata, 'steps': records}
        (output/'report.json').write_text(json.dumps(report, indent=2)+'\n')
        np.savez_compressed(output/'rollout.npz', qpos=positions, qvel=velocities, dt=.02)
    print(json.dumps(demo.status(), indent=2), flush=True)
    print('Output:', output, flush=True)
    if not demo.status()['success']:
        raise SystemExit(1)


if __name__ == '__main__':
    main()
