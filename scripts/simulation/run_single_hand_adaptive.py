#!/usr/bin/env python3
"""Run the single-hand adaptive three-stage regrasp reference."""
import argparse
import json
from pathlib import Path
import time

import mujoco
import numpy as np

from robot_core.paths import local_root
from twin_sim.single_hand_adaptive import AdaptiveSingleHandWuji2


def jsonable(value):
    if isinstance(value, np.ndarray):
        return value.tolist()
    if isinstance(value, dict):
        return {k: jsonable(v) for k, v in value.items()}
    if isinstance(value, (list, tuple)):
        return [jsonable(v) for v in value]
    return value


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--view', action='store_true')
    parser.add_argument('--loop', action='store_true',
                        help='with --view, repeatedly replay one simulated cycle')
    parser.add_argument('--view-steps', type=int, default=4)
    parser.add_argument('--retreat-repeats', type=int, choices=(1, 3), default=1,
                        help='supported fingertip-fixed retreat segments')
    parser.add_argument('--output', type=Path)
    args = parser.parse_args()
    if args.view_steps < 1:
        parser.error('--view-steps must be positive')
    if args.loop and not args.view:
        parser.error('--loop requires --view')
    output = args.output or local_root()/'outputs/potato/single_hand_adaptive'/time.strftime('%Y%m%d_%H%M%S')
    output.mkdir(parents=True, exist_ok=False)
    from twin_sim.regrasp_microskill import MicroSkillConfig
    skill = AdaptiveSingleHandWuji2(
        config=MicroSkillConfig(retreat_m=.010, support_repeats=args.retreat_repeats))
    model, data = skill.model, skill.data
    camera = mujoco.MjvCamera()
    camera.lookat[:] = [.43, -.005, .30]
    camera.distance, camera.azimuth, camera.elevation = .52, 135, -25
    records, qpos, qvel = [], [], []
    skill.request('single-hand-demo')

    def tick():
        status = skill.step()
        records.append(jsonable(status))
        qpos.append(data.qpos.copy())
        qvel.append(data.qvel.copy())
        return status

    try:
        if args.view:
            from mujoco import viewer
            display_data = data
            frame = 0
            hold_frames = 0
            playback_round = 1
            if args.loop:
                for _ in range(1600):
                    tick()
                    if skill.phase in ('HOLD', 'FAULT'):
                        break
                if skill.phase != 'HOLD' or skill.completed < 1:
                    raise RuntimeError('Cannot loop an unsuccessful simulation')
                display_data = mujoco.MjData(model)
                mujoco.mj_copyData(display_data, model, data)
                display_data.qpos[:] = qpos[0]
                display_data.qvel[:] = qvel[0]
                display_data.time = records[0]['time_s']
                mujoco.mj_forward(model, display_data)
            paused = [False]
            def key(k):
                if k == 32:
                    paused[0] = not paused[0]
            with viewer.launch_passive(model, display_data, key_callback=key,
                                       show_left_ui=False, show_right_ui=False) as window:
                window.opt.geomgroup[2] = 0
                window.cam.lookat[:] = camera.lookat
                window.cam.distance, window.cam.azimuth, window.cam.elevation = .52, 135, -25
                print('SINGLE_HAND_ADAPTIVE_READY: SPACE pause; close to exit'
                      + ('; LOOP playback enabled' if args.loop else ''), flush=True)
                window.user_scn.ngeom = 0
                while window.is_running():
                    start = time.monotonic()
                    with window.lock():
                        if args.loop:
                            if not paused[0]:
                                if frame == len(records)-1:
                                    hold_frames += 1
                                    if hold_frames >= 50:
                                        frame, hold_frames = 0, 0
                                        playback_round += 1
                                        print(f'LOOP playback cycle {playback_round}', flush=True)
                                else:
                                    frame = min(frame+args.view_steps, len(records)-1)
                            display_data.qpos[:] = qpos[frame]
                            display_data.qvel[:] = qvel[frame]
                            display_data.time = records[frame]['time_s']
                            mujoco.mj_forward(model, display_data)
                        elif not paused[0] and skill.phase not in ('HOLD', 'FAULT'):
                            for _ in range(args.view_steps):
                                if skill.phase in ('HOLD', 'FAULT'):
                                    break
                                tick()
                    s = records[frame] if args.loop else skill.status()
                    window.set_texts([(100, mujoco.mjtGridPos.mjGRID_TOPLEFT,
                        'SINGLE HAND ADAPTIVE | WUJI2\n'+s['phase'],
                        f"loads {np.round(s['adaptive_observation']['fingertip_tactile_n'], 2)} N\n"
                        f"retreats {s['wrist_retreats']} | drift {s['max_drift_mm']:.2f} mm\n"
                        + ('PAUSED' if paused[0] else 'RUNNING')
                        + (f' | LOOP {playback_round}' if args.loop else ''))])
                    window.sync()
                    time.sleep(max(0, .02-(time.monotonic()-start)))
        else:
            for _ in range(1600):
                tick()
                if skill.phase in ('HOLD', 'FAULT'):
                    break
    finally:
        report = {'result': jsonable(skill.status()), 'events': jsonable(skill.events),
                  'model_metadata': jsonable(skill.model_metadata), 'observations': records}
        (output/'report.json').write_text(json.dumps(report, indent=2)+'\n')
        np.savez_compressed(output/'rollout.npz', qpos=qpos, qvel=qvel, dt=skill.dt)
    print(json.dumps(jsonable(skill.status()), indent=2))
    print('Output:', output)
    if skill.phase != 'HOLD' or skill.completed < 1:
        raise SystemExit(1)


if __name__ == '__main__':
    main()
