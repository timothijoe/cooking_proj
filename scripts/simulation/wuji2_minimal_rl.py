#!/usr/bin/env python3
"""Train/export or independently replay the minimal Hand 2 PPO bundle."""
import argparse
import json
from pathlib import Path
import time

import numpy as np
from twin_sim.wuji2_minimal_rl import (MinimalWuji2Env, generate_reference,
                                     write_manifest, load_bundle)


def rollout(env, policy=None, seed=0, video=None):
    obs, _ = env.reset(seed=seed)
    frames = []
    renderer = writer = None
    if video:
        import mujoco
        import imageio.v2 as imageio
        env.skill.model.vis.global_.offwidth = 800
        env.skill.model.vis.global_.offheight = 608
        renderer = mujoco.Renderer(env.skill.model, width=800, height=608)
        cam = mujoco.MjvCamera()
        cam.lookat[:] = [.43, 0, .29]
        cam.distance, cam.azimuth, cam.elevation = .65, 135, -25
        option = mujoco.MjvOption()
        option.geomgroup[2] = 0
        writer = imageio.get_writer(str(video), fps=25)
    total = 0.
    try:
        while True:
            action = np.zeros(3) if policy is None else policy.predict(obs, deterministic=True)[0]
            obs, reward, term, trunc, info = env.step(action)
            total += reward
            frames.append({'action': action.tolist(), **info})
            if writer and env.steps % 2 == 0:
                renderer.update_scene(env.skill.data, camera=cam, scene_option=option)
                from PIL import Image, ImageDraw
                frame = Image.fromarray(renderer.render())
                draw = ImageDraw.Draw(frame)
                draw.rectangle((0, 0, 800, 48), fill=(20, 25, 30))
                draw.text((10, 7), 'WUJI2 | EXPORTED PPO | 3D RESIDUAL | '+info['phase'], fill='white')
                draw.text((10, 27), f"t={env.steps*.02:.2f}s | drift={info['object_drift_mm']:.2f}mm | joint-only feedback", fill='white')
                writer.append_data(np.asarray(frame))
            if term or trunc:
                break
    finally:
        if writer:
            writer.close()
            renderer.close()
    return {'seed': seed, 'return': total, 'result': info, 'frames': frames}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('mode', choices=['reference', 'train', 'replay'])
    parser.add_argument('--bundle', type=Path, default=Path('local/outputs/potato/wuji2_minimal_rl'))
    parser.add_argument('--steps', type=int, default=8192)
    parser.add_argument('--seed', type=int, default=0)
    parser.add_argument('--video', action='store_true')
    args = parser.parse_args()
    if args.steps <= 0:
        parser.error('--steps must be positive')
    args.bundle.mkdir(parents=True, exist_ok=True)
    if args.mode == 'replay':
        policy, env = load_bundle(args.bundle)
        report = rollout(env, policy, args.seed, args.bundle/'replay.mp4' if args.video else None)
        (args.bundle/'replay.json').write_text(json.dumps(report, indent=2)+'\n')
        print(json.dumps(report['result'], indent=2), flush=True)
        if not report['result']['success']:
            raise SystemExit(2)
        return
    if (args.bundle/'policy.zip').exists():
        parser.error('bundle already contains a policy; choose a new --bundle directory')
    teacher = generate_reference(args.bundle/'reference.npz')
    env = MinimalWuji2Env(args.bundle/'reference.npz')
    reference = rollout(env)
    print('zero residual', json.dumps(reference['result']), flush=True)
    (args.bundle/'reference_report.json').write_text(json.dumps(
        {'teacher': teacher, 'replay': reference}, indent=2)+'\n')
    if not reference['result']['success']:
        raise RuntimeError('joint-only reference failed; do not train on an invalid baseline')
    if args.mode == 'reference':
        return
    from stable_baselines3 import PPO
    from stable_baselines3.common.monitor import Monitor
    import torch
    torch.set_num_threads(1)
    train_env = Monitor(MinimalWuji2Env(args.bundle/'reference.npz', randomize=True),
                        filename=str(args.bundle/'training'))
    policy = PPO('MlpPolicy', train_env, seed=args.seed, device='cpu', n_steps=512,
                 batch_size=128, learning_rate=1e-4, gamma=.995,
                 policy_kwargs={'net_arch': [64, 64], 'log_std_init': -2.5}, verbose=1)
    start = time.monotonic()
    policy.learn(total_timesteps=args.steps)
    policy.save(args.bundle/'policy.zip')
    write_manifest(args.bundle, env, policy.num_timesteps)
    # Evaluate the exported and freshly reloaded model, never the in-memory trainer.
    exported, replay_env = load_bundle(args.bundle)
    nominal = rollout(replay_env, exported)
    checks = []
    for seed in [100, 101, 102]:
        replay_env.randomize = True
        checks.append({'reference': rollout(replay_env, seed=seed),
                       'ppo': rollout(replay_env, exported, seed=seed)})
    report = {'training_and_evaluation_seconds': time.monotonic()-start, 'actual_steps': policy.num_timesteps,
              'nominal_reference': reference, 'nominal_ppo': nominal, 'perturbed': checks}
    (args.bundle/'evaluation.json').write_text(json.dumps(report, indent=2)+'\n')
    print('reloaded PPO', json.dumps(nominal['result']), flush=True)
    if not nominal['result']['success']:
        raise RuntimeError('exported policy failed nominal acceptance; see evaluation.json')


if __name__ == '__main__':
    main()
