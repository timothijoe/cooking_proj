#!/usr/bin/env python3
"""Physically cut soft food, independently score it, and inspect recorded states."""
import argparse
from dataclasses import asdict
import hashlib
import importlib.metadata
import json
import math
import os
from pathlib import Path
import subprocess
import time

import numpy as np

from robot_core.paths import local_root
from twin_sim.cutting.score import score_directory


def write_json(path, value):
    path.write_text(json.dumps(value, indent=2, allow_nan=False)+'\n')


def record(args):
    from twin_sim.cutting.task import run_cutting
    output = args.output or local_root()/'outputs/physical_cutting'/time.strftime('%Y%m%d_%H%M%S')
    output.mkdir(parents=True, exist_ok=False)
    source = Path(__file__).resolve().parents[2]
    sources = [*sorted((source/'packages/cooking_simulation/src/twin_sim/cutting').glob('*.py')),
               Path(__file__).resolve()]
    source_hashes = {str(p.relative_to(source)): hashlib.sha256(p.read_bytes()).hexdigest()
                     for p in sources}
    head = subprocess.check_output(['git', 'rev-parse', 'HEAD'], cwd=source, text=True).strip()
    write_json(output/'manifest.json', {'status': 'running', 'food': args.food,
                                      'mode': args.mode, 'cuts': args.cuts,
                                      'source_sha256': source_hashes, 'git_head': head})
    last_progress = [-1]
    def progress(sim):
        second = int(sim.step_count*sim.config.dt)
        if second > last_progress[0]:
            print(f'Physics {sim.step_count*sim.config.dt:.2f}s | '
                  f'{len(sim.x)} material points | blade edge '
                  f'{1000*(sim.blade_x[2]-sim.half_size[2]):.1f} mm', flush=True)
            last_progress[0] = second
    sim, states, trace, metadata = run_cutting(
        args.food, cuts=args.cuts, mode=args.mode, force_limit=args.force_limit,
        push=not args.no_push, max_wall_s=args.max_wall, on_frame=progress)
    np.savez_compressed(output/'states.npz', **states)
    np.savez_compressed(output/'trace.npz', **trace)
    manifest = {
        'status': 'failed' if metadata['error'] else 'complete', 'task': metadata,
        'config': asdict(sim.config),
        'git_head': head, 'source_sha256': source_hashes,
        'packages': {name: importlib.metadata.version(name) for name in ('numpy', 'numba', 'scipy', 'mujoco')},
        'sha256': {name: hashlib.sha256((output/name).read_bytes()).hexdigest()
                   for name in ('states.npz', 'trace.npz')},
    }
    write_json(output/'manifest.json', manifest)
    result = score_directory(output)
    write_json(output/'report.json', result)
    print(json.dumps({'output': str(output), 'task': metadata, 'result': result}, indent=2), flush=True)
    return output, result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--food', choices=('potato', 'banana', 'block'), default='potato')
    parser.add_argument('--cuts', type=int, choices=(1, 2, 3), default=2)
    parser.add_argument('--mode', choices=('full', 'partial', 'uncut', 'no-fracture'), default='full')
    parser.add_argument('--force-limit', type=float, default=10., help='guided actuator force limit, N')
    parser.add_argument('--max-wall', type=float, default=600., help='maximum physics/JIT wall time, seconds')
    parser.add_argument('--no-push', action='store_true')
    parser.add_argument('--output', type=Path)
    parser.add_argument('--replay', type=Path, help='inspect a saved run without running physics')
    parser.add_argument('--score-only', action='store_true')
    parser.add_argument('--video', action='store_true')
    parser.add_argument('--view', action='store_true')
    parser.add_argument('--start-paused', action='store_true')
    parser.add_argument('--particles', action='store_true', help='display raw material points')
    args = parser.parse_args()
    if not math.isfinite(args.force_limit) or args.force_limit <= 0:
        parser.error('--force-limit must be finite and positive')
    if not math.isfinite(args.max_wall) or not 0 < args.max_wall <= 600:
        parser.error('--max-wall must be in (0, 600] seconds')
    if args.start_paused and not args.view:
        parser.error('--start-paused requires --view')
    if args.score_only and not args.replay:
        parser.error('--score-only requires --replay')
    if args.replay:
        output, result = args.replay, score_directory(args.replay)
        print(json.dumps(result, indent=2), flush=True)
    else:
        output, result = record(args)
    if not args.score_only and (args.video or args.view):
        if args.video and not args.view:
            os.environ.setdefault('MUJOCO_GL', 'egl')
        from twin_sim.cutting.visualize import visualize
        visualize(output, video=args.video, view=args.view,
                  start_paused=args.start_paused, particles=args.particles)
    # Negative controls are valid runs whose failure to cut is explicitly expected.
    if args.replay:
        if args.score_only and not result['success']:
            raise SystemExit(1)
    elif args.mode == 'full' and not result['success']:
        raise SystemExit(1)


if __name__ == '__main__':
    main()
