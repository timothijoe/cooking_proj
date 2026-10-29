#!/usr/bin/env python3
"""Run / replay the actual Tianji + Wuji2 deformable slicing experiment."""
import argparse
from pathlib import Path


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--cuts', type=int, default=2, choices=[1, 2])
    parser.add_argument('--mode', default='full', choices=['full', 'partial', 'hover', 'no-fracture'])
    parser.add_argument('--max-wall-s', type=float, default=1200.)
    parser.add_argument('--render', action='store_true')
    parser.add_argument('--replay-only', action='store_true')
    parser.add_argument('--score-only', action='store_true')
    args = parser.parse_args()
    if args.score_only:
        import json
        from twin_sim.cutting.robot_score import score_robot_slicing
        print(json.dumps(score_robot_slicing(args.output), indent=2))
        return
    report = None
    if not args.replay_only:
        from twin_sim.cutting.robot import run_robot_slicing
        report = run_robot_slicing(args.output, cuts=args.cuts, mode=args.mode, max_wall_s=args.max_wall_s)
    if args.render:
        from twin_sim.cutting.robot_visualize import render_robot_slicing
        render_robot_slicing(args.output)
    if report is not None and args.mode == 'full' and not report['success']:
        raise SystemExit(1)


if __name__ == '__main__':
    main()
