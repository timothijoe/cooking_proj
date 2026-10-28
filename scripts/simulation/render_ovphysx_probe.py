#!/usr/bin/env python3
"""Offline visualization of recorded native PhysX nodes, not a Kit renderer."""
import argparse
import json
from collections import Counter
from itertools import product
from pathlib import Path

import imageio.v2 as imageio
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d.art3d import Poly3DCollection
import numpy as np


def boundary_faces(points, tets):
    faces, counts = {}, Counter()
    for tet in tets:
        for opposite in range(4):
            ids = np.delete(tet, opposite)
            a, b, c = points[ids]
            if np.dot(np.cross(b-a, c-a), points[tet[opposite]]-a) > 0:
                ids = ids[[0, 2, 1]]
            key = tuple(sorted(ids)); counts[key] += 1; faces[key] = ids
    return np.asarray([faces[key] for key in faces if counts[key] == 1])


def display(points):
    return np.asarray(points)[..., [0, 2, 1]]


def tool_mesh(pose, case):
    if case == 'blade':
        vertices = np.array(list(product((-1, 1), repeat=3)))*[.001, .02, .03]
        faces = [[0, 1, 3, 2], [4, 6, 7, 5], [0, 4, 5, 1],
                 [2, 3, 7, 6], [0, 2, 6, 4], [1, 5, 7, 3]]
        x, y, z, w = pose[3:]
        rotation = np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
                             [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
                             [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])
        vertices = vertices@rotation.T+pose[:3]
        return [display(vertices[f]) for f in faces]
    u, v = np.meshgrid(np.linspace(0, 2*np.pi, 17), np.linspace(0, np.pi, 10))
    xyz = np.stack([np.sin(v)*np.cos(u), np.cos(v), np.sin(v)*np.sin(u)], axis=-1)*.01+pose[:3]
    return [display(np.array([xyz[a, b], xyz[a+1, b], xyz[a+1, b+1], xyz[a, b+1]]))
            for a in range(9) for b in range(16)]


def setup(ax):
    ax.set_xlim(-.055, .055); ax.set_ylim(-.035, .035); ax.set_zlim(0, .10)
    ax.set_xlabel('X (m)'); ax.set_ylabel('Z (m)'); ax.set_zlabel('Height (m)')
    ax.set_box_aspect((1.1, .7, 1.)); ax.view_init(23, -55)
    board = np.array([[-.1, -.07, 0], [.1, -.07, 0], [.1, .07, 0], [-.1, .07, 0]])
    ax.add_collection3d(Poly3DCollection([board], facecolor='#a77948', alpha=.7))


def main(root, video):
    states = {case: dict(np.load(root/(case+'_v1')/'states.npz')) for case in ('hover', 'press', 'blade')}
    faces = boundary_faces(states['press']['reference'], states['press']['tets'])
    fig = plt.figure(figsize=(13, 8))
    grid = fig.add_gridspec(2, 6)
    for j, (case, s) in enumerate(states.items()):
        ax = fig.add_subplot(grid[0, 2*j:2*j+2], projection='3d'); setup(ax)
        r = s['reference']; top=(r[:, 1]>.04)&(abs(r[:, 0])<=.011)&(abs(r[:, 2])<=.011)
        frame = int(np.argmin(s['position'][:, top, 1].mean(axis=1)))
        ax.add_collection3d(Poly3DCollection(display(s['position'][frame])[faces],
                                            facecolor='#e7bc64', edgecolor='#987a37', linewidth=.25))
        ax.add_collection3d(Poly3DCollection(tool_mesh(s['tool_pose'][frame], case), facecolor='#8696a5', alpha=.85))
        report_path = root/(case+'_v1')/'analysis.json'
        if not report_path.exists(): report_path = root/(case+'_v1')/'report.json'
        report = json.loads(report_path.read_text())
        suffix = 'INVALID: inverted elements' if report.get('inverted_tet_samples',0) else 'Native connected FEM mesh'
        ax.set_title(f'{case}: t={s["time_s"][frame]:.2f}s\n{suffix}')
    ax = fig.add_subplot(grid[1, :3])
    for case, s in states.items():
        r=s['reference']; top=(r[:, 1]>.04)&(abs(r[:, 0])<=.011)&(abs(r[:, 2])<=.011)
        ax.plot(s['time_s'], 1000*s['position'][:, top, 1].mean(axis=1), label=case)
    ax.set(xlabel='Time (s)', ylabel='Central top height (mm)'); ax.grid(alpha=.3); ax.legend()
    ax = fig.add_subplot(grid[1, 3:])
    for case, s in states.items(): ax.plot(s['time_s'], s['derived_reaction_y'], label=case)
    ax.set(xlabel='Time (s)', ylabel='Derived contact reaction Y (N)'); ax.grid(alpha=.3); ax.legend()
    label = 'Isaac Sim 6.2 minimal Kit + PhysX' if root.name.startswith('kit_cases') else 'Native OVPhysX GPU FEM'
    fig.suptitle(label+': recorded states and inverse-dynamics reaction estimates\nControlled rigid proxies; no robot assets or fracture model')
    fig.tight_layout(rect=(0, 0, 1, .92)); fig.savefig(root/'comparison.png', dpi=150); plt.close(fig)
    if video:
        s = states['press']; fig=plt.figure(figsize=(7.04, 6.08));ax=fig.add_subplot(projection='3d');setup(ax)
        food=Poly3DCollection([],facecolor='#e7bc64',edgecolor='#987a37',linewidth=.3)
        tool=Poly3DCollection([],facecolor='#8696a5',alpha=.9)
        ax.add_collection3d(food);ax.add_collection3d(tool)
        with imageio.get_writer(root/'press_replay.mp4', fps=25) as writer:
            for frame in range(0,len(s['time_s']),2):
                food.set_verts(display(s['position'][frame])[faces])
                tool.set_verts(tool_mesh(s['tool_pose'][frame], 'press'))
                ax.set_title(f'PhysX GPU FEM | recorded-state replay | {s["time_s"][frame]:.2f}s\nForce-driven rigid fingertip proxy; no anchors')
                fig.canvas.draw(); writer.append_data(np.asarray(fig.canvas.buffer_rgba())[:,:,:3])
        plt.close(fig)
    print(root/'comparison.png')


if __name__ == '__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directory',type=Path);parser.add_argument('--video',action='store_true')
    args=parser.parse_args();main(args.directory,args.video)
