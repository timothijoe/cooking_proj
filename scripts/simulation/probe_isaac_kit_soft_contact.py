"""Run with Isaac Sim's Kit --exec and the saved headless_physics_v2.kit.

Uses the native GPU Warp tensor frontend, not ovphysx. Input scenes are authored
separately; do not load the ovphysx package in this process. This is a rigid-tool
contact probe, not a Tianji/Wuji robot task or a cutting implementation.
"""
import asyncio
import hashlib
import json
import os
from pathlib import Path
import time
import traceback

import numpy as np
import warp as wp
import omni.kit.app
import omni.usd
import omni.physx
import omni.physics.tensors as tensors


ROOT = Path(os.environ.get('COOKING_ISAAC_PROBE_ROOT', 'local/outputs/isaac_probe_20261028')).resolve()
ATTEMPT = os.environ.get('COOKING_ISAAC_ATTEMPT', 'kit_cases')
BLADE_TARGET = float(os.environ.get('COOKING_ISAAC_BLADE_TARGET_Y', '.023'))
if Path(ATTEMPT).name != ATTEMPT or not np.isfinite(BLADE_TARGET):
    raise ValueError('Invalid probe attempt name or blade target')


async def run_case(case):
    output = ROOT/ATTEMPT/(case+'_v1')
    output.mkdir(parents=True, exist_ok=False)
    context = omni.usd.get_context()
    await context.open_stage_async(str(ROOT/(case+'_v1')/'scene.usda'))
    stage = context.get_stage()
    reference = np.asarray(stage.GetPrimAtPath('/World/Food').GetAttribute('points').Get())
    tets = np.asarray(stage.GetPrimAtPath('/World/Food').GetAttribute('tetVertexIndices').Get())
    physics = omni.physx.get_physx_simulation_interface()
    attached = physics.attach_stage(context.get_stage_id())
    assert attached, 'Native PhysX stage attachment failed'
    started = time.monotonic()
    try:
        physics.simulate(1e-6, 0.); physics.fetch_results()
        simulation = tensors.create_simulation_view('warp', stage_id=context.get_stage_id())
        food = simulation.create_volume_deformable_body_view('/World/Food')
        tool = simulation.create_rigid_body_view('/World/Tool')
        assert food.count == tool.count == 1
        assert food.get_simulation_nodal_positions().shape == (1, 225, 3)
        elements = food.get_simulation_element_indices().numpy().copy()
        indices = wp.array([0], dtype=wp.uint32, device='cuda:0')
        force_data = wp.zeros((1, 3), dtype=wp.float32, device='cuda:0')
        torque_data = wp.zeros((1, 3), dtype=wp.float32, device='cuda:0')
        mass = float(tool.get_masses().numpy().reshape(-1)[0])
        assert abs(mass-.08)<1e-5, mass
        dt, start = .002, .09 if case == 'blade' else .065
        records = {key: [] for key in ('position', 'tool_pose', 'time_s', 'drive_force_y', 'derived_reaction_y')}
        for step in range(1500):
            if time.monotonic()-started > 90:
                raise TimeoutError('Kit native probe exceeded 90 seconds')
            t = step*dt
            position = tool.get_transforms().numpy().copy()[0]
            velocity = tool.get_velocities().numpy().copy()[0]
            down = (BLADE_TARGET if case == 'blade' else .030) if case != 'hover' else start
            target = np.interp(t, [0., .4, 1.2, 2., 2.7, 3.], [start, start, down, down, start, start])
            force = 500*(np.array([0., target, 0.])-position[:3])-8*velocity[:3]
            force[1] += mass*9.81
            force *= min(1., 5/max(np.linalg.norm(force), 1e-12))
            torque = -.04*np.sign(position[6])*position[3:6]-.002*velocity[3:6]
            torque *= min(1., .05/max(np.linalg.norm(torque), 1e-12))
            force_data.assign(force.astype(np.float32).reshape(1,3))
            torque_data.assign(torque.astype(np.float32).reshape(1,3))
            tool.apply_forces_and_torques_at_position(force_data, torque_data, None, indices, True)
            physics.simulate(dt, t); physics.fetch_results()
            if step%10==0 or step==1499:
                x = food.get_simulation_nodal_positions().numpy().copy()[0]
                pose = tool.get_transforms().numpy().copy()[0]
                new_velocity = tool.get_velocities().numpy().copy()[0]
                assert np.isfinite(x).all() and np.isfinite(pose).all()
                reaction = mass*(new_velocity[1]-velocity[1])/dt-force[1]+mass*9.81
                for key,value in [('position',x),('tool_pose',pose),('time_s',t+dt),
                                  ('drive_force_y',force[1]),('derived_reaction_y',reaction)]:
                    records[key].append(value)
            if step%100==0:
                await omni.kit.app.get_app().next_update_async()
        states = {key:np.asarray(value) for key,value in records.items()}
        states.update(reference=reference,tets=tets,native_elements=elements)
        np.savez_compressed(output/'states.npz',**states)
        top=(reference[:,1]>.04)&(abs(reference[:,0])<=.011)&(abs(reference[:,2])<=.011)
        hold=(states['time_s']>1.5)&(states['time_s']<1.95)
        rest_volume = np.linalg.det(np.transpose(reference[tets[:,1:]]-reference[tets[:,0,None]], (0,2,1)))
        actual_volume = np.linalg.det(np.transpose(states['position'][:,tets[:,1:]]-states['position'][:,tets[:,0,None]], (0,1,3,2)))
        ratios = actual_volume/rest_volume
        report={'case':case,'backend':'Isaac Sim 6.2 minimal Kit + native PhysX 110.4.4',
                'scope':'GPU FEM with force-and-torque limited rigid proxy; no robot asset, no fracture model, no RTX rendering qualification',
                'nodes':225,'tetrahedra':len(tets),'duration_s':3.,
                'blade_target_center_y_m':BLADE_TARGET,
                'minimum_signed_volume_ratio':float(ratios.min()),
                'inverted_tet_samples':int((ratios<=0).sum()),
                'positive_volume':bool(np.all(ratios>0)),
                'minimum_center_top_y_m':float(states['position'][:,top,1].mean(axis=1).min()),
                'final_center_top_y_m':float(states['position'][-1,top,1].mean()),
                'max_horizontal_tool_error_m':float(np.linalg.norm(states['tool_pose'][:,[0,2]],axis=1).max()),
                'mean_hold_derived_reaction_n':float(states['derived_reaction_y'][hold].mean()),
                'native_connectivity_unchanged':bool(np.array_equal(elements,food.get_simulation_element_indices().numpy())),
                'reaction_definition':'inverse dynamics m*dv_y/dt - drive_force_y - gravity_y; not native contact sensor',
                'source_sha256':hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
                'wall_time_s':time.monotonic()-started}
        (output/'report.json').write_text(json.dumps(report,indent=2)+'\n')
        print('KIT_CONTACT_RESULT',json.dumps(report),flush=True)
        return report
    finally:
        tensors.reset()
        physics.detach_stage()


async def main():
    app=omni.kit.app.get_app()
    try:
        results=[]
        for case in ('hover','press','blade'):
            results.append(await run_case(case))
        report={'completed':True,'results':results}
    except Exception as error:
        report={'completed':False,'error':str(error),'traceback':traceback.format_exc()}
    (ROOT/(ATTEMPT+'_results.json')).write_text(json.dumps(report,indent=2)+'\n')
    print('KIT_CONTACT_SUMMARY',json.dumps(report),flush=True)
    app.post_quit(0 if report['completed'] else 1)


asyncio.ensure_future(main())
