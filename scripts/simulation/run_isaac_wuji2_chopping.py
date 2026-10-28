"""Native PhysX Tianji + Hand 2 chopping; launch with Kit --exec.

Uses existing MuJoCo FK/IK reference logic with native PhysX joint, object and
contact feedback. Physical integration is exclusively PhysX. Rigid-food shallow
knife strokes preserve the scope of the existing MuJoCo nine-cut demo.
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
import mujoco
import omni.usd
import omni.kit.app
import omni.physx
import omni.physics.tensors as tensors

from twin_sim.isaac_wuji2_chopping import PhysxWuji2Plant, PhysxWuji2ChoppingDemo


ROOT = Path(os.environ.get('COOKING_ISAAC_ROBOT_ROOT', 'local/outputs/isaac_robot_20261028')).resolve()
ATTEMPT = os.environ.get('COOKING_ISAAC_ROBOT_ATTEMPT', 'native_demo_01')


class NativeTransport:
    dt = .002

    def __init__(self, physics, simulation, mapping, metadata, initial):
        self.physics, self.metadata, self.initial = physics, metadata, initial
        self.robot=simulation.create_articulation_view(mapping['robot_root']+'/**')
        assert self.robot.count==1 and self.robot.max_dofs==34 and self.robot.shared_metatype.fixed_base
        self.names=list(self.robot.shared_metatype.dof_names)
        self.order=np.array([self.names.index(n) for n in metadata['actuator_joint_names']])
        self.inverse=np.argsort(self.order)
        self.gpu_indices=wp.array([0],dtype=wp.uint32,device='cuda:0')
        self.cpu_indices=wp.array([0],dtype=wp.uint32,device='cpu')
        self.limit=np.max(np.abs(metadata['force_limits']),axis=1)[self.inverse]
        self.kp=np.asarray(metadata['kp'])[self.inverse]
        self.kd=np.asarray(metadata['kd'])[self.inverse]
        self.robot.set_dof_positions(self.gpu(initial['qpos'][metadata['qids']][self.inverse]),self.gpu_indices)
        self.robot.set_dof_velocities(self.gpu(np.zeros(34)),self.gpu_indices)
        self.robot.set_dof_armatures(self.cpu(initial['armature'][self.inverse]),self.cpu_indices)
        self.robot.set_dof_stiffnesses(self.cpu(self.kp),self.cpu_indices)
        self.robot.set_dof_dampings(self.cpu(self.kd),self.cpu_indices)
        self.robot.set_dof_max_forces(self.cpu(self.limit),self.cpu_indices)
        self.robot.set_dof_position_targets(self.gpu(initial['ctrl'][self.inverse]),self.gpu_indices)
        self.food=simulation.create_rigid_body_view(mapping['body_paths']['potato'])
        q=initial['qpos']
        # Joint-address metadata also explicitly stores the food's free joint.
        p=metadata.get('food_qposadr',34)
        food_pose=np.r_[q[p:p+3],q[p+4:p+7],q[p+3]]
        self.food.set_transforms(self.gpu(food_pose),self.gpu_indices)
        self.food.set_velocities(self.gpu(np.zeros(6)),self.gpu_indices)
        paths=mapping['body_paths'];food=paths['potato']
        def contact(sensor,filters):
            return simulation.create_rigid_contact_view(sensor,
                filter_patterns=[filters for _ in sensor],max_contact_data_count=4096)
        self.finger_views=[]
        for finger in ('index_finger','middle_finger','ring_finger'):
            self.finger_views.append(contact([paths['l_'+finger+'_distal'],paths['l_'+finger+'_tip_sensor_frame']],[food]))
        hand=[path for n,path in paths.items() if n.startswith('l_') and n!='left_hand_mount']
        helpers=[path for n,path in paths.items() if n.startswith(('l_thumb_','l_pinky_'))]
        self.helper_view=contact(helpers,[food])
        self.self_view=contact(hand,hand)
        self.knife_view=contact([paths['right_tool_body']],
            [p for n,p in paths.items() if n not in ('right_tool_body','left_hand_mount')])
        self.time=0.;self.finger_loads=np.zeros(3)
        self.finger_contact_counts=np.zeros(3,dtype=int)
        self.sensor_times=[];self.sensor_forces=[];self.sensor_counts=[]
        self.helper_contact_n=self.self_contact_n=self.knife_contact_n=self.penetration_m=0.
        self.force_budget_fraction=0.
        self._last_target=None;self._feedforward=np.zeros(34)
        self.step(initial['ctrl'])

    @staticmethod
    def gpu(values):return wp.array(np.asarray(values,dtype=np.float32).reshape(1,-1),device='cuda:0')

    @staticmethod
    def cpu(values):return wp.array(np.asarray(values,dtype=np.float32).reshape(1,-1),device='cpu')

    def query_contact(self, view):
        forces,points,normals,separation,counts,starts=view.get_normal_contact_data(self.dt)
        force=forces.numpy().reshape(-1);sep=separation.numpy().reshape(-1)
        count=counts.numpy().reshape(-1);start=starts.numpy().reshape(-1)
        values=[];distances=[]
        for n,i in zip(count,start):
            if n:
                values.extend(force[int(i):int(i+n)]);distances.extend(sep[int(i):int(i+n)])
        return (float(np.maximum(values,0).sum()) if values else 0.,
                float(max(values)) if values else 0.,
                max(0.,-float(min(distances))) if distances else 0.,int(count.sum()))

    def step(self, target):
        if self._last_target is None or not np.array_equal(target,self._last_target):
            self._last_target=np.asarray(target).copy()
            self.robot.set_dof_position_targets(self.gpu(target[self.inverse]),self.gpu_indices)
            gravity=self.robot.get_gravity_compensation_forces().numpy()[0].copy()
            mask=np.array([n.startswith(('left_joint','right_joint')) for n in self.names])
            self._feedforward=np.clip(gravity*mask,-self.limit,self.limit)
            budget=np.maximum(0.,self.limit-np.abs(self._feedforward))
            self.robot.set_dof_max_forces(self.cpu(budget),self.cpu_indices)
            self.force_budget_fraction=float(np.max((budget+np.abs(self._feedforward))/self.limit))
        self.robot.set_dof_actuation_forces(self.gpu(self._feedforward),self.gpu_indices)
        self.physics.simulate(self.dt,self.time);self.physics.fetch_results();self.time+=self.dt
        self.joint_position=self.robot.get_dof_positions().numpy()[0,self.order].copy()
        self.joint_velocity=self.robot.get_dof_velocities().numpy()[0,self.order].copy()
        self.food_pose=self.food.get_transforms().numpy()[0].copy()
        self.food_velocity=self.food.get_velocities().numpy()[0].copy()
        readings=[self.query_contact(v) for v in self.finger_views]
        self.finger_loads=np.array([r[0] for r in readings])
        self.finger_contact_counts=np.array([r[3] for r in readings])
        self.sensor_times.append(self.time)
        self.sensor_forces.append(self.finger_loads.copy())
        self.sensor_counts.append(self.finger_contact_counts.copy())
        drop_at=float(os.environ.get('COOKING_ISAAC_DROP_FEEDBACK_AT','inf'))
        if self.time>=drop_at:
            self.finger_loads[1]=0.;self.finger_contact_counts[1]=0
        self.penetration_m=max(r[2] for r in readings)
        self.helper_contact_n=self.query_contact(self.helper_view)[1]
        self.self_contact_n=self.query_contact(self.self_view)[1]
        self.knife_contact_n=self.query_contact(self.knife_view)[1]


async def main():
    app=omni.kit.app.get_app();physics=None;demo=None
    if Path(ATTEMPT).name!=ATTEMPT or ATTEMPT in ('.','..'):
        print('Invalid attempt name',flush=True);app.post_quit(2);return
    output=ROOT/ATTEMPT
    if output.exists():
        print('Refusing to overwrite existing attempt: '+str(output),flush=True)
        app.post_quit(2);return
    output.mkdir(parents=True,exist_ok=False)
    positions=[];velocities=[];targets=[];reports=[];native_links=[];transport=None
    started=time.monotonic()
    source_files=[Path(__file__),Path(__file__).parents[2]/'packages/cooking_simulation/src/twin_sim/isaac_wuji2_chopping.py']
    source_hashes={str(p):hashlib.sha256(p.read_bytes()).hexdigest() for p in source_files}
    try:
        metadata=json.loads((ROOT/'source/metadata.json').read_text())
        mapping=json.loads((ROOT/'usd_map.json').read_text())
        with np.load(ROOT/'source/initial_with_poses.npz') as data: initial=dict(data)
        context=omni.usd.get_context();await context.open_stage_async(str(ROOT/'robot_native_verified.usda'))
        physics=omni.physx.get_physx_simulation_interface();assert physics.attach_stage(context.get_stage_id())
        physics.simulate(1e-8,0.);physics.fetch_results()
        simulation=tensors.create_simulation_view('warp',stage_id=context.get_stage_id())
        transport=NativeTransport(physics,simulation,mapping,metadata,initial)
        mass_error=None
        if 'body_mass' in metadata:
            native_mass=transport.robot.get_masses().numpy()[0]
            native_names=list(transport.robot.shared_metatype.link_names)
            expected_mass=np.array([metadata['body_mass'][metadata['body_names'].index(n)] for n in native_names])
            mass_error=float(np.max(abs(native_mass-expected_mass)))
            if mass_error>1e-5:raise ValueError('Imported link mass mismatch: '+str(mass_error))
        def forbidden_step(*args,**kwargs):raise RuntimeError('MuJoCo physical stepping is forbidden in native PhysX task')
        mujoco.mj_step=forbidden_step
        plant=PhysxWuji2Plant(transport,initial)
        demo=PhysxWuji2ChoppingDemo(plant=plant)
        second=-1
        for step in range(3000):
            if time.monotonic()-started>900:raise TimeoutError('Native nine-cut task exceeded 900 seconds')
            result=demo.step();reports.append(result)
            positions.append(plant.data.qpos.copy());velocities.append(plant.data.qvel.copy());targets.append(plant.data.ctrl.copy())
            native_links.append(transport.robot.get_link_transforms().numpy()[0].copy())
            if int(transport.time)>second:
                second=int(transport.time)
                print('NATIVE_CHOP_PROGRESS',round(transport.time,2),result['phase'],plant.phase,'cuts',demo.cuts,'regrasps',plant.completed,'loads',plant.loads().tolist(),flush=True)
                await app.next_update_async()
            if demo.done:break
        final=demo.status()
        final['source_sha256']=hashlib.sha256(Path(__file__).read_bytes()).hexdigest()
        final['source_hashes_before_run']=source_hashes
        final['feedback_fault_injection_at_s']=os.environ.get('COOKING_ISAAC_DROP_FEEDBACK_AT')
        final['maximum_imported_link_mass_error_kg']=mass_error
        final['wall_time_s']=time.monotonic()-started
        final['native_joint_names']=transport.names
        final['native_link_names']=list(transport.robot.shared_metatype.link_names)
        final['physical_steps_backend']='PhysX only; mj_step replaced with a raising guard'
    except Exception as error:
        final={'success':False,'error':str(error),'traceback':traceback.format_exc()}
    (output/'report.json').write_text(json.dumps({'result':final,'steps':reports,
        'events':demo.events if demo else []},indent=2)+'\n')
    np.savez_compressed(output/'rollout.npz',qpos=positions,qvel=velocities,targets=targets,native_links=native_links,dt=.02,
        native_sensor_time=transport.sensor_times if transport else [],
        native_normal_force_samples=transport.sensor_forces if transport else [],
        native_contact_count_samples=transport.sensor_counts if transport else [],
        native_physics_dt=transport.dt if transport else 0.)
    print('NATIVE_CHOP_RESULT',json.dumps(final),flush=True)
    tensors.reset()
    if physics:physics.detach_stage()
    app.post_quit(0 if final.get('success') else 1)


asyncio.ensure_future(main())
