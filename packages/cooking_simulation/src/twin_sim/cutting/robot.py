"""Tianji/Wuji2 MuJoCo dynamics coupled to the persistent-cut TLMPM core.

No rigid food, fragment spawning, prescribed material velocity, or independent
knife integrator. All rigid/material contact impulses have an opposite wrench
applied to the actual articulated body. Parameters describe synthetic soft food.
"""
from dataclasses import asdict
import hashlib
import json
from pathlib import Path
import time
from types import SimpleNamespace
import xml.etree.ElementTree as ET

import mujoco
import numpy as np
from numba import njit
from scipy.spatial import ConvexHull, cKDTree

from twin_sim.cutting.core import (CutConfig, CuttingSimulation, blade_query,
                                   friction_impulse, material_step)
from twin_sim.cutting.geometry import material_points
from twin_sim.cutting.score import components
from twin_sim.kinematics import Kinematics
from twin_sim.model import SimulationModel
from twin_sim.names import LEFT_ARM, RIGHT_ARM
from twin_sim.wuji2_chopping import Wuji2ChoppingDemo, build_wuji2_chopping_xml


MATERIAL_ROTATION = np.array([[0., -1., 0.], [1., 0., 0.], [0., 0., 1.]])
MATERIAL_ORIGIN = np.array([.435, -.012, .23])
BLADE_ROTATION = np.array([[1., 0., 0.], [0., 0., 1.], [0., -1., 0.]])


@njit(cache=True)
def closest_triangle(p, a, b, c):
    """Closest point on a triangle, including its edges and vertices."""
    ab, ac, ap = b-a, c-a, p-a
    d1, d2 = np.dot(ab, ap), np.dot(ac, ap)
    if d1 <= 0 and d2 <= 0:
        return a
    bp = p-b
    d3, d4 = np.dot(ab, bp), np.dot(ac, bp)
    if d3 >= 0 and d4 <= d3:
        return b
    vc = d1*d4-d3*d2
    if vc <= 0 and d1 >= 0 and d3 <= 0:
        return a+ab*(d1/(d1-d3))
    cp = p-c
    d5, d6 = np.dot(ab, cp), np.dot(ac, cp)
    if d6 >= 0 and d5 <= d6:
        return c
    vb = d5*d2-d1*d6
    if vb <= 0 and d2 >= 0 and d6 <= 0:
        return a+ac*(d2/(d2-d6))
    va = d3*d6-d5*d4
    if va <= 0 and d4-d3 >= 0 and d5-d6 >= 0:
        return b+(c-b)*((d4-d3)/((d4-d3)+(d5-d6)))
    return a+(ab*vb+ac*vc)/(va+vb+vc)


@njit(cache=True)
def hull_query(p, triangles, planes):
    maximum, face = -np.inf, 0
    for i in range(len(planes)):
        distance = np.dot(planes[i, :3], p)+planes[i, 3]
        if distance > maximum:
            maximum, face = distance, i
    if maximum <= 0:
        return planes[face, :3].copy(), maximum
    tri = triangles[face]
    delta = p-closest_triangle(p, tri[0], tri[1], tri[2])
    distance2 = np.dot(delta, delta)
    for tri in triangles:
        # Exact pruning: a triangle cannot be closer than its own AABB.
        lower = 0.
        for axis in range(3):
            lo = min(tri[0, axis], tri[1, axis], tri[2, axis])
            hi = max(tri[0, axis], tri[1, axis], tri[2, axis])
            lower += max(lo-p[axis], 0., p[axis]-hi)**2
        if lower >= distance2:
            continue
        d = p-closest_triangle(p, tri[0], tri[1], tri[2])
        norm2 = np.dot(d, d)
        if norm2 < distance2:
            distance2, delta = norm2, d
    distance = np.sqrt(distance2)
    return delta/max(distance, 1e-14), distance


@njit(cache=True)
def contact_kernel(x, velocity, origins, rotations, body_origins, twists,
                   inverse_masses, triangles, planes, offsets, bounds, world_bounds, kinds,
                   histories, damage, radius, mass, dt, normal_scale,
                   half_size, bevel, cutting, work_threshold, mu_s, mu_d):
    """Common-point impulse pairs. Wrenches use each rigid body's origin.

    Collider 0 is the board, 1 is the knife, subsequent entries are the actual
    MuJoCo CAD convex hulls. Finite articulated effective mass is J M^-1 J^T.
    """
    impulse = np.zeros_like(x)
    reactions = np.zeros((len(kinds), 6))
    loads = np.zeros(len(kinds))
    max_overlap, work = 0., 0.
    for k in range(len(kinds)):
        for p in range(len(x)):
            if kinds[k] != 0 and (x[p, 0] < world_bounds[k, 0, 0]-radius or
                    x[p, 1] < world_bounds[k, 0, 1]-radius or x[p, 2] < world_bounds[k, 0, 2]-radius or
                    x[p, 0] > world_bounds[k, 1, 0]+radius or x[p, 1] > world_bounds[k, 1, 1]+radius or
                    x[p, 2] > world_bounds[k, 1, 2]+radius):
                histories[k, p] *= 0
                continue
            local = rotations[k].T @ (x[p]-origins[k])
            if kinds[k] == 0:
                n, distance = np.array([0., 0., 1.]), local[2]
            else:
                if np.any(local < bounds[k, 0]-radius) or np.any(local > bounds[k, 1]+radius):
                    histories[k, p] *= 0
                    continue
                if kinds[k] == 1:
                    _, n, distance = blade_query(local, np.zeros(3), half_size, bevel)
                else:
                    lo, hi = offsets[k], offsets[k+1]
                    n, distance = hull_query(local, triangles[lo:hi], planes[lo:hi])
                n = rotations[k] @ n
            arm = x[p]-body_origins[k]
            relative = velocity[p]-twists[k, :3]-np.cross(twists[k, 3:], arm)
            gap = distance-radius
            max_overlap = max(max_overlap, -gap)
            predicted = gap+dt*min(np.dot(relative, n), 0.)
            if predicted >= 0:
                histories[k, p] *= 0
                continue
            wrench = np.empty(6)
            wrench[:3], wrench[3:] = n, np.cross(arm, n)
            effective = 1/(1/mass+np.dot(wrench, inverse_masses[k] @ wrench))
            jn = normal_scale*effective/dt*(-predicted)
            tangent, updated = friction_impulse(n, relative, jn, histories[k, p],
                                                 effective, dt, mu_s, mu_d, .05, .1)
            histories[k, p] = updated
            applied = jn*n+tangent
            if kinds[k] == 1 and cutting:
                advance = np.dot(relative, rotations[k, :, 2])
                front = -half_size[2]-local[2]
                if 0 <= front <= 2*radius and advance > 0:
                    resistance = max(-np.dot(applied, rotations[k, :, 2]), 0.)
                    if damage[p] >= 1:
                        applied += resistance*rotations[k, :, 2]
                    else:
                        increment = resistance*advance
                        damage[p] = min(1., damage[p]+increment/work_threshold)
                        work += increment
            impulse[p] += applied
            reactions[k, :3] -= applied
            reactions[k, 3:] -= np.cross(arm, applied)
            loads[k] += np.linalg.norm(applied)/dt
    return impulse, reactions, loads, max_overlap, work


@njit(cache=True)
def cut_history(x, velocity, sides, center, rotation, twist, half_size, spacing, dt, cut):
    digit = 3**cut
    for p in range(len(x)):
        local = rotation.T @ (x[p]-center)
        relative = velocity[p]-twist[:3]-np.cross(twist[3:], x[p]-center)
        advance = np.dot(relative, rotation[:, 2])
        front = -half_size[2]-local[2]
        if ((sides[p]//digit) % 3 == 0 and abs(local[0]) <= 6*spacing
                and abs(local[1]) <= half_size[1]
                and -2*spacing-max(advance*dt, 0.) <= front <= 0):
            sides[p] += digit*(1 if local[0] < 0 else 2)


class RobotSlicer:
    """Shared clock, finite-effort robot servos, and physical deformable food."""
    def __init__(self):
        # Reuse the validated CAD and its initial arm/finger configuration only.
        source = Wuji2ChoppingDemo()
        root = ET.fromstring(build_wuji2_chopping_xml(source.hand.shape))
        food = root.find(".//body[@name='potato']")
        for parent in root.iter():
            if food in list(parent):
                parent.remove(food)
                break
        root.find('option').set('timestep', '.00025')
        blade = root.find(".//geom[@name='right_knife_blade']")
        self.blade_pos = source.model.geom_pos[source.hand.blade].copy()
        self.blade_quat = source.model.geom_quat[source.hand.blade].copy()
        hx, hy, hz, bevel = .006, .1, .05, .015
        section = [(0., -hz), (hx, -hz+bevel), (hx, hz), (-hx, hz), (-hx, -hz+bevel)]
        canonical = np.array([(x, y, z) for y in (-hy, hy) for x, z in section])
        original = canonical @ BLADE_ROTATION.T
        ET.SubElement(root.find('asset'), 'mesh', name='physical_sharp_blade',
                      vertex=' '.join(map(str, original.ravel())))
        blade.attrib.pop('size', None)
        blade.set('type', 'mesh'); blade.set('mesh', 'physical_sharp_blade')
        blade.set('rgba', '.68 .75 .81 1')
        visual = root.find(".//geom[@name='right_blade_visual']")
        if visual is not None:
            visual.set('rgba', '0 0 0 0')
        # Retain tool mass/inertia even though the collider now has a sharp edge.
        body = root.find(".//body[@name='right_tool_body']")
        bid = source.model.body('right_tool_body').id
        if body.find('inertial') is None:
            ET.SubElement(body, 'inertial', mass=str(source.model.body_mass[bid]),
                pos=' '.join(map(str, source.model.body_ipos[bid])),
                quat=' '.join(map(str, source.model.body_iquat[bid])),
                diaginertia=' '.join(map(str, source.model.body_inertia[bid])))
        self.xml = ET.tostring(root, encoding='unicode')
        self.model = m = mujoco.MjModel.from_xml_string(self.xml)
        m.actuator_gainprm[:] = source.model.actuator_gainprm
        m.actuator_biasprm[:] = source.model.actuator_biasprm
        m.dof_armature[:] = source.model.dof_armature[:m.nv]
        self.data = d = mujoco.MjData(m)
        d.qpos[:] = source.data.qpos[:m.nq]
        d.ctrl[:] = source.data.ctrl
        self.left = SimulationModel._arm_indices(m, LEFT_ARM)
        self.right = SimulationModel._arm_indices(m, RIGHT_ARM)
        self.scratch = scratch = mujoco.MjData(m)
        self.iks = []
        for arm, site in [(self.left, 'left_palm_tcp_site'), (self.right, 'right_tool_tip_site')]:
            sim = SimpleNamespace(model=m, data=scratch, require_site=lambda name: m.site(name).id)
            self.iks.append(Kinematics(sim, arm, site))
        self.blade_body = m.body('right_tool_body').id
        matrix = np.zeros(9); mujoco.mju_quat2Mat(matrix, self.blade_quat)
        self.blade_local_rotation = matrix.reshape(3, 3) @ BLADE_ROTATION
        mujoco.mj_forward(m, d)
        # Reset poses, then all subsequent movement is integrated by mj_step.
        palm = self.iks[0].fk(d.qpos[self.left.qpos_ids])
        palm[1, 3] += .030
        palm[2, 3] -= .032
        self._reset_arm(self.left, self.iks[0], palm)
        mujoco.mj_forward(m, d)
        self.palm = palm.copy()
        self.right_pose = self.iks[1].fk(d.qpos[self.right.qpos_ids])
        center, _ = self.blade_frame()
        self.right_pose[:3, 3] += np.array([.435, -.038, .352])-center
        self._reset_arm(self.right, self.iks[1], self.right_pose)
        mujoco.mj_forward(m, d)
        size, h = (.104, .078, .052), .013
        pts = material_points(size, h)
        pts = pts[np.sum(((pts-[0., 0., size[2]/2])/(np.array(size)/2))**2, axis=1) <= 1.]
        self.config = c = CutConfig(size=size, grid_spacing=h, dt=m.opt.timestep,
            density=.22/(len(pts)*(h/2)**3), blade_half_size=(hx, hy, hz),
            blade_bevel_height=bevel, friction_static=.65, friction_dynamic=.5)
        self.material = CuttingSimulation(c, reference_points=pts)
        self.tip_ids = [f.tip for f in source.hand.fingers]
        self.hand_qids = source.hand.hand.qpos_ids.copy()
        self.fingers = []
        for f in source.hand.fingers:
            clone = object.__new__(type(f))
            clone.__dict__.update(f.__dict__)
            clone.model, clone.data = m, scratch
            clone.owner = SimpleNamespace(lead_target=.004, extension_active=False)
            self.fingers.append(clone)
        self.tip_targets = np.array([d.geom_xpos[f.tip].copy() for f in self.fingers])
        self.hand_act = source.hand.hand.actuator_ids.copy()
        self._colliders()
        self.histories = np.zeros((len(self.kinds), len(pts), 3))
        self.last_loads = np.zeros(len(self.kinds))
        self.max_momentum_error = self.max_interface_error = 0.
        self.min_det = 1.
        self.max_overlap = self.peak_knife_load = self.work = 0.
        self.max_effort_utilization = 0.
        self.last_interface_residual = np.zeros(6)
        self.last_momentum_residual = np.zeros(3)
        self.last_robot_impulse = np.zeros(3)
        self.last_material_impulse = np.zeros(3)
        self.last_board_impulse = np.zeros(3)
        self.last_overlap = 0.
        self.last_min_det = 1.
        self.last_effort_utilization = 0.
        self.initial_center = self.blade_frame()[0].copy()
        self.time = 0.

    def _reset_arm(self, arm, ik, pose):
        self.scratch.qpos[:] = self.data.qpos
        result = ik.ik(pose, self.data.qpos[arm.qpos_ids], tolerance=1e-6)
        if not result.success:
            raise ValueError('Unreachable robot initialization')
        self.data.qpos[arm.qpos_ids] = result.joints_rad
        self.data.ctrl[arm.actuator_ids] = result.joints_rad

    def blade_frame(self):
        b = self.blade_body
        r = self.data.xmat[b].reshape(3, 3)
        return self.data.xpos[b]+r @ self.blade_pos, r @ self.blade_local_rotation

    def _colliders(self):
        m = self.model
        self.geoms = [-1, -1]
        self.bodies = [0, self.blade_body]
        kinds = [0, 1]
        tris, planes, offsets = [], [], [0, 0, 0]
        bounds = [np.zeros((2, 3)), np.array([-self.material.half_size, self.material.half_size])]
        for g in range(m.ngeom):
            body = m.body(int(m.geom_bodyid[g])).name
            if not body.startswith('l_') or not (m.geom_contype[g] or m.geom_conaffinity[g]):
                continue
            if m.geom_type[g] != mujoco.mjtGeom.mjGEOM_MESH:
                raise ValueError('Hand contact requires the source CAD meshes')
            mesh = m.geom_dataid[g]
            v = m.mesh_vert[m.mesh_vertadr[mesh]:m.mesh_vertadr[mesh]+m.mesh_vertnum[mesh]].astype(float)
            hull = ConvexHull(v)
            tris.extend(v[hull.simplices]); planes.extend(hull.equations)
            self.geoms.append(g); self.bodies.append(int(m.geom_bodyid[g])); kinds.append(2)
            offsets.append(len(tris)); bounds.append(np.array([v.min(axis=0), v.max(axis=0)]))
        self.triangles, self.planes = np.array(tris), np.array(planes)
        self.offsets, self.bounds, self.kinds = np.array(offsets), np.array(bounds), np.array(kinds)
        self.bodies = np.array(self.bodies)
        self.origins = np.zeros((len(kinds), 3))
        self.rotations = np.tile(np.eye(3), (len(kinds), 1, 1))
        self.body_origins = np.zeros_like(self.origins)
        self.twists = np.zeros((len(kinds), 6))
        self.inverse_masses = np.zeros((len(kinds), 6, 6))
        self.mass_matrix = np.zeros((m.nv, m.nv))
        self.world_bounds = np.zeros_like(self.bounds)

    def _rigid_state(self):
        m, d = self.model, self.data
        mujoco.mj_fullM(m, d, self.mass_matrix)
        inverse = np.linalg.inv(self.mass_matrix)
        cache = {}
        for k, body in enumerate(self.bodies):
            if k == 0:
                self.origins[k] = MATERIAL_ORIGIN
                continue
            if body not in cache:
                j = np.zeros((6, m.nv))
                mujoco.mj_jac(m, d, j[:3], j[3:], d.xpos[body], int(body))
                cache[body] = (j @ d.qvel, j @ inverse @ j.T)
            self.twists[k], self.inverse_masses[k] = cache[body]
            self.body_origins[k] = d.xpos[body]
            if k == 1:
                self.origins[k], self.rotations[k] = self.blade_frame()
            else:
                self.origins[k] = d.geom_xpos[self.geoms[k]]
                self.rotations[k] = d.geom_xmat[self.geoms[k]].reshape(3, 3)
        centers = (self.bounds[:, 0]+self.bounds[:, 1])/2
        half = (self.bounds[:, 1]-self.bounds[:, 0])/2
        center = self.origins+np.einsum('nij,nj->ni', self.rotations, centers)
        extent = np.einsum('nij,nj->ni', np.abs(self.rotations), half)
        self.world_bounds[:, 0], self.world_bounds[:, 1] = center-extent, center+extent

    def finger_loads(self):
        # Include distal shell/nail as well as sensor CAD, as in the reference.
        result = []
        for finger in ('index_finger', 'middle_finger', 'ring_finger'):
            result.append(sum(self.last_loads[k] for k in range(2, len(self.kinds))
                if finger in self.model.body(int(self.bodies[k])).name
                and any(s in self.model.body(int(self.bodies[k])).name for s in ('tip', 'distal'))))
        return np.array(result)

    def command(self, knife_center, approach=False, loads=None):
        m, d = self.model, self.data
        self.scratch.qpos[:] = d.qpos
        target = self.right_pose.copy()
        target[:3, 3] += np.asarray(knife_center)-self.initial_center
        result = self.iks[1].ik(target, d.ctrl[self.right.actuator_ids], tolerance=1e-6)
        if not result.success:
            raise ValueError('Knife Cartesian IK failed')
        d.ctrl[self.right.actuator_ids] = result.joints_rad
        loads = self.finger_loads() if loads is None else loads
        self.scratch.qpos[:] = d.qpos
        if approach:
            self.palm[2, 3] -= .00004
        solved = self.iks[0].ik(self.palm, d.ctrl[self.left.actuator_ids], tolerance=1e-6)
        if not solved.success:
            raise ValueError('Support wrist IK failed')
        d.ctrl[self.left.actuator_ids] = solved.joints_rad
        self.scratch.qpos[self.left.qpos_ids] = solved.joints_rad
        self.tip_targets[:, 2] += np.clip((loads-.65)*.00020, -.00015, .00015)
        for f, target in zip(self.fingers, self.tip_targets):
            f.solve(target, 0.)
        command = self.scratch.qpos[self.hand_qids]
        d.ctrl[self.hand_act] += np.clip(command-d.ctrl[self.hand_act], -.035, .035)

    def step(self, cutting=False, cut_index=0):
        m, d, s, c = self.model, self.data, self.material, self.config
        mujoco.mj_step1(m, d)
        self._rigid_state()
        x = s.x @ MATERIAL_ROTATION.T+MATERIAL_ORIGIN
        v = s.velocity @ MATERIAL_ROTATION.T
        if cutting:
            twist = self.twists[1].copy()
            twist[:3] += np.cross(twist[3:], self.origins[1]-self.body_origins[1])
            cut_history(x, v, s.sides, self.origins[1], self.rotations[1], twist,
                        s.half_size, c.grid_spacing, c.dt, cut_index)
        impulse, reactions, loads, overlap, work = contact_kernel(
            x, v, self.origins, self.rotations, self.body_origins, self.twists,
            self.inverse_masses, self.triangles, self.planes, self.offsets, self.bounds, self.world_bounds,
            self.kinds, self.histories, s.damage, s.radius, s.mass, c.dt, c.normal_scale,
            s.half_size, c.blade_bevel_height, cutting,
            c.cutting_energy*s.volume**(2/3)*(1-c.sharpness)/c.sharpness,
            c.friction_static, c.friction_dynamic)
        linear_error = impulse.sum(axis=0)+reactions[:, :3].sum(axis=0)
        angular_error = np.cross(x, impulse).sum(axis=0)+(reactions[:, 3:]+
            np.cross(self.body_origins, reactions[:, :3])).sum(axis=0)
        self.last_interface_residual = np.r_[linear_error, angular_error]
        self.last_robot_impulse = reactions[1:, :3].sum(axis=0)
        self.last_material_impulse = impulse.sum(axis=0)
        self.last_board_impulse = reactions[0, :3].copy()
        self.max_interface_error = max(self.max_interface_error,
                                      np.linalg.norm(linear_error), np.linalg.norm(angular_error))
        before = s.mass*s.velocity.sum(axis=0)
        pairs = cKDTree(s.x).query_pairs(2*s.radius, output_type='ndarray')
        internal, pair_overlap = s._pair_contact(pairs)
        external = impulse @ MATERIAL_ROTATION
        external[:, 2] -= s.mass*9.81*c.dt
        mu = c.young_modulus/(2*(1+c.poisson_ratio))
        lam = c.young_modulus*c.poisson_ratio/((1+c.poisson_ratio)*(1-2*c.poisson_ratio))
        material_step(s.x, s.velocity, s.deformation, s.sides, s.nodes, s.weights,
                      s.gradients, external+internal, s.mass, s.volume, mu, lam,
                      c.dt, c.flip_fraction, s.node_count)
        residual = s.mass*s.velocity.sum(axis=0)-before-external.sum(axis=0)
        self.last_momentum_residual = residual
        self.max_momentum_error = max(self.max_momentum_error, np.linalg.norm(residual))
        d.qfrc_applied[:] = 0
        for k in range(1, len(self.kinds)):
            if loads[k] > 0:
                mujoco.mj_applyFT(m, d, reactions[k, :3]/c.dt, reactions[k, 3:]/c.dt,
                    self.body_origins[k], int(self.bodies[k]), d.qfrc_applied)
        for arm in (self.left, self.right):
            m.actuator_biasprm[arm.actuator_ids, 0] = d.qfrc_bias[arm.dof_ids]
        mujoco.mj_step2(m, d)
        self.last_loads = loads
        self.time += c.dt
        self.last_overlap = max(overlap, pair_overlap)
        self.max_overlap = max(self.max_overlap, self.last_overlap)
        self.peak_knife_load = max(self.peak_knife_load, loads[1])
        self.work += work
        self.last_min_det = float(np.linalg.det(s.deformation).min())
        self.min_det = min(self.min_det, self.last_min_det)
        limits = np.max(np.abs(m.actuator_forcerange), axis=1)
        self.last_effort_utilization = float(np.max(np.abs(d.actuator_force)/np.maximum(limits, 1e-12)))
        self.max_effort_utilization = max(self.max_effort_utilization, self.last_effort_utilization)
        if d.warning.number.any() or not np.isfinite(d.qpos).all() or not np.isfinite(s.x).all():
            raise ValueError('Nonfinite state or MuJoCo warning')


def knife_path(t, cuts=2, mode='full'):
    """Commands for two parallel cuts and a contact-driven separating push."""
    top, bottom = .352, .254 if mode == 'partial' else .2285
    if mode == 'hover':
        return np.array([.435, -.038, top]), 0, False, 'HOVER'
    cut = min(int(t//2.4), cuts-1)
    u, y = t-2.4*cut, (-.038, -.025)[cut]
    if mode == 'partial' and u >= 1.5:
        z = np.interp(u, [1.5, 2., 3.8], [bottom+.05, top, top])
        return np.array([.435, y, z]), cut, False, 'WITHDRAW'
    if cut == cuts-1 and u >= 1.5:
        z = np.interp(u, [1.5, 1.7, 2.8, 3.5, 3.8], [bottom+.05, .284, .284, top, top])
        y -= np.interp(u, [1.7, 2.8], [0., .018])
        return np.array([.435, y, z]), cut, False, 'PUSH' if u < 2.8 else 'WITHDRAW'
    z = np.interp(u, [0., .25, 1.3, 1.5, 2., 2.4], [top, top, bottom+.05, bottom+.05, top, top])
    if cut > 0 and u < .25:
        y = np.interp(u, [0., .25], [-.038, y])
    return np.array([.435, y, z]), cut, mode != 'no-fracture' and .25 <= u < 1.5, 'CUT' if .25 <= u < 1.5 else 'POSITION'


def run_robot_slicing(directory, *, cuts=2, mode='full', max_wall_s=1200., support_s=3.):
    if cuts not in (1, 2) or mode not in ('full', 'partial', 'hover', 'no-fracture'):
        raise ValueError('Supported: 1/2 cuts, full/partial/hover/no-fracture')
    if not np.isfinite(max_wall_s) or not 0 < max_wall_s <= 1800:
        raise ValueError('max_wall_s must be in (0, 1800]')
    out = Path(directory)
    if out.exists() and any(out.iterdir()):
        raise FileExistsError(f'Refusing to overwrite experiment evidence: {out}')
    out.mkdir(parents=True, exist_ok=True)
    robot = RobotSlicer()
    (out/'scene.xml').write_text(robot.xml)
    c, s, d = robot.config, robot.material, robot.data
    states = {k: [] for k in ('time_s', 'position', 'velocity', 'deformation', 'sides', 'damage',
                              'qpos', 'qvel', 'ctrl', 'phase', 'blade_position', 'blade_rotation', 'finger_loads_n')}
    trace = {k: [] for k in ('time_s', 'knife_load_n', 'finger_loads_n', 'edge_z_m', 'phase',
        'interface_residual', 'momentum_residual_ns', 'robot_impulse_ns',
        'material_impulse_ns', 'board_impulse_ns', 'qfrc_applied_nm',
        'minimum_det_f', 'maximum_overlap_m', 'effort_utilization')}
    def snapshot(phase):
        center, rotation = robot.blade_frame()
        values = dict(time_s=robot.time, position=s.x, velocity=s.velocity, deformation=s.deformation,
            sides=s.sides, damage=s.damage, qpos=d.qpos, qvel=d.qvel, ctrl=d.ctrl, phase=phase,
            blade_position=center, blade_rotation=rotation, finger_loads_n=robot.finger_loads())
        for k, v in values.items():
            states[k].append(v.copy() if isinstance(v, np.ndarray) else v)
    snapshot('INITIAL')
    started, error = time.monotonic(), ''
    support_stable, cut_started = 0., None
    load_sum, load_count = np.zeros(3), 0
    report = {}
    duration = 2.4*(cuts-1)+3.8
    try:
        for i in range(round((support_s+duration)/c.dt)):
            if time.monotonic()-started > max_wall_s:
                raise TimeoutError('Robot slicing wall-time budget')
            if i % 40 == 0:
                loads = load_sum/max(load_count, 1)
                load_sum[:], load_count = 0., 0
                if cut_started is None:
                    phase, cutting, index = 'SUPPORT', False, 0
                    support_stable = support_stable+.01 if np.all(loads > .08) else 0.
                    if support_stable >= .10:
                        cut_started = robot.time
                        print(f'SUPPORT_READY t={robot.time:.2f} loads={loads}', flush=True)
                    elif robot.time >= support_s:
                        raise ValueError(f'No stable three-finger support: {loads}')
                    center = robot.initial_center
                    approach = bool(np.min(loads) < .08 and robot.time < 1.2)
                else:
                    elapsed = robot.time-cut_started
                    center, index, cutting, phase = knife_path(elapsed, cuts, mode)
                    approach = False
                    if elapsed >= duration:
                        break
                robot.command(center, approach=approach, loads=loads)
            robot.step(cutting=cutting, cut_index=index)
            load_sum += robot.finger_loads(); load_count += 1
            if i % 80 == 0:
                snapshot(phase)
            trace['time_s'].append(robot.time)
            trace['knife_load_n'].append(robot.last_loads[1])
            trace['finger_loads_n'].append(robot.finger_loads())
            trace['edge_z_m'].append(float(robot.blade_frame()[0][2]-.05))
            trace['phase'].append(phase)
            trace['interface_residual'].append(robot.last_interface_residual.copy())
            trace['momentum_residual_ns'].append(robot.last_momentum_residual.copy())
            trace['robot_impulse_ns'].append(robot.last_robot_impulse.copy())
            trace['material_impulse_ns'].append(robot.last_material_impulse.copy())
            trace['board_impulse_ns'].append(robot.last_board_impulse.copy())
            trace['qfrc_applied_nm'].append(d.qfrc_applied.copy())
            trace['minimum_det_f'].append(robot.last_min_det)
            trace['maximum_overlap_m'].append(robot.last_overlap)
            trace['effort_utilization'].append(robot.last_effort_utilization)
            if i % 2000 == 0:
                print(f't={robot.time:.2f} {phase} knife={robot.last_loads[1]:.3f}N '
                      f'loads={robot.finger_loads().round(3)} components={len(components(s.nodes,s.weights,s.sides)[1])}', flush=True)
    except (Exception, KeyboardInterrupt) as exc:
        error = f'{type(exc).__name__}: {exc}'
        print(error, flush=True)
    snapshot('FAILED' if error else 'COMPLETE')
    state_arrays = {k: np.asarray(v) for k, v in states.items()}
    state_arrays.update(reference=s.reference, nodes=s.nodes, weights=s.weights,
        material_rotation=MATERIAL_ROTATION, material_origin=MATERIAL_ORIGIN)
    np.savez_compressed(out/'states.npz', **state_arrays)
    np.savez_compressed(out/'trace.npz', **{k: np.asarray(v) for k, v in trace.items()})
    labels, sizes = components(s.nodes, s.weights, s.sides)
    history = []
    for cut in range(cuts):
        times = state_arrays['time_s']-(cut_started or 0.)
        frame = int(np.argmin(abs(times-(2.4*cut+1.5))))
        history.append(len(components(s.nodes, s.weights, state_arrays['sides'][frame])[1]))
    displacement = []
    push_start = (cut_started or 0.)+2.4*(cuts-1)+1.7
    frame = int(np.argmin(abs(state_arrays['time_s']-push_start)))
    for label in range(len(sizes)):
        mask = labels == label
        displacement.append((s.x[mask].mean(axis=0)-state_arrays['position'][frame, mask].mean(axis=0)).tolist())
    relative = np.ptp(np.array(displacement)[:, 0])
    checks = dict(completed=not error, connected_initially=len(components(s.nodes,s.weights,state_arrays['sides'][0])[1]) == 1,
        expected_components=len(sizes) == cuts+1, progressive_components=history == list(range(2,cuts+2)),
        nontrivial_pieces=bool(sizes.min()/len(s.x) > .03), interface_balance=robot.max_interface_error < 1e-9,
        material_momentum=robot.max_momentum_error < 1e-8, positive_deformation=robot.min_det > .05,
        finite_efforts=robot.max_effort_utilization <= 1.00001,
        bounded_contact_overlap=robot.max_overlap < s.radius,
        physical_knife_contact=robot.peak_knife_load > .01, independent_motion=relative > .003)
    checks = {name: bool(value) for name, value in checks.items()}
    report.update(success=bool(all(checks.values())), checks=checks, error=error,
        mode=mode, cuts=cuts, particles=len(s.x), mass_kg=s.mass*len(s.x), time_s=robot.time,
        wall_s=time.monotonic()-started, support_ready_s=cut_started, components=len(sizes),
        component_fractions=(sizes/len(s.x)).tolist(), progressive_components=history,
        piece_displacement_m=displacement, relative_piece_motion_m=float(relative),
        maximum_interface_residual=robot.max_interface_error, maximum_material_momentum_residual_ns=robot.max_momentum_error,
        minimum_det_f=robot.min_det, maximum_overlap_m=robot.max_overlap,
        peak_knife_load_n=robot.peak_knife_load, cutting_work_j=robot.work,
        maximum_effort_utilization=robot.max_effort_utilization,
        calibration='Synthetic elastic soft food, not calibrated potato; parallel planar cuts only')
    (out/'manifest.json').write_text(json.dumps(dict(config=asdict(c), cuts=cuts, mode=mode,
        right_dof_ids=robot.right.dof_ids.tolist(),
        runtime_actuator_gainprm=robot.model.actuator_gainprm.tolist(),
        runtime_dof_armature=robot.model.dof_armature.tolist(),
        source_sha256={name: hashlib.sha256(Path(__file__).with_name(name).read_bytes()).hexdigest()
                       for name in ('robot.py', 'core.py', 'geometry.py')},
        sha256={name: hashlib.sha256((out/name).read_bytes()).hexdigest()
                for name in ('states.npz', 'trace.npz', 'scene.xml')},
        material_origin=MATERIAL_ORIGIN.tolist(), material_rotation=MATERIAL_ROTATION.tolist()), indent=2))
    (out/'report.json').write_text(json.dumps(report, indent=2))
    print(json.dumps(report, indent=2), flush=True)
    return report
