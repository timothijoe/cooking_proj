"""Articulated visual skins from the documented Wuji1 V3 / Hand 2.2 V2 GLBs.

Skins follow robot bodies and carry no mass, collision or force information.
Source files are never edited. Bind poses come from the archived URDF poses.
"""

import hashlib
import json
import os
from pathlib import Path
import struct
import xml.etree.ElementTree as ET

import mujoco as mj
import numpy as np

from .assets import HANDS, PROJECT, resolve_asset_paths
from .cutting.run import load

def glove_source():
    override = os.environ.get('COOKING_GLOVE_SOURCE')
    if override:
        return Path(override).expanduser().resolve()
    local = HANDS / 'wuji_four_hands'
    return local if local.is_dir() else PROJECT.parent / 'prep_station_v1/isaac_sim/wuji_four_hands'


SOURCE = glove_source()
CONV = np.array([[1., 0, 0], [0, 0, -1.], [0, 1., 0]])


def glb(path):
    blob = path.read_bytes()
    size = struct.unpack_from('<I', blob, 12)[0]
    doc = json.loads(blob[20:20 + size])
    data = blob[28 + size:]
    def accessor(index):
        a = doc['accessors'][index]
        view = doc['bufferViews'][a['bufferView']]
        count = {'SCALAR': 1, 'VEC2': 2, 'VEC3': 3, 'VEC4': 4}[a['type']]
        dtype = np.dtype({5123: '<u2', 5125: '<u4', 5126: '<f4'}[a['componentType']])
        offset = view.get('byteOffset', 0) + a.get('byteOffset', 0)
        stride = view.get('byteStride', count * dtype.itemsize)
        return np.ndarray((a['count'], count), dtype=dtype, buffer=data, offset=offset,
                          strides=(stride, dtype.itemsize)).copy()
    return doc, data, accessor


def node_positions(node, points):
    if 'matrix' in node:
        matrix = np.array(node['matrix']).reshape(4, 4).T
        return points @ matrix[:3, :3].T + matrix[:3, 3]
    q = node.get('rotation', [0., 0., 0., 1.])
    rotation = np.empty(9)
    mj.mju_quat2Mat(rotation, np.array([q[3], *q[:3]]))
    return (points * node.get('scale', [1., 1., 1.])) @ rotation.reshape(3, 3).T + node.get('translation', [0., 0., 0.])


def segments(model, data, generation):
    result = []
    if generation == 2:
        prefixes = ['l_thumb', 'l_index_finger', 'l_middle_finger', 'l_ring_finger', 'l_pinky']
        for prefix in prefixes:
            bones = [prefix + '_proximal_abd', prefix + '_middle', prefix + '_distal']
            points = [data.body(b).xpos.copy() for b in bones]
            # Distal tip offset from the same native hand geometry.
            end = data.body(bones[-1]).xpos + data.body(bones[-1]).xmat.reshape(3, 3) @ [0., 0., -.026]
            points.append(end)
            result.extend((bones[j], points[j], points[j + 1]) for j in range(3))
    else:
        for finger in range(1, 6):
            bones = [f'right_finger{finger}_link{j}' for j in (2, 3, 4)]
            points = [data.body(b).xpos.copy() for b in bones]
            end = data.body(bones[-1]).xpos + data.body(bones[-1]).xmat.reshape(3, 3) @ [-.001, 0., .028]
            points.append(end)
            result.extend((bones[j], points[j], points[j + 1]) for j in range(3))
    return result


def skin_weights(points, skeleton):
    """Nearest finger, smooth adjacent phalanges, with a palm transition at MCP."""
    starts = np.array([s[1] for s in skeleton])
    delta = np.array([s[2] - s[1] for s in skeleton])
    length2 = np.sum(delta * delta, axis=1)
    weights = np.zeros((len(points), 16), np.float32)  # palm + 3 bones x 5 fingers
    for begin in range(0, len(points), 20000):
        p = points[begin:begin + 20000]
        projection = np.einsum('nkj,kj->nk', p[:, None] - starts, delta) / length2
        closest = starts + np.clip(projection, 0, 1)[:, :, None] * delta
        distance2 = np.sum((p[:, None] - closest) ** 2, axis=2)
        nearest = distance2.argmin(1)
        for finger in range(5):
            selected = np.flatnonzero(nearest // 3 == finger)
            if not len(selected): continue
            ds = distance2[selected, finger * 3:finger * 3 + 3]
            w = 1 / (ds + .000025) ** 4
            w /= w.sum(1, keepdims=True)
            j0 = finger * 3
            t = np.clip(projection[selected, j0] / .25, 0, 1)
            palm = np.where(nearest[selected] == j0, 1 - t * t * (3 - 2 * t), 0.)
            palm = np.where(np.min(ds, axis=1) > .021 ** 2, 1., palm)
            weights[begin + selected, 0] = palm
            weights[begin + selected, 1 + j0:1 + j0 + 3] = w * (1 - palm[:, None])
    assert np.allclose(weights.sum(1), 1, atol=1e-5)
    return weights


def write_skin(path, vertices, uv, faces, names, weights, model, data):
    used = np.flatnonzero(np.any(weights > 1e-5, axis=0))
    weights[weights <= 1e-5] = 0
    weights /= weights.sum(1, keepdims=True)
    with path.open('wb') as f:
        f.write(struct.pack('<4i', len(vertices), len(uv), len(faces), len(used)))
        f.write(np.asarray(vertices, '<f4').tobytes())
        f.write(np.asarray(uv, '<f4').tobytes())
        f.write(np.asarray(faces, '<i4').tobytes())
        for k in used:
            body = model.body(names[k]).id
            ids = np.flatnonzero(weights[:, k] > 0)
            name = names[k].encode()
            if len(name) >= 40: raise ValueError('Skin bone name too long')
            f.write(name + b'\0' * (40 - len(name)))
            f.write(np.asarray(data.xpos[body], '<f4').tobytes())
            f.write(np.asarray(data.xquat[body], '<f4').tobytes())
            f.write(struct.pack('<i', len(ids)))
            f.write(np.asarray(ids, '<i4').tobytes())
            f.write(np.asarray(weights[ids, k], '<f4').tobytes())


def _scene_for_output(path, output):
    """Rebase file references before copying MJCF elements into another directory."""
    root = ET.fromstring(resolve_asset_paths(path.read_text()))
    for item in root.iter():
        if item.get('file'):
            asset = path.parent.resolve() / item.get('file')
            item.set('file', os.path.relpath(asset, output.resolve()))
    return root


def build(folder, output, *, physics=False):
    output.mkdir(parents=True, exist_ok=False)
    model, trace = load(folder)
    if physics:
        model = mj.MjModel.from_xml_path(str((folder / 'initial_scene.xml').resolve()))
    data = mj.MjData(model)
    if physics:
        initial = np.load(folder / 'initial_state.npz')
        data.qpos[:] = initial['qpos']
        initial_q, initial_v, initial_ctrl = [initial[k].copy() for k in ('qpos', 'qvel', 'ctrl')]
        initial.close()
    else:
        data.qpos[:] = trace['qpos'][0]
    metadata = json.loads((SOURCE / 'docs/handedness.json').read_text())
    for gen, name in ((1, 'wuji1_right_glove'), (2, 'wuji2_2_left_glove')):
        for joint, angle in metadata[str(gen)][name]['display_pose_rad'].items():
            data.qpos[model.jnt_qposadr[model.joint(joint).id]] = angle
    mj.mj_kinematics(model, data)
    root = _scene_for_output(folder / ('initial_scene.xml' if physics else 'display.xml'), output)
    asset = root.find('asset')
    deformable = root.find('deformable')
    if deformable is None: deformable = ET.SubElement(root, 'deformable')
    report = {'source': str(SOURCE), 'parts': [], 'physics_changed': False,
              'method': 'MuJoCo linear blend skins, nearest finger with adjacent phalange weights'}
    for generation, filename, anchor in ((1, 'wuji1_right_glove', 'right_palm_link'),
                                         (2, 'wuji2_2_left_glove', 'l_wrist')):
        path = SOURCE / 'models' / (filename + '.glb')
        document, binary, get = glb(path)
        report[filename + '_sha256'] = hashlib.sha256(path.read_bytes()).hexdigest()
        skeleton = segments(model, data, generation)
        bone_names = [anchor] + [s[0] for s in skeleton]
        origin = data.body(anchor).xpos.copy()
        rotation = data.body(anchor).xmat.reshape(3, 3).copy()
        for index, material in enumerate(document['materials']):
            pbr = material.get('pbrMetallicRoughness', {})
            attrib = dict(name=f'{filename}_material{index}', rgba=' '.join(map(str, pbr.get('baseColorFactor', [1., 1., 1., 1.]))),
                          specular=str(.15 + .35 * pbr.get('metallicFactor', 0)), shininess=str(1 - pbr.get('roughnessFactor', .7)))
            if 'baseColorTexture' in pbr:
                texture = document['textures'][pbr['baseColorTexture']['index']]
                image = document['images'][texture['source']]
                view = document['bufferViews'][image['bufferView']]
                offset = view.get('byteOffset', 0)
                image_path = output / f'{filename}_texture{index}.png'
                image_path.write_bytes(binary[offset:offset + view['byteLength']])
                texname = f'{filename}_texture{index}'
                ET.SubElement(asset, 'texture', name=texname, type='2d', file=image_path.name)
                attrib['texture'] = texname
            ET.SubElement(asset, 'material', **attrib)
        for node in document['nodes']:
            for primitive in document['meshes'][node['mesh']]['primitives']:
                attrs = primitive['attributes']
                local = node_positions(node, get(attrs['POSITION']).astype(float)) @ CONV.T
                world = local @ rotation.T + origin
                faces = get(primitive['indices']).reshape(-1, 3)
                uv = get(attrs['TEXCOORD_0']) if 'TEXCOORD_0' in attrs else np.empty((0, 2))
                if len(uv): uv[:, 1] = 1 - uv[:, 1]
                if node['name'].endswith(('_knit', '_grip')):
                    weights = skin_weights(world, skeleton)
                    names = bone_names
                else:
                    body = anchor if 'nail_cap' not in node['name'] else node['name'].replace('_nail_cap', '')
                    names, weights = [body], np.ones((len(world), 1), np.float32)
                name = filename + '_' + node['name']
                skin_path = output / (name + '.skn')
                write_skin(skin_path, world, uv, faces, names, weights, model, data)
                ET.SubElement(deformable, 'skin', name=name, file=skin_path.name,
                              material=f'{filename}_material{primitive.get("material", 0)}', group='1')
                report['parts'].append({'name': name, 'vertices': len(world), 'triangles': len(faces), 'bones': names})
    # Hide only the old hand visual geoms. Physics/collisions are untouched.
    for body in root.iter('body'):
        name = body.get('name', '')
        if name.startswith('l_') and name != 'l_finger_guard' or name.startswith('right_finger') or name == 'right_palm_link':
            for geom in body.findall('geom'):
                if geom.get('contype') == '0' or geom.get('group') == '1': geom.set('rgba', '0 0 0 0')
    if physics:
        keyframe = ET.SubElement(root, 'keyframe')
        ET.SubElement(keyframe, 'key', name='initial', qpos=' '.join(map(str, initial_q)),
                      qvel=' '.join(map(str, initial_v)), ctrl=' '.join(map(str, initial_ctrl)))
    target = output / ('physics_skinned.xml' if physics else 'display_skinned.xml')
    target.write_text(ET.tostring(root, encoding='unicode'))
    updated = mj.MjModel.from_xml_path(str(target.resolve()))
    for key in ('body_mass', 'body_inertia', 'jnt_range', 'dof_armature', 'geom_contype', 'geom_conaffinity', 'actuator_gainprm'):
        if not np.array_equal(getattr(model, key), getattr(updated, key)):
            raise RuntimeError(f'Visual conversion changed physics: {key}')
    report['skin_count'] = updated.nskin
    report['physical_arrays_identical'] = True
    (output / 'skin_report.json').write_text(json.dumps(report, indent=2) + '\n')
    print(target, updated.nskin, flush=True)
    return target


def reuse(folder, template, target):
    """Apply an existing bind rig to new cutting meshes, preserving their topology."""
    from copy import deepcopy
    root = _scene_for_output(folder / 'display.xml', target.parent)
    source = _scene_for_output(Path(template), target.parent)
    for item in source.find('asset'):
        if item.get('name', '').startswith(('wuji1_right_glove_', 'wuji2_2_left_glove_')):
            root.find('asset').append(deepcopy(item))
    root.append(deepcopy(source.find('deformable')))
    for body in root.iter('body'):
        name = body.get('name', '')
        if name.startswith('l_') and name != 'l_finger_guard' or name.startswith('right_finger') or name == 'right_palm_link':
            for geom in body.findall('geom'):
                if geom.get('contype') == '0' or geom.get('group') == '1': geom.set('rgba', '0 0 0 0')
    target.write_text(ET.tostring(root, encoding='unicode'))
    old, _ = load(folder)
    new = mj.MjModel.from_xml_path(str(target.resolve()))
    for key in ('body_mass', 'body_inertia', 'dof_armature', 'geom_contype', 'geom_conaffinity', 'actuator_gainprm'):
        assert np.array_equal(getattr(old, key), getattr(new, key)), key
    return target


if __name__ == '__main__':
    import argparse
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('source', type=Path)
    parser.add_argument('output', type=Path)
    parser.add_argument('--physics', action='store_true')
    args = parser.parse_args()
    build(args.source, args.output, physics=args.physics)
