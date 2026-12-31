"""Append-only sample catalog for the project's Z-up, metre-scale produce GLBs."""
import argparse
import hashlib
import io
import json
from pathlib import Path
import re
import numpy as np
import trimesh
from cooking.assets import PROJECT

CATALOG = PROJECT/'manifests/produce'
ROOT = PROJECT/'local/essential/core/meshes/produce'
DEFAULT = 'mandarin-feishu_20261231-001'


def digest(data):
    return hashlib.sha256(data).hexdigest()


def mesh(data):
    t = trimesh.load_mesh(io.BytesIO(data), file_type='glb', process=False)
    if not t.is_volume or not np.isfinite(t.vertices).all() or not (.001 < t.extents.min() and t.extents.max() < 1):
        raise ValueError('Expected a watertight GLB in metres')
    return t


def sample(key=DEFAULT):
    if not re.fullmatch('[a-z0-9_-]+', key):
        raise ValueError(key)
    entry = json.loads((CATALOG/(key+'.json')).read_text())
    src = PROJECT/entry['file']
    data = src.read_bytes()
    if entry['id']!=key or digest(data)!=entry['sha256']:
        raise ValueError('Sample identity mismatch')
    return mesh(data)


def add(src, batch, number, label):
    kind = src.stem
    if not all(re.fullmatch('[a-z0-9_]+', s) for s in (kind, batch)) or number<1:
        raise ValueError('Use a lower case kind, batch and positive sample number')
    key = f'{kind}-{batch}-{number:03d}'
    path = ROOT/batch/kind/f'{number:03d}'/src.name
    data = src.read_bytes()
    t = mesh(data)
    record = dict(id=key, kind=kind, label=label, batch=batch, specimen=number,
                  file=path.relative_to(PROJECT).as_posix(), sha256=digest(data),
                  source=f'{src.parent.parent.name}/{src.parent.name}/{src.name}',
                  unit='m', up='+Z', size_mm=(1000*t.extents).round(4).tolist(),
                  volume_cm3=round(1e6*t.volume,4), triangles=len(t.faces),
                  measured_mass_g=None, physical_calibration=None)
    index = CATALOG/f'{key}.json'
    files = [(path, data), (index, (json.dumps(record, indent=2, ensure_ascii=False)+'\n').encode())]
    for target, content in files:
        if target.exists() and target.read_bytes()!=content:
            raise FileExistsError(f'{key}: choose another specimen number')
    for target, content in files:
        target.parent.mkdir(parents=True,exist_ok=True)
        if not target.exists():
            with target.open('xb') as f:
                f.write(content)
    sample(key)
    print(key, record['size_mm'], record['sha256'])


if __name__=='__main__':
    cli = argparse.ArgumentParser(description=__doc__)
    sub = cli.add_subparsers(dest='action',required=True)
    cmd = sub.add_parser('add')
    cmd.add_argument('path',type=Path)
    cmd.add_argument('--batch',required=True)
    cmd.add_argument('--number',type=int,required=True)
    cmd.add_argument('--label',required=True)
    sub.add_parser('verify')
    a = cli.parse_args()
    if a.action=='add':
        add(a.path,a.batch,a.number,a.label)
    else:
        for file in sorted(CATALOG.glob('*.json')):
            print(file.stem,sample(file.stem))
