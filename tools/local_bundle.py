"""Small, explicit runtime bundles; standard-library-only verified restoration."""

import argparse
import hashlib
import io
import json
import os
from pathlib import Path, PurePosixPath
import shutil
import subprocess
import tarfile
import tempfile
import xml.etree.ElementTree as ET

PROJECT = Path(__file__).resolve().parents[1]
SEEDS = [
    'MarvinCCS/marvin_final_fixed.xml',
    'wuji-description/hand2/hand2_beta2/body/mjcf/left_with_mount.xml',
    'm6lite750/arms/left/mjcf/arm.xml', 'm6lite750/arms/right/mjcf/arm.xml',
    'm6lite750/wuji_hand2_2_description/mjcf/left_with_glove.xml',
    'm6lite750/wuji_hand2_2_description/urdf/left_with_glove.urdf',
    'm6lite750/wuji1/mjcf/right.xml', 'm6lite750/wuji1/urdf/right.urdf',
]
WEIGHTS = ['learning28/sample.json', 'learned29/touch.json', 'ppo35/actor5.json',
           'proprio39-data/model.json', 'proprio40-teacher/hand.json',
           'proprio40-teacher/guard.json', 'proprio41-training/hand.json',
           'proprio43-hand.json', 'proprio42-robustness/protocol.json']
VIDEOS = ['proprio43-video/urdf-friction/three_view.mp4',
          'proprio43-video/legacy-combined/three_view.mp4',
          'food_physics_v4/tapered/nominal/films/tofu_guard_v4.mp4']
EXCLUDED = ['training corpora and failed trials', 'old outputs and rendered frames',
            'virtualenvs and Python binary packages', 'hardware SDKs', 'Isaac Sim and Blender',
            'STEP/CAD and unused USD assets', 'old portable archives and version backups',
            'external frame symlinks, recordings and unrelated prep-station assets']


def digest(path):
    with Path(path).open('rb') as f:
        return hashlib.file_digest(f, 'sha256').hexdigest()


def xml_dependencies(path, found=None, inherited=None):
    found = set() if found is None else found
    path = Path(path).resolve()
    if path in found: return found
    if not path.is_file(): raise FileNotFoundError(path)
    found.add(path)
    root = ET.parse(path).getroot()
    compiler = root.find('compiler')
    if compiler is None: compiler = root.find('mujoco/compiler')
    dirs = dict(inherited or {})
    if compiler is not None:
        for kind in ('mesh', 'texture'):
            value = compiler.get(kind + 'dir', compiler.get('assetdir'))
            if value: dirs[kind] = (path.parent / value).resolve()
    for node in root.iter():
        value = node.get('file', node.get('filename'))
        if not value: continue
        if '://' in value: raise ValueError(f'Unresolved asset URI: {path}: {value}')
        base = path.parent if root.tag == 'robot' or node.tag == 'include' else dirs.get(node.tag, path.parent)
        dependency = (base / value).resolve()
        if not dependency.is_file(): raise FileNotFoundError(f'{path}: {dependency}')
        if node.tag == 'include': xml_dependencies(dependency, found, dirs)
        else: found.add(dependency)
    return found


def selections(project=PROJECT, kind='runtime'):
    project = Path(project).resolve()
    files = {}
    def add(path, destination=None):
        path = Path(path)
        if not path.is_file(): raise FileNotFoundError(path)
        destination = destination or path.relative_to(project).as_posix()
        safe_name(destination)
        if destination in files and files[destination] != path: raise ValueError('Duplicate destination')
        files[destination] = path
    assets = project / 'local/assets'
    outputs = project / 'local/outputs'
    if kind == 'videos':
        for name in VIDEOS: add(outputs / name)
        for p in (outputs / 'proprio43-video').glob('*/video_report.json'): add(p)
        add(outputs / 'proprio43-video/verification.json')
        for v, c in [('urdf', 'friction_1mNm'), ('legacy', 'combined_mild')]:
            add(outputs / f'proprio43-evaluation/full/{v}/{c}/53006/report.json',
                f'local/migration-reports/proprio43-{v}-{c}.json')
        for name in ['summary.json', 'paired_results.csv', 'comparison.png']:
            add(outputs / 'proprio43-evaluation' / name, 'local/migration-reports/proprio43-' + name)
        add(outputs / 'food_physics_v4/tapered/nominal/report.json', 'local/migration-reports/food-v4-nominal.json')
        return files
    for seed in SEEDS:
        for path in xml_dependencies(assets / seed): add(path)
    for name in ['cleaver/cleaver.glb', 'cleaver/cleaver_mm.stl', 'finger_guard/finger_guard_mm.stl']:
        add(assets / 'm6lite750' / name)
    # Preserve complete tiny visual cache, not CAD/export variants.
    for p in (assets / 'm6lite750/cleaver/mjcf').glob('*'):
        if p.is_file(): add(p)
    for p in assets.rglob('*'):
        if p.is_file() and (p.name.lower().startswith(('license', 'copying', 'notice')) or p.name == 'package.xml'): add(p)
    for p in (outputs / 'mesh_assets_v5').glob('*/*_m.ply'): add(p)
    add(outputs / 'mesh_assets_v5/cleaver/cleaver.glb')
    for name in WEIGHTS: add(outputs / name)
    for p in (outputs / 'proprio43-calibration').glob('*/*.json'): add(p)
    # These four small reference command sequences are executable inputs, not
    # the large derived training corpora or historical experiment directories.
    for folder in ['proprio40-teacher/53001', 'proprio40-teacher/53003',
                   'proprio41-evaluation2/legacy/53006', 'proprio41-evaluation2/urdf/53006']:
        for name in ['inputs.npz', 'inputs.audit.json']: add(outputs / folder / name)
    mcut = project / 'local/vendor/mcut'
    for directory in ['source', 'include', 'cmake']:
        for p in (mcut / directory).rglob('*'):
            if p.is_file(): add(p)
    for name in ['CMakeLists.txt', 'LICENSE.txt', 'COPYING', 'COPYING.LESSER', 'README.md', 'CONTRIBUTORS']:
        add(mcut / name)
    # Store the resolved library as a regular file: no dangling .so symlink.
    add(mcut / 'build/bin/libmcut.so')
    glove = Path(os.environ.get('COOKING_GLOVE_SOURCE', assets / 'wuji_four_hands'))
    if not glove.is_dir(): glove = project.parent / 'prep_station_v1/isaac_sim/wuji_four_hands'
    for name in ['models/wuji1_right_glove.glb', 'models/wuji2_2_left_glove.glb', 'docs/handedness.json']:
        add(glove / name, 'local/assets/wuji_four_hands/' + name)
    return files


def safe_name(name):
    path = PurePosixPath(name)
    if '\\' in name or path.is_absolute() or '..' in path.parts or str(path) != name or not path.parts or path.parts[0] != 'local':
        raise ValueError(f'Unsafe bundle path: {name}')
    return path


def build(output, kind, project=PROJECT):
    output = Path(output)
    output.mkdir(parents=True, exist_ok=True)
    archive = output / ('runtime-minimal.tar.gz' if kind == 'runtime' else 'videos-optional.tar.gz')
    if archive.exists(): raise FileExistsError(archive)
    files = selections(project, kind)
    commit = subprocess.check_output(['git', 'rev-parse', 'HEAD'], cwd=project, text=True).strip()
    dirty = bool(subprocess.check_output(['git', 'status', '--porcelain'], cwd=project))
    entries = [{'path': name, 'bytes': src.stat().st_size, 'sha256': digest(src)} for name, src in sorted(files.items())]
    manifest = {'schema': 1, 'kind': kind, 'source_commit': commit, 'source_worktree_dirty': dirty,
                'files': entries, 'total_bytes': sum(x['bytes'] for x in entries), 'excluded': EXCLUDED,
                'native_library': 'MCUT Linux x86_64; source included for rebuilding',
                'dependencies': 'Python environment and optional SciPy/Torch installed separately'}
    payload = (json.dumps(manifest, ensure_ascii=False, indent=2) + '\n').encode()
    manifest_name = f'local/migration-manifests/{kind}.json'
    with tarfile.open(archive, 'w:gz', compresslevel=6, dereference=True) as tar:
        for name, src in sorted(files.items()): tar.add(src, arcname=name, recursive=False)
        info = tarfile.TarInfo(manifest_name); info.size = len(payload); info.mode = 0o644
        tar.addfile(info, io.BytesIO(payload))
    checksum = digest(archive)
    archive.with_name(archive.name + '.sha256').write_text(f'{checksum}  {archive.name}\n')
    (output / f'{kind}-manifest.json').write_bytes(payload)
    result = {'archive': str(archive), 'bytes': archive.stat().st_size, 'sha256': checksum,
              'files': len(entries), 'unpacked_bytes': manifest['total_bytes'], 'source_commit': commit, 'dirty': dirty}
    print(json.dumps(result, indent=2))
    return result


def inspect_archive(archive, verify=True):
    archive = Path(archive)
    sidecar = archive.with_name(archive.name + '.sha256')
    if verify and digest(archive) != sidecar.read_text().split()[0]: raise ValueError('Archive SHA-256 mismatch')
    with tarfile.open(archive, 'r:gz') as tar:
        members = tar.getmembers()
        names = [m.name for m in members]
        if len(names) != len(set(names)): raise ValueError('Duplicate archive paths')
        for m in members:
            safe_name(m.name)
            if not m.isfile(): raise ValueError('Only regular files are accepted')
        indexes = [m for m in members if m.name in ('local/migration-manifests/runtime.json', 'local/migration-manifests/videos.json')]
        if len(indexes) != 1 or indexes[0].size > 4 * 1024**2: raise ValueError('Invalid manifest')
        manifest = json.load(tar.extractfile(indexes[0]))
        expected = {row['path']: row for row in manifest['files']}
        if len(expected) != len(manifest['files']) or set(expected) | {indexes[0].name} != set(names):
            raise ValueError('Manifest and payload differ')
        for m in members:
            if m.name not in expected: continue
            row = expected[m.name]
            if m.size != row['bytes']: raise ValueError('File size mismatch')
            if hashlib.file_digest(tar.extractfile(m), 'sha256').hexdigest() != row['sha256']:
                raise ValueError(f'File SHA-256 mismatch: {m.name}')
    return manifest


def restore(archive, root):
    root = Path(root).resolve()
    if not (root / 'pyproject.toml').is_file(): raise ValueError('Restore into a cloned project root')
    manifest = inspect_archive(archive)
    with tarfile.open(archive, 'r:gz') as tar:
        # Check ALL destinations before writing any files; never replace user data.
        members = tar.getmembers()
        for m in members:
            target = root / m.name
            if target.exists() or target.is_symlink(): raise FileExistsError(f'Refusing to overwrite: {target}')
            for parent in target.parents:
                if parent == root: break
                if parent.is_symlink(): raise ValueError(f'Symlink destination: {parent}')
            if not target.resolve().is_relative_to(root): raise ValueError('Destination escapes project')
        with tempfile.TemporaryDirectory(prefix='.migration-stage-', dir=root) as stage:
            for m in members:
                target = Path(stage) / m.name
                target.parent.mkdir(parents=True, exist_ok=True)
                with tar.extractfile(m) as src, target.open('xb') as dst: shutil.copyfileobj(src, dst)
                target.chmod(m.mode & 0o755)
            for m in members:
                target = root / m.name
                target.parent.mkdir(parents=True, exist_ok=True)
                # Exclusive creation also rejects a destination created meanwhile.
                with (Path(stage) / m.name).open('rb') as src, target.open('xb') as dst: shutil.copyfileobj(src, dst)
                target.chmod(m.mode & 0o755)
    print(f"Restored {len(manifest['files'])} verified files into {root}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('action', choices=['plan', 'build', 'verify', 'restore'])
    parser.add_argument('path', type=Path, nargs='?')
    parser.add_argument('--kind', choices=['runtime', 'videos'], default='runtime')
    parser.add_argument('--root', type=Path, default=PROJECT)
    args = parser.parse_args()
    if args.action == 'plan':
        files = selections(args.root, args.kind)
        print(json.dumps({'files':len(files), 'bytes':sum(p.stat().st_size for p in files.values()),
                          'paths':sorted(files)}, indent=2))
    elif args.path is None: parser.error('path required')
    elif args.action == 'build': build(args.path, args.kind, args.root)
    elif args.action == 'verify': print(f"Verified {len(inspect_archive(args.path)['files'])} files")
    else: restore(args.path, args.root)


if __name__ == '__main__': main()
