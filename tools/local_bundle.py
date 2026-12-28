"""Small, explicit runtime bundles; standard-library-only verified restoration."""

import argparse
import hashlib
import io
import json
from pathlib import Path, PurePosixPath
import shutil
import subprocess
import tarfile
import tempfile

if __package__:
    from .asset_layout import legacy_map, refresh_links
else:
    from asset_layout import legacy_map, refresh_links

PROJECT = Path(__file__).resolve().parents[1]
ROOTS = ('local/essential', 'local/baseline', 'vendor/essential')
VIDEOS = ('client-replay-118cbcd/video/three_view.mp4',
          'client-replay-118cbcd/isaac/fastcut.mp4', 'real2sim-joint-v7/V7-360.mp4')
EXCLUDED = ['reinstallable environments', 'cache and archives', 'unlisted assets and SDKs']
TELEOP_MODELS = ('local/essential/teleop/hands/wuji_hand2_beta2', 'local/baseline/wuji_right_v1', 'local/baseline/omi_v2')
BUNDLES = {
    'runtime': 'runtime-minimal', 'videos': 'videos-optional',
    'simulation_v02': 'simulation_v02', 'teleop_v02': 'teleop_v02',
    'models_v02': 'models_v02', 'research_v02': 'research_v02',
    'sponge_data_v1': 'sponge_data_v1',
}


def digest(path):
    with Path(path).open('rb') as f:
        return hashlib.file_digest(f, 'sha256').hexdigest()


def pinned_entries(project, kind):
    """Partition the original runtime without modifying old recovery manifests."""
    def read(lock, roots):
        lines = (project / 'manifests' / (lock + '.sha256')).read_text().splitlines()
        entries = [line.split('  ', 1) for line in lines if line]
        if not entries:
            raise ValueError(f'Empty runtime manifest: {lock}')
        for _, name in entries:
            if not any(safe_name(name).is_relative_to(root) for root in roots):
                raise ValueError(f'Outside runtime roots: {name}')
        return entries

    if kind == 'videos':
        return [(None, 'local/media/videos/' + name) for name in VIDEOS]
    if kind == 'sponge_data_v1':
        # Optional companion to essential deltas for machines with the previous full packages.
        return [row for k in ('simulation_v02', 'research_v02') for row in pinned_entries(project, k)
                if row[1].startswith(('local/baseline/sponge_v1/', 'local/research/datasets/sponge_v1/'))]
    if kind == 'models_v02':
        return read(kind, ('local/essential/extended',))
    if kind == 'research_v02':
        return read(kind, ('local/research/experiments', 'local/research/datasets',
                           'local/research/recordings/camera-preview'))
    if kind == 'runtime':
        return read('runtime', ROOTS)
    if kind in ('simulation_v02', 'teleop_v02'):
        teleop = kind == 'teleop_v02'
        entries = []
        for checksum, name in read('runtime', ('local/essential/core', TELEOP_MODELS[0], 'local/baseline', 'vendor/essential/core/mcut')):
            if any(PurePosixPath(name).is_relative_to(root) for root in TELEOP_MODELS) == teleop:
                entries.append((checksum, name))
        if teleop:
            entries += read('omi_sdk', ('vendor/essential/teleop/tianji_v0408', 'vendor/essential/teleop/patches/tianji_v0408',
                                       'vendor/essential/teleop/wuji_sdk_v2026_12_21'))
            entries += read('omi_recordings', ('local/research/recordings/omi_right',))
        return entries
    raise ValueError(kind)


def selections(project=PROJECT, kind='runtime'):
    """Ship only explicitly pinned inputs, even when other SDKs are installed."""
    project = Path(project).resolve()
    files = {}
    for checksum, name in pinned_entries(project, kind):
        relative = safe_name(name)
        path = project / relative
        if path.resolve() != path or name in files:
            raise ValueError(f'Linked or duplicate asset: {name}')
        if not path.is_file():
            raise FileNotFoundError(path)
        if checksum is not None and digest(path) != checksum:
            raise ValueError(f'Asset SHA-256 mismatch: {name}')
        files[name] = path
    return files


def safe_name(name):
    path = PurePosixPath(name)
    if '\\' in name or path.is_absolute() or '..' in path.parts or str(path) != name or not path.parts:
        raise ValueError(f'Unsafe bundle path: {name}')
    if path.parts[0] != 'local' and path.parts[:2] != ('vendor', 'essential'):
        raise ValueError(f'Unsafe bundle path: {name}')
    return path


def build(output, kind, project=PROJECT):
    output = Path(output)
    output.mkdir(parents=True, exist_ok=True)
    archive = output / (BUNDLES[kind] + '.tar.gz')
    for path in (archive, output / (archive.name + '.sha256'), output / f'{kind}-manifest.json'):
        if path.exists() or path.is_symlink(): raise FileExistsError(path)
    files = selections(project, kind)
    commit = subprocess.check_output(['git', 'rev-parse', 'HEAD'], cwd=project, text=True).strip()
    dirty = bool(subprocess.check_output(['git', 'status', '--porcelain'], cwd=project))
    entries = [{'path': name, 'bytes': src.stat().st_size, 'sha256': digest(src)} for name, src in sorted(files.items())]
    manifest = {'schema': 1, 'kind': kind, 'source_commit': commit, 'source_worktree_dirty': dirty,
                'files': entries, 'total_bytes': sum(x['bytes'] for x in entries), 'excluded': EXCLUDED,
                'dependencies': 'Python environment and optional dependencies installed separately'}
    if kind in ('runtime', 'simulation_v02'):
        manifest['native_library'] = 'MCUT Linux x86_64; source included for rebuilding'
    elif kind == 'teleop_v02':
        manifest['native_library'] = 'Tianji 0408 and Wuji 2026.12.21; CPython 3.12 Linux x86_64'
    elif kind in ('models_v02', 'research_v02'):
        manifest['requires'] = ['simulation_v02']
    payload = (json.dumps(manifest, ensure_ascii=False, indent=2) + '\n').encode()
    manifest_name = f'local/transfer/manifests/{kind}.json'
    with tarfile.open(archive, 'x:gz', compresslevel=6, dereference=False) as tar:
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
        indexes = [m for m in members if m.name in {
            'local/migration-manifests/runtime.json', 'local/migration-manifests/videos.json',
            *(f'local/transfer/manifests/{kind}.json' for kind in BUNDLES)}]
        if len(indexes) != 1 or indexes[0].size > 4 * 1024**2: raise ValueError('Invalid manifest')
        manifest = json.load(tar.extractfile(indexes[0]))
        if PurePosixPath(indexes[0].name).stem != manifest['kind']:
            raise ValueError('Bundle kind mismatch')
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
        # Flat Version 02 archives keep their original signatures and member names.
        old = legacy_map(PROJECT)
        names = {m.name: old.get(m.name, (m.name,))[0] for m in members}
        if len(set(names.values())) != len(members):
            raise ValueError('Duplicate destination after layout upgrade')
        for m in members:
            target = root / names[m.name]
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
                target = root / names[m.name]
                target.parent.mkdir(parents=True, exist_ok=True)
                # Exclusive creation also rejects a destination created meanwhile.
                with (Path(stage) / m.name).open('rb') as src, target.open('xb') as dst: shutil.copyfileobj(src, dst)
                target.chmod(m.mode & 0o755)
    if any(n.startswith('local/essential/') for n in names.values()):
        refresh_links(root)
    print(f"Restored {len(manifest['files'])} verified files into {root}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('action', choices=['plan', 'build', 'verify', 'restore'])
    parser.add_argument('path', type=Path, nargs='?')
    parser.add_argument('--kind', choices=BUNDLES, default='runtime')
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
