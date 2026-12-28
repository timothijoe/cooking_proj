"""Read an OMI worktree without importing it. Capture immutable local baselines."""
import argparse
from collections import Counter
from datetime import datetime, timezone
import hashlib
import json
from pathlib import Path
import re
import subprocess
import tarfile
import tempfile

PROJECT = Path(__file__).resolve().parents[1]
ARCHIVE = PROJECT / 'local/archive/omi_versions'
SOURCE = Path('/home/ubuntu/cooking_proj/omi_proj')
HAND = Path.home() / 'obelisk/real2worlds2real/real2sim/assets/robots/hands/wuji_hand2_beta2'


def git(root, *args):
    return subprocess.check_output(['git', '--no-optional-locks', '-C', str(root), *args])


def sha(path):
    with path.open('rb') as f:
        return hashlib.file_digest(f, 'sha256').hexdigest()


def destination(name):
    """Only link files with a known migration counterpart."""
    p = Path(name)
    if name.startswith('scripts/wuji') or name == 'scripts/xbox0408.sh':
        return ('tools/real/' if p.suffix == '.sh' else 'cooking/real/') + p.name
    if name in ('scripts/arm_distance.py', 'scripts/arm_workspace.py', 'scripts/arm_reach.py',
                'scripts/wrist_level.py', 'scripts/xbox_hand_step.py'):
        return 'cooking/real/' + p.name
    if name == 'local/workspace-snapshot-1798382786944778353.json':
        return 'local/baseline/omi_v2/workspace_snapshot.json'
    if name == 'local/walk-readonly.npz':
        return 'local/baseline/omi_v2/walk_readonly.npz'
    if name == 'scripts/gamepad_test.py':
        return 'cooking/real/gamepad.py'
    if name == 'scripts/env_ros.sh':
        return 'tools/real/env_ros.sh'
    if name.startswith('ros2/arm_delta_cmd/'):
        return name
    if name.startswith('ros2/live_feedback_interfaces/marvin_msgs/'):
        return name.replace('live_feedback_interfaces/', '')
    if name.startswith('src/omi_hil_rl/real/'):
        return 'cooking/real/' + p.name
    if name.startswith('tests/test_'):
        return 'tests/real/' + p.name
    if name == 'local/wuji-right-pose.json':
        return 'local/baseline/wuji_right_v1/pose.json'
    if name == 'local/wuji-compare.json':
        return 'local/research/experiments/omi_right/original.json'
    if name.startswith(('local/pair-', 'local/wuji-air-')):
        return 'local/research/recordings/omi_right/' + p.name
    if name.endswith('/readwait.patch'):
        return 'vendor/essential/teleop/patches/tianji_v0408/readwait.patch'
    for source, target in (
        ('local/vendor/xbox0408-readwait/', 'vendor/essential/teleop/tianji_v0408/readwait/'),
        ('local/vendor/sdk00040800/', 'vendor/essential/teleop/tianji_v0408/original/'),
        ('local/wuji-lib/', 'vendor/essential/teleop/wuji_sdk_v2026_12_21/'),
        ('external/hand/', 'local/essential/teleop/hands/wuji_hand2_beta2/'),
    ):
        if name.startswith(source):
            return target + name[len(source):]


def inventory(root, hand):
    names = git(root, 'ls-files', '-co', '--exclude-standard', '-z').decode().split('\0')
    files = {n: root/n for n in names if n and (root/n).exists()}
    # Include the ignored SDKs and logs, but never walk a virtualenv or ROS install.
    for p in (root/'local').rglob('*'):
        if p.is_file() and not {'ros2', '__pycache__', 'objs'} & set(p.relative_to(root).parts):
            files[p.relative_to(root).as_posix()] = p
    for p in root.parent.glob('*.py'):
        files['external/parent/' + p.name] = p
    for p in hand.rglob('*'):
        rel = p.relative_to(hand).as_posix()
        if p.is_file() and (rel.startswith(('body/meshes/right/', 'body/urdf/right'))
                            or rel in {'LICENSE', 'CHANGELOG.md', 'provenance.json'}):
            files['external/hand/' + rel] = p
    entries = {}
    for name, path in sorted(files.items()):
        if path.is_symlink():
            raise ValueError(f'Review symlink before snapshot: {name}')
        entries[name] = dict(bytes=path.stat().st_size, sha256=sha(path),
                             executable=bool(path.stat().st_mode & 0o111))
    return dict(head=git(root,'rev-parse','HEAD').decode().strip(),
                branch=git(root,'branch','--show-current').decode().strip(),
                status=git(root,'status','--porcelain','-uall').decode().splitlines(),
                source=str(root), hand=str(hand), files=entries), files


def capture(folder, root, hand):
    if folder.exists() or (PROJECT/'manifests'/f'{folder.name}.json').exists():
        raise FileExistsError(f'Choose a new snapshot id: {folder.name}')
    index, files = inventory(root, hand)
    folder.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=folder.parent) as tmp:
        stage = Path(tmp)
        with tarfile.open(stage/'source.tar.gz', 'w:gz') as tar:
            for n, path in sorted(files.items()):
                tar.add(path, arcname=n, recursive=False)
        with tarfile.open(stage/'source.tar.gz') as tar:
            for m in tar:
                if not m.isfile() or hashlib.file_digest(tar.extractfile(m),'sha256').hexdigest() != index['files'][m.name]['sha256']:
                    raise RuntimeError(f'File changed during snapshot: {m.name}')
        (stage/'tracked.patch').write_bytes(git(root,'diff','--no-ext-diff','--binary','HEAD'))
        if inventory(root, hand)[0] != index:
            raise RuntimeError('Source changed during snapshot. Retry when stable.')
        index['captured_utc'] = datetime.now(timezone.utc).isoformat()
        index['targets'] = {}
        lines = ['source\tbytes\tsha256\tdestination']
        for n, data in index['files'].items():
            target = destination(n)
            if target and (PROJECT/target).is_file():
                index['targets'][n] = dict(path=target, sha256=sha(PROJECT/target))
            else:
                target = ''
            lines.append(f"{n}\t{data['bytes']}\t{data['sha256']}\t{target}")
        (stage/'files.tsv').write_text('\n'.join(lines)+'\n')
        (stage/'index.json').write_text(json.dumps(index, indent=2, ensure_ascii=False)+'\n')
        hashes = [f'{sha(p)}  {p.name}' for p in sorted(stage.iterdir())]
        (stage/'checksums.sha256').write_text('\n'.join(hashes)+'\n')
        stage.rename(folder)
    print(folder, len(files), Counter(n.split('/')[0] for n in files))


def changes(old, new, project=PROJECT):
    rows = []
    for n in sorted(old['files'].keys() | new['files'].keys()):
        before, after = old['files'].get(n), new['files'].get(n)
        target = old['targets'].get(n)
        local_changed = False
        if target:
            p = project/target['path']
            if not p.exists() and destination(n):
                p = project/destination(n)
            local_changed = not p.is_file() or sha(p) != target['sha256']
        if before == after and not local_changed:
            continue
        state = ('added' if before is None else 'deleted' if after is None else
                 'modified' if before != after else 'unchanged')
        rows.append(dict(source=n, change=state, target=target and target['path'],
                         local_changed=local_changed,
                         adapted=bool(target and target['sha256'] != before['sha256'])))
    return rows


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('action', choices=['capture', 'diff'])
    ap.add_argument('identifier')
    ap.add_argument('--source', type=Path, default=SOURCE)
    ap.add_argument('--hand', type=Path, default=HAND)
    args = ap.parse_args()
    if not re.fullmatch('[a-z][a-z0-9_]*', args.identifier):
        ap.error('Use a lowercase letter followed by letters, digits or underscores')
    folder = ARCHIVE/args.identifier
    root, hand = args.source.resolve(), args.hand.resolve()
    if args.action == 'capture':
        capture(folder, root, hand)
    else:
        baseline = folder/'index.json'
        if not baseline.is_file():
            baseline = PROJECT/'manifests'/f'{args.identifier}.json'
        old = json.loads(baseline.read_text())
        new, _ = inventory(root, hand)
        print(json.dumps(dict(previous=old['head'], current=new['head'],
                              old_status=old['status'], current_status=new['status'],
                              changes=changes(old,new)), indent=2, ensure_ascii=False))


if __name__ == '__main__':
    main()
