import json
import subprocess

import pytest

from tools import omi_snapshot as snap


def test_source_and_target_changes(tmp_path):
    path = tmp_path/'adapted.py'
    path.write_text('local edit')
    old = {'files': {'original': {'sha256': 'upstream'}, 'removed': {}},
           'targets': {'original': {'path': 'adapted.py', 'sha256': 'adapted'}}}
    new = {'files': {'original': {'sha256': 'new'}, 'added': {}}}
    added, modified, deleted = snap.changes(old, new, tmp_path)
    assert [r['change'] for r in (added, modified, deleted)] == ['added','modified','deleted']
    assert modified['local_changed'] and modified['adapted']
    assert snap.changes(old, old, tmp_path)[0]['change'] == 'unchanged'


def test_capture_dirty_tree_and_local_assets(tmp_path):
    src = tmp_path/'project'
    src.mkdir()
    def git(*args):
        subprocess.run(['git', *args], cwd=src, check=True)
    git('init', '-q')
    (src/'.gitignore').write_text('local/\n')
    (src/'file.py').write_text('old')
    git('add', '.')
    git('-c', 'user.name=Test', '-c', 'user.email=test@example.invalid',
        'commit', '-qm', 'fixture')
    (src/'file.py').write_text('new')
    (src/'new.py').write_text('untracked')
    (src/'local').mkdir()
    (src/'local/log.json').write_text('{}')
    dest = tmp_path/'trial'
    snap.capture(dest, src, tmp_path/'hand')
    index = json.loads((dest/'index.json').read_text())
    assert set(index['files']) == {'.gitignore','file.py','new.py','local/log.json'}
    assert index['files']['file.py']['sha256'] == snap.sha(src/'file.py')
    assert snap.changes(index, snap.inventory(src,tmp_path/'hand')[0]) == []
    with pytest.raises(FileExistsError):
        snap.capture(dest, src, tmp_path/'hand')
