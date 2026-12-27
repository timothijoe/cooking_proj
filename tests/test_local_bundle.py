"""Migration integrity and overwrite protections use only small fixture archives."""

import hashlib
import io
import json
import tarfile

import pytest

from tools.local_bundle import digest, inspect_archive, restore, safe_name


def fixture_archive(tmp_path, *, payload=b'asset', claimed=None, name='local/assets/model.txt'):
    path = tmp_path / 'fixture.tar.gz'
    metadata = {'kind': 'runtime', 'files': [{'path': name, 'bytes': len(payload),
                 'sha256': hashlib.sha256(payload if claimed is None else claimed).hexdigest()}]}
    entries = {name: payload, 'local/migration-manifests/runtime.json': json.dumps(metadata).encode()}
    with tarfile.open(path, 'w:gz') as tar:
        for key, data in entries.items():
            info = tarfile.TarInfo(key); info.size = len(data)
            tar.addfile(info, io.BytesIO(data))
    path.with_name(path.name + '.sha256').write_text(digest(path) + '  fixture.tar.gz\n')
    return path


def test_restore_preserves_bytes_and_refuses_overwrite(tmp_path):
    archive = fixture_archive(tmp_path)
    target = tmp_path / 'checkout'; target.mkdir()
    (target / 'pyproject.toml').write_text('[project]\nname="fixture"\n')
    restore(archive, target)
    asset = target / 'local/assets/model.txt'
    assert asset.read_bytes() == b'asset'
    asset.write_bytes(b'user change')
    with pytest.raises(FileExistsError): restore(archive, target)
    assert asset.read_bytes() == b'user change'


def test_inner_hash_mismatch_rejected_before_install(tmp_path):
    archive = fixture_archive(tmp_path, claimed=b'other')
    with pytest.raises(ValueError, match='SHA-256'): inspect_archive(archive)


@pytest.mark.parametrize('name', ['../secret', '/etc/file', 'local/../../escape', 'local\\escape', 'local/a/../b'])
def test_archive_paths_cannot_escape(name):
    with pytest.raises(ValueError): safe_name(name)


def test_symlink_destination_rejected(tmp_path):
    archive = fixture_archive(tmp_path)
    target = tmp_path / 'checkout'; target.mkdir()
    (target / 'pyproject.toml').touch()
    outside = tmp_path / 'outside'; outside.mkdir()
    (target / 'local').symlink_to(outside, target_is_directory=True)
    with pytest.raises(ValueError, match='Symlink'): restore(archive, target)
    assert not list(outside.iterdir())


def test_runtime_selection_pins_only_reviewed_files(tmp_path):
    from tools.local_bundle import selections

    lock = tmp_path / 'manifests/runtime.sha256'
    lock.parent.mkdir()
    paths = ['local/essential/robots/arm.xml', 'local/baseline/model.json',
             'vendor/essential/mcut/lib.so']
    for name in paths + ['vendor/essential/unlisted.bin', 'local/research/raw.npz']:
        p = tmp_path / name
        p.parent.mkdir(parents=True, exist_ok=True)
        p.write_bytes(b'fixture')
    lock.write_text(''.join(f'{digest(tmp_path / n)}  {n}\n' for n in paths))
    assert list(selections(tmp_path)) == paths
    (tmp_path / paths[0]).write_bytes(b'changed')
    with pytest.raises(ValueError, match='SHA-256'):
        selections(tmp_path)
    lock.write_text('0  local/research/raw.npz\n')
    with pytest.raises(ValueError, match='Outside runtime'):
        selections(tmp_path)


@pytest.mark.parametrize('name', ['vendor/archive/sdk', 'vendor/essential/../bad', 'vendor/other'])
def test_vendor_paths_are_restricted(name):
    with pytest.raises(ValueError):
        safe_name(name)
