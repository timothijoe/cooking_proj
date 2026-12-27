import hashlib
import shutil
import tarfile
from pathlib import Path

import pytest

from tools import asset_layout as layout
from tools import asset_versions as versions


def write(root, name, data):
    path = root / "local/essential/core" / name
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_bytes(data)
    return path


@pytest.fixture
def machines(tmp_path):
    src, dst = tmp_path / "src", tmp_path / "dst"
    write(src, "robots/arm", b"original")
    write(src, "mesh/old", b"mesh")
    write(src, "other", b"unchanged")
    write(src, "obsolete", b"old")
    shutil.copytree(src, dst)
    return src, dst


def test_delta_rename_delete_add_edit_and_reapply(machines, tmp_path):
    src, dst = machines
    before = versions.snapshot(src, "core")
    versions.save(src, before)
    assert versions.lookup(src, before["id"][:12]) == before
    assert before["id"] == versions.snapshot(dst, "core")["id"]
    write(src, "robots/arm", b"updated")
    write(src, "added", b"updated")
    (src / "local/essential/core/obsolete").unlink()
    (src / "local/essential/core/mesh/old").rename(src / "local/essential/core/mesh/new")
    (src / "local/essential/core/other").chmod(0o755)
    after = versions.snapshot(src, "core")
    path = tmp_path / "update.tar.gz"
    versions.pack(src, before, after, path)
    with tarfile.open(path) as t:
        assert t.getnames() == ["delta.json", "blobs/" + hashlib.sha256(b"updated").hexdigest()]
    versions.apply(dst, path)
    assert versions.scan(dst, "core")["id"] == before["id"]
    versions.apply(dst, path, True)
    assert versions.scan(dst, "core")["id"] == after["id"]
    assert versions.lookup(dst, after["id"]) == after
    assert next((dst / "local/archive/asset_updates").rglob("obsolete")).read_bytes() == b"old"
    versions.apply(dst, path, True)
    assert len(list((dst / "local/archive/asset_updates").iterdir())) == 1
    with pytest.raises(ValueError, match="No changes"):
        versions.pack(dst, after, after, tmp_path / "empty.tar.gz")


def test_conflict_tamper_and_rollback(machines, tmp_path, monkeypatch):
    src, dst = machines
    a = versions.scan(src, "core")
    write(src, "robots/arm", b"new")
    write(src, "new", b"new")
    b = versions.scan(src, "core")
    path = tmp_path / "patch.tar.gz"
    versions.pack(src, a, b, path)
    write(dst, "other", b"local edit")
    with pytest.raises(ValueError, match="Wrong base"):
        versions.apply(dst, path, True)
    assert (dst / "local/essential/core/other").read_bytes() == b"local edit"
    write(dst, "other", b"unchanged")

    def fail(*args):
        raise OSError("simulated failure")

    monkeypatch.setattr(versions, "save", fail)
    with pytest.raises(OSError, match="simulated failure"):
        versions.apply(dst, path, True)
    assert versions.scan(dst, "core")["id"] == a["id"]
    path.write_bytes(path.read_bytes() + b"bad")
    with pytest.raises(ValueError, match="SHA-256"):
        versions.apply(dst, path, True)
    assert versions.scan(dst, "core")["id"] == a["id"]


def test_reject_links_wrong_scope_and_changed_sender(machines, tmp_path):
    src, dst = machines
    a = versions.scan(src, "core")
    with pytest.raises(ValueError, match="mix"):
        versions.changes(a, versions.scan(src, "teleop"))
    for name in ("local/essential/teleop/sdk", "/tmp/file", "local/essential/core/../bad"):
        bad = {name: next(iter(a["files"].values()))}
        with pytest.raises(ValueError, match="Invalid asset"):
            versions.validate({"layer": "core", "files": bad, "id": versions.version("core", bad)})
    p = write(src, "other", b"changed")
    b = versions.scan(src, "core")
    p.write_bytes(b"changed again")
    with pytest.raises(ValueError, match="Working files"):
        versions.pack(src, a, b, tmp_path / "update.tar.gz")
    p.unlink()
    p.symlink_to(dst / "local/essential/core/other")
    with pytest.raises(ValueError, match="link"):
        versions.scan(src, "core")


def test_flat_upgrade_and_extended_dependencies(tmp_path):
    files = {
        "runtime": "local/essential/core/robots/arm/mesh.stl",
        "models_v02": "local/essential/extended/robots/arm/model.urdf",
        "omi_sdk": "vendor/essential/teleop/sdk/lib.so",
    }
    (tmp_path / "manifests").mkdir()
    for lock, name in files.items():
        old = "/".join(Path(name).parts[:2] + Path(name).parts[3:])
        path = tmp_path / old
        path.parent.mkdir(exist_ok=True, parents=True)
        path.write_bytes(lock.encode())
        (tmp_path / "manifests" / f"{lock}.sha256").write_text(f"{layout.digest(path)}  {name}\n")
    layout.migrate(tmp_path)
    assert not (tmp_path / files["runtime"]).exists()
    layout.migrate(tmp_path, True)
    for lock, name in files.items():
        assert (tmp_path / name).read_bytes() == lock.encode()
    assert (tmp_path / "local/essential/robots/arm/mesh.stl").read_bytes() == b"runtime"
    assert len(versions.scan(tmp_path, "extended")["files"]) == 1
    assert (tmp_path / "local/essential/extended/robots/arm/mesh.stl").is_symlink()
    with pytest.raises(ValueError, match="Already layered"):
        layout.migrate(tmp_path, True)


def test_published_ids_cover_version_02():
    from tools.local_bundle import pinned_entries

    for layer, kind in [("core", "simulation_v02"), ("extended", "models_v02"), ("teleop", "teleop_v02")]:
        expected = {
            name: sha for sha, name in pinned_entries(layout.PROJECT, kind) if name.startswith(layout.ROOTS)
        }
        manifests = [path for path in (layout.PROJECT / "manifests/asset_versions").glob("*.json")]
        data = [versions.lookup(layout.PROJECT, p.stem) for p in manifests]
        assert any(
            s["layer"] == layer and {p: r["sha256"] for p, r in s["files"].items()} == expected for s in data
        )


def test_layered_install_does_not_require_other_groups(machines, tmp_path):
    src, dst = machines
    before = versions.scan(src, "core")
    write(src, "robots/arm", b"changed")
    after = versions.scan(src, "core")
    extra = dst / "local/essential/extended/robots/extra.xml"
    extra.parent.mkdir(parents=True)
    extra.write_text("extended")
    layout.refresh_links(dst)
    identifier = versions.scan(dst, "extended")["id"]
    patch = tmp_path / "demo.tar.gz"
    versions.pack(src, before, after, patch)
    versions.apply(dst, patch, True)
    assert versions.scan(dst, "extended")["id"] == identifier
    assert (extra.parent / "arm").read_bytes() == b"changed"
    assert not (dst / "vendor/essential/teleop").exists()
