import json
import sys
from zipfile import ZipFile

import pytest
from tools import asset_mark as am
from tools import asset_versions as av


def mock_asset(root, content):
    directory = root / "local/essential/core"
    directory.mkdir(parents=True, exist_ok=True)
    (root / "pyproject.toml").touch()
    (directory / "model").write_bytes(content)


def test_roundtrip(tmp_path, monkeypatch, capsys):
    a, b = tmp_path / "a", tmp_path / "b"
    mock_asset(a, b"original")
    mock_asset(b, b"original")
    original = am.mark(a)
    assert am.mark(a) == original
    assert am.read(am.mark(b))[0]["id"] == am.read(original)[0]["id"]
    assert len(ZipFile(original).namelist()) == 4
    mock_asset(b, b"from peer")
    other = am.mark(b)
    before = av.scan(a, "core")
    monkeypatch.setattr(
        sys,
        "argv",
        ["asset_mark.py", "--root", str(a), "--peer", str(other), "--base", str(original), "--remember"],
    )
    am.main()
    assert "peer local/essential/core/model" in capsys.readouterr().out
    after = av.lookup(a, av.scan(b, "core")["id"])
    assert av.scan(a, "core") == before
    mock_asset(a, b"mine")
    am.main()
    assert "conflict local/essential/core/model" in capsys.readouterr().out
    mock_asset(a, b"original")
    patch = tmp_path / "change.tar.gz"
    av.pack(b, before, after, patch)
    av.apply(a, patch, False)
    assert av.scan(a, "core") == before
    av.apply(a, patch, True)
    assert am.read(am.mark(a))[0]["id"] == am.read(other)[0]["id"]
    # Return transfer after the peer has adopted the first update.
    mock_asset(a, b"back")
    av.pack(a, after, av.scan(a, "core"), tmp_path / "back.tar.gz")
    av.apply(b, tmp_path / "back.tar.gz", True)
    assert av.scan(a, "core") == av.scan(b, "core")


def test_deletion_modify_and_same_edits():
    base = {"a": 1, "b": 2, "c": 3}
    assert list(am.compare(base, {"b": 4, "c": 3}, {"a": 2, "b": 4, "d": 5})) == [
        ("conflict", "a"),
        ("peer", "c"),
        ("peer", "d"),
    ]


def test_bad_mark(tmp_path):
    mock_asset(tmp_path, b"abc")
    archive = am.mark(tmp_path)
    broken = tmp_path / "bad.zip"
    with ZipFile(archive) as z, ZipFile(broken, "w") as target:
        for name in z.namelist():
            data = json.loads(z.read(name))
            if name == "mark.json":
                data["id"] = "0" * 64
            target.writestr(name, json.dumps(data))
    with pytest.raises(ValueError, match="Invalid essential set"):
        am.read(broken)
