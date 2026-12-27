"""Offline, content-addressed essential snapshots and verified per-layer deltas."""

import argparse
import hashlib
import io
import json
import os
import re
import shutil
import subprocess
import tarfile
import tempfile
from datetime import UTC, datetime
from pathlib import Path, PurePosixPath

if __package__:
    from .asset_layout import LAYERS, PROJECT, ROOTS, digest, is_overlay, refresh_links
else:
    from asset_layout import LAYERS, PROJECT, ROOTS, digest, is_overlay, refresh_links

REGISTRY = Path("local/transfer/asset_versions")
HASH = re.compile("[0-9a-f]{64}")
MAX_INDEX = 16 * 1024**2


def encode(obj):
    return json.dumps(obj, ensure_ascii=False, sort_keys=True, separators=(",", ":")).encode()


def version(layer, files):
    return hashlib.sha256(encode([1, layer, files])).hexdigest()


def checked(root, path):
    if path.resolve() != path or not path.is_relative_to(root):
        raise ValueError(f"Linked or external path: {path}")
    return path


def validate(data):
    layer, files = data["layer"], data["files"]
    if layer not in LAYERS or not isinstance(files, dict):
        raise ValueError("Invalid asset snapshot")
    for name, row in files.items():
        p = PurePosixPath(name)
        if not isinstance(row, dict) or set(row) != {"sha256", "bytes", "exec"}:
            raise ValueError("Invalid file metadata")
        if (
            str(p) != name
            or ".." in p.parts
            or "\\" in name
            or len(p.parts) < 4
            or not any(p.is_relative_to(r + "/" + layer) for r in ROOTS)
            or any(ord(c) < 32 for c in name)
            or "__pycache__" in p.parts
            or p.suffix == ".pyc"
            or not HASH.fullmatch(row["sha256"])
            or type(row["bytes"]) is not int
            or row["bytes"] < 0
            or type(row["exec"]) is not bool
        ):
            raise ValueError(f"Invalid asset record: {name}")
    if version(layer, files) != data["id"]:
        raise ValueError("Asset version ID mismatch")
    return data


def scan(root, layer):
    if layer not in LAYERS:
        raise ValueError(layer)
    files = {}
    for prefix in ROOTS:
        folder = checked(root, root / prefix / layer)
        if not folder.exists():
            continue
        if not folder.is_dir():
            raise ValueError(folder)
        for path in sorted(folder.rglob("*")):
            if path.is_symlink():
                if layer == "extended" and prefix == "local/essential":
                    if is_overlay(path, folder):
                        continue
                    if path.suffix == ".mp4" and path.resolve().is_relative_to(root / "local/media"):
                        continue
                raise ValueError(f"Unmanaged link: {path}")
            if path.is_dir() or "__pycache__" in path.parts or path.suffix == ".pyc":
                continue
            if not path.is_file():
                raise ValueError(f"Not a regular file: {path}")
            st = path.stat()
            files[path.relative_to(root).as_posix()] = {
                "sha256": digest(path),
                "bytes": st.st_size,
                "exec": bool(st.st_mode & 0o111),
            }
    return validate({"layer": layer, "files": files, "id": version(layer, files)})


def snapshot(root, layer):
    data = scan(root, layer)

    def git(*args):
        return subprocess.check_output(["git", *args], cwd=root, stderr=subprocess.DEVNULL, text=True).strip()

    try:
        if Path(git("rev-parse", "--show-toplevel")).resolve() == root:
            data.update(git_head=git("rev-parse", "HEAD"), dirty=bool(git("status", "--porcelain")))
    except (OSError, subprocess.CalledProcessError):
        pass
    data["created_utc"] = datetime.now(UTC).isoformat()
    return data


def save(root, data):
    folder = checked(root, root / REGISTRY)
    folder.mkdir(parents=True, exist_ok=True)
    path = checked(root, folder / (data["id"] + ".json"))
    if path.exists():
        if validate(json.loads(path.read_bytes()))["id"] != data["id"]:
            raise ValueError("Conflicting saved version")
    else:
        with path.open("xb") as f:
            f.write(encode(data) + b"\n")
    return path


def lookup(root, key):
    if not re.fullmatch("[0-9a-f]{12,64}", key):
        raise ValueError("Specify at least 12 hex digits of an asset ID")
    found = {
        p.stem: p
        for d in (root / "manifests/asset_versions", root / REGISTRY)
        for p in checked(root, d).glob(key + "*.json")
    }
    if len(found) != 1:
        raise ValueError(f"Unknown or ambiguous asset ID: {key}")
    path = checked(root, next(iter(found.values())))
    data = validate(json.loads(path.read_bytes()))
    if data["id"] != path.stem:
        raise ValueError("Snapshot filename mismatch")
    return data


def changes(before, after):
    validate(before)
    validate(after)
    if before["layer"] != after["layer"]:
        raise ValueError("Cannot mix asset layers")
    a, b = before["files"], after["files"]
    return {
        name: ("add" if name not in a else "remove" if name not in b else "modify")
        for name in sorted(a.keys() | b.keys())
        if a.get(name) != b.get(name)
    }


def blobs(before, after):
    known = {v["sha256"] for v in before["files"].values()}
    return {v["sha256"]: name for name, v in after["files"].items() if v["sha256"] not in known}


def pack(root, before, after, output):
    diff = changes(before, after)
    if not diff:
        raise ValueError("No changes to transfer")
    if not before["files"] or not after["files"]:
        raise ValueError("Both snapshots must be non-empty")
    if scan(root, after["layer"])["id"] != after["id"]:
        raise ValueError("Working files differ from target snapshot")
    payload = blobs(before, after)
    if output.is_symlink():
        raise ValueError("Linked output")
    output = output.resolve()
    if any(output.is_relative_to(root / r) for r in ROOTS):
        raise ValueError("Write archives outside essential")
    output.parent.mkdir(parents=True, exist_ok=True)
    sidecar = Path(str(output) + ".sha256")
    if output.exists() or sidecar.exists() or sidecar.is_symlink():
        raise FileExistsError(output)
    data = encode({"base": before, "target": after})
    if len(data) > MAX_INDEX:
        raise ValueError("Delta manifest too large")
    with tempfile.TemporaryDirectory(dir=output.parent) as tmp:
        archive = Path(tmp) / "bundle"
        with tarfile.open(archive, "w:gz", compresslevel=6) as t:
            meta = tarfile.TarInfo("delta.json")
            meta.size = len(data)
            t.addfile(meta, io.BytesIO(data))
            for sha, name in sorted(payload.items()):
                src = checked(root, root / name)
                info = tarfile.TarInfo("blobs/" + sha)
                info.size = after["files"][name]["bytes"]
                with src.open("rb") as stream:
                    t.addfile(info, stream)
        # Reject working tree changes during packing.
        if scan(root, after["layer"])["id"] != after["id"]:
            raise ValueError("Files changed during packing")
        os.link(archive, output)
    with sidecar.open("x") as f:
        f.write(f"{digest(output)}  {output.name}\n")
    print(f"{len(diff)} paths, {len(payload)} blobs, {output.stat().st_size} bytes: {output}")


def read_delta(archive, stage):
    if digest(archive) != Path(str(archive) + ".sha256").read_text().split()[0]:
        raise ValueError("Delta SHA-256 mismatch")
    with tarfile.open(archive, "r|gz") as t:
        meta = t.next()
        if not meta or meta.name != "delta.json" or not meta.isfile() or meta.size > MAX_INDEX:
            raise ValueError("Invalid delta manifest")
        data = json.load(t.extractfile(meta))
        before, after = data["base"], data["target"]
        if not changes(before, after):
            raise ValueError("Empty delta")
        pending = blobs(before, after)
        while (m := t.next()) is not None:
            sha = m.name.removeprefix("blobs/")
            if not m.isfile() or sha not in pending or m.name != "blobs/" + sha:
                raise ValueError(f"Unexpected delta member: {m.name}")
            if m.size != after["files"][pending.pop(sha)]["bytes"]:
                raise ValueError("Blob length mismatch")
            with (stage / sha).open("xb") as output:
                shutil.copyfileobj(t.extractfile(m), output)
            if digest(stage / sha) != sha:
                raise ValueError("Blob SHA-256 mismatch")
        if pending:
            raise ValueError("Incomplete delta")
    return before, after


def apply(root, archive, execute=False):
    with tempfile.TemporaryDirectory(dir=root, prefix=".asset-stage-") as tmp:
        stage = Path(tmp)
        before, after = read_delta(archive, stage)
        layer = before["layer"]
        actual = scan(root, layer)
        diff = changes(before, after)
        if actual["id"] == after["id"]:
            if execute:
                save(root, after)
            print("Already at", after["id"])
            return
        if actual["id"] != before["id"]:
            paths = list(changes(before, actual))[:5]
            raise ValueError(f"Wrong base or local changes: {actual['id']} {paths}")
        if not before["files"] or not after["files"]:
            raise ValueError("Both snapshots must be non-empty")
        existing = {row["sha256"]: root / name for name, row in before["files"].items()}
        # Stage all updates, including renames and mode-only changes, before touching originals.
        for name, action in diff.items():
            path = checked(root, root / name)
            if path.is_dir():
                raise ValueError(f"Directory conflict: {name}")
            if action == "remove":
                continue
            row = after["files"][name]
            sha = row["sha256"]
            dest = stage / name
            dest.parent.mkdir(parents=True, exist_ok=True)
            shutil.copyfile(existing.get(sha, stage / sha), dest)
            dest.chmod(0o755 if row["exec"] else 0o644)
            if digest(dest) != sha or dest.stat().st_size != row["bytes"]:
                raise ValueError(f"Staged asset mismatch: {name}")
        print(layer, before["id"], "->", after["id"])
        for name, action in diff.items():
            print(action, name)
        if not execute:
            print("Verified only. Use --execute to apply.")
            return
        archive_root = checked(root, root / "local/archive/asset_updates")
        archive_root.mkdir(parents=True, exist_ok=True)
        backup = Path(tempfile.mkdtemp(prefix=layer + "-" + before["id"][:12] + "-", dir=archive_root))
        (backup / "base.json").write_bytes(encode(before))
        moved, installed = [], []
        try:
            for name, action in diff.items():
                path = checked(root, root / name)
                if action != "add":
                    if digest(path) != before["files"][name]["sha256"]:
                        raise ValueError(f"Local modification: {name}")
                    saved = backup / name
                    saved.parent.mkdir(parents=True, exist_ok=True)
                    path.rename(saved)
                    moved.append((path, saved))
                if action != "remove":
                    path.parent.mkdir(parents=True, exist_ok=True)
                    os.link(stage / name, path)
                    installed.append(path)
            if scan(root, layer)["id"] != after["id"]:
                raise ValueError("Post-install verification failed")
            refresh_links(root)
            save(root, before)
            save(root, after)
        except BaseException:
            for path in reversed(installed):
                path.unlink()
            for path, saved in reversed(moved):
                saved.rename(path)
            refresh_links(root)
            raise
        print("Updated. Previous files:", backup)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root", type=Path, default=PROJECT)
    sub = parser.add_subparsers(dest="action", required=True)
    sub.add_parser("status")
    take = sub.add_parser("snapshot")
    take.add_argument("layer", choices=LAYERS)
    for op in ("diff", "pack"):
        cmd = sub.add_parser(op)
        cmd.add_argument("base")
        cmd.add_argument("target")
        if op == "pack":
            cmd.add_argument("--output", type=Path)
    update = sub.add_parser("apply")
    update.add_argument("archive", type=Path)
    update.add_argument("--execute", action="store_true")
    args = parser.parse_args()
    root = args.root.resolve()
    if not (root / "pyproject.toml").is_file():
        parser.error("Specify a project root containing pyproject.toml")
    if args.action == "status":
        for layer in LAYERS:
            state = scan(root, layer)
            print(layer, len(state["files"]), state["id"] if state["files"] else "not installed")
    elif args.action == "snapshot":
        data = snapshot(root, args.layer)
        if not data["files"]:
            parser.error("No files in this layer")
        print(args.layer, data["id"], save(root, data))
    elif args.action == "apply":
        apply(root, args.archive, args.execute)
    else:
        a, b = lookup(root, args.base), lookup(root, args.target)
        if args.action == "diff":
            for name, action in changes(a, b).items():
                print(action, name)
        else:
            dest = args.output or (
                root / "local/transfer" / f"{a['layer']}_{a['id'][:12]}_{b['id'][:12]}.tar.gz"
            )
            pack(root, a, b, dest)


if __name__ == "__main__":
    try:
        main()
    except (OSError, ValueError, KeyError, tarfile.TarError) as error:
        raise SystemExit(str(error)) from error
