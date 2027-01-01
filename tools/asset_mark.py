"""Exchange small essential manifests between two project checkouts, never asset payloads."""

import argparse
import hashlib
import json
from pathlib import Path
from zipfile import ZIP_DEFLATED, ZipFile

if __package__:
    from . import asset_versions as av
else:
    import asset_versions as av


def identifier(ids):
    return hashlib.sha256(av.encode(["essential-set-v1", ids])).hexdigest()


def read(path):
    """Read known members in memory. No extraction or installation from a peer."""
    with ZipFile(path) as z:
        if len(z.infolist()) != 1 + len(av.LAYERS) or any(
            item.file_size > av.MAX_INDEX for item in z.infolist()
        ):
            raise ValueError("Unexpected mark contents")
        meta = json.loads(z.read("mark.json"))
        ids = meta["layers"]
        if set(ids) != set(av.LAYERS) or identifier(ids) != meta["id"]:
            raise ValueError("Invalid essential set")
        snapshots = {}
        for layer, key in ids.items():
            if not av.HASH.fullmatch(key):
                raise ValueError("Invalid layer ID")
            data = av.validate(json.loads(z.read(key + ".json")))
            if data["id"] != key or data["layer"] != layer:
                raise ValueError("Wrong layer in mark")
            snapshots[layer] = data
    return meta, snapshots


def mark(root):
    snapshots = {layer: av.snapshot(root, layer) for layer in av.LAYERS}
    ids = {k: v["id"] for k, v in snapshots.items()}
    meta = dict(
        id=identifier(ids),
        layers=ids,
        **{k: v for k, v in snapshots["core"].items() if k in ("git_head", "dirty", "created_utc")},
    )
    for data in snapshots.values():
        if data["files"]:
            av.save(root, data)
    folder = av.checked(root, root / "local/transfer/asset_marks")
    folder.mkdir(parents=True, exist_ok=True)
    out = av.checked(root, folder / f"essential_{meta['id'][:16]}.zip")
    if not out.exists():
        with ZipFile(out, "x", compression=ZIP_DEFLATED) as z:
            z.writestr("mark.json", av.encode(meta) + b"\n")
            for data in snapshots.values():
                z.writestr(data["id"] + ".json", av.encode(data) + b"\n")
    existing, _ = read(out)
    if existing["id"] != meta["id"]:
        raise ValueError("Conflicting mark")
    sidecar = av.checked(root, Path(str(out) + ".sha256"))
    checksum = f"{av.digest(out)}  {out.name}\n"
    if sidecar.exists():
        if sidecar.read_text() != checksum:
            raise ValueError("Mark checksum mismatch")
    else:
        with sidecar.open("x") as stream:
            stream.write(checksum)
    return out


def compare(base, local, peer):
    """Separate one-sided edits, identical edits and divergent edits at each path."""
    for path in sorted(set(base) | set(local) | set(peer)):
        before, here, there = base.get(path), local.get(path), peer.get(path)
        if here == there:
            continue
        if before == there:
            yield "local", path
        elif before == here:
            yield "peer", path
        else:
            yield "conflict", path


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root", type=Path, default=av.PROJECT)
    parser.add_argument("--peer", type=Path, help="Compare this checkout against another machine's mark")
    parser.add_argument("--base", type=Path, help="Last shared mark, only if both machines confirmed it")
    parser.add_argument(
        "--remember",
        action="store_true",
        help="Register validated peer manifests for asset_versions.py, no asset changes",
    )
    args = parser.parse_args()
    root = args.root.resolve()
    if not (root / "pyproject.toml").is_file():
        parser.error("Expected a cooking project root")
    if not args.peer:
        if args.base or args.remember:
            parser.error("--base and --remember require --peer")
        print(mark(root))
        return
    _, peer = read(args.peer)
    base = read(args.base)[1] if args.base else None
    if args.remember:
        for snapshot in peer.values():
            if snapshot["files"]:
                av.save(root, {k: snapshot[k] for k in ("id", "layer", "files")})
    for layer in av.LAYERS:
        local = av.scan(root, layer)
        other = peer[layer]
        if local["id"] == other["id"]:
            print(layer, "same", local["id"][:12])
            continue
        print(layer, "different", "local", local["id"], "peer", other["id"])
        if base:
            for label, path in compare(base[layer]["files"], local["files"], other["files"]):
                print(label, path)
        else:
            for path, action in av.changes(other, local).items():
                print("peer-to-local", action, path)


if __name__ == "__main__":
    main()
