"""Upgrade the flat Version 02 assets in place, retaining a rollback copy."""

import argparse
import hashlib
import os
import shutil
import tempfile
from datetime import datetime
from pathlib import Path, PurePosixPath

PROJECT = Path(__file__).resolve().parents[1]
LAYERS = ("core", "extended", "teleop")
ROOTS = ("local/essential", "vendor/essential")


def digest(path):
    with path.open("rb") as stream:
        return hashlib.file_digest(stream, "sha256").hexdigest()


def legacy_map(project):
    """Only approved files can be moved from a flat installation."""
    result = {}
    for lock in ("runtime", "models_v02", "omi_sdk"):
        for row in (project / "manifests" / (lock + ".sha256")).read_text().splitlines():
            sha, name = row.split("  ", 1)
            p = PurePosixPath(name)
            if not any(p.is_relative_to(r) for r in ROOTS):
                continue
            if p.parts[2] not in LAYERS or ".." in p.parts or str(p) != name:
                raise ValueError(name)
            old = "/".join(p.parts[:2] + p.parts[3:])
            if old in result:
                raise ValueError(f"Ambiguous legacy path: {old}")
            result[old] = (name, sha)
    return result


def is_overlay(path, extended):
    """Links generated for core resources referenced by extended model packages."""
    target = extended.parent / "core" / path.relative_to(extended)
    return path.is_symlink() and os.readlink(path) == os.path.relpath(target, path.parent)


def refresh_links(project):
    """Keep historical MJCF paths valid. Never replace an unrelated file or link."""
    root = project / "local/essential"
    core, extra = root / "core", root / "extended"
    for folder in (root, core, extra):
        if folder.resolve() != folder:
            raise ValueError(f"Linked layer: {folder}")
    if extra.is_dir():
        for p in extra.rglob("*"):
            if is_overlay(p, extra) and not p.exists():
                p.unlink()
        for src in core.rglob("*"):
            if not src.is_file() or src.is_symlink():
                continue
            rel = src.relative_to(core)
            if rel.parts[0] not in ("robots", "hands", "meshes"):
                continue
            dst = extra / rel
            if dst.parent.resolve() != dst.parent:
                raise ValueError(f"Linked parent: {dst}")
            if not dst.exists() and not dst.is_symlink():
                dst.parent.mkdir(parents=True, exist_ok=True)
                dst.symlink_to(os.path.relpath(src, dst.parent))
    for name in ("robots", "hands"):
        alias = root / name
        target = (extra if (extra / name).is_dir() else core) / name
        if not target.is_dir():
            continue
        if alias.is_symlink() and os.readlink(alias) in (f"core/{name}", f"extended/{name}"):
            if alias.resolve() == target:
                continue
            alias.unlink()
        if alias.exists() or alias.is_symlink():
            raise FileExistsError(f"Flat assets still installed: {alias}")
        alias.symlink_to(target.relative_to(root), target_is_directory=True)


def migrate(project, apply=False, *, reference=None):
    project = Path(project).resolve()
    mapping = legacy_map(reference or project)
    plan, previews = {}, {}
    for prefix in ROOTS:
        folder = project / prefix
        if folder.resolve() != folder:
            raise ValueError(f"Linked asset root: {folder}")
        if any((folder / layer).exists() for layer in LAYERS):
            raise ValueError(f"Already layered: {folder}")
        for src in folder.rglob("*"):
            if src.is_symlink():
                if src.suffix != ".mp4" or not src.resolve().is_relative_to(project / "local/media"):
                    raise ValueError(f"Unexpected link: {src}")
                previews[src] = src.resolve(strict=True)
                continue
            if src.is_dir():
                continue
            old = str(src.relative_to(project))
            if old not in mapping or not src.is_file():
                raise ValueError(f"Unlisted asset: {old}")
            name, sha = mapping[old]
            if digest(src) != sha:
                raise ValueError(f"Local changes: {old}")
            plan[src] = (name, sha)
    if not plan:
        raise ValueError("No flat assets found")
    print(f"{len(plan)} verified files, {len(previews)} preview links")
    if not apply:
        return
    archive = project / "local/archive"
    if archive.resolve() != archive:
        raise ValueError("Linked archive directory")
    archive.mkdir(parents=True, exist_ok=True)
    backup = Path(tempfile.mkdtemp(prefix=datetime.now().strftime("flat_%Y%m%d_%H%M%S_"), dir=archive))
    moved = []
    with tempfile.TemporaryDirectory(dir=project) as tmp:
        stage = Path(tmp)
        for src, (name, sha) in plan.items():
            dst = stage / name
            dst.parent.mkdir(parents=True, exist_ok=True)
            shutil.copy2(src, dst)
            if digest(dst) != sha:
                raise ValueError(name)
        for src, target in previews.items():
            dst = stage / "local/essential/extended" / src.relative_to(project / "local/essential")
            dst.parent.mkdir(parents=True, exist_ok=True)
            dst.symlink_to(os.path.relpath(target, (project / dst.relative_to(stage)).parent))
        refresh_links(stage)
        try:
            for prefix in ROOTS:
                old = project / prefix
                if not old.exists():
                    continue
                saved = backup / prefix
                saved.parent.mkdir(parents=True, exist_ok=True)
                old.rename(saved)
                moved.append((old, saved))
                if (stage / prefix).exists():
                    (stage / prefix).rename(old)
        except BaseException:
            for old, saved in reversed(moved):
                if old.exists():
                    old.rename(stage / old.relative_to(project))
                saved.rename(old)
            raise
    if previews:
        (backup / "local/media").symlink_to("../../../media", target_is_directory=True)
    print(f"Flat layout saved in {backup}")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root", type=Path, default=PROJECT)
    parser.add_argument("--apply", action="store_true", help="Migrate after a successful preflight")
    args = parser.parse_args()
    migrate(args.root, args.apply, reference=PROJECT)
