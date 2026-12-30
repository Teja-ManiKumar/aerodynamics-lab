"""Verify and copy declared project assets without replacing conflicting bytes."""

from hashlib import sha256
import os
from pathlib import Path
import stat
import tempfile
from typing import BinaryIO

from aeroforge_schemas.project import EngineeringProject

MAX_ASSET_BYTES = 256 * 1024 * 1024
ASSET_READ_CHUNK_BYTES = 1024 * 1024


def _assert_no_symlink_or_reparse(base_dir: Path, rel_path: Path) -> None:
    if rel_path.is_absolute() or rel_path.drive or not rel_path.parts:
        raise ValueError(f"Asset path must be non-empty and relative: {rel_path}")
    cur = base_dir
    for part in rel_path.parts:
        if part in ("", ".", ".."):
            raise ValueError(f"Unsafe relative segment '{part}' in asset path: {rel_path}")
        cur = cur / part
        if cur.exists() or os.path.lexists(cur):
            st = os.lstat(cur)
            is_link = stat.S_ISLNK(st.st_mode)
            reparse = bool(getattr(st, "st_file_attributes", 0) & getattr(stat, "FILE_ATTRIBUTE_REPARSE_POINT", 0))
            if is_link or reparse:
                raise ValueError(f"Asset path traverses symlink or reparse point: {cur}")


def _asset_path(root: Path, relative_path: str) -> Path:
    rel = Path(relative_path)
    _assert_no_symlink_or_reparse(root, rel)
    root_resolved = root.resolve(strict=True)
    path = (root_resolved / rel).resolve(strict=True)
    if not path.is_relative_to(root_resolved) or not path.is_file():
        raise ValueError("Asset must be a regular file inside its project directory")
    return path


def _asset_size(source: BinaryIO) -> int:
    size = os.fstat(source.fileno()).st_size
    if not 0 <= size <= MAX_ASSET_BYTES:
        raise ValueError("Asset exceeds the prototype's 256 MiB file-work limit")
    return size


def asset_bytes(root: Path, relative_path: str, expected_sha256: str) -> bytes:
    path = _asset_path(root, relative_path)
    with path.open("rb") as source:
        # Size the allocation to this open file. Request one extra byte to detect growth.
        size = _asset_size(source)
        content = source.read(size + 1)
    if len(content) != size:
        raise ValueError(f"Asset size changed during read: {relative_path}")
    if sha256(content).hexdigest() != expected_sha256:
        raise ValueError(f"Asset SHA-256 mismatch for {relative_path}")
    return content


def _verify_asset_stream(
    path: Path, relative_path: str, expected_sha256: str, output: BinaryIO | None = None,
) -> None:
    digest = sha256()
    with path.open("rb") as source:
        remaining = _asset_size(source)
        while remaining:
            chunk = source.read(min(remaining, ASSET_READ_CHUNK_BYTES))
            if not chunk:
                raise ValueError(f"Asset size changed during read: {relative_path}")
            remaining -= len(chunk)
            digest.update(chunk)
            if output is not None:
                output.write(chunk)
        if source.read(1):
            raise ValueError(f"Asset size changed during read: {relative_path}")
    if digest.hexdigest() != expected_sha256:
        raise ValueError(f"Asset SHA-256 mismatch for {relative_path}")


def verify_asset(root: Path, relative_path: str, expected_sha256: str) -> None:
    _verify_asset_stream(_asset_path(root, relative_path), relative_path, expected_sha256)


def verify_assets(project: EngineeringProject, root: Path) -> None:
    for asset in project.assets:
        verify_asset(root, asset.path, asset.sha256)


def copy_assets(project: EngineeringProject, source_root: Path, destination: Path) -> None:
    destination_root = destination.parent.resolve(strict=True)
    for asset in project.assets:
        source = _asset_path(source_root, asset.path)
        _assert_no_symlink_or_reparse(destination_root, Path(asset.path))
        target = destination_root / asset.path
        if target.resolve() == destination.resolve():
            raise ValueError("The project document path conflicts with an asset")
        if not target.resolve().is_relative_to(destination_root):
            raise ValueError("Destination asset escapes the project directory")
        target.parent.mkdir(parents=True, exist_ok=True)
        if target.exists():
            _verify_asset_stream(source, asset.path, asset.sha256)
            verify_asset(destination_root, asset.path, asset.sha256)
            continue
        descriptor, name = tempfile.mkstemp(prefix=".lab-asset-", dir=target.parent)
        staged = Path(name)
        try:
            with os.fdopen(descriptor, "wb") as output:
                _verify_asset_stream(source, asset.path, asset.sha256, output)
                output.flush()
                os.fsync(output.fileno())
            try:
                os.link(staged, target)
            except FileExistsError:
                verify_asset(destination_root, asset.path, asset.sha256)
        finally:
            staged.unlink(missing_ok=True)
