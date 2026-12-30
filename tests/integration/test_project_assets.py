from hashlib import sha256
from pathlib import Path
from uuid import uuid4

import pytest

from aeroforge_schemas.project import AssemblyVehicle, EngineeringProject, GeometryAsset
from app.services.project_assets import copy_assets, verify_assets


def test_asset_copy_verifies_source_and_preserves_conflicting_destination(tmp_path):
    source, target = tmp_path / "source", tmp_path / "target"
    (source / "assets").mkdir(parents=True)
    target.mkdir()
    original = b"original exact geometry"
    (source / "assets/part.step").write_bytes(original)
    project = EngineeringProject(
        id=uuid4(), name="CAD", aircraft_family="fixed_wing", vehicle=AssemblyVehicle(),
        assets=[GeometryAsset(id="part", path="assets/part.step",
                              sha256=sha256(original).hexdigest(), role="exact_geometry")],
    )
    destination = target / "project.json"
    copy_assets(project, source, destination)
    assert (target / "assets/part.step").read_bytes() == original
    verify_assets(project, target)
    copy_assets(project, source, destination)
    (target / "assets/part.step").write_bytes(b"another design")
    with pytest.raises(ValueError, match="SHA-256"):
        copy_assets(project, source, destination)
    assert (target / "assets/part.step").read_bytes() == b"another design"
    (source / "assets/part.step").write_bytes(b"changed source")
    with pytest.raises(ValueError, match="SHA-256"):
        verify_assets(project, source)


def test_asset_document_collision_is_refused(tmp_path):
    original = b"original"
    (tmp_path / "project.json").write_bytes(original)
    project = EngineeringProject(
        id=uuid4(), name="CAD", aircraft_family="fixed_wing", vehicle=AssemblyVehicle(),
        assets=[GeometryAsset(id="part", path="project.json",
                              sha256=sha256(original).hexdigest(), role="parametric_source")],
    )
    with pytest.raises(ValueError, match="conflicts with an asset"):
        copy_assets(project, tmp_path, tmp_path / "project.json")
    assert (tmp_path / "project.json").read_bytes() == original


def test_project_asset_verification_and_copy_use_bounded_reads(tmp_path, monkeypatch):
    source, target = tmp_path / "source", tmp_path / "target"
    source.mkdir()
    target.mkdir()
    payload = (b"CAD-data" * 300_000) + b"end"
    (source / "part.step").write_bytes(payload)
    project = EngineeringProject(
        id=uuid4(), name="CAD", aircraft_family="fixed_wing", vehicle=AssemblyVehicle(),
        assets=[GeometryAsset(id="part", path="part.step",
                              sha256=sha256(payload).hexdigest(), role="exact_geometry")],
    )
    real_open = Path.open
    requested = []

    class MeasuredReader:
        def __init__(self, file):
            self.file = file

        def __enter__(self):
            return self

        def __exit__(self, *args):
            self.file.close()

        def fileno(self):
            return self.file.fileno()

        def read(self, size):
            requested.append(size)
            return self.file.read(size)

    def measure_asset_reads(path, *args, **kwargs):
        file = real_open(path, *args, **kwargs)
        return MeasuredReader(file) if path.name == "part.step" and args == ("rb",) else file

    with monkeypatch.context() as patch:
        patch.setattr(Path, "open", measure_asset_reads)
        verify_assets(project, source)
        assert len(requested) >= 3 and max(requested) <= 1024 * 1024
        requested.clear()
        copy_assets(project, source, target / "project.json")
        assert len(requested) >= 3 and max(requested) <= 1024 * 1024
    assert (target / "part.step").read_bytes() == payload

    (source / "part.step").write_bytes(b"corrupt")
    other = tmp_path / "other"
    other.mkdir()
    with pytest.raises(ValueError, match="SHA-256"):
        copy_assets(project, source, other / "project.json")
    assert not list(other.iterdir())


def test_asset_read_is_bounded_by_open_file_size(tmp_path, monkeypatch):
    from app.services import project_assets

    path = tmp_path / "part.step"
    path.write_bytes(b"CAD")
    original = Path.open
    sizes = []

    class MeasuredReader:
        def __enter__(self):
            self.file = original(path, "rb")
            return self

        def __exit__(self, *args):
            self.file.close()

        def fileno(self):
            return self.file.fileno()

        def read(self, size):
            sizes.append(size)
            return self.file.read(size)

    monkeypatch.setattr(Path, "open", lambda *args, **kwargs: MeasuredReader())
    digest = sha256(b"CAD").hexdigest()
    assert project_assets.asset_bytes(tmp_path, path.name, digest) == b"CAD"
    assert sizes == [4]
    monkeypatch.setattr(project_assets, "MAX_ASSET_BYTES", 3)
    assert project_assets.asset_bytes(tmp_path, path.name, digest) == b"CAD"
    monkeypatch.setattr(project_assets, "MAX_ASSET_BYTES", 2)
    with pytest.raises(ValueError, match="exceeds"):
        project_assets.asset_bytes(tmp_path, path.name, digest)
    assert sizes == [4, 4]


@pytest.mark.parametrize("reported", [2, 4])
def test_asset_rejects_size_change_even_with_matching_digest(tmp_path, monkeypatch, reported):
    from types import SimpleNamespace

    from app.services import project_assets

    path = tmp_path / "changing.step"
    path.write_bytes(b"CAD")
    with monkeypatch.context() as patch:
        patch.setattr(project_assets.os, "fstat", lambda fd: SimpleNamespace(st_size=reported))
        with pytest.raises(ValueError, match="size changed"):
            project_assets.asset_bytes(tmp_path, path.name, sha256(b"CAD").hexdigest())
