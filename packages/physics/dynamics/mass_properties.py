"""Mass-property assembly from parts (parallel axis theorem).

Positions are expressed in the design body frame (design datum at origin).
The assembled inertia tensor is expressed about the assembly centre of mass,
in design-frame axes.

Fail-closed: a non-physical assembly (non-positive inertia, principal moments
violating the triangle inequality) raises ValueError instead of silently
producing an invalid simulation ("component failure = project failure" applies
to the model inputs too).

Verified in tests/physics/test_mass_properties.py.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Iterable, Sequence

import numpy as np


def _quat_wxyz_to_rotation_matrix(q_wxyz: Sequence[float], unit_tol: float = 1e-4) -> np.ndarray:
    """Convert active Hamilton (w, x, y, z) unit quaternion to 3x3 rotation matrix."""
    q = np.asarray(q_wxyz, dtype=float)
    if q.shape != (4,) or not np.all(np.isfinite(q)):
        raise ValueError("orientation_wxyz must be a finite 4-vector (w, x, y, z)")
    norm = float(np.linalg.norm(q))
    if norm <= 1e-12:
        raise ValueError("orientation_wxyz cannot be zero-norm")
    if abs(norm - 1.0) > unit_tol:
        raise ValueError(f"orientation_wxyz must be unit-length (|q|={norm:.6g})")
    w, x, y, z = (q / norm).tolist()
    return np.array(
        [
            [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - w * z), 2.0 * (x * z + w * y)],
            [2.0 * (x * y + w * z), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - w * x)],
            [2.0 * (x * z - w * y), 2.0 * (y * z + w * x), 1.0 - 2.0 * (x * x + y * y)],
        ],
        dtype=float,
    )


@dataclass(frozen=True)
class Part:
    """A rigid component with its own CoG located in the design frame."""

    name: str
    mass_kg: float
    position_m: np.ndarray  # (3,) position of the part's own CoG
    inertia_about_own_cog: np.ndarray | None = None  # (3,3) in part local axes (rotated if orientation_wxyz set)
    orientation_wxyz: tuple[float, float, float, float] | None = None
    suppressed: bool = False
    visible: bool = True
    mass_known: bool = True

    def __post_init__(self) -> None:
        pos = np.asarray(self.position_m, dtype=float)
        object.__setattr__(self, "position_m", pos)
        if not isinstance(self.mass_known, bool) or not self.mass_known:
            if not self.suppressed:
                raise ValueError(f"part {self.name!r}: mass is unknown (cannot substitute zero)")
        if not np.isfinite(self.mass_kg) or self.mass_kg < 0.0:
            raise ValueError(f"part {self.name!r}: mass must be finite and >= 0")
        if pos.shape != (3,) or not np.all(np.isfinite(pos)):
            raise ValueError(f"part {self.name!r}: position must be a finite 3-vector")
        if self.orientation_wxyz is not None:
            _ = _quat_wxyz_to_rotation_matrix(self.orientation_wxyz)
        if self.inertia_about_own_cog is not None:
            inertia = np.asarray(self.inertia_about_own_cog, dtype=float)
            if inertia.shape != (3, 3) or not np.all(np.isfinite(inertia)):
                raise ValueError(f"part {self.name!r}: inertia must be a finite 3x3 matrix")
            if not np.allclose(inertia, inertia.T, rtol=0.0, atol=1e-12 * np.max(np.abs(inertia))):
                raise ValueError(f"part {self.name!r}: inertia tensor must be symmetric")
            object.__setattr__(self, "inertia_about_own_cog", inertia)


@dataclass(frozen=True)
class MassProperties:
    mass_kg: float
    cog_m: np.ndarray  # (3,)
    inertia_about_cog: np.ndarray  # (3,3) about the assembly CoG, design axes

    @property
    def principal_moments(self) -> np.ndarray:
        """Principal moments of inertia (eigenvalues), ascending."""
        return np.sort(np.linalg.eigvalsh(self.inertia_about_cog))

    @property
    def principal_axes(self) -> np.ndarray:
        """Principal axes (columns), ordered to match ``principal_moments``."""
        eigvals, eigvecs = np.linalg.eigh(self.inertia_about_cog)
        order = np.argsort(eigvals)
        return eigvecs[:, order]


def assemble_mass_properties(parts: Sequence[Part]) -> MassProperties:
    """Assemble total mass, CoG and inertia tensor from parts.

    Inertia of each non-suppressed part is rotated by orientation_wxyz (if provided)
    and transferred to the assembly CoG via the parallel axis theorem:
    I += R I_own R^T + m * (|d|^2 * E - d d^T), d = r_part - r_cog.
    Visibility flags never affect mass properties.
    """
    if not parts:
        raise ValueError("assembly requires at least one part")
    active = [p for p in parts if not p.suppressed]
    if not active:
        raise ValueError("assembly has all parts suppressed")
    total = float(sum(p.mass_kg for p in active))
    if not np.isfinite(total):
        raise ValueError("assembly total mass must be finite")
    if total <= 0.0:
        raise ValueError("assembly has zero or negative total mass")
    cog = sum(p.mass_kg * p.position_m for p in active) / total
    if not np.all(np.isfinite(cog)):
        raise ValueError("assembly center of mass must be finite")

    inertia = np.zeros((3, 3))
    for p in active:
        d = p.position_m - cog
        inertia += p.mass_kg * (float(np.dot(d, d)) * np.eye(3) - np.outer(d, d))
        if p.inertia_about_own_cog is not None:
            i_own = p.inertia_about_own_cog
            # An admissible sum can hide a nonphysical member. Check in its own frame.
            _validate_inertia(i_own)
            if p.orientation_wxyz is not None:
                rot = _quat_wxyz_to_rotation_matrix(p.orientation_wxyz)
                i_own = rot @ i_own @ rot.T
            inertia += i_own

    _validate_inertia(inertia)
    return MassProperties(mass_kg=total, cog_m=cog, inertia_about_cog=inertia)


def _validate_inertia(inertia: np.ndarray) -> None:
    """Fail closed on physically impossible inertia tensors.

    Zero eigenvalues are allowed (idealized flat/point distributions, e.g. a
    dumbbell with a massless rod, have a free rotation axis); strictly
    negative eigenvalues are not. The triangle inequality on principal
    moments must hold, with equality permitted. RigidBody additionally
    requires positive definiteness because it must invert the tensor.
    """
    if not np.all(np.isfinite(inertia)):
        raise ValueError("non-physical inertia: tensor must be finite")
    eigenvalues = np.linalg.eigvalsh(inertia)
    if not np.all(np.isfinite(eigenvalues)):
        raise ValueError("non-physical inertia: principal moments must be finite")
    # Roundoff scales with the tensor. A unit floor would admit impossible small parts.
    scale = float(np.max(np.abs(eigenvalues)))
    if np.any(eigenvalues < -1e-12 * scale):
        raise ValueError(f"non-physical inertia (negative eigenvalue): {eigenvalues}")
    i1, i2, i3 = np.sort(eigenvalues)  # ascending
    if i1 < (i3 - i2) - 1e-9 * scale:
        raise ValueError(
            "non-physical inertia: principal moments violate the triangle "
            f"inequality (I1+I2={i1 + i2:.6g} < I3={i3:.6g})"
        )


def require_material_density_and_source(
    density_kg_m3: float | None,
    density_source: str | None,
) -> tuple[float, str]:
    """Fail closed when density or its provenance citation is missing for mass-property calculations."""
    if density_kg_m3 is None or isinstance(density_kg_m3, bool):
        raise ValueError("mass-property computation refused: material density_kg_m3 is missing")
    value = float(density_kg_m3)
    if not np.isfinite(value) or value <= 0.0:
        raise ValueError("mass-property computation refused: material density_kg_m3 must be finite and > 0")
    if not isinstance(density_source, str) or not density_source.strip():
        raise ValueError("mass-property computation refused: material density source is missing")
    return value, density_source.strip()


def part_from_material_volume(
    name: str,
    volume_m3: float,
    position_m: Sequence[float] | np.ndarray,
    *,
    density_kg_m3: float | None = None,
    density_source: str | None = None,
    unit_density_inertia_m5: np.ndarray | None = None,
) -> Part:
    """Build a Part from volume and sourced density, refusing missing density/source."""
    if volume_m3 is None or isinstance(volume_m3, bool) or not np.isfinite(volume_m3) or float(volume_m3) <= 0.0:
        raise ValueError(f"part {name!r}: volume_m3 must be finite and > 0")
    density, _ = require_material_density_and_source(density_kg_m3, density_source)
    mass_kg = float(volume_m3) * density
    inertia = (
        np.asarray(unit_density_inertia_m5, dtype=float) * density
        if unit_density_inertia_m5 is not None
        else None
    )
    return Part(name=name, mass_kg=mass_kg, position_m=np.asarray(position_m, dtype=float), inertia_about_own_cog=inertia)


def iter_parts_schemas(parts: Iterable[Part]) -> Iterable[Part]:  # pragma: no cover
    """Placeholder for future schema-level part iteration helpers."""
    yield from parts
