"""Phase 2 Universal Engineering Document Architecture (document_version = '2.0').

Coexists cleanly with frozen WP1-WP3 '1.0' contracts (aeroforge_schemas.project)
without mutating locked schema hashes. Provides:
- Strict RFC 8259 parsing (rejecting duplicate keys and non-finite constants)
- RFC 8785 JSON Canonicalization Scheme (JCS) with UTF-16 code-unit key sorting
- Independent RFC 9562 UUIDv4 project & revision identity + fork lineage
- Separated classification (aircraft family vs templates/benchmarks)
- Reusable PartDefinition vs placed AssemblyInstance (cycle-free tree) vs cyclic mate/electrical graphs
- Explicit SI units, Z-up frame, active Hamilton wxyz quaternions
- Segregated presentation_preferences excluded from engineering_input_sha256
- Append-only evidence_records with automatic CURRENT -> STALE invalidation
- Lossless migration from v0.1, v1.0, and legacy native flat JSON snapshots
"""

from __future__ import annotations

from datetime import datetime, timezone
from hashlib import sha256
import json
import math
import re
from typing import Annotated, Any, Literal
import uuid

from pydantic import BaseModel, ConfigDict, Field, FiniteFloat, field_validator, model_validator

from aeroforge_schemas.project import EngineeringProject, GeometryAsset, Vector3

QuaternionWXYZ = tuple[FiniteFloat, FiniteFloat, FiniteFloat, FiniteFloat]


def _check_unit_quat(q: QuaternionWXYZ) -> QuaternionWXYZ:
    n2 = sum(float(c) * float(c) for c in q)
    if not math.isfinite(n2) or not math.isclose(n2, 1.0, abs_tol=1e-5):
        raise ValueError(f"Quaternion wxyz must have unit norm (got norm^2={n2!r})")
    return q

DOCUMENT_V2_VERSION: Literal["2.0"] = "2.0"
DOCUMENT_V2_SCHEMA_ID = "aeroforge.engineering_document.v2"

_UUID_RE = re.compile(r"^[0-9a-f]{8}-[0-9a-f]{4}-[0-9a-f]{4}-[0-9a-f]{4}-[0-9a-f]{12}$")

NATIVE_FAMILY_INDEX_TO_SLUG: dict[int, tuple[str, str | None, str | None]] = {
    # native_enum_index -> (vehicle_family, design_template, benchmark_preset)
    0: ("multirotor", None, None),
    1: ("fixed_wing", None, None),
    2: ("helicopter", None, None),
    3: ("vtol", None, None),
    4: ("component_part", "custom_part", None),
    5: ("multirotor", None, "benchmark_200"),
    6: ("seaplane", None, None),
    7: ("jet", None, None),
    8: ("insect_flapper", None, None),
    9: ("morphing_wing", None, None),
    10: ("cargo_uav", None, None),
    11: ("tailsitter", None, None),
    12: ("flying_wing", None, None),
    13: ("rocket_spacecraft", None, None),
    14: ("airliner", None, None),
    15: ("human_scale", None, None),
    16: ("multirotor", None, "benchmark_2000"),
}

LEGACY_SLUG_TO_CLASSIFICATION: dict[str, tuple[str, str | None, str | None, int]] = {
    "multirotor": ("multirotor", None, None, 0),
    "fixed_wing": ("fixed_wing", None, None, 1),
    "helicopter": ("helicopter", None, None, 2),
    "vtol": ("vtol", None, None, 3),
    "custom_part": ("component_part", "custom_part", None, 4),
    "component_part": ("component_part", "custom_part", None, 4),
    "benchmark_200": ("multirotor", None, "benchmark_200", 5),
    "seaplane": ("seaplane", None, None, 6),
    "jet": ("jet", None, None, 7),
    "insect_flapper": ("insect_flapper", None, None, 8),
    "morphing_wing": ("morphing_wing", None, None, 9),
    "cargo_uav": ("cargo_uav", None, None, 10),
    "tailsitter": ("tailsitter", None, None, 11),
    "flying_wing": ("flying_wing", None, None, 12),
    "rocket_spacecraft": ("rocket_spacecraft", None, None, 13),
    "airliner": ("airliner", None, None, 14),
    "human_scale": ("human_scale", None, None, 15),
    "benchmark_2000": ("multirotor", None, "benchmark_2000", 16),
}

VEHICLE_FAMILIES = Literal[
    "multirotor",
    "fixed_wing",
    "helicopter",
    "vtol",
    "seaplane",
    "jet",
    "insect_flapper",
    "morphing_wing",
    "cargo_uav",
    "tailsitter",
    "flying_wing",
    "rocket_spacecraft",
    "airliner",
    "human_scale",
    "component_part",
]


def new_uuid4() -> str:
    return str(uuid.uuid4())


def _is_valid_uuid_str(value: str) -> bool:
    return bool(_UUID_RE.match(value.lower()))


def _strict_pairs_hook(pairs: list[tuple[str, Any]]) -> dict[str, Any]:
    out: dict[str, Any] = {}
    for k, v in pairs:
        if k in out:
            raise ValueError(f"Duplicate JSON object key '{k}' rejected under strict RFC 8259 rules")
        out[k] = v
    return out


def _reject_nonfinite_constant(const: str) -> Any:
    raise ValueError(f"Non-RFC8259 JSON number constant '{const}' rejected")


def strict_json_loads(raw: str | bytes) -> Any:
    text = raw.decode("utf-8") if isinstance(raw, (bytes, bytearray)) else raw
    return json.loads(
        text,
        object_pairs_hook=_strict_pairs_hook,
        parse_constant=_reject_nonfinite_constant,
    )


def jcs_format_number(value: int | float) -> str:
    if isinstance(value, bool):
        return "true" if value else "false"
    if isinstance(value, int):
        return str(value)
    x = float(value)
    if not math.isfinite(x):
        raise ValueError(f"Non-finite IEEE-754 float {value!r} cannot be serialized to RFC 8785 JCS")
    if x == 0.0:
        return "0"
    sign = "-" if x < 0.0 else ""
    ax = -x if x < 0.0 else x
    # Python repr(float) produces exact shortest round-trip IEEE-754 decimal representation
    s = repr(ax)
    if "e" in s or "E" in s:
        mant, exp_str = s.lower().split("e", 1)
        exp_val = int(exp_str)
    else:
        mant = s
        exp_val = 0
    if "." in mant:
        int_p, frac_p = mant.split(".", 1)
        digits = int_p + frac_p
        n = len(int_p) + exp_val
    else:
        digits = mant
        n = len(mant) + exp_val
    # Normalize leading/trailing zeros
    strip_lead = len(digits) - len(digits.lstrip("0"))
    digits = digits[strip_lead:]
    n -= strip_lead
    digits = digits.rstrip("0")
    if not digits:
        return "0"
    k = len(digits)
    if k <= n <= 21:
        return sign + digits + ("0" * (n - k))
    if 0 < n <= 21:
        return sign + digits[:n] + "." + digits[n:]
    if -6 < n <= 0:
        return sign + "0." + ("0" * (-n)) + digits
    exp_out = n - 1
    exp_sign = "+" if exp_out >= 0 else ""
    mant_out = digits[0] if k == 1 else f"{digits[0]}.{digits[1:]}"
    return f"{sign}{mant_out}e{exp_sign}{exp_out}"


def jcs_escape_string(s: str) -> str:
    out: list[str] = ['"']
    for ch in s:
        code = ord(ch)
        if ch == '"':
            out.append('\\"')
        elif ch == "\\":
            out.append("\\\\")
        elif ch == "\b":
            out.append("\\b")
        elif ch == "\f":
            out.append("\\f")
        elif ch == "\n":
            out.append("\\n")
        elif ch == "\r":
            out.append("\\r")
        elif ch == "\t":
            out.append("\\t")
        elif code < 0x20:
            out.append(f"\\u{code:04x}")
        else:
            out.append(ch)
    out.append('"')
    return "".join(out)


def _utf16_sort_key(key: str) -> bytes:
    return key.encode("utf-16-be")


def jcs_canonicalize(value: Any) -> str:
    if value is None:
        return "null"
    if isinstance(value, bool):
        return "true" if value else "false"
    if isinstance(value, (int, float)):
        return jcs_format_number(value)
    if isinstance(value, str):
        return jcs_escape_string(value)
    if isinstance(value, (list, tuple)):
        return "[" + ",".join(jcs_canonicalize(item) for item in value) + "]"
    if isinstance(value, dict):
        items = []
        for k in sorted(value.keys(), key=_utf16_sort_key):
            if not isinstance(k, str):
                raise TypeError("JCS object keys must be strings")
            items.append(jcs_escape_string(k) + ":" + jcs_canonicalize(value[k]))
        return "{" + ",".join(items) + "}"
    if isinstance(value, BaseModel):
        return jcs_canonicalize(value.model_dump(mode="json"))
    raise TypeError(f"Unsupported type for JCS canonicalization: {type(value).__name__}")


def jcs_canonical_bytes(value: Any) -> bytes:
    return jcs_canonicalize(value).encode("utf-8")


def _finite_float(v: float) -> float:
    if not math.isfinite(float(v)):
        raise ValueError("Value must be finite")
    return float(v)


def _pos_float(v: float) -> float:
    x = _finite_float(v)
    if x <= 0.0:
        raise ValueError("Value must be strictly positive")
    return x


def _nonneg_float(v: float) -> float:
    x = _finite_float(v)
    if x < 0.0:
        raise ValueError("Value must be non-negative")
    return x


class DocV2Model(BaseModel):
    model_config = ConfigDict(extra="forbid", allow_inf_nan=False)


class ConventionsV2(DocV2Model):
    units: Literal["SI"] = "SI"
    world_frame: Literal["local_right_handed_z_up"] = "local_right_handed_z_up"
    quaternion_order: Literal["wxyz"] = "wxyz"
    rotation_convention: Literal["active_hamilton"] = "active_hamilton"
    length_unit: Literal["m"] = "m"
    mass_unit: Literal["kg"] = "kg"
    time_unit: Literal["s"] = "s"
    angle_unit: Literal["rad"] = "rad"
    temperature_unit: Literal["K"] = "K"
    pressure_unit: Literal["Pa"] = "Pa"
    force_unit: Literal["N"] = "N"


class DocumentMetadataV2(DocV2Model):
    project_id: str = Field(default_factory=new_uuid4)
    name: str = Field(default="Quad MN3508 Baseline", min_length=1, max_length=256)
    document_revision: int = Field(default=1, ge=1)
    revision_id: str = Field(default_factory=new_uuid4)
    parent_revision_id: str | None = None
    forked_from_project_id: str | None = None
    forked_from_revision_id: str | None = None
    author: str = Field(default="lead_eng", min_length=1, max_length=128)
    created_utc: str = Field(default_factory=lambda: datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ"))
    updated_utc: str = Field(default_factory=lambda: datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ"))
    migrated_from_version: str | None = None
    legacy_uuid5_migrated: bool = False
    legacy_migrated_items: list[str] = Field(default_factory=list)
    unsupported_features: list[str] = Field(default_factory=list)

    @field_validator("project_id", "revision_id")
    @classmethod
    def validate_required_uuid(cls, v: str) -> str:
        low = v.strip().lower()
        if not _is_valid_uuid_str(low):
            raise ValueError(f"Invalid UUID '{v}'")
        return low

    @field_validator("parent_revision_id", "forked_from_project_id", "forked_from_revision_id")
    @classmethod
    def validate_optional_uuid(cls, v: str | None) -> str | None:
        if v is None:
            return None
        low = v.strip().lower()
        if not _is_valid_uuid_str(low):
            raise ValueError(f"Invalid UUID '{v}'")
        return low


class ClassificationV2(DocV2Model):
    vehicle_family: VEHICLE_FAMILIES = "multirotor"
    design_template: str | None = None
    benchmark_preset: str | None = None
    native_family_enum: int = Field(default=0, ge=0, le=16)


class VehicleParamsV2(DocV2Model):
    rotor_count: int = Field(default=4, ge=1, le=32)
    arm_length_m: Annotated[float, Field(gt=0.0)] = 0.300
    frame_width_m: Annotated[float, Field(gt=0.0)] = 0.145
    hub_height_m: Annotated[float, Field(gt=0.0)] = 0.048
    prop_diameter_m: Annotated[float, Field(gt=0.0)] = 0.381
    prop_pitch_rad: float = math.radians(16.0)
    prop_blades: int = Field(default=2, ge=1, le=12)
    vtol_tilt_rad: float = 0.0
    wingspan_m: Annotated[float, Field(gt=0.0)] = 1.65
    root_chord_m: Annotated[float, Field(gt=0.0)] = 0.28
    tip_chord_m: Annotated[float, Field(gt=0.0)] = 0.16
    sweep_rad: float = math.radians(12.0)
    dihedral_rad: float = math.radians(4.5)
    twist_tip_rad: float = math.radians(-2.5)
    airfoil_code: str = Field(default="2412", min_length=1)
    fuselage_length_m: Annotated[float, Field(gt=0.0)] = 1.12
    fuselage_radius_m: Annotated[float, Field(gt=0.0)] = 0.085
    main_rotor_diameter_m: Annotated[float, Field(gt=0.0)] = 1.48
    tail_boom_length_m: Annotated[float, Field(gt=0.0)] = 0.88
    frame_mass_kg: Annotated[float, Field(gt=0.0)] = 1.20
    motor_mass_kg: Annotated[float, Field(gt=0.0)] = 0.103
    battery_mass_kg: Annotated[float, Field(ge=0.0)] = 1.55
    payload_mass_kg: Annotated[float, Field(ge=0.0)] = 0.35
    fuel_mass_kg: Annotated[float, Field(ge=0.0)] = 0.85
    cargo_mass_kg: Annotated[float, Field(ge=0.0)] = 1.80
    pilot_mass_kg: Annotated[float, Field(ge=0.0)] = 60.0
    battery_capacity_ah: Annotated[float, Field(gt=0.0)] = 10.0
    battery_r0_ohm: Annotated[float, Field(gt=0.0)] = 0.025
    battery_cells_s: int = Field(default=6, ge=1, le=24)
    rotor_rpm: Annotated[float, Field(ge=0.0)] = 4800.0
    alpha_rad: float = math.radians(5.5)
    airspeed_m_s: Annotated[float, Field(ge=0.0)] = 18.0
    wing_tc_ratio: Annotated[float, Field(gt=0.0, lt=1.0)] = 0.09
    screw_size_idx: int = Field(default=2, ge=0, le=5)
    titanium_screws: bool = False
    wire_awg: int = Field(default=12, ge=2, le=30)


class EnvironmentV2(DocV2Model):
    world_frame: Literal["local_right_handed_z_up"] = "local_right_handed_z_up"
    ambient_temperature_k: Annotated[float, Field(gt=0.0)] = 298.15
    pressure_pa: Annotated[float, Field(gt=0.0)] = 101325.0
    altitude_asl_m: float = 0.0
    rain_mm_h: Annotated[float, Field(ge=0.0)] = 0.0
    relative_humidity: Annotated[float, Field(ge=0.0, le=1.0)] = 0.0
    snow_water_equivalent_mm_h: Annotated[float, Field(ge=0.0)] = 0.0
    icing_requested: bool = False
    wind_world_m_s: Vector3 = (0.0, 0.0, 0.0)
    turbulence_pct: Annotated[float, Field(ge=0.0, le=100.0)] = 10.0
    terrain_asset_id: str | None = None


class PowertrainSelectionV2(DocV2Model):
    hardware_catalog_idx: int = Field(default=0, ge=0, le=32)
    active_propulsion_part_id: str = "motor_mn3508_kv380"
    active_battery_part_id: str = "bat_6s_10000_hv"
    motor_cooling_grade: int = Field(default=1, ge=0, le=2)
    alt_prop_mode: int = Field(default=0, ge=0, le=4)
    toroidal_prop_enabled: bool = False
    use_bench_calibration: bool = False
    cal_measured_mass_kg: Annotated[float, Field(ge=0.0)] = 0.0
    cal_measured_max_thrust_n: Annotated[float, Field(ge=0.0)] = 0.0
    cal_measured_r0_ohm: Annotated[float, Field(ge=0.0)] = 0.0
    cal_measured_hover_a: Annotated[float, Field(ge=0.0)] = 0.0


class DisciplineParamsV2(DocV2Model):
    mfg_tolerance_pct: float = 5.0
    float_beam_m: float = 0.14
    float_deadrise_rad: float = math.radians(18.0)
    water_chop_m: float = 0.04
    jet_throttle_pct: float = 85.0
    intake_area_m2: float = 0.0032
    nozzle_area_ratio: float = 1.15
    cable_length_m: float = 1.20
    payload_released: bool = False
    transition_pitch_rad: float = math.radians(70.0)
    duct_area_ratio: float = 1.0
    rf_distance_km: float = 2.5
    stealth_shaping: bool = False
    heli_descent_m_s: float = 0.0
    vortex_generators: bool = False
    use_stealth_ram: bool = True
    ram_thickness_m: float = 0.0018
    lightning_ka: float = 200.0
    orbit_target_alt_m: float = 35786000.0
    hyd_pressure_pa: float = 20700000.0
    redundant_fcc_channels: int = Field(default=3, ge=1, le=8)
    initial_crack_m: float = 0.0012
    ehd_voltage_v: float = 32000.0
    ehd_gap_m: float = 0.025
    cyclorotor_rpm: float = 1650.0
    rocket_stage1_prop_kg: float = 18500.0
    rocket_stage2_prop_kg: float = 4200.0
    rocket_isp1_s: float = 295.0
    rocket_thrust_n: float = 340000.0
    rocket_nose_radius_m: float = 0.85
    reentry_speed_m_s: float = 7650.0
    reentry_alt_m: float = 68000.0
    jet_afterburner: bool = False
    jet_ramjet: bool = False
    rocket_saturn_v_preset: bool = False
    afc_enabled: bool = False
    afc_slots: int = 14
    afc_bleed_pct: float = 4.6
    afc_backup_flaps_locked: bool = True
    inventor_preset_idx: int = 0
    human_scale_mode: int = 0
    brs_canopy_area_m2: float = 105.0
    brs_deploy_alt_m: float = 80.0
    seat_stroke_m: float = 0.28
    flap_freq_hz: float = 40.0
    stroke_amp_rad: float = math.radians(78.0)
    morph_tuck_pct: float = 0.0
    wing_asymmetry_diff: float = 0.0
    tail_spread_pct: float = 70.0
    tail_tilt_rad: float = math.radians(5.0)
    structural_material_id: str | None = Field(default=None, min_length=1)
    structural_youngs_modulus_pa: float | None = Field(default=None, gt=0.0)
    structural_yield_mpa: float | None = Field(default=None, gt=0.0)


class WorkplaneV2(DocV2Model):
    kind: str = "XY"
    picked_face_id: int = -1
    face_topo_id: str = ""
    origin_m: Vector3 = (0.0, 0.0, 0.0)
    normal: Vector3 = (0.0, 0.0, 1.0)
    u_axis: Vector3 = (1.0, 0.0, 0.0)
    v_axis: Vector3 = (0.0, 1.0, 0.0)


class FreeformEntityV2(DocV2Model):
    id: str
    kind: str = "line"
    construction: bool = False
    closed: bool = True
    p0: list[float] | None = None
    p1: list[float] | None = None
    center: list[float] | None = None
    radius: float | None = None
    start_deg: float | None = None
    end_deg: float | None = None
    slot_width: float | None = None
    sides: int | None = None
    points: list[float] | None = None


class FreeformConstraintV2(DocV2Model):
    kind: str = "length"
    a: str = ""
    b: str = ""
    axis: str = ""
    pt_a: int = 0
    pt_b: int = 0
    value: float = 0.05
    target_xy: list[float] = Field(default_factory=lambda: [0.0, 0.0])


class FreeformSketchV2(DocV2Model):
    name: str = "BaseSketch"
    workplane: WorkplaneV2 = Field(default_factory=WorkplaneV2)
    entities: list[FreeformEntityV2] = Field(default_factory=list)
    constraints: list[FreeformConstraintV2] = Field(default_factory=list)


class FreeformFeatureV2(DocV2Model):
    op: str = "extrude_boss"
    suppressed: bool = False
    symmetric: bool = False
    depth_m: float = 0.030
    angle_rad: float = 2.0 * math.pi
    radius_m: float = 0.002
    loft_offset_m: float = 0.060
    loft_scale: float = 0.55
    k_factor: float = 0.44
    flange_length_m: float = 0.025
    plane: str = "YZ"
    count: int = Field(default=3, ge=1)
    step_m: Vector3 = (0.05, 0.0, 0.0)
    target_indices: list[int] = Field(default_factory=list)
    sketch: FreeformSketchV2 | None = None


class CustomPartV2(DocV2Model):
    part_name: str = "Custom Motor Arm"
    sketch_kind: str = "rounded_plate"
    width_m: Annotated[float, Field(gt=0.0)] = 0.048
    length_m: Annotated[float, Field(gt=0.0)] = 0.240
    thickness_m: Annotated[float, Field(gt=0.0)] = 0.012
    hole_radius_m: Annotated[float, Field(ge=0.0)] = 0.008
    revolve_360: bool = False
    circular_pattern_count: int = Field(default=1, ge=1, le=64)
    material_name: str = "Carbon Fiber CFRP"
    density_kg_m3: Annotated[float, Field(gt=0.0)] = 1580.0
    density_override_source: str | None = Field(default=None, min_length=1, exclude_if=lambda v: v is None)
    freeform_mode: bool = False
    picked_face_id: int = -1
    active_workplane: WorkplaneV2 = Field(default_factory=WorkplaneV2)
    freeform_sketch: FreeformSketchV2 = Field(default_factory=FreeformSketchV2)
    freeform_features: list[FreeformFeatureV2] = Field(default_factory=list)
    attach_custom_part: bool = False


class PartDefinitionV2(DocV2Model):
    part_def_id: str = Field(min_length=1)
    catalog_id: str = ""
    name: str = "Standard Part"
    category: str = "Motors"
    shape: str = "motor_can"
    mass_kg: Annotated[float, Field(ge=0.0)] = 0.01
    od_m: Annotated[float, Field(ge=0.0)] = 0.020
    id_m: Annotated[float, Field(ge=0.0)] = 0.005
    length_m: Annotated[float, Field(ge=0.0)] = 0.020
    width_m: Annotated[float, Field(ge=0.0)] = 0.020
    height_m: Annotated[float, Field(ge=0.0)] = 0.010
    blades: int = Field(default=2, ge=0)
    pitch_rad: float = math.radians(15.0)
    provenance: str = "UNVERIFIED_ESTIMATE"
    geometry_asset_id: str | None = None


class AssemblyInstanceV2(DocV2Model):
    instance_id: str = Field(min_length=1)
    part_def_id: str = Field(min_length=1)
    name: str = "Part Instance"
    parent_instance_id: str | None = None
    attached_body_id: str = "chassis"
    position_m: Vector3 = (0.0, 0.0, 0.0)
    orientation_wxyz: QuaternionWXYZ = (1.0, 0.0, 0.0, 0.0)

    @field_validator("orientation_wxyz")
    @classmethod
    def check_quat(cls, v: QuaternionWXYZ) -> QuaternionWXYZ:
        return _check_unit_quat(v)


class RigidBodyNodeV2(DocV2Model):
    id: str = Field(min_length=1)
    name: str = "Body"
    mass_kg: Annotated[float, Field(ge=0.0)] = 0.25
    half_extents_m: tuple[float, float, float] = (0.05, 0.05, 0.02)
    grounded: bool = False
    collision_enabled: bool = True
    subassembly_id: str = "root"
    parent_body_id: str | None = None
    local_quat_wxyz: QuaternionWXYZ = (1.0, 0.0, 0.0, 0.0)

    @field_validator("local_quat_wxyz")
    @classmethod
    def check_quat(cls, v: QuaternionWXYZ) -> QuaternionWXYZ:
        return _check_unit_quat(v)


class MechanicalMateV2(DocV2Model):
    id: str = Field(min_length=1)
    kind: str = "revolute"
    parent_body: str = Field(min_length=1)
    child_body: str = Field(min_length=1)
    anchor_parent_m: Vector3 = (0.0, 0.0, 0.0)
    anchor_child_m: Vector3 = (0.0, 0.0, 0.0)
    axis_local: Vector3 = (0.0, 0.0, 1.0)
    drive_value: float = 0.0
    secondary_value: float = 0.0
    limit_min: float = -180.0
    limit_max: float = 180.0
    enforce_limits: bool = True
    gear_ratio: float = 1.0
    pitch_radius_m: float = 0.02
    coupled_mate_id: str = ""
    load_capacity_n: float = 475.0
    suppressed: bool = False


class ElectricalConnectionV2(DocV2Model):
    id: str = Field(min_length=1)
    source_node: str = Field(min_length=1)
    target_node: str = Field(min_length=1)
    wire_awg: int = Field(default=12, ge=2, le=30)
    length_m: Annotated[float, Field(ge=0.0)] = 0.25
    net_name: str = "DC_BUS"


class AssemblyV2(DocV2Model):
    part_definitions: list[PartDefinitionV2] = Field(default_factory=list)
    instances: list[AssemblyInstanceV2] = Field(default_factory=list)
    bodies: list[RigidBodyNodeV2] = Field(default_factory=list)
    mechanical_mates: list[MechanicalMateV2] = Field(default_factory=list)
    electrical_connections: list[ElectricalConnectionV2] = Field(default_factory=list)

    @model_validator(mode="after")
    def validate_graphs(self) -> "AssemblyV2":
        def_ids = {d.part_def_id for d in self.part_definitions}
        if len(def_ids) != len(self.part_definitions):
            raise ValueError("Duplicate part_def_id in assembly.part_definitions")

        inst_map: dict[str, AssemblyInstanceV2] = {}
        for inst in self.instances:
            if inst.instance_id in inst_map:
                raise ValueError(f"Duplicate instance_id '{inst.instance_id}'")
            if inst.part_def_id not in def_ids:
                raise ValueError(f"Instance '{inst.instance_id}' references missing part_def_id '{inst.part_def_id}'")
            inst_map[inst.instance_id] = inst

        for inst in self.instances:
            seen: set[str] = {inst.instance_id}
            cur = inst.parent_instance_id
            while cur is not None:
                if cur not in inst_map:
                    raise ValueError(f"Instance '{inst.instance_id}' references missing parent_instance_id '{cur}'")
                if cur in seen:
                    raise ValueError(f"Containment cycle detected in assembly.instances involving '{cur}'")
                seen.add(cur)
                cur = inst_map[cur].parent_instance_id

        body_map: dict[str, RigidBodyNodeV2] = {}
        for b in self.bodies:
            if b.id in body_map:
                raise ValueError(f"Duplicate rigid body id '{b.id}'")
            body_map[b.id] = b

        for b in self.bodies:
            seen_b: set[str] = {b.id}
            cur_b = b.parent_body_id
            while cur_b is not None:
                if cur_b not in body_map:
                    raise ValueError(f"Body '{b.id}' references missing parent_body_id '{cur_b}'")
                if cur_b in seen_b:
                    raise ValueError(f"Containment cycle detected in assembly.bodies involving '{cur_b}'")
                seen_b.add(cur_b)
                cur_b = body_map[cur_b].parent_body_id

        for m in self.mechanical_mates:
            if m.parent_body == m.child_body:
                raise ValueError(f"Self-mate forbidden on mate '{m.id}' ('{m.parent_body}')")
            if body_map:
                if m.parent_body not in body_map or m.child_body not in body_map:
                    raise ValueError(f"Mate '{m.id}' references missing rigid body")

        return self


class CompositePlyV2(DocV2Model):
    material: str = "T700_EPOXY_UD"
    angle_rad: float = 0.0
    thickness_m: Annotated[float, Field(gt=0.0)] = 0.00015


class CompositeLayupV2(DocV2Model):
    plies: list[CompositePlyV2] = Field(default_factory=lambda: [
        CompositePlyV2(material="T700_EPOXY_UD", angle_rad=0.0, thickness_m=0.00015),
        CompositePlyV2(material="T700_EPOXY_UD", angle_rad=math.radians(45.0), thickness_m=0.00015),
        CompositePlyV2(material="T700_EPOXY_UD", angle_rad=math.radians(-45.0), thickness_m=0.00015),
        CompositePlyV2(material="T700_EPOXY_UD", angle_rad=math.radians(90.0), thickness_m=0.00015),
        CompositePlyV2(material="T700_EPOXY_UD", angle_rad=math.radians(90.0), thickness_m=0.00015),
        CompositePlyV2(material="T700_EPOXY_UD", angle_rad=math.radians(-45.0), thickness_m=0.00015),
        CompositePlyV2(material="T700_EPOXY_UD", angle_rad=math.radians(45.0), thickness_m=0.00015),
        CompositePlyV2(material="T700_EPOXY_UD", angle_rad=0.0, thickness_m=0.00015),
    ])


class BoundaryConditionsV2(DocV2Model):
    conformal_mesh_tier: int = Field(default=1, ge=0, le=2)
    fea_fixed_face_ids: list[int] = Field(default_factory=list)
    fea_loaded_face_ids: list[int] = Field(default_factory=list)
    cfd_inlet_face_ids: list[int] = Field(default_factory=list)
    cfd_outlet_face_ids: list[int] = Field(default_factory=list)

    @field_validator("fea_fixed_face_ids", "fea_loaded_face_ids", "cfd_inlet_face_ids", "cfd_outlet_face_ids")
    @classmethod
    def check_nonneg_ids(cls, vals: list[int]) -> list[int]:
        for x in vals:
            if x < 0:
                raise ValueError("Boundary condition face IDs must be >= 0")
        return vals


class SolverConfigV2(DocV2Model):
    viscous_cfd_closure: int = Field(default=1, ge=0, le=3)
    viscous_cfd_res: int = Field(default=1, ge=0, le=2)
    viscous_cfd_max_iters: int = Field(default=420, ge=1, le=100000)
    viscous_cfd_cont_tol: Annotated[float, Field(gt=0.0)] = 5e-4
    viscous_cfd_mom_tol: Annotated[float, Field(gt=0.0)] = 1e-3
    wall_heat_flux_w_m2: float = 0.0
    cfd_turbulence_intensity_pct: Annotated[float, Field(ge=0.0)] = 1.5
    cfd_wall_roughness_m: Annotated[float, Field(ge=0.0)] = 0.0
    cfd_outlet_gauge_pa: float = 0.0
    cfd_include_rotors: bool = True
    nonlinear_fea_mode: int = Field(default=2, ge=0, le=3)
    fea_load_factor_g: float = 4.5
    bird_velocity_m_s: Annotated[float, Field(ge=0.0)] = 45.0
    bird_mass_kg: Annotated[float, Field(ge=0.0)] = 0.45


class ControlNodeV2(DocV2Model):
    id: int = Field(ge=0)
    block_id: str = Field(min_length=1)
    kind: str = Field(min_length=1)
    x: float = 40.0
    y: float = 80.0
    p0: float = 1.0
    p1: float = 0.0
    p2: float = 0.0
    in0: int = -1
    in1: int = -1
    in2: int = -1
    in3: int = -1


class ControlGraphV2(DocV2Model):
    output_node_id: int = 10
    nodes: list[ControlNodeV2] = Field(default_factory=list)

    @model_validator(mode="after")
    def validate_unique_ids(self) -> "ControlGraphV2":
        seen: set[int] = set()
        for n in self.nodes:
            if n.id in seen:
                raise ValueError(f"Duplicate control graph node id {n.id}")
            seen.add(n.id)
        return self


class GeometrySectionV2(DocV2Model):
    assets: list[GeometryAsset] = Field(default_factory=list)
    legacy_parts: list[dict[str, Any]] = Field(default_factory=list)
    legacy_rotors: list[dict[str, Any]] = Field(default_factory=list)


class ExperimentRecordV2(DocV2Model):
    scenario: str = "hover-ideal"
    backend_id: str = "lab_core"
    seed: int = Field(default=0, ge=0)
    parameters: dict[str, Any] = Field(default_factory=dict)


class EvidenceRecordV2(DocV2Model):
    evidence_id: str = Field(default_factory=new_uuid4)
    status: Literal["CURRENT", "STALE", "FAILED", "INCONCLUSIVE"] = "CURRENT"
    qualification_state: Literal["DEVELOPMENT", "QUALIFIED", "SYNTHETIC", "UNVERIFIED"] = "DEVELOPMENT"
    solver_id: str = "lab_core"
    document_revision: int = Field(default=1, ge=1)
    revision_id: str = ""
    engineering_input_sha256: str = ""
    summary: str = ""
    metrics: dict[str, Any] = Field(default_factory=dict)
    artifacts: list[str] = Field(default_factory=list)


class SectionCutV2(DocV2Model):
    enabled: bool = False
    axis: int = Field(default=1, ge=0, le=2)
    offset_m: float = 0.0
    flip: bool = False


AppearanceChannel = Annotated[float, Field(ge=0.0, le=1.0, strict=True)]


class CustomPartAppearanceV2(DocV2Model):
    """Display-only PBR material authored by the native workbench."""

    preset_id: str
    base_color_srgb: tuple[AppearanceChannel, AppearanceChannel, AppearanceChannel]
    metalness: AppearanceChannel
    roughness: AppearanceChannel
    f0: AppearanceChannel
    opacity: AppearanceChannel


class PresentationPreferencesV2(DocV2Model):
    unit_system: Literal["MetricSI", "AviationImperial"] = "MetricSI"
    nav_preset: Literal["Standard", "Fusion360", "SolidWorks", "Blender", "SiemensNX"] = "Standard"
    shading_mode: int = 0
    viewport_layout: int = 0
    camera_yaw_rad: float = 0.65
    camera_pitch_rad: float = 0.42
    camera_distance_m: float = 1.65
    camera_target_m: Vector3 = (0.0, 0.0, 0.0)
    section_cut: SectionCutV2 = Field(default_factory=SectionCutV2)
    explode_factor: float = 0.0
    spin_phase_rad: float = 0.0
    show_rc_hud: bool = False
    use_usb_joystick: bool = False
    show_streamlines: bool = True
    show_engineering_suites: bool = False
    suites_active_tab: int = -1
    show_pfd_hud: bool = False
    show_cfd_isosurface: bool = False
    show_class_a_gordon: bool = False
    show_mate_gizmos: bool = False
    animate_mates: bool = False
    animate_flapping: bool = False
    open_unified_workflow: bool = False
    open_node_editor: bool = False
    open_drawing_sheet: bool = False
    open_variables_window: bool = False
    open_python_console: bool = False
    open_tutorial_gallery: bool = False
    open_polar_convergence: bool = False
    open_peer_sharing: bool = False
    no_python_mode: bool = False
    pdm_user: str = "lead_eng"
    pdm_status_line: str = "Vault idle (Rev A IN_WORK)"
    pick_face_action: int = 0
    custom_part_appearance: CustomPartAppearanceV2 | None = Field(default=None, exclude_if=lambda v: v is None)


_DEFAULT_WORKPLANE_DICT = WorkplaneV2().model_dump(mode="json")


class EngineeringDocumentV2(DocV2Model):
    schema_id: Literal["aeroforge.engineering_document.v2"] = DOCUMENT_V2_SCHEMA_ID
    document_version: Literal["2.0"] = DOCUMENT_V2_VERSION
    conventions: ConventionsV2 = Field(default_factory=ConventionsV2)
    metadata: DocumentMetadataV2 = Field(default_factory=DocumentMetadataV2)
    classification: ClassificationV2 = Field(default_factory=ClassificationV2)
    vehicle_params: VehicleParamsV2 = Field(default_factory=VehicleParamsV2)
    environment: EnvironmentV2 = Field(default_factory=EnvironmentV2)
    powertrain_selection: PowertrainSelectionV2 = Field(default_factory=PowertrainSelectionV2)
    discipline_params: DisciplineParamsV2 = Field(default_factory=DisciplineParamsV2)
    part_studio: CustomPartV2 = Field(default_factory=CustomPartV2)
    assembly: AssemblyV2 = Field(default_factory=AssemblyV2)
    composite_layup: CompositeLayupV2 = Field(default_factory=CompositeLayupV2)
    boundary_conditions: BoundaryConditionsV2 = Field(default_factory=BoundaryConditionsV2)
    solver_config: SolverConfigV2 = Field(default_factory=SolverConfigV2)
    control_graph: ControlGraphV2 = Field(default_factory=ControlGraphV2)
    geometry: GeometrySectionV2 = Field(default_factory=GeometrySectionV2)
    experiment: ExperimentRecordV2 = Field(default_factory=ExperimentRecordV2)
    evidence_records: list[EvidenceRecordV2] = Field(default_factory=list)
    presentation_preferences: PresentationPreferencesV2 = Field(default_factory=PresentationPreferencesV2)

    def engineering_input_payload(self, *, legacy_null_materials: bool = False) -> dict[str, Any]:
        """Authoritative engineering payload hashed for dependency invalidation.
        Excludes presentation_preferences, evidence_records, and mutable revision timestamps.
        """
        full = self.model_dump(mode="json")
        ps = dict(full["part_studio"])
        if ps.get("active_workplane") == _DEFAULT_WORKPLANE_DICT:
            ps.pop("active_workplane", None)
        discipline = full["discipline_params"]
        if not legacy_null_materials:
            for key in ("structural_material_id", "structural_youngs_modulus_pa", "structural_yield_mpa"):
                if discipline[key] is None:
                    del discipline[key]
        return {
            "schema_id": full["schema_id"],
            "document_version": full["document_version"],
            "conventions": full["conventions"],
            "classification": full["classification"],
            "vehicle_params": full["vehicle_params"],
            "environment": full["environment"],
            "powertrain_selection": full["powertrain_selection"],
            "discipline_params": discipline,
            "part_studio": ps,
            "assembly": full["assembly"],
            "composite_layup": full["composite_layup"],
            "boundary_conditions": full["boundary_conditions"],
            "solver_config": full["solver_config"],
            "control_graph": full["control_graph"],
            "geometry": full["geometry"],
            "experiment": full["experiment"],
        }

    def engineering_input_sha256(self) -> str:
        return sha256(jcs_canonical_bytes(self.engineering_input_payload())).hexdigest()

    def legacy_null_materials_sha256(self) -> str:
        """Engineering digest used by earlier Python documents with unset overrides."""
        return sha256(jcs_canonical_bytes(self.engineering_input_payload(legacy_null_materials=True))).hexdigest()

    def canonical_bytes(self) -> bytes:
        return jcs_canonical_bytes(self.model_dump(mode="json"))

    def fingerprint(self) -> str:
        return sha256(self.canonical_bytes()).hexdigest()

    def reconcile_evidence_staleness(self) -> "EngineeringDocumentV2":
        current = [ev for ev in self.evidence_records if ev.status == "CURRENT"]
        if not current:
            return self
        accepted_hashes = {self.engineering_input_sha256(), self.legacy_null_materials_sha256()}
        for ev in current:
            if ev.engineering_input_sha256 not in accepted_hashes:
                ev.status = "STALE"
        return self

    def bump_revision(self, reason: str | None = None) -> "EngineeringDocumentV2":
        self.metadata.parent_revision_id = self.metadata.revision_id
        self.metadata.revision_id = new_uuid4()
        self.metadata.document_revision += 1
        self.metadata.updated_utc = datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ")
        self.reconcile_evidence_staleness()
        if reason:
            self.metadata.legacy_migrated_items = list(self.metadata.legacy_migrated_items)
        return self


def fork_document(doc: EngineeringDocumentV2, new_name: str | None = None) -> EngineeringDocumentV2:
    cloned = EngineeringDocumentV2.model_validate(doc.model_dump(mode="json"))
    cloned.metadata.forked_from_project_id = doc.metadata.project_id
    cloned.metadata.forked_from_revision_id = doc.metadata.revision_id
    cloned.metadata.project_id = new_uuid4()
    cloned.metadata.parent_revision_id = None
    cloned.metadata.revision_id = new_uuid4()
    cloned.metadata.document_revision = 1
    if new_name:
        cloned.metadata.name = new_name
    else:
        cloned.metadata.name = f"{doc.metadata.name} (Fork)"
    now = datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ")
    cloned.metadata.created_utc = now
    cloned.metadata.updated_utc = now
    return cloned


def migrate_v1_to_v2(proj: EngineeringProject | dict[str, Any]) -> EngineeringDocumentV2:
    p = proj if isinstance(proj, EngineeringProject) else EngineeringProject.model_validate(proj)
    fam_slug, tmpl, bench, native_enum = LEGACY_SLUG_TO_CLASSIFICATION.get(
        p.aircraft_family, ("multirotor", None, None, 0)
    )
    if "200" in p.name and "benchmark" in p.name.lower() and bench is None:
        bench = "benchmark_200"

    notes: list[str] = ["Migrated from document_version=1.0 (EngineeringProject)"]
    defs_by_id: dict[str, PartDefinitionV2] = {}
    instances: list[AssemblyInstanceV2] = []
    legacy_parts: list[dict[str, Any]] = []
    legacy_rotors: list[dict[str, Any]] = []
    rotor_count = 4
    arm_length = 0.30

    if p.vehicle.format == "assembly_1":
        for idx, node in enumerate(p.vehicle.nodes):
            comp_ref = node.component_reference or node.geometry_asset_id or f"part_def_{idx}"
            if comp_ref not in defs_by_id:
                defs_by_id[comp_ref] = PartDefinitionV2(
                    part_def_id=comp_ref,
                    catalog_id=comp_ref,
                    name=node.name,
                    category="AssemblyComponent",
                    geometry_asset_id=node.geometry_asset_id,
                )
            instances.append(AssemblyInstanceV2(
                instance_id=node.id,
                part_def_id=comp_ref,
                name=node.name,
                parent_instance_id=node.parent_id,
                position_m=node.position_m,
                orientation_wxyz=node.orientation_wxyz,
            ))
    else:
        snap = p.vehicle.snapshot
        legacy_parts = [pt.model_dump(mode="json") for pt in snap.parts]
        legacy_rotors = [rt.model_dump(mode="json") for rt in snap.rotors]
        if legacy_rotors:
            rotor_count = max(1, len(legacy_rotors))
            arm_length = max(
                0.05,
                max((math.hypot(r["position_m"][0], r["position_m"][1]) for r in legacy_rotors), default=0.30),
            )

    pid_str = str(p.id).lower()
    is_v5 = False
    try:
        is_v5 = (p.id.version == 5) if hasattr(p.id, "version") else (uuid.UUID(pid_str).version == 5)
    except ValueError:
        is_v5 = False

    doc = EngineeringDocumentV2(
        metadata=DocumentMetadataV2(
            project_id=pid_str,
            name=p.name,
            migrated_from_version="1.0",
            legacy_uuid5_migrated=is_v5,
            legacy_migrated_items=notes,
        ),
        classification=ClassificationV2(
            vehicle_family=fam_slug,  # type: ignore[arg-type]
            design_template=tmpl,
            benchmark_preset=bench,
            native_family_enum=native_enum,
        ),
        vehicle_params=VehicleParamsV2(
            rotor_count=rotor_count,
            arm_length_m=arm_length,
        ),
        environment=EnvironmentV2(
            ambient_temperature_k=p.environment.temperature_k,
            pressure_pa=p.environment.pressure_pa,
            rain_mm_h=p.environment.rain_mm_h,
            relative_humidity=p.environment.relative_humidity,
            snow_water_equivalent_mm_h=p.environment.snow_water_equivalent_mm_h,
            icing_requested=p.environment.icing_requested,
            wind_world_m_s=p.environment.wind_world_m_s,
            terrain_asset_id=p.environment.terrain_asset_id,
        ),
        assembly=AssemblyV2(
            part_definitions=list(defs_by_id.values()),
            instances=instances,
        ),
        geometry=GeometrySectionV2(
            assets=list(p.assets),
            legacy_parts=legacy_parts,
            legacy_rotors=legacy_rotors,
        ),
        experiment=ExperimentRecordV2(
            scenario=p.experiment.scenario,
            backend_id=p.experiment.backend_id,
            seed=p.experiment.seed,
            parameters=dict(p.experiment.parameters),
        ),
    )
    return doc


def _euler_deg_to_quat_wxyz(roll_deg: float, pitch_deg: float, yaw_deg: float) -> tuple[float, float, float, float]:
    rx = 0.5 * math.radians(roll_deg)
    ry = 0.5 * math.radians(pitch_deg)
    rz = 0.5 * math.radians(yaw_deg)
    cx, sx = math.cos(rx), math.sin(rx)
    cy, sy = math.cos(ry), math.sin(ry)
    cz, sz = math.cos(rz), math.sin(rz)
    return (
        cx * cy * cz + sx * sy * sz,
        sx * cy * cz - cx * sy * sz,
        cx * sy * cz + sx * cy * sz,
        cx * cy * sz - sx * sy * cz,
    )


def migrate_native_flat_to_v2(raw: dict[str, Any]) -> EngineeringDocumentV2:
    fam_str = str(raw.get("aircraft_family", "multirotor"))
    fam_slug, tmpl, bench, native_enum = LEGACY_SLUG_TO_CLASSIFICATION.get(
        fam_str, ("multirotor", None, None, 0)
    )
    notes = ["Migrated from legacy native-flat JSON payload"]
    vp = VehicleParamsV2(
        rotor_count=int(raw.get("n_rotors", raw.get("rotor_count", 4))),
        arm_length_m=float(raw.get("arm_length_m", 0.300)),
        frame_width_m=float(raw.get("frame_width_m", 0.145)),
        hub_height_m=float(raw.get("hub_height_m", 0.048)),
        prop_diameter_m=float(raw.get("prop_diameter_m", 0.381)),
        prop_pitch_rad=math.radians(float(raw.get("prop_pitch_deg", 16.0))),
        prop_blades=int(raw.get("prop_blades", 2)),
        vtol_tilt_rad=math.radians(float(raw.get("vtol_tilt_deg", 0.0))),
        wingspan_m=float(raw.get("wingspan_m", 1.65)),
        root_chord_m=float(raw.get("root_chord_m", 0.28)),
        tip_chord_m=float(raw.get("tip_chord_m", 0.16)),
        sweep_rad=math.radians(float(raw.get("sweep_deg", 12.0))),
        dihedral_rad=math.radians(float(raw.get("dihedral_deg", 4.5))),
        twist_tip_rad=math.radians(float(raw.get("twist_tip_deg", -2.5))),
        airfoil_code=str(raw.get("airfoil_code", "2412")),
        fuselage_length_m=float(raw.get("fuselage_length_m", 1.12)),
        fuselage_radius_m=float(raw.get("fuselage_radius_m", 0.085)),
        main_rotor_diameter_m=float(raw.get("main_rotor_diameter_m", 1.48)),
        tail_boom_length_m=float(raw.get("tail_boom_length_m", 0.88)),
        frame_mass_kg=float(raw.get("frame_mass_kg", 1.20)),
        motor_mass_kg=float(raw.get("motor_mass_kg", 0.103)),
        battery_mass_kg=float(raw.get("battery_mass_kg", 1.55)),
        payload_mass_kg=float(raw.get("payload_mass_kg", 0.35)),
        fuel_mass_kg=float(raw.get("fuel_mass_kg", 0.85)),
        cargo_mass_kg=float(raw.get("cargo_mass_kg", 1.80)),
        pilot_mass_kg=float(raw.get("pilot_mass_kg", 60.0)),
        battery_capacity_ah=float(raw.get("battery_capacity_ah", 10.0)),
        battery_r0_ohm=float(raw.get("battery_r0_ohm", 0.025)),
        battery_cells_s=int(raw.get("battery_cells_s", 6)),
        rotor_rpm=float(raw.get("rotor_rpm", 4800.0)),
        alpha_rad=math.radians(float(raw.get("alpha_deg", 5.5))),
        airspeed_m_s=float(raw.get("airspeed_m_s", 18.0)),
        wing_tc_ratio=float(raw.get("wing_tc_ratio", 0.09)),
        screw_size_idx=int(raw.get("screw_size_idx", 2)),
        titanium_screws=bool(raw.get("titanium_screws", False)),
        wire_awg=int(raw.get("wire_awg", 12)),
    )
    env = EnvironmentV2(
        ambient_temperature_k=float(raw.get("oat_c", 25.0)) + 273.15,
        altitude_asl_m=float(raw.get("altitude_asl_m", 0.0)),
        rain_mm_h=float(raw.get("rain_mm_h", 0.0)),
        wind_world_m_s=(float(raw.get("wind_x_m_s", 0.0)), float(raw.get("wind_y_m_s", 0.0)), 0.0),
        turbulence_pct=float(raw.get("turbulence_pct", 10.0)),
    )
    lib_pay = raw.get("library_mates_payload") or {}
    defs_by_id: dict[str, PartDefinitionV2] = {}
    instances: list[AssemblyInstanceV2] = []
    for p in lib_pay.get("inserted_parts", []):
        cat_id = str(p.get("catalog_id") or p.get("instance_id") or "part")
        if cat_id not in defs_by_id:
            defs_by_id[cat_id] = PartDefinitionV2(
                part_def_id=cat_id,
                catalog_id=str(p.get("catalog_id", "")),
                name=str(p.get("name", "Standard Part")),
                category=str(p.get("category", "Motors")),
                shape=str(p.get("shape", "motor_can")),
                mass_kg=float(p.get("mass_kg", 0.01)),
                od_m=float(p.get("od_mm", 20.0)) * 1e-3,
                id_m=float(p.get("id_mm", 5.0)) * 1e-3,
                length_m=float(p.get("length_mm", 20.0)) * 1e-3,
                width_m=float(p.get("width_mm", 20.0)) * 1e-3,
                height_m=float(p.get("height_mm", 10.0)) * 1e-3,
                blades=int(p.get("blades", 2)),
                pitch_rad=math.radians(float(p.get("pitch_deg", 15.0))),
                provenance=str(p.get("provenance", "UNVERIFIED_ESTIMATE")),
            )
        rot = p.get("rot_deg", [0.0, 0.0, 0.0])
        pos = p.get("pos_m", [0.0, 0.0, 0.0])
        instances.append(AssemblyInstanceV2(
            instance_id=str(p.get("instance_id", f"inst_{len(instances)}")),
            part_def_id=cat_id,
            name=str(p.get("name", "Part Instance")),
            attached_body_id=str(p.get("attached_body_id", "chassis")),
            position_m=(float(pos[0]), float(pos[1]), float(pos[2])),
            orientation_wxyz=_euler_deg_to_quat_wxyz(float(rot[0]), float(rot[1]), float(rot[2])),
        ))
    bodies = [
        RigidBodyNodeV2(
            id=str(b["id"]),
            name=str(b.get("name", b["id"])),
            mass_kg=float(b.get("mass_kg", 0.25)),
            half_extents_m=tuple(float(v) for v in b.get("half_extents_m", [0.05, 0.05, 0.02])),  # type: ignore[arg-type]
            grounded=bool(b.get("grounded", False)),
            collision_enabled=bool(b.get("collision_enabled", True)),
            subassembly_id=str(b.get("subassembly_id", "root")),
        )
        for b in lib_pay.get("mate_bodies", [])
    ]
    mates = [
        MechanicalMateV2(
            id=str(m["id"]),
            kind=str(m.get("kind", "revolute")),
            parent_body=str(m["parent_body"]),
            child_body=str(m["child_body"]),
            anchor_parent_m=tuple(float(v) for v in m.get("anchor_parent_m", [0.0, 0.0, 0.0])),  # type: ignore[arg-type]
            anchor_child_m=tuple(float(v) for v in m.get("anchor_child_m", [0.0, 0.0, 0.0])),  # type: ignore[arg-type]
            axis_local=tuple(float(v) for v in m.get("axis_local", [0.0, 0.0, 1.0])),  # type: ignore[arg-type]
            drive_value=float(m.get("drive_value", 0.0)),
            secondary_value=float(m.get("secondary_value", 0.0)),
            limit_min=float(m.get("limit_min", -180.0)),
            limit_max=float(m.get("limit_max", 180.0)),
            enforce_limits=bool(m.get("enforce_limits", True)),
            gear_ratio=float(m.get("gear_ratio", 1.0)),
            pitch_radius_m=float(m.get("pitch_radius_m", 0.02)),
            coupled_mate_id=str(m.get("coupled_mate_id", "")),
            load_capacity_n=float(m.get("load_capacity_n", 475.0)),
            suppressed=bool(m.get("suppressed", False)),
        )
        for m in lib_pay.get("mechanical_mates", [])
    ]

    plies_raw = raw.get("composite_plies")
    plies = CompositeLayupV2()
    if isinstance(plies_raw, list) and plies_raw:
        plies = CompositeLayupV2(plies=[
            CompositePlyV2(
                material=str(pl.get("material", "T700_EPOXY_UD")),
                angle_rad=math.radians(float(pl.get("angle_deg", 0.0))),
                thickness_m=float(pl.get("thickness_mm", 0.15)) * 1e-3,
            )
            for pl in plies_raw
        ])

    ctrl_nodes_raw = raw.get("ctrl_nodes") or []
    ctrl_graph = ControlGraphV2(
        output_node_id=int(raw.get("ctrl_output_node_id", 10)),
        nodes=[ControlNodeV2.model_validate(n) for n in ctrl_nodes_raw],
    )

    ff_pay = raw.get("freeform_payload") or {}
    part_studio = CustomPartV2(
        part_name=str(raw.get("part_name", "Custom Motor Arm")),
        sketch_kind=str(raw.get("sketch_kind", "rounded_plate")),
        width_m=float(raw.get("part_width_m", 0.048)),
        length_m=float(raw.get("part_length_m", 0.240)),
        thickness_m=float(raw.get("part_thickness_m", 0.012)),
        hole_radius_m=float(raw.get("part_hole_radius_m", 0.008)),
        revolve_360=bool(raw.get("part_revolve_360", False)),
        circular_pattern_count=int(raw.get("part_circular_pattern_count", 1)),
        freeform_mode=bool(raw.get("freeform_mode", ff_pay.get("freeform_mode", False))),
        picked_face_id=int(ff_pay.get("picked_face_id", -1)),
        attach_custom_part=bool(raw.get("attach_custom_part", False)),
    )
    if "freeform_sketch" in ff_pay:
        sk = ff_pay["freeform_sketch"]
        part_studio.freeform_sketch = FreeformSketchV2(
            name=str(sk.get("name", "BaseSketch")),
            workplane=WorkplaneV2.model_validate(sk.get("workplane", {})),
            entities=[FreeformEntityV2.model_validate(e) for e in sk.get("entities", [])],
            constraints=[FreeformConstraintV2.model_validate(c) for c in sk.get("constraints", [])],
        )
    if "freeform_features" in ff_pay:
        part_studio.freeform_features = [
            FreeformFeatureV2(
                op=str(ft.get("op", "extrude_boss")),
                suppressed=bool(ft.get("suppressed", False)),
                symmetric=bool(ft.get("symmetric", False)),
                depth_m=float(ft.get("depth_m", 0.030)),
                angle_rad=math.radians(float(ft.get("angle_deg", 360.0))),
                radius_m=float(ft.get("radius_m", 0.002)),
                loft_offset_m=float(ft.get("loft_offset_m", 0.060)),
                loft_scale=float(ft.get("loft_scale", 0.55)),
                k_factor=float(ft.get("k_factor", 0.44)),
                flange_length_m=float(ft.get("flange_length_m", 0.025)),
                plane=str(ft.get("plane", "YZ")),
                count=int(ft.get("count", 3)),
                step_m=(float(ft.get("dx_m", 0.05)), float(ft.get("dy_m", 0.0)), float(ft.get("dz_m", 0.0))),
            )
            for ft in ff_pay.get("freeform_features", [])
        ]

    bcs = BoundaryConditionsV2(
        conformal_mesh_tier=int(raw.get("conformal_mesh_tier", 1)),
        fea_fixed_face_ids=[int(x) for x in raw.get("fea_fixed_face_ids", [])],
        fea_loaded_face_ids=[int(x) for x in raw.get("fea_loaded_face_ids", [])],
        cfd_inlet_face_ids=[int(x) for x in raw.get("cfd_inlet_face_ids", [])],
        cfd_outlet_face_ids=[int(x) for x in raw.get("cfd_outlet_face_ids", [])],
    )
    scfg = SolverConfigV2(
        viscous_cfd_closure=int(raw.get("viscous_cfd_closure", 1)),
        viscous_cfd_res=int(raw.get("viscous_cfd_res", 1)),
        viscous_cfd_max_iters=int(raw.get("viscous_cfd_max_iters", 420)),
        viscous_cfd_cont_tol=float(raw.get("viscous_cfd_cont_tol", 5e-4)),
        viscous_cfd_mom_tol=float(raw.get("viscous_cfd_mom_tol", 1e-3)),
        wall_heat_flux_w_m2=float(raw.get("wall_heat_flux_w_m2", 0.0)),
        cfd_turbulence_intensity_pct=float(raw.get("cfd_turbulence_intensity_pct", 1.5)),
        cfd_wall_roughness_m=float(raw.get("cfd_wall_roughness_mm", 0.0)) * 1e-3,
        cfd_outlet_gauge_pa=float(raw.get("cfd_outlet_gauge_pa", 0.0)),
        cfd_include_rotors=bool(raw.get("cfd_include_rotors", True)),
        nonlinear_fea_mode=int(raw.get("nonlinear_fea_mode", 2)),
        fea_load_factor_g=float(raw.get("fea_load_factor_g", 4.5)),
    )

    return EngineeringDocumentV2(
        metadata=DocumentMetadataV2(
            project_id=new_uuid4(),
            name=str(raw.get("name", "Migrated Native Project")),
            migrated_from_version="native-flat-1.x",
            legacy_migrated_items=notes,
        ),
        classification=ClassificationV2(
            vehicle_family=fam_slug,  # type: ignore[arg-type]
            design_template=tmpl,
            benchmark_preset=bench,
            native_family_enum=native_enum,
        ),
        vehicle_params=vp,
        environment=env,
        powertrain_selection=PowertrainSelectionV2(
            hardware_catalog_idx=int(raw.get("hardware_catalog_idx", 0)),
            active_propulsion_part_id=str(raw.get("active_propulsion_part_id", "motor_mn3508_kv380")),
            active_battery_part_id=str(raw.get("active_battery_part_id", "bat_6s_10000_hv")),
            motor_cooling_grade=int(raw.get("motor_cooling_grade", 1)),
            alt_prop_mode=int(raw.get("alt_prop_mode", 0)),
            toroidal_prop_enabled=bool(raw.get("toroidal_prop_enabled", False)),
            use_bench_calibration=bool(raw.get("use_bench_calibration", False)),
        ),
        part_studio=part_studio,
        assembly=AssemblyV2(
            part_definitions=list(defs_by_id.values()),
            instances=instances,
            bodies=bodies,
            mechanical_mates=mates,
        ),
        composite_layup=plies,
        boundary_conditions=bcs,
        solver_config=scfg,
        control_graph=ctrl_graph,
    )


def migrate_to_v2(raw_input: dict[str, Any] | str | bytes) -> EngineeringDocumentV2:
    data = strict_json_loads(raw_input) if isinstance(raw_input, (str, bytes, bytearray)) else raw_input
    if not isinstance(data, dict):
        raise ValueError("Document root must be a JSON object")
    doc_ver = data.get("document_version")
    if doc_ver == "2.0":
        return EngineeringDocumentV2.model_validate(data)
    if doc_ver == "1.0":
        return migrate_v1_to_v2(data)
    if doc_ver is not None:
        raise ValueError(f"Unsupported document_version {doc_ver!r}")
    if data.get("schema_version") == "0.1":
        from aeroforge_schemas.project import import_legacy_project
        v1 = import_legacy_project(data)
        doc = migrate_v1_to_v2(v1)
        doc.metadata.migrated_from_version = "0.1"
        doc.metadata.legacy_migrated_items.append("Migrated from schema_version=0.1 legacy multirotor snapshot")
        return doc
    if "aircraft_family" in data:
        return migrate_native_flat_to_v2(data)
    raise ValueError("Unrecognized engineering document format")


V1_SUPPORTED_FAMILIES: tuple[str, ...] = ("multirotor", "fixed_wing", "helicopter", "vtol")
V1_SUPPORTED_BACKENDS: tuple[str, ...] = ("unassigned", "legacy_python")


class LegacyExportIncompatibilityError(ValueError):
    """Raised when lossless Version 1.0 export is requested for non-representable Version 2.0 content."""

    def __init__(self, incompatibilities: list[str]) -> None:
        self.incompatibilities = list(incompatibilities)
        joined = "; ".join(self.incompatibilities)
        super().__init__(f"Version 2.0 document cannot be losslessly exported to Version 1.0: {joined}")


def check_v1_export_compatibility(doc: EngineeringDocumentV2) -> list[str]:
    """Detect Version 2.0 engineering semantics that frozen Version 1.0 cannot represent losslessly."""
    issues: list[str] = []
    fam = doc.classification.vehicle_family
    if fam not in V1_SUPPORTED_FAMILIES:
        issues.append(f"classification.vehicle_family={fam!r} (V1 supports only {V1_SUPPORTED_FAMILIES})")
    if doc.classification.design_template is not None:
        issues.append(f"classification.design_template={doc.classification.design_template!r}")
    if doc.classification.benchmark_preset is not None:
        can_infer_b200 = (
            doc.classification.benchmark_preset == "benchmark_200"
            and fam == "multirotor"
            and "200" in doc.metadata.name
            and "benchmark" in doc.metadata.name.lower()
        )
        if not can_infer_b200:
            issues.append(f"classification.benchmark_preset={doc.classification.benchmark_preset!r}")

    if doc.experiment.backend_id not in V1_SUPPORTED_BACKENDS:
        issues.append(f"experiment.backend_id={doc.experiment.backend_id!r} (V1 supports only {V1_SUPPORTED_BACKENDS})")

    if doc.assembly.bodies:
        issues.append(f"assembly.bodies ({len(doc.assembly.bodies)} rigid bodies)")
    if doc.assembly.mechanical_mates:
        issues.append(f"assembly.mechanical_mates ({len(doc.assembly.mechanical_mates)} mates)")
    if doc.assembly.electrical_connections:
        issues.append(f"assembly.electrical_connections ({len(doc.assembly.electrical_connections)} connections)")

    has_instances = bool(doc.assembly.instances)
    has_legacy = bool(doc.geometry.legacy_parts or doc.geometry.legacy_rotors)
    if has_instances and has_legacy:
        issues.append("geometry.legacy_parts/legacy_rotors combined with assembly.instances")
    if has_legacy and fam != "multirotor":
        issues.append(f"geometry.legacy_parts/legacy_rotors incompatible with V1 family {fam!r}")

    referenced_defs = {inst.part_def_id for inst in doc.assembly.instances}
    unreferenced = [d.part_def_id for d in doc.assembly.part_definitions if d.part_def_id not in referenced_defs]
    if unreferenced:
        issues.append(f"assembly.unreferenced_part_definitions ({len(unreferenced)})")
    for pd in doc.assembly.part_definitions:
        baseline_pd = PartDefinitionV2(
            part_def_id=pd.part_def_id,
            catalog_id=pd.part_def_id,
            name=pd.name,
            category=pd.category if pd.category in ("AssemblyComponent", "Motors") else "AssemblyComponent",
            geometry_asset_id=pd.geometry_asset_id,
        )
        if pd.category not in ("AssemblyComponent", "Motors") or pd.model_copy(update={"catalog_id": pd.part_def_id, "category": baseline_pd.category}) != baseline_pd:
            # Allow catalog_id == "" when it matches default PartDefinitionV2 without custom CAD scalars
            if (
                pd.mass_kg != 0.01
                or pd.od_m != 0.020
                or pd.id_m != 0.005
                or pd.length_m != 0.020
                or pd.width_m != 0.020
                or pd.height_m != 0.010
                or pd.blades != 2
                or not math.isclose(pd.pitch_rad, math.radians(15.0), abs_tol=1e-9)
                or pd.provenance != "UNVERIFIED_ESTIMATE"
                or pd.shape != "motor_can"
            ):
                issues.append(f"assembly.part_definitions[{pd.part_def_id!r}] custom physical attributes")
                break
    for inst in doc.assembly.instances:
        if inst.attached_body_id != "chassis":
            issues.append(f"assembly.instances[{inst.instance_id!r}].attached_body_id={inst.attached_body_id!r}")
            break

    if doc.composite_layup != CompositeLayupV2():
        issues.append("composite_layup")
    if doc.boundary_conditions != BoundaryConditionsV2():
        issues.append("boundary_conditions")
    if doc.solver_config != SolverConfigV2():
        issues.append("solver_config")
    if doc.control_graph != ControlGraphV2():
        issues.append("control_graph")
    if doc.part_studio != CustomPartV2():
        issues.append("part_studio")
    if doc.powertrain_selection != PowertrainSelectionV2():
        issues.append("powertrain_selection")
    if doc.discipline_params != DisciplineParamsV2():
        issues.append("discipline_params")
    if doc.evidence_records:
        issues.append(f"evidence_records ({len(doc.evidence_records)} records)")

    default_vp = VehicleParamsV2().model_dump(mode="json")
    cur_vp = doc.vehicle_params.model_dump(mode="json")
    v1_allowed_vp = {"rotor_count", "arm_length_m"} if has_legacy else set()
    changed_vp = [k for k, v in cur_vp.items() if k not in v1_allowed_vp and v != default_vp[k]]
    if changed_vp:
        issues.append(f"vehicle_params ({', '.join(changed_vp[:5])}{'...' if len(changed_vp) > 5 else ''})")

    if doc.environment.altitude_asl_m != 0.0 or doc.environment.turbulence_pct != 10.0:
        issues.append("environment.altitude_asl_m/turbulence_pct")

    return issues


def export_v2_to_v1_with_report(doc: EngineeringDocumentV2, *, allow_lossy: bool = False) -> dict[str, Any]:
    """Export to Version 1.0 EngineeringProject, returning conversion metadata without mutating doc."""
    from aeroforge_schemas.design import DroneDesign
    from aeroforge_schemas.project import AssemblyNode, AssemblyVehicle, Environment, Experiment, LegacyMultirotorVehicle

    incompatibilities = check_v1_export_compatibility(doc)
    if incompatibilities and not allow_lossy:
        raise LegacyExportIncompatibilityError(incompatibilities)

    fam_v1 = doc.classification.vehicle_family
    if fam_v1 not in V1_SUPPORTED_FAMILIES:
        # Only reachable when allow_lossy=True was explicitly authorized by caller
        fam_v1 = "fixed_wing" if fam_v1 in ("jet", "seaplane", "flying_wing", "airliner", "morphing_wing") else (
            "vtol" if fam_v1 == "tailsitter" else "multirotor"
        )

    env_v1 = Environment(
        world_frame="local_right_handed_z_up",
        temperature_k=doc.environment.ambient_temperature_k,
        pressure_pa=doc.environment.pressure_pa,
        rain_mm_h=doc.environment.rain_mm_h,
        relative_humidity=doc.environment.relative_humidity,
        snow_water_equivalent_mm_h=doc.environment.snow_water_equivalent_mm_h,
        icing_requested=doc.environment.icing_requested,
        wind_world_m_s=doc.environment.wind_world_m_s,
        terrain_asset_id=doc.environment.terrain_asset_id,
    )
    defs_by_id = {d.part_def_id: d for d in doc.assembly.part_definitions}
    if doc.assembly.instances:
        nodes = [
            AssemblyNode(
                id=i.instance_id,
                name=i.name,
                parent_id=i.parent_instance_id,
                geometry_asset_id=defs_by_id[i.part_def_id].geometry_asset_id if i.part_def_id in defs_by_id else None,
                component_reference=i.part_def_id,
                position_m=i.position_m,
                orientation_wxyz=i.orientation_wxyz,
            )
            for i in doc.assembly.instances
        ]
        vehicle: Any = AssemblyVehicle(format="assembly_1", nodes=nodes)
    elif doc.geometry.legacy_parts or doc.geometry.legacy_rotors:
        snap = DroneDesign(
            name=doc.metadata.name,
            parts=doc.geometry.legacy_parts,
            rotors=doc.geometry.legacy_rotors,
        )
        fam_v1 = "multirotor"
        vehicle = LegacyMultirotorVehicle(format="legacy_multirotor_0.1", snapshot=snap)
    else:
        vehicle = AssemblyVehicle(format="assembly_1", nodes=[])

    backend_v1 = doc.experiment.backend_id if doc.experiment.backend_id in V1_SUPPORTED_BACKENDS else "unassigned"
    proj = EngineeringProject(
        document_version="1.0",
        id=doc.metadata.project_id,
        name=doc.metadata.name,
        aircraft_family=fam_v1,  # type: ignore[arg-type]
        units="SI",
        vehicle=vehicle,
        assets=list(doc.geometry.assets),
        environment=env_v1,
        experiment=Experiment(
            scenario=doc.experiment.scenario,
            backend_id=backend_v1,  # type: ignore[arg-type]
            seed=doc.experiment.seed,
            parameters=dict(doc.experiment.parameters),
        ),
    )
    return {
        "project": proj,
        "lossy": bool(incompatibilities),
        "incompatible_properties": incompatibilities,
    }


def export_v2_to_v1(doc: EngineeringDocumentV2, *, allow_lossy: bool = False) -> EngineeringProject:
    return export_v2_to_v1_with_report(doc, allow_lossy=allow_lossy)["project"]
