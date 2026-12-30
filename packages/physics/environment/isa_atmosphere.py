"""US Standard Atmosphere 1976 (-0.5..32 km geopotential) with dry-air viscosity and optional moist-air density."""

from __future__ import annotations

from dataclasses import dataclass
import math

R_DRY_AIR = 287.05287  # J/(kg*K)
R_WATER_VAPOR = 461.495  # J/(kg*K)
GAMMA_AIR = 1.4
G0 = 9.80665
EARTH_RADIUS_ISA_M = 6356766.0
MIN_GEOPOTENTIAL_ALTITUDE_M = -500.0
MAX_GEOPOTENTIAL_ALTITUDE_M = 32000.0
SUTHERLAND_C1 = 1.458e-6
SUTHERLAND_S = 110.4


@dataclass(frozen=True)
class AtmosphereState:
    altitude_m: float
    geopotential_altitude_m: float
    altitude_reference: str
    temperature_k: float
    pressure_pa: float
    density_kg_m3: float
    speed_of_sound_m_s: float
    dynamic_viscosity_pa_s: float
    kinematic_viscosity_m2_s: float
    relative_humidity: float = 0.0
    vapor_pressure_pa: float = 0.0
    pressure_profile_note: str = "HYDROSTATIC_ISA_1976"
    speed_of_sound_model: str = "IDEAL_DRY_AIR_GAMMA_1_4"


def geometric_to_geopotential_m(geometric_alt_m: float) -> float:
    """Convert geometric MSL altitude z to standard geopotential altitude h = R_E * z / (R_E + z)."""
    if not math.isfinite(geometric_alt_m) or geometric_alt_m <= -EARTH_RADIUS_ISA_M:
        raise ValueError("geometric_alt_m must be finite and above Earth center")
    return (EARTH_RADIUS_ISA_M * geometric_alt_m) / (EARTH_RADIUS_ISA_M + geometric_alt_m)


def saturation_vapor_pressure_pa(temperature_k: float) -> float:
    """Magnus-Tetens saturation pressure over liquid water with an input guard of [-55 C, 100 C]."""
    if not math.isfinite(temperature_k) or temperature_k <= 0.0:
        raise ValueError("temperature_k must be finite and > 0 K")
    t_c = temperature_k - 273.15
    if t_c < -55.0 or t_c > 100.0:
        raise ValueError(
            f"Temperature {t_c:.2f} C outside Magnus-Tetens saturation vapor pressure applicability [-55 C, 100 C]"
        )
    return 610.78 * math.exp((17.27 * t_c) / (t_c + 237.3))


def isa_atmosphere_1976(
    altitude_m: float,
    *,
    temperature_offset_k: float = 0.0,
    relative_humidity: float = 0.0,
    altitude_kind: str = "geopotential_msl",
) -> AtmosphereState:
    """Compute SI atmosphere properties (Troposphere <= 11 km, Lower Stratosphere 11..32 km geopotential)."""
    if not math.isfinite(altitude_m):
        raise ValueError("altitude_m must be finite")
    if not math.isfinite(temperature_offset_k):
        raise ValueError("temperature_offset_k must be finite")
    if not math.isfinite(relative_humidity) or not 0.0 <= relative_humidity <= 1.0:
        raise ValueError("relative_humidity must stay in [0.0, 1.0]")

    kind_norm = str(altitude_kind).strip().lower()
    if kind_norm in ("geopotential", "geopotential_msl"):
        h = float(altitude_m)
        alt_ref = "GEOPOTENTIAL_MSL_M"
    elif kind_norm in ("geometric", "geometric_msl"):
        minimum_z = MIN_GEOPOTENTIAL_ALTITUDE_M / (1.0 - MIN_GEOPOTENTIAL_ALTITUDE_M / EARTH_RADIUS_ISA_M)
        maximum_z = MAX_GEOPOTENTIAL_ALTITUDE_M / (1.0 - MAX_GEOPOTENTIAL_ALTITUDE_M / EARTH_RADIUS_ISA_M)
        if not minimum_z <= altitude_m <= maximum_z:
            raise ValueError("Geometric altitude_m must correspond to [-500, 32000] geopotential m for ISA-1976 layers")
        h = geometric_to_geopotential_m(float(altitude_m))
        # The input is within the geometric interval. Correct any conversion roundoff at its endpoints.
        h = min(MAX_GEOPOTENTIAL_ALTITUDE_M, max(MIN_GEOPOTENTIAL_ALTITUDE_M, h))
        alt_ref = "GEOMETRIC_MSL_M_CONVERTED_TO_GEOPOTENTIAL"
    else:
        raise ValueError(
            f"Unsupported altitude_kind={altitude_kind!r}: specify 'geopotential_msl' or 'geometric_msl' "
            "(never treat raw AGL silently as MSL)."
        )

    if not MIN_GEOPOTENTIAL_ALTITUDE_M <= h <= MAX_GEOPOTENTIAL_ALTITUDE_M:
        raise ValueError("Geopotential altitude_m must lie within [-500, 32000] m for ISA-1976 layers")

    # Continuous base pressures computed from exact hydrostatic layer equations (NASA TM-X-74335)
    t0 = 288.15
    p0 = 101325.0
    lapse0 = -0.0065
    t_11 = t0 + lapse0 * 11000.0  # 216.65 K
    p_11 = p0 * ((t_11 / t0) ** (-G0 / (R_DRY_AIR * lapse0)))
    p_20 = p_11 * math.exp(-G0 * (20000.0 - 11000.0) / (R_DRY_AIR * t_11))

    if h <= 11000.0:
        t_isa = t0 + lapse0 * h
        p_pa = p0 * ((t_isa / t0) ** (-G0 / (R_DRY_AIR * lapse0)))
    elif h <= 20000.0:
        t_isa = t_11
        p_pa = p_11 * math.exp(-G0 * (h - 11000.0) / (R_DRY_AIR * t_11))
    else:
        lapse2 = 0.0010
        t_isa = t_11 + lapse2 * (h - 20000.0)
        p_pa = p_20 * ((t_isa / t_11) ** (-G0 / (R_DRY_AIR * lapse2)))

    # Validate local off-standard temperature explicitly without silent floor clamping
    t_k = t_isa + float(temperature_offset_k)
    if t_k <= 75.0 or t_k > 1200.0:
        raise ValueError(
            f"Ambient temperature {t_k:.2f} K outside ideal-gas / Sutherland atmospheric range (75 K, 1200 K]"
        )

    pv = 0.0
    if relative_humidity > 0.0:
        e_sat = saturation_vapor_pressure_pa(t_k)
        pv = float(relative_humidity) * e_sat
        if pv >= p_pa:
            raise ValueError(
                f"Water-vapor partial pressure {pv:.1f} Pa >= ambient pressure {p_pa:.1f} Pa (unsupported boiling/supersaturated state)"
            )
        rho = ((p_pa - pv) / (R_DRY_AIR * t_k)) + (pv / (R_WATER_VAPOR * t_k))
    else:
        rho = p_pa / (R_DRY_AIR * t_k)

    a = math.sqrt(GAMMA_AIR * R_DRY_AIR * t_k)
    mu = SUTHERLAND_C1 * (t_k ** 1.5) / (t_k + SUTHERLAND_S)
    nu = mu / rho
    profile_note = (
        "LOCAL_NON_HYDROSTATIC_TEMP_OFFSET_AT_STD_PRESSURE"
        if abs(temperature_offset_k) > 0.0
        else "HYDROSTATIC_ISA_1976"
    )
    sound_model = (
        "DRY_AIR_APPROXIMATION_HUMIDITY_EXCLUDED"
        if relative_humidity > 0.0
        else "IDEAL_DRY_AIR_GAMMA_1_4"
    )
    return AtmosphereState(
        altitude_m=float(altitude_m),
        geopotential_altitude_m=h,
        altitude_reference=alt_ref,
        temperature_k=t_k,
        pressure_pa=p_pa,
        density_kg_m3=rho,
        speed_of_sound_m_s=a,
        dynamic_viscosity_pa_s=mu,
        kinematic_viscosity_m2_s=nu,
        relative_humidity=float(relative_humidity),
        vapor_pressure_pa=pv,
        pressure_profile_note=profile_note,
        speed_of_sound_model=sound_model,
    )
