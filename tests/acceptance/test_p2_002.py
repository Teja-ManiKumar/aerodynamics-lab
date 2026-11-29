"""P2-002 Acceptance Tests: Human-Scale Contracts, Separation of 60kg Pilot vs Full Apparatus, & Public Reference Schema."""

from __future__ import annotations

import json
from pathlib import Path

import pytest
from pydantic import ValidationError

from aeroforge_schemas.human_scale import (
    HumanOccupantAndApparatusSpec,
    HumanScaleControlContract,
    HumanScaleVehicleContract,
    RedundancyAndRecoverySpec,
)

ROOT = Path(__file__).resolve().parents[2]


def _make_valid_contract(**overrides) -> HumanScaleVehicleContract:
    kwargs = dict(
        id="p2_octo_evtol_202kg",
        occupant_apparatus=HumanOccupantAndApparatusSpec(
            pilot_mass_kg=60.0,
            airframe_apparatus_mass_kg=82.0,
            propulsion_and_energy_mass_kg=48.0,
            brs_system_mass_kg=12.0,
            harness_attachment_rating_kn=18.0,
            total_mass_kg=202.0,
            density_source="phase2_human_scale_benchmarks",
        ),
        recovery=RedundancyAndRecoverySpec(
            mode="human_scale_evtol",
            rotor_or_actuator_count=8,
            control_channels="triplex_fcc",
            require_n_minus_1_hover=True,
            brs_canopy_area_m2=105.0,
            brs_cd=0.82,
            min_safe_deploy_alt_m=45.0,
            seat_stroke_m=0.28,
            max_occupant_gz_limit=15.0,
        ),
        controls=HumanScaleControlContract(
            pilot_control_latency_ms=45.0,
            override_authority_ratio=1.25,
            human_muscle_continuous_limit_w=380.0,
        ),
    )
    kwargs.update(overrides)
    return HumanScaleVehicleContract(**kwargs)


def test_p2_002_contracts_roundtrip_and_pilot_apparatus_separation() -> None:
    c = _make_valid_contract()
    assert c.crewed_flight_authorized is False
    assert c.no_drone_extrapolation_certified is True
    assert c.physical_validation_status == "UNVALIDATED_HUMAN_SCALE"
    assert c.occupant_apparatus.pilot_mass_kg == 60.0
    assert c.occupant_apparatus.total_mass_kg == 202.0

    # Roundtrip JSON validation
    raw = c.model_dump_json()
    restored = HumanScaleVehicleContract.model_validate_json(raw)
    assert restored == c


def test_p2_002_rejects_pilot_only_mass_and_simplex_evtol_and_crewed_auth() -> None:
    # 1. Must refuse treating pilot-only mass (60 kg) as complete total takeoff mass
    with pytest.raises(ValidationError, match="pilot_mass_kg=60.00"):
        HumanOccupantAndApparatusSpec(
            pilot_mass_kg=60.0,
            airframe_apparatus_mass_kg=82.0,
            propulsion_and_energy_mass_kg=48.0,
            brs_system_mass_kg=12.0,
            harness_attachment_rating_kn=18.0,
            total_mass_kg=60.0,
            density_source="invalid_pilot_only",
        )

    # 2. Must refuse simplex FCC on powered human-scale eVTOL
    with pytest.raises(ValidationError, match="simplex"):
        RedundancyAndRecoverySpec(
            mode="human_scale_evtol",
            rotor_or_actuator_count=8,
            control_channels="simplex",
            require_n_minus_1_hover=True,
            brs_canopy_area_m2=105.0,
            brs_cd=0.82,
            min_safe_deploy_alt_m=45.0,
            seat_stroke_m=0.28,
            max_occupant_gz_limit=15.0,
        )

    # 3. Must refuse < 4 rotors on powered human-scale eVTOL
    with pytest.raises(ValidationError, match=">= 4 rotors"):
        RedundancyAndRecoverySpec(
            mode="human_scale_evtol",
            rotor_or_actuator_count=2,
            control_channels="triplex_fcc",
            require_n_minus_1_hover=True,
            brs_canopy_area_m2=105.0,
            brs_cd=0.82,
            min_safe_deploy_alt_m=45.0,
            seat_stroke_m=0.28,
            max_occupant_gz_limit=15.0,
        )

    # 4. Software contract must never authorize crewed flight or bypass drone-extrapolation block
    with pytest.raises(ValidationError, match="cannot authorize crewed"):
        _make_valid_contract(crewed_flight_authorized=True)

    with pytest.raises(ValidationError, match="extrapolated"):
        _make_valid_contract(no_drone_extrapolation_certified=False)


def test_p2_002_public_benchmark_sources_and_integrity() -> None:
    bench_path = ROOT / "data" / "benchmarks" / "public" / "phase2_human_scale_2026" / "human_scale_benchmarks.json"
    assert bench_path.exists()
    bench = json.loads(bench_path.read_text(encoding="utf-8"))
    assert bench["policy_role"] == "DEVELOPMENT"
    assert bench["physical_acceptance_granted"] is False
    assert bench["crewed_flight_authorized"] is False
    ref_ids = {r["id"] for r in bench["references"]}
    assert {
        "mit_daedalus_nasa_tm86809_hpa",
        "nasa_sp3006_eiband_crashworthiness",
        "knacke_brs_parachute_recovery",
    }.issubset(ref_ids)

    pub_sources = json.loads((ROOT / "data" / "benchmarks" / "public_sources.json").read_text(encoding="utf-8"))
    entry = next(s for s in pub_sources["datasets"] if s["id"] == "phase2_human_scale_benchmarks")
    assert entry["source_status"] == "ANALYTICAL_BENCHMARK_VERIFIED"
    assert entry["aircraft_model_match"] is False
