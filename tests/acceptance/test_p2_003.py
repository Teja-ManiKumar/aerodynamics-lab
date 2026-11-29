"""P2-003 Acceptance Tests: Human-Scale Mechanics, N-1 Rotor-Out, Knacke BRS, Eiband +Gz & Bio-Hover Refusal."""

from __future__ import annotations

import math

import pytest

from aeroforge_schemas.human_scale import (
    HumanOccupantAndApparatusSpec,
    HumanScaleControlContract,
    HumanScaleVehicleContract,
    RedundancyAndRecoverySpec,
)
from physics.human_scale.solver import GRAVITY, evaluate_human_scale_contract


def _build_contract(
    *,
    mode: str = "human_scale_evtol",
    rotor_count: int = 8,
    brs_canopy_area_m2: float = 105.0,
    seat_stroke_m: float = 0.28,
    total_mass_kg: float = 202.0,
    airframe_mass_kg: float = 82.0,
    energy_mass_kg: float = 48.0,
) -> HumanScaleVehicleContract:
    return HumanScaleVehicleContract(
        id=f"p2_test_{mode}",
        occupant_apparatus=HumanOccupantAndApparatusSpec(
            pilot_mass_kg=60.0,
            airframe_apparatus_mass_kg=airframe_mass_kg,
            propulsion_and_energy_mass_kg=energy_mass_kg,
            brs_system_mass_kg=12.0,
            harness_attachment_rating_kn=18.0,
            total_mass_kg=total_mass_kg,
            density_source="phase2_human_scale_benchmarks",
        ),
        recovery=RedundancyAndRecoverySpec(
            mode=mode,
            rotor_or_actuator_count=rotor_count,
            control_channels="triplex_fcc" if mode == "human_scale_evtol" else "mechanical_linkage",
            require_n_minus_1_hover=(mode == "human_scale_evtol"),
            brs_canopy_area_m2=brs_canopy_area_m2,
            brs_cd=0.82,
            min_safe_deploy_alt_m=30.0 if mode != "human_scale_evtol" else 45.0,
            seat_stroke_m=seat_stroke_m,
            max_occupant_gz_limit=15.0,
        ),
        controls=HumanScaleControlContract(
            pilot_control_latency_ms=45.0,
            override_authority_ratio=1.25,
            human_muscle_continuous_limit_w=380.0,
        ),
    )


def test_p2_003_evtol_nominal_n1_brs_and_eiband_gates() -> None:
    res = evaluate_human_scale_contract(_build_contract(), rotor_diameter_m=1.65, max_total_thrust_n=4200.0)
    assert res["badge"] == "UNVALIDATED_HUMAN_SCALE"
    assert res["crewed_flight_authorized"] is False
    assert res["physical_acceptance_granted"] is False
    assert res["n_minus_1_ok"] is True
    assert res["brs_recovery_ok"] is True
    assert res["eiband_gz_ok"] is True
    assert res["all_modeled_gates_ok"] is True
    assert res["n_minus_1_tw"] == pytest.approx(res["nominal_tw"] * 7.0 / 8.0, rel=1e-3)
    expected_sink = math.sqrt((2.0 * 202.0 * GRAVITY) / (1.225 * 105.0 * 0.82))
    assert res["brs_sink_speed_m_s"] == pytest.approx(expected_sink, abs=0.01)


def test_p2_003_refuses_undersized_brs_excessive_gz_and_bio_human_hover() -> None:
    # 1. Undersized BRS canopy -> sink speed exceeds 6.5 m/s limit
    bad_brs = evaluate_human_scale_contract(_build_contract(brs_canopy_area_m2=22.0))
    assert bad_brs["brs_sink_speed_m_s"] > 6.5
    assert bad_brs["brs_recovery_ok"] is False
    assert bad_brs["all_modeled_gates_ok"] is False

    # 2. Rigid seat stroke (0.05m) -> impact +Gz exceeds 15G Eiband tolerance
    bad_seat = evaluate_human_scale_contract(_build_contract(seat_stroke_m=0.05))
    assert bad_seat["seat_impact_gz"] > 15.0
    assert bad_seat["eiband_gz_ok"] is False
    assert bad_seat["all_modeled_gates_ok"] is False

    # 2b. Unreefed overspeed BRS deployment (22 m/s) -> opening shock exceeds 15G Eiband tolerance
    bad_shock = evaluate_human_scale_contract(_build_contract(), deploy_speed_m_s=22.0)
    assert bad_shock["brs_opening_shock_g"] > 15.0
    assert bad_shock["eiband_gz_ok"] is False
    assert bad_shock["all_modeled_gates_ok"] is False

    # 3. Low thrust (N-1 failure): 2150 N across 202 kg -> N-1 T/W < 1.08
    bad_n1 = evaluate_human_scale_contract(_build_contract(rotor_count=4), max_total_thrust_n=2200.0)
    assert bad_n1["n_minus_1_ok"] is False
    assert bad_n1["all_modeled_gates_ok"] is False

    # 4. Daedalus-class winged HPA passes within continuous human power; biological flapping hover fails
    hpa_c = _build_contract(
        mode="human_powered_aircraft",
        rotor_count=1,
        airframe_mass_kg=28.0,
        energy_mass_kg=1.0,
        total_mass_kg=101.0,
    )
    hpa_res = evaluate_human_scale_contract(hpa_c, wingspan_m=34.0, l_over_d=35.0, cruise_speed_m_s=6.7)
    assert hpa_res["human_power_feasible"] is True
    assert hpa_res["power_req_w"] < 380.0

    bio_c = _build_contract(
        mode="human_bio_wing_study",
        rotor_count=1,
        airframe_mass_kg=28.0,
        energy_mass_kg=1.0,
        total_mass_kg=101.0,
    )
    bio_res = evaluate_human_scale_contract(bio_c, wingspan_m=10.0)
    assert bio_res["human_power_feasible"] is False
    assert bio_res["all_modeled_gates_ok"] is False
    assert bio_res["power_req_w"] > 2000.0
