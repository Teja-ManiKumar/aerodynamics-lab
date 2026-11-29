"""Phase 2 human-scale development benchmark evaluation & conservative uncertainty reporting."""

from __future__ import annotations

import json
from pathlib import Path
from typing import Any

from aeroforge_schemas.human_scale import (
    HumanOccupantAndApparatusSpec,
    HumanScaleControlContract,
    HumanScaleVehicleContract,
    RedundancyAndRecoverySpec,
)
from physics.human_scale.solver import evaluate_human_scale_contract

ROOT = Path(__file__).resolve().parents[3]


def evaluate_all_phase2_datasets() -> dict[str, Any]:
    """Run deterministic Phase 2 checks against MIT Daedalus, Knacke BRS & Eiband reference bounds."""
    bench_doc = json.loads(
        (ROOT / "data" / "benchmarks" / "public" / "phase2_human_scale_2026" / "human_scale_benchmarks.json").read_text(
            encoding="utf-8"
        )
    )
    hpa_ref = next(r for r in bench_doc["references"] if r["id"] == "mit_daedalus_nasa_tm86809_hpa")

    # 1. Human-scale eVTOL (60 kg pilot assumption explicitly distinct from 202 kg complete apparatus AUW)
    evtol_contract = HumanScaleVehicleContract(
        id="p2_dev_octo_evtol_202kg",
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
    evtol_eval = evaluate_human_scale_contract(evtol_contract, rotor_diameter_m=1.65, max_total_thrust_n=4200.0)

    # 2. MIT Daedalus HPA winged cruise (feasible within human continuous power) vs flapping hover (infeasible)
    hpa_contract = HumanScaleVehicleContract(
        id="p2_dev_daedalus_hpa_99p7kg",
        occupant_apparatus=HumanOccupantAndApparatusSpec(
            pilot_mass_kg=hpa_ref["pilot_mass_kg"],
            airframe_apparatus_mass_kg=hpa_ref["empty_apparatus_mass_kg"] - 4.0,
            propulsion_and_energy_mass_kg=1.0,
            brs_system_mass_kg=4.0,
            harness_attachment_rating_kn=12.0,
            total_mass_kg=hpa_ref["total_mass_kg"] + 1.0,
            density_source="mit_daedalus_nasa_tm86809_hpa",
        ),
        recovery=RedundancyAndRecoverySpec(
            mode="human_powered_aircraft",
            rotor_or_actuator_count=1,
            control_channels="mechanical_linkage",
            require_n_minus_1_hover=False,
            brs_canopy_area_m2=55.0,
            brs_cd=0.82,
            min_safe_deploy_alt_m=30.0,
            seat_stroke_m=0.25,
            max_occupant_gz_limit=15.0,
        ),
        controls=HumanScaleControlContract(
            pilot_control_latency_ms=65.0,
            override_authority_ratio=1.0,
            human_muscle_continuous_limit_w=380.0,
        ),
    )
    hpa_eval = evaluate_human_scale_contract(
        hpa_contract,
        wingspan_m=hpa_ref["wingspan_m"],
        l_over_d=hpa_ref["l_over_d_cruise"],
        cruise_speed_m_s=hpa_ref["cruise_speed_m_s"],
    )

    bio_hover_contract = hpa_contract.model_copy(
        update={
            "id": "p2_dev_bio_human_hover_refusal",
            "recovery": hpa_contract.recovery.model_copy(update={"mode": "human_bio_wing_study"}),
        }
    )
    bio_hover_eval = evaluate_human_scale_contract(bio_hover_contract, wingspan_m=10.0)

    return {
        "schema_version": "1.0",
        "phase": 2,
        "policy_role": "DEVELOPMENT",
        "badge": "UNVALIDATED_HUMAN_SCALE",
        "physical_acceptance_granted": False,
        "crewed_flight_authorized": False,
        "joint_model_uncertainty_band_pct": 12.5,
        "evtol_eval": evtol_eval,
        "daedalus_hpa_eval": hpa_eval,
        "bio_human_hover_eval": bio_hover_eval,
    }
