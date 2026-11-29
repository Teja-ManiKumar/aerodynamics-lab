"""Versioned Phase 2 (Human-Scale & Crewed Systems) occupant, apparatus, redundancy, and recovery contracts.

Note: Separate from frozen WP1-WP3 foundation contracts (`foundation.py`, `project.py`, `cad.py`).
Schema or software verification never authorizes human or crewed flight without independent certification.
"""

from __future__ import annotations

from typing import Literal

from pydantic import Field, FiniteFloat, StrictBool, StrictInt, model_validator

from aeroforge_schemas.foundation import Digest, Frames, Positive
from aeroforge_schemas.project import Identifier, ProjectModel


class HumanOccupantAndApparatusSpec(ProjectModel):
    """Explicit separation of occupant mass (e.g. 60 kg pilot assumption) from full aircraft/harness mass."""

    contract_version: Literal["human_occupant_1"] = "human_occupant_1"
    pilot_mass_kg: FiniteFloat = Field(ge=40.0, le=135.0)
    airframe_apparatus_mass_kg: Positive = Field(gt=12.0)
    propulsion_and_energy_mass_kg: Positive
    brs_system_mass_kg: FiniteFloat = Field(ge=4.0)
    harness_attachment_rating_kn: FiniteFloat = Field(ge=12.0)
    total_mass_kg: Positive
    density_source: str = Field(min_length=3, max_length=200)
    frames: Frames = Field(default_factory=Frames)

    @model_validator(mode="after")
    def verify_complete_apparatus_mass(self):
        component_sum = (
            float(self.pilot_mass_kg)
            + float(self.airframe_apparatus_mass_kg)
            + float(self.propulsion_and_energy_mass_kg)
            + float(self.brs_system_mass_kg)
        )
        if self.total_mass_kg < component_sum - 1e-6:
            raise ValueError(
                f"total_mass_kg={self.total_mass_kg:.2f} cannot treat pilot_mass_kg={self.pilot_mass_kg:.2f} "
                f"as total takeoff mass; sum of pilot+apparatus+energy+BRS is {component_sum:.2f} kg"
            )
        return self


class RedundancyAndRecoverySpec(ProjectModel):
    """N-1 propulsion redundancy, flight-control channel voting, BRS parachute, and Eiband +Gz tolerance."""

    contract_version: Literal["human_recovery_1"] = "human_recovery_1"
    mode: Literal["human_scale_evtol", "human_powered_aircraft", "human_bio_wing_study"] = "human_scale_evtol"
    rotor_or_actuator_count: StrictInt = Field(ge=1, le=32)
    control_channels: Literal["triplex_fcc", "dual_redundant", "mechanical_linkage", "simplex"] = "triplex_fcc"
    require_n_minus_1_hover: StrictBool = True
    brs_canopy_area_m2: Positive
    brs_cd: FiniteFloat = Field(ge=0.55, le=1.25)
    min_safe_deploy_alt_m: FiniteFloat = Field(ge=25.0)
    seat_stroke_m: FiniteFloat = Field(ge=0.05, le=0.60)
    max_occupant_gz_limit: FiniteFloat = Field(gt=1.0, le=15.0)

    @model_validator(mode="after")
    def reject_simplex_powered_crewed_hover(self):
        if self.mode == "human_scale_evtol" and self.control_channels == "simplex":
            raise ValueError("Human-scale powered eVTOL refuses simplex single-point flight control")
        if self.mode == "human_scale_evtol" and self.rotor_or_actuator_count < 4:
            raise ValueError("Human-scale powered eVTOL requires >= 4 rotors for N-1 fault-tolerant control")
        return self


class HumanScaleControlContract(ProjectModel):
    """Human-in-the-loop authority, latency bounds, and metabolic sustained power reference."""

    contract_version: Literal["human_control_1"] = "human_control_1"
    pilot_control_latency_ms: FiniteFloat = Field(gt=0.0, le=120.0)
    override_authority_ratio: FiniteFloat = Field(ge=1.0, le=3.0)
    human_muscle_continuous_limit_w: FiniteFloat = Field(gt=0.0, le=450.0)
    physical_review_required: StrictBool = True


class HumanScaleVehicleContract(ProjectModel):
    """Top-level Phase 2 human-scale contract uniting occupant loads, recovery, controls, and honesty locks."""

    contract_version: Literal["human_scale_vehicle_1"] = "human_scale_vehicle_1"
    id: Identifier
    occupant_apparatus: HumanOccupantAndApparatusSpec
    recovery: RedundancyAndRecoverySpec
    controls: HumanScaleControlContract
    reference_dataset_sha256: Digest | None = None
    no_drone_extrapolation_certified: StrictBool = True
    crewed_flight_authorized: StrictBool = False
    physical_validation_status: Literal["UNVALIDATED_HUMAN_SCALE", "DEVELOPMENT"] = "UNVALIDATED_HUMAN_SCALE"

    @model_validator(mode="after")
    def refuse_software_crewed_authorization(self):
        if self.crewed_flight_authorized:
            raise ValueError("Software contract cannot authorize crewed or human flight")
        if not self.no_drone_extrapolation_certified:
            raise ValueError("Drone validation results cannot be extrapolated to crewed vehicles")
        return self
