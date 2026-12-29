"""Import, create, validate, package, version, recover, author, or simulate an Aerodynamics Lab project."""

import argparse
from dataclasses import fields
from hashlib import sha256
import html
import json
import math
import os
from pathlib import Path
import sys
import tempfile

if not os.environ.get("HOME") and not os.environ.get("USERPROFILE"):
    _fallback_home = os.environ.get("LOCALAPPDATA") or os.environ.get("TEMP") or tempfile.gettempdir()
    os.environ.setdefault("USERPROFILE", _fallback_home)
    os.environ.setdefault("HOME", _fallback_home)
    os.environ.setdefault("XDG_CONFIG_HOME", _fallback_home)

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / "apps/api"), str(ROOT / "packages"), str(ROOT / "packages/shared-schemas")]

from aeroforge_schemas.project import EngineeringProject, import_legacy_project  # noqa: E402
from app.services.project_assets import copy_assets  # noqa: E402
from app.services.project_service import run_project  # noqa: E402
from desktop_worker.environment_authoring import author_test_ground  # noqa: E402
from desktop_worker.io import read_strict_json, write_result, write_started  # noqa: E402
from desktop_worker.learning_experiments import create_guided_experiment_bundle, save_and_reproduce_experiment  # noqa: E402
from desktop_worker.project_workflow import (  # noqa: E402
    ProjectWorkflowError,
    create_document_v2,
    create_project_document,
    fork_project_document_file,
    inspect_and_validate_document_v2,
    inspect_and_validate_project,
    list_document_versions_v2,
    list_project_versions,
    recover_last_valid_document_v2,
    recover_last_valid_project,
    save_and_version_document_v2,
    save_and_version_project,
    write_recovery_snapshot,
)
from desktop_worker.twin_comparison import compare_frozen_run_and_source, export_labeled_comparison  # noqa: E402
from desktop_worker.plm_vault import run_plm_vault_action, run_plm_vault_workflow  # noqa: E402
from desktop_worker.html_report import generate_traceable_html_report  # noqa: E402
from desktop_worker.windows_packaging import verify_staged_package_integrity  # noqa: E402
from geometry.class_a_surfacing import evaluate_gordon_class_a_network  # noqa: E402
from physics.aerodynamics.viscous_3d_cfd import run_viscous_3d_navier_stokes  # noqa: E402
from physics.structures.nonlinear_composites_fea import solve_nonlinear_composite_impact_fea  # noqa: E402
from physics.aerodynamics.active_flow_control import evaluate_active_flow_control  # noqa: E402
from physics.dynamics.universal_inventor import synthesize_and_test_invention  # noqa: E402
from physics.validation.physical_evidence_pipeline import ingest_and_audit_physical_evidence  # noqa: E402
from geometry.fixed_wing_cad import ParametricWingSpec, compute_wing_geometry_properties, export_2d_engineering_drawing_svg_dxf  # noqa: E402
from geometry.part_designer import CustomPartRecipe, build_custom_part, swap_assembly_part  # noqa: E402
from geometry.freeform_cad import build_freeform_cad_model, solve_freeform_sketch, unfold_sheet_metal_flat_pattern  # noqa: E402
from geometry.mechanical_mates import export_assembly_step_xcaf, solve_mechanical_mates, sweep_mate_envelope  # noqa: E402
from geometry.standard_library import (  # noqa: E402
    build_standard_bom_summary,
    evaluate_bolted_joint_mechanics,
    generate_fastener_stack_instances,
    list_standard_library,
)
from geometry.ewis_harness import build_ewis_3d_bundle_step, evaluate_ewis_harness, export_ewis_nailboard_svg_dxf  # noqa: E402
from geometry.ecad_mcad import build_ecad_pcb_occt, export_idf_emn_emp, parse_idf_emn_emp  # noqa: E402
from geometry.drawing_mbd import export_engineering_drawing_mbd  # noqa: E402
from geometry.composites_layup import compute_ply_draping_and_flat_patterns, evaluate_composite_laminate  # noqa: E402
from geometry.cam_manufacturing import analyze_dfm_manufacturability, evaluate_machining_physics, generate_cam_toolpath_and_gcode  # noqa: E402
from physics.aerodynamics.aero_sizing_cfd import (  # noqa: E402
    export_openfoam_su2_cfd_cases,
    run_conceptual_sizing_and_mission,
    solve_2d_euler_fvm_airfoil,
    solve_3d_vlm_and_trim,
)
from physics.structures.wingbox_fea_fsi import (  # noqa: E402
    export_nastran_bdf_and_calculix_shell,
    run_two_way_fsi_wing,
    solve_modal_buckling_and_pk_flutter,
    solve_wingbox_shell_beam_fea,
)
from optimization.bounded_sweep import run_bounded_sweep  # noqa: E402
from physics.validation.virtual_evidence_scorecard import compute_virtual_evidence_scorecard  # noqa: E402
from physics.aerodynamics.fixed_wing import run_fixed_wing_mission  # noqa: E402
from physics.aerodynamics.aeroacoustics_and_vrs import (  # noqa: E402
    evaluate_helicopter_vrs_and_asymmetry,
    evaluate_hydro_cavitation,
    evaluate_rf_and_rcs,
    evaluate_rotor_and_jet_aeroacoustics,
)
from physics.aerodynamics.rockets_and_cfd import evaluate_multistage_rocket, export_and_run_detailed_cfd_fea  # noqa: E402
from physics.aerodynamics.embedded_3d_cfd_fea import run_embedded_3d_cfd_fea  # noqa: E402
from physics.aerodynamics.rotorcraft_vtol import run_helicopter_autorotation_mission, run_vtol_transition_corridor  # noqa: E402
from physics.aerodynamics.sixdof_fixed_wing import build_derivatives_from_wing, simulate_6dof_fixed_wing  # noqa: E402
from physics.autonomy.sitl_and_swarms import run_multi_drone_swarm, run_sitl_closed_loop_mission  # noqa: E402
from physics.autonomy.gnc_autopilot_hil import (  # noqa: E402
    run_autopilot_hil_sitl_cosim,
    simulate_closed_loop_gnc_tecs_l1,
    solve_6dof_trim_and_linearize,
)
from physics.dynamics.assembly_layout import build_multirotor_layout_and_bom  # noqa: E402
from physics.dynamics.slung_load_and_tailsitter import evaluate_failure_atlas_cases, import_electrophysics_powerpack  # noqa: E402
from physics.environment.adverse_weather import evaluate_icing_and_shedding, evaluate_rain_wet_effects  # noqa: E402
from physics.environment.isa_atmosphere import isa_atmosphere_1976  # noqa: E402
from physics.propulsion.loader import ComponentLibrary  # noqa: E402
from physics.scenarios.desktop_runner import run_authoritative_desktop_simulation  # noqa: E402
from physics.scenarios.mission_authoring import author_mission, run_authored_mission  # noqa: E402
from physics.validation.phase1_dataset_eval import evaluate_all_phase1_datasets  # noqa: E402
from physics.validation.phase2_dataset_eval import evaluate_all_phase2_datasets  # noqa: E402
from physics.systems.comprehensive_engineering import evaluate_all_comprehensive_engineering, generate_cnc_gcode  # noqa: E402
from physics.aerodynamics.phase3_phase4_eval import evaluate_all_phase3_and_phase4_benchmarks  # noqa: E402
from physics.autonomy.hil_serial import run_hil_bridge_probe  # noqa: E402
from physics.autonomy.control_block_compiler import (  # noqa: E402
    ControlBlock,
    ControlGraph,
    compile_control_graph_to_misra_c,
    verify_compiled_graph_sil_and_mcdc,
)
from physics.bridges.opensource_ecosystem import (  # noqa: E402
    export_openvsp_vsp3,
    export_paraview_pvd,
    parse_openvsp_vsp3,
)
from physics.validation.protocol_registry import load_frozen_protocol_catalog, register_validation_protocol  # noqa: E402


def read_request(path: Path) -> dict:
    """Object-based commands must reject non-object and non-finite payloads before dispatch."""
    payload = read_strict_json(path.read_text(encoding="utf-8"))
    if not isinstance(payload, dict):
        raise ValueError("Worker input must be a JSON object")
    return payload


def screening_number(spec: dict, key: str, default: float | None = None) -> float:
    value = spec.get(key, default)
    if type(value) not in (int, float) or not math.isfinite(value):
        raise ValueError(f"{key} must be a finite JSON number")
    return float(value)


def read_part_recipe(spec: dict) -> CustomPartRecipe:
    """Keep the JSON types intact until the recipe can reject malformed fields."""
    if not isinstance(spec, dict):
        raise ValueError("Custom part recipe must be a JSON object")
    values = {field.name: spec[field.name] for field in fields(CustomPartRecipe) if field.name in spec}
    # Preserve the worker's canonical floating-point representation for recipe hashes.
    for key in ("width_m", "length_m", "thickness_m", "hole_radius_m", "density_kg_m3"):
        if type(values.get(key)) is int:
            values[key] = float(values[key])
    return CustomPartRecipe(**values)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "command",
        choices=(
            "import-legacy",
            "create",
            "validate",
            "package",
            "save-version",
            "list-versions",
            "recover",
            "layout-bom",
            "author-ground",
            "author-mission",
            "run-mission",
            "simulate",
            "compare-source",
            "register-protocol",
            "guided-experiment",
            "bounded-sweep",
            "fixed-wing-sim",
            "6dof-fixed-wing",
            "export-drawing",
            "vtol-transition",
            "autorotation-sim",
            "adverse-weather",
            "swarm-sim",
            "sitl-mission",
            "build-custom-part",
            "swap-assembly-part",
            "solve-sketch",
            "freeform-cad",
            "standard-library",
            "solve-mates",
            "assembly-step",
            "fastener-joint",
            "ewis-harness",
            "ecad-mcad",
            "drawing-mbd",
            "composites-layup",
            "cam-toolpath",
            "aero-vlm-trim",
            "conceptual-sizing",
            "high-fidelity-cfd",
            "wingbox-fea",
            "modal-buckling-flutter",
            "two-way-fsi",
            "gnc-trim-lqr",
            "gnc-tecs-l1-sim",
            "gnc-hil-cosim",
            "plm-vault-eco",
            "plm-vault-action",
            "class-a-surface",
            "viscous-3d-cfd",
            "nonlinear-fea",
            "export-html-report",
            "physical-vv-dossier",
            "verify-release-bundle",
            "afc-x65-solve",
            "invent-vehicle-sim",
            "sheet-flat-pattern",
            "hil-probe",
            "evidence-scorecard",
            "phase1-eval",
            "phase2-eval",
            "full-engineering-eval",
            "export-gcode",
            "failure-atlas",
            "load-powerpack",
            "multiphysics-audit",
            "rocket-sim",
            "cfd-fea-export",
            "embedded-cfd-fea",
            "phase3-4-eval",
            "compile-control-graph",
            "run-python-session",
            "export-y145-svg",
            "import-vsp3",
            "export-pvd",
            "validate-v2",
            "migrate-v2",
            "save-version-v2",
            "list-versions-v2",
            "recover-v2",
            "fork-v2",
            "run",
        ),
    )
    parser.add_argument("input", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--error-output", type=Path)
    parser.add_argument("--completion-output", type=Path)
    parser.add_argument("--started-output", type=Path)
    parser.add_argument("--asset-root", type=Path)
    parser.add_argument("--restore-to", type=Path)
    parser.add_argument("--note", default="")
    args = parser.parse_args()
    paths = [path.resolve() for path in (args.input, args.output, args.error_output, args.completion_output, args.started_output) if path]
    if len(paths) != len(set(paths)):
        parser.error("input, output, error and completion paths must be separate")
    try:
        write_started(args.started_output)
        if args.command == "create":
            spec = read_request(args.input)
            ref_path = spec.get("reference_design_path")
            project = create_project_document(
                spec.get("name", "New Flight Project"),
                aircraft_family=spec.get("aircraft_family", "multirotor"),
                template=spec.get("template", "assembly_empty"),
                reference_design_path=Path(ref_path) if ref_path else (ROOT / "data/designs/quad_mn3508_6s.json"),
            )
            args.output.parent.mkdir(parents=True, exist_ok=True)
            payload = project.model_dump(mode="json")
            write_result(args.output, payload)
            write_recovery_snapshot(project, args.output, args.output.parent)
        elif args.command == "list-versions":
            payload = list_project_versions(args.input)
            write_result(args.output, payload)
        elif args.command == "recover":
            payload = recover_last_valid_project(args.input, restore_to=args.restore_to)
            write_result(args.output, payload)
        elif args.command == "layout-bom":
            spec = read_request(args.input)
            library = ComponentLibrary(ROOT / "data" / "components")
            payload = build_multirotor_layout_and_bom(spec, library)
            write_result(args.output, payload)
        elif args.command == "author-ground":
            spec = read_request(args.input)
            project = EngineeringProject.model_validate(spec["project"])
            updated = author_test_ground(project, spec["test_ground"])
            write_result(args.output, updated.model_dump(mode="json"))
        elif args.command == "author-mission":
            spec = read_request(args.input)
            project = EngineeringProject.model_validate(spec["project"])
            updated = author_mission(project, spec["mission"])
            write_result(args.output, updated.model_dump(mode="json"))
        elif args.command == "run-mission":
            spec = read_request(args.input)
            project = EngineeringProject.model_validate(spec["project"] if "project" in spec else spec)
            payload = run_authored_mission(
                project,
                mass_kg=float(spec.get("mass_kg", 1.5)) if isinstance(spec, dict) else 1.5,
                render_fps_hint=float(spec.get("render_fps_hint", 60.0)) if isinstance(spec, dict) else 60.0,
            )
            write_result(args.output, payload)
        elif args.command == "simulate":
            spec = read_request(args.input)
            proj_obj = spec["project"] if isinstance(spec, dict) and "project" in spec else spec
            dt_val = spec.get("dt_s") if isinstance(spec, dict) else None
            payload = run_authoritative_desktop_simulation(
                proj_obj,
                dt_s=float(dt_val) if dt_val is not None else None,
            )
            write_result(args.output, payload)
        elif args.command == "compare-source":
            spec = read_request(args.input)
            payload = compare_frozen_run_and_source(
                spec["frozen_run"],
                spec["source_record"],
                channel=str(spec.get("channel", "z")),
                unit=str(spec.get("unit", "m")),
                tolerance_abs=float(spec.get("tolerance_abs", 0.25)),
            )
            if spec.get("export_csv_path"):
                csv_out = Path(spec["export_csv_path"])
                payload["exported"] = export_labeled_comparison(payload, args.output, csv_out)
            write_result(args.output, payload)
        elif args.command == "register-protocol":
            spec = read_request(args.input)
            if spec.get("catalog_path"):
                payload = load_frozen_protocol_catalog(Path(spec["catalog_path"]))
            else:
                payload = register_validation_protocol(
                    spec["protocol"],
                    tolerance_bindings=spec.get("tolerance_bindings", {}),
                    frozen_sha256=spec.get("frozen_sha256"),
                )
            write_result(args.output, payload)
        elif args.command == "guided-experiment":
            spec = read_request(args.input)
            proj = EngineeringProject.model_validate(spec["project"])
            bundle = create_guided_experiment_bundle(
                proj,
                hypothesis=str(spec.get("hypothesis", "Higher target altitude increases hover climb demand")),
                target_altitude_m=float(spec.get("target_altitude_m", 3.5)),
                hover_duration_s=float(spec.get("hover_duration_s", 0.3)),
                wind_world_m_s=tuple(float(v) for v in spec.get("wind_world_m_s", [0.0, 0.0, 0.0])),
                seed=int(spec.get("seed", 42)),
            )
            if spec.get("save_bundle_path"):
                bundle["reproduction_check"] = save_and_reproduce_experiment(bundle, Path(spec["save_bundle_path"]))
            write_result(args.output, bundle)
        elif args.command == "bounded-sweep":
            from aeroforge_schemas.design import DroneDesign
            from physics.structures.materials import load_materials

            spec = read_request(args.input)
            design_path = ROOT / "data" / "designs" / "quad_mn3508_6s.json"
            if spec.get("project") and spec["project"].get("vehicle", {}).get("format") == "legacy_multirotor_0.1":
                design = DroneDesign.model_validate(spec["project"]["vehicle"]["snapshot"])
            else:
                design = DroneDesign.model_validate_json(design_path.read_bytes())
            library = ComponentLibrary(ROOT / "data" / "components")
            mat_id = spec.get("material_id", "cfrp_quasi_iso")
            mat = load_materials(ROOT / "data" / "components" / "materials.json").get(mat_id)
            grid_spec = spec.get(
                "grid_spec",
                {"battery_capacity_ah": [10.0, 16.0], "rotor_count": [4], "arm_length_m": [0.25, 0.35], "payload_kg": [0.0, 2.0]},
            )
            payload = run_bounded_sweep(
                design,
                library,
                grid_spec,
                material=mat,
                constraints=spec.get("constraints"),
                seed=int(spec.get("seed", 42)),
            )
            write_result(args.output, payload)
        elif args.command == "fixed-wing-sim":
            spec = read_request(args.input)
            wing = ParametricWingSpec(
                name=str(spec.get("name", "Fixed-Wing Aircraft")),
                wingspan_m=float(spec.get("wingspan_m", 1.8)),
                root_chord_m=float(spec.get("root_chord_m", 0.28)),
                tip_chord_m=float(spec.get("tip_chord_m", 0.16)),
                airfoil_code=str(spec.get("airfoil_code", "2412")),
            )
            payload = {
                "geometry": compute_wing_geometry_properties(wing),
                "mission": run_fixed_wing_mission(
                    wing,
                    mass_kg=float(spec.get("mass_kg", 2.2)),
                    duration_s=float(spec.get("duration_s", 6.0)),
                ),
            }
            write_result(args.output, payload)
        elif args.command == "vtol-transition":
            spec = read_request(args.input)
            payload = run_vtol_transition_corridor(
                mass_kg=screening_number(spec, "mass_kg", 3.0),
                wing_area_m2=screening_number(spec, "wing_area_m2", 0.45),
                max_rotor_thrust_n=screening_number(spec, "max_rotor_thrust_n", 45.0),
                max_cruise_thrust_n=screening_number(spec, "max_cruise_thrust_n", 25.0),
                ambient_temp_c=screening_number(spec, "ambient_temp_c", 25.0),
            )
            write_result(args.output, payload)
        elif args.command == "adverse-weather":
            spec = read_request(args.input)
            missing = [key for key in ("oat_c", "lwc_g_m3", "exposure_s") if key not in spec]
            payload = {
                "rain": evaluate_rain_wet_effects(rain_mm_h=screening_number(spec, "rain_mm_h", 0.0)),
                "icing": {
                    "verdict": "INCONCLUSIVE",
                    "physical_validation_status": "UNVALIDATED",
                    "missing_inputs": missing,
                } if missing else evaluate_icing_and_shedding(
                    oat_c=screening_number(spec, "oat_c"),
                    lwc_g_m3=screening_number(spec, "lwc_g_m3"),
                    exposure_s=screening_number(spec, "exposure_s"),
                ),
            }
            write_result(args.output, payload)
        elif args.command == "swarm-sim":
            spec = read_request(args.input)
            payload = run_multi_drone_swarm(
                initial_positions_m=[tuple(float(v) for v in p) for p in spec["initial_positions_m"]],
                target_positions_m=[tuple(float(v) for v in p) for p in spec["target_positions_m"]],
                min_separation_m=float(spec.get("min_separation_m", 1.0)),
            )
            write_result(args.output, payload)
        elif args.command == "export-drawing":
            spec = read_request(args.input)
            wing = ParametricWingSpec(
                name=str(spec.get("name", "FixedWing")),
                wingspan_m=float(spec.get("wingspan_m", 1.8)),
                root_chord_m=float(spec.get("root_chord_m", 0.26)),
                tip_chord_m=float(spec.get("tip_chord_m", 0.14)),
                airfoil_code=str(spec.get("airfoil_code", "2412")),
            )
            payload = export_2d_engineering_drawing_svg_dxf(
                wing,
                svg_path=Path(spec["svg_path"]) if spec.get("svg_path") else None,
                dxf_path=Path(spec["dxf_path"]) if spec.get("dxf_path") else None,
            )
            write_result(args.output, payload)
        elif args.command == "6dof-fixed-wing":
            spec = read_request(args.input)
            speed = float(spec.get("initial_airspeed_m_s", spec.get("airspeed_m_s", 18.0)))
            if not math.isfinite(speed) or speed <= 0:
                raise ValueError("Fixed-wing airspeed must be finite and positive")
            inertia = spec.get("inertia_diag_kg_m2")
            if "inertia_diag_kg_m2" in spec and (not isinstance(inertia, list) or len(inertia) != 3):
                raise ValueError("Expected three diagonal moments of inertia")
            tensor = spec.get("inertia_tensor_kg_m2")
            if "inertia_tensor_kg_m2" in spec and (not isinstance(tensor, list) or len(tensor) != 3):
                raise ValueError("Expected a 3x3 body-frame inertia tensor")
            initial_altitude = float(spec.get("initial_altitude_m", 40.0))
            site_altitude = float(spec.get("altitude_asl_m", 0.0))
            # Match the desktop's existing OAT/altitude lapse convention: OAT
            # specifies the sea-level temperature relative to ISA's 15 Â°C.
            temperature_offset = float(spec.get("oat_c", 15.0)) - 15.0
            reference_atmosphere = None
            if "altitude_asl_m" in spec or "oat_c" in spec:
                reference_atmosphere = isa_atmosphere_1976(site_altitude + initial_altitude,
                                                           temperature_offset_k=temperature_offset)
            wing = ParametricWingSpec(
                name=str(spec.get("name", "FixedWing")),
                wingspan_m=float(spec.get("wingspan_m", 1.8)),
                root_chord_m=float(spec.get("root_chord_m", 0.26)),
                tip_chord_m=float(spec.get("tip_chord_m", 0.14)),
                sweep_le_deg=float(spec.get("sweep_le_deg", spec.get("sweep_deg", 0.0))),
                dihedral_deg=float(spec.get("dihedral_deg", 2.0)),
                twist_tip_deg=float(spec.get("twist_tip_deg", -2.0)),
                oswald_e=float(spec.get("oswald_e", 0.82)),
                airfoil_code=str(spec.get("airfoil_code", "2412")),
            )
            payload = simulate_6dof_fixed_wing(
                aero=build_derivatives_from_wing(wing, airspeed_ref_m_s=speed,
                                                reference_atmosphere=reference_atmosphere),
                mass_kg=float(spec.get("mass_kg", 2.2)),
                inertia_diag_kg_m2=tuple(float(v) for v in inertia) if inertia is not None else None,
                inertia_tensor_kg_m2=tensor,
                initial_airspeed_m_s=speed,
                initial_altitude_m=initial_altitude,
                wind_world_m_s=(float(spec.get("wind_x_m_s", 0.0)), float(spec.get("wind_y_m_s", 0.0)), 0.0),
                turbulence_pct=float(spec.get("turbulence_pct", 0.0)),
                site_altitude_asl_m=site_altitude,
                temperature_offset_k=temperature_offset,
                aileron_rad=float(spec.get("aileron_rad", 0.0)),
                rudder_rad=float(spec.get("rudder_rad", 0.0)),
                elevator_rad=float(spec.get("elevator_rad", -0.02)),
                thrust_n=float(spec.get("thrust_n", 3.5)),
                duration_s=float(spec.get("duration_s", 1.2)),
                dt_s=float(spec.get("dt_s", 0.01)),
            )
            if reference_atmosphere is not None:
                payload["effective_config"]["polar_reference_atmosphere"] = {
                    "density_kg_m3": reference_atmosphere.density_kg_m3,
                    "dynamic_viscosity_pa_s": reference_atmosphere.dynamic_viscosity_pa_s,
                }
            payload["estimated_defaults"] = [
                key for key in ("mass_kg", "inertia_diag_kg_m2", "initial_altitude_m", "thrust_n")
                if key not in spec and not (key == "inertia_diag_kg_m2" and tensor is not None)
            ]
            write_result(args.output, payload)
        elif args.command == "autorotation-sim":
            spec = read_request(args.input)
            payload = run_helicopter_autorotation_mission(
                mass_kg=screening_number(spec, "mass_kg", 3.2),
                rotor_radius_m=screening_number(spec, "rotor_radius_m", 0.72),
                initial_rpm=screening_number(spec, "initial_rpm", 1650.0),
                initial_vertical_speed_m_s=screening_number(spec, "initial_vertical_speed_m_s", -5.2),
                flare_altitude_m=screening_number(spec, "flare_altitude_m", 8.0),
                min_safe_rpm=screening_number(spec, "min_safe_rpm", 950.0),
            )
            write_result(args.output, payload)
        elif args.command == "sitl-mission":
            spec = read_request(args.input)
            payload = run_sitl_closed_loop_mission(firmware_kind=str(spec.get("firmware_kind", "ardupilot")))
            write_result(args.output, payload)
        elif args.command == "build-custom-part":
            spec = read_request(args.input)
            recipe = read_part_recipe(spec)
            export_dir = Path(spec["export_dir"]) if spec.get("export_dir") else None
            payload = build_custom_part(recipe, export_dir=export_dir)
            write_result(args.output, payload)
        elif args.command == "swap-assembly-part":
            spec = read_request(args.input)
            recipe = read_part_recipe(spec["replacement"])
            payload = swap_assembly_part(
                spec["parts"],
                target_part_name=spec["target_part_name"],
                replacement=recipe,
                replacement_position_m=spec.get("replacement_position_m"),
            )
            write_result(args.output, payload)
        elif args.command == "evidence-scorecard":
            spec = read_request(args.input)
            payload = compute_virtual_evidence_scorecard(
                vehicle_family=str(spec.get("vehicle_family", "multirotor")),
                cpp_mass_kg=float(spec["cpp_mass_kg"]),
                python_mass_kg=float(spec["python_mass_kg"]),
                clearance_ok=bool(spec.get("clearance_ok", True)),
                mach=float(spec.get("mach", 0.05)),
                alpha_deg=float(spec.get("alpha_deg", 5.0)),
                has_custom_modified_part=bool(spec.get("has_custom_modified_part", False)),
                benchmark_twin_percent=spec.get("benchmark_twin_percent"),
            )
            write_result(args.output, payload)
        elif args.command == "phase1-eval":
            payload = evaluate_all_phase1_datasets()
            write_result(args.output, payload)
        elif args.command == "failure-atlas":
            payload = evaluate_failure_atlas_cases()
            write_result(args.output, payload)
        elif args.command == "load-powerpack":
            spec = read_request(args.input)
            bat = import_electrophysics_powerpack(spec)
            write_result(args.output, bat.model_dump(mode="json"))
        elif args.command == "multiphysics-audit":
            spec = read_request(args.input)
            payload = {
                "aeroacoustics": evaluate_rotor_and_jet_aeroacoustics(
                    is_jet=bool(spec.get("aircraft_family") == "jet"),
                    rotor_rpm=float(spec.get("rotor_rpm", 4800.0)),
                    jet_mach=float(spec.get("airspeed_m_s", 92.0)) / 340.3,
                ),
                "helicopter_highspeed": evaluate_helicopter_vrs_and_asymmetry(
                    horizontal_speed_m_s=float(spec.get("airspeed_m_s", 12.0)),
                ),
                "cavitation": evaluate_hydro_cavitation(prop_rpm=float(spec.get("rotor_rpm", 3800.0))),
                "rf_rcs": evaluate_rf_and_rcs(
                    sweep_deg=float(spec.get("sweep_deg", 26.0)),
                    rain_mm_h=float(spec.get("rain_mm_h", 0.0)),
                ),
            }
            write_result(args.output, payload)
        elif args.command == "rocket-sim":
            spec = read_request(args.input)
            payload = evaluate_multistage_rocket(
                payload_mass_kg=float(spec.get("payload_mass_kg", 250.0)),
                target_altitude_m=float(spec.get("altitude_asl_m", 220000.0)) if float(spec.get("altitude_asl_m", 0.0)) > 50000.0 else 220000.0,
            )
            write_result(args.output, payload)
        elif args.command == "cfd-fea-export":
            spec = read_request(args.input)
            export_dir = Path(spec.get("export_dir", str(args.output.parent / "cfd_fea_export")))
            payload = export_and_run_detailed_cfd_fea(
                project_name=str(spec.get("name", "AerodynamicsLabDesign")),
                airspeed_m_s=float(spec.get("airspeed_m_s", 18.0)),
                wingspan_m=float(spec.get("wingspan_m", 1.65)),
                root_chord_m=float(spec.get("root_chord_m", 0.28)),
                mass_kg=float(spec.get("mass_kg", 3.1)),
                output_dir=export_dir,
            )
            write_result(args.output, payload)
        elif args.command == "embedded-cfd-fea":
            spec = read_request(args.input)
            exp_dir = Path(spec["export_dir"]) if spec.get("export_dir") else None
            write_result(args.output, run_embedded_3d_cfd_fea(spec, export_dir=exp_dir))
        elif args.command == "phase3-4-eval":
            write_result(args.output, evaluate_all_phase3_and_phase4_benchmarks())
        elif args.command == "phase2-eval":
            write_result(args.output, evaluate_all_phase2_datasets())
        elif args.command == "full-engineering-eval":
            write_result(args.output, evaluate_all_comprehensive_engineering())
        elif args.command == "export-gcode":
            spec = read_request(args.input)
            out_nc = Path(spec["output_path"]) if spec.get("output_path") else (args.output.parent / "AerodynamicsLabPart.nc")
            write_result(
                args.output,
                generate_cnc_gcode(
                    part_name=str(spec.get("part_name", "WingRib_01")),
                    span_mm=float(spec.get("span_mm", 280.0)),
                    chord_mm=float(spec.get("chord_mm", 180.0)),
                    stepover_mm=float(spec.get("stepover_mm", 12.0)),
                    cut_depth_mm=float(spec.get("cut_depth_mm", 4.0)),
                    output_path=out_nc,
                ),
            )
        elif args.command == "solve-sketch":
            spec = read_request(args.input)
            write_result(args.output, solve_freeform_sketch(spec))
        elif args.command == "freeform-cad":
            spec = read_request(args.input)
            exp_dir = Path(spec["export_dir"]) if spec.get("export_dir") else None
            try:
                write_result(args.output, build_freeform_cad_model(spec, export_dir=exp_dir))
            except Exception as err:
                if spec.get("mesh_out_path"):
                    mp = Path(spec["mesh_out_path"])
                    mp.parent.mkdir(parents=True, exist_ok=True)
                    mp.write_text(
                        json.dumps({
                            "ok": False,
                            "status": "failed",
                            "design_rev_hash": int(spec.get("design_rev_hash", 0)),
                            "failed_feature": getattr(err, "feature_id", ""),
                            "failed_feature_idx": getattr(err, "feature_idx", -1),
                            "failed_op": getattr(err, "op", ""),
                            "failed_stage": getattr(err, "stage", ""),
                            "error": str(err),
                        }),
                        encoding="utf-8",
                    )
                raise
        elif args.command == "standard-library":
            spec = read_request(args.input)
            cat = spec.get("category")
            q = spec.get("query")
            res = {"items": list_standard_library(cat, q)}
            if spec.get("bom_part_ids"):
                res["bom"] = build_standard_bom_summary(list(spec["bom_part_ids"]))
            write_result(args.output, res)
        elif args.command == "solve-mates":
            spec = read_request(args.input)
            res = solve_mechanical_mates(spec)
            if spec.get("sweep"):
                res["envelope"] = sweep_mate_envelope(spec, steps=int(spec.get("sweep_steps", 9)))
            write_result(args.output, res)
        elif args.command == "assembly-step":
            spec = read_request(args.input)
            step_p = Path(spec.get("export_step_path") or (args.output.parent / "assembly_xcaf.step"))
            write_result(args.output, export_assembly_step_xcaf(spec, step_p))
        elif args.command == "fastener-joint":
            spec = read_request(args.input)
            out = evaluate_bolted_joint_mechanics(spec)
            if spec.get("generate_pattern", True):
                out["hardware_pattern"] = generate_fastener_stack_instances(spec)
            write_result(args.output, out)
        elif args.command == "ewis-harness":
            spec = read_request(args.input)
            ev = evaluate_ewis_harness(spec)
            if spec.get("export_dir"):
                ed = Path(spec["export_dir"])
                ev["nailboard"] = export_ewis_nailboard_svg_dxf(ev, ed)
                if spec.get("export_3d_step", False):
                    sp = ed / "ewis_bundle.step"
                    if build_ewis_3d_bundle_step(ev, sp):
                        ev["step_path"] = str(sp)
                        ev["step_export_status"] = "EXPORTED_UNVALIDATED"
                    else:
                        ev["step_export_status"] = "REFUSED_ROUTE_OR_SWEEP"
            write_result(args.output, ev)
        elif args.command == "ecad-mcad":
            spec = read_request(args.input)
            if spec.get("emn_text"):
                parsed = parse_idf_emn_emp(str(spec["emn_text"]), str(spec.get("emp_text", "")))
                spec = {**spec, **parsed}
            exp_dir = Path(spec["export_dir"]) if spec.get("export_dir") else None
            out = build_ecad_pcb_occt(spec, export_dir=exp_dir)
            if exp_dir is not None and spec.get("export_idf", True):
                out["idf_exports"] = export_idf_emn_emp(spec, exp_dir, stem=str(spec.get("board_name", "pcb")).lower())
            write_result(args.output, out)
        elif args.command == "drawing-mbd":
            spec = read_request(args.input)
            out_dir = Path(spec.get("export_dir") or (args.output.parent / "drawing_mbd"))
            write_result(args.output, export_engineering_drawing_mbd(spec, out_dir, stem=str(spec.get("stem", "engineering_drawing"))))
        elif args.command == "composites-layup":
            spec = read_request(args.input)
            out = evaluate_composite_laminate(spec)
            if spec.get("drape", True) or spec.get("export_dir"):
                ed = Path(spec["export_dir"]) if spec.get("export_dir") else None
                drape_spec = dict(spec)
                if spec.get("plies") and "ply_angles_deg" not in drape_spec:
                    drape_spec["ply_angles_deg"] = [float(p.get("angle_deg", 0.0)) for p in spec["plies"]]
                out["draping"] = compute_ply_draping_and_flat_patterns(drape_spec, out_dir=ed)
            write_result(args.output, out)
        elif args.command == "cam-toolpath":
            spec = read_request(args.input)
            out_nc = Path(spec["output_path"]) if spec.get("output_path") else (args.output.parent / "AerodynamicsLabCAM.nc")
            preview = generate_cam_toolpath_and_gcode(spec, output_path=out_nc)
            write_result(args.output, preview)
            if preview["collision_alerts"]:
                raise ValueError("CAM example export refused. " + preview["collision_alerts"][0])
        elif args.command == "aero-vlm-trim":
            spec = read_request(args.input)
            write_result(args.output, solve_3d_vlm_and_trim(spec))
        elif args.command == "conceptual-sizing":
            spec = read_request(args.input)
            write_result(args.output, run_conceptual_sizing_and_mission(spec))
        elif args.command == "high-fidelity-cfd":
            spec = read_request(args.input)
            out = solve_2d_euler_fvm_airfoil(spec)
            if spec.get("export_dir"):
                out["cfd_cases"] = export_openfoam_su2_cfd_cases(spec, Path(spec["export_dir"]))
            write_result(args.output, out)
        elif args.command == "wingbox-fea":
            spec = read_request(args.input)
            out = solve_wingbox_shell_beam_fea(spec)
            if spec.get("export_dir"):
                out["fea_decks"] = export_nastran_bdf_and_calculix_shell(spec, Path(spec["export_dir"]))
            write_result(args.output, out)
        elif args.command == "modal-buckling-flutter":
            spec = read_request(args.input)
            write_result(args.output, solve_modal_buckling_and_pk_flutter(spec))
        elif args.command == "two-way-fsi":
            spec = read_request(args.input)
            out = run_two_way_fsi_wing(spec)
            if spec.get("export_dir"):
                out["fea_decks"] = export_nastran_bdf_and_calculix_shell(spec, Path(spec["export_dir"]))
            write_result(args.output, out)
        elif args.command == "gnc-trim-lqr":
            spec = read_request(args.input)
            write_result(args.output, solve_6dof_trim_and_linearize(spec))
        elif args.command == "gnc-tecs-l1-sim":
            spec = read_request(args.input)
            write_result(args.output, simulate_closed_loop_gnc_tecs_l1(spec))
        elif args.command == "gnc-hil-cosim":
            spec = read_request(args.input)
            write_result(args.output, run_autopilot_hil_sitl_cosim(spec))
        elif args.command == "plm-vault-eco":
            spec = read_request(args.input)
            vd = Path(spec.get("vault_dir") or (args.output.parent / "plm_vault"))
            write_result(args.output, run_plm_vault_workflow(spec, vd))
        elif args.command == "plm-vault-action":
            spec = read_request(args.input)
            vd = Path(spec.get("vault_dir") or (args.output.parent / "plm_vault"))
            write_result(args.output, run_plm_vault_action(spec, vd))
        elif args.command == "class-a-surface":
            spec = read_request(args.input)
            ed = Path(spec["export_dir"]) if spec.get("export_dir") else None
            write_result(args.output, evaluate_gordon_class_a_network(spec, export_dir=ed))
        elif args.command == "viscous-3d-cfd":
            spec = read_request(args.input)
            write_result(args.output, run_viscous_3d_navier_stokes(spec, repo_root=ROOT))
        elif args.command == "nonlinear-fea":
            spec = read_request(args.input)
            write_result(args.output, solve_nonlinear_composite_impact_fea(spec))
        elif args.command == "export-html-report":
            spec = read_request(args.input)
            out_h = Path(spec.get("output_html") or (args.output.parent / "aerodynamics_lab_report.html"))
            write_result(args.output, generate_traceable_html_report(spec, out_h))
        elif args.command == "physical-vv-dossier":
            spec = read_request(args.input)
            od = Path(spec["out_dir"]) if spec.get("out_dir") else (args.output.parent / "physical_vv")
            write_result(args.output, ingest_and_audit_physical_evidence(spec, out_dir=od))
        elif args.command == "verify-release-bundle":
            spec = read_request(args.input)
            write_result(args.output, verify_staged_package_integrity(Path(spec["package_dir"])))
        elif args.command == "afc-x65-solve":
            spec = read_request(args.input)
            write_result(args.output, evaluate_active_flow_control(spec))
        elif args.command == "invent-vehicle-sim":
            spec = read_request(args.input)
            write_result(args.output, synthesize_and_test_invention(spec))
        elif args.command == "sheet-flat-pattern":
            spec = read_request(args.input)
            out_dxf = Path(spec["output_dxf"]) if spec.get("output_dxf") else (args.output.parent / "sheet_flat_blank.dxf")
            write_result(args.output, unfold_sheet_metal_flat_pattern(spec, output_dxf=out_dxf))
        elif args.command == "hil-probe":
            spec = read_request(args.input)
            write_result(args.output, run_hil_bridge_probe(spec))
        elif args.command == "compile-control-graph":
            spec = read_request(args.input)
            raw_blocks = spec.get("blocks") or []
            if raw_blocks:
                blocks = [
                    ControlBlock(
                        str(b["block_id"]),
                        str(b["kind"]),
                        tuple(str(x) for x in b.get("inputs", ())),
                        dict(b.get("params") or {}),
                    )
                    for b in raw_blocks
                ]
                graph = ControlGraph(
                    name=str(spec.get("name", "gui_control_graph")),
                    dt_s=float(spec.get("dt_s", 0.005)),
                    blocks=blocks,
                    output_block_id=str(spec.get("output_block_id") or blocks[-1].block_id),
                )
            else:
                graph = None
            res = verify_compiled_graph_sil_and_mcdc(graph)
            emitted = compile_control_graph_to_misra_c(graph) if graph is not None else compile_control_graph_to_misra_c()
            res["c_header_lines"] = len(emitted["aero_ctrl_graph.h"].splitlines())
            res["c_source_lines"] = len(emitted["aero_ctrl_graph.c"].splitlines())
            res["c_source_preview"] = "\n".join(emitted["aero_ctrl_graph.c"].splitlines()[:28])
            write_result(args.output, res)
        elif args.command == "run-python-session":
            import contextlib
            import io
            from aerolab.sdk import AerolabSession, UnitConverter

            spec = read_request(args.input)
            code = spec.get("code")
            if not isinstance(code, str) or not code.strip():
                raise ValueError("Python session requires non-empty script text")
            buf = io.StringIO()
            args.output.parent.mkdir(parents=True, exist_ok=True)
            session = AerolabSession(
                ROOT, workspace_dir=Path(tempfile.mkdtemp(prefix="sdk-", dir=args.output.parent.resolve()))
            )
            env_ns = {
                "__builtins__": __builtins__,
                "session": session,
                "units": UnitConverter,
                "math": math,
                "ROOT": ROOT,
            }
            # User scripts run as local Python. Publish failures through the worker protocol.
            try:
                with contextlib.redirect_stdout(buf):
                    exec(compile(code, "<aerolab_console>", "exec"), env_ns, env_ns)
            except (SystemExit, MemoryError, RecursionError) as exc:
                raise ProjectWorkflowError(
                    f"Python session terminated ({type(exc).__name__}): {exc}",
                    category="python_session_fatal",
                    recoverable=False,
                ) from exc
            except Exception as exc:
                raise ValueError(f"Python session failed ({type(exc).__name__}): {exc}") from exc
            write_result(
                args.output,
                {
                    "status": "OK",
                    "stdout": buf.getvalue(),
                    "history_len": len(session.history),
                },
            )
        elif args.command == "export-y145-svg":
            spec = read_request(args.input)
            out_svg = Path(spec.get("output_svg") or (args.output.parent / "y145_drawing_sheet.svg"))
            out_svg.parent.mkdir(parents=True, exist_ok=True)
            items = spec.get("annotations") or []
            elems = [
                '<svg xmlns="http://www.w3.org/2000/svg" width="1100" height="760" viewBox="0 0 1100 760">',
                '<rect width="1100" height="760" fill="#f8fafc" stroke="#0f172a" stroke-width="3"/>',
                '<rect x="20" y="20" width="1060" height="720" fill="none" stroke="#334155" stroke-width="1.5"/>',
                f'<text x="40" y="56" font-family="Consolas" font-size="20" fill="#0f172a">ASME Y14.5 ENGINEERING DRAWING â€” {html.escape(str(spec.get("title", "Aerodynamics Lab Part")), quote=True)}</text>',
                '<rect x="140" y="130" width="640" height="380" fill="#e2e8f0" stroke="#1e293b" stroke-width="2"/>',
            ]
            for it in items:
                x = float(it.get("x", 300.0))
                y = float(it.get("y", 280.0))
                if not math.isfinite(x) or not math.isfinite(y):
                    raise ValueError("Drawing annotation coordinates must be finite")
                label = html.escape(str(it.get("label", "DATUM A")), quote=True)
                elems.append(f'<circle cx="{x:.1f}" cy="{y:.1f}" r="14" fill="#0284c7" stroke="#0f172a" stroke-width="1.5"/>')
                elems.append(f'<text x="{x + 20:.1f}" y="{y + 5:.1f}" font-family="Consolas" font-size="14" fill="#0f172a">{label}</text>')
            elems.append('<rect x="740" y="610" width="320" height="110" fill="#ffffff" stroke="#0f172a" stroke-width="1.5"/>')
            elems.append('<text x="755" y="640" font-family="Consolas" font-size="13">THIRD ANGLE PROJECTION (SI mm)</text>')
            elems.append('<text x="755" y="665" font-family="Consolas" font-size="13">GD&amp;T TRUE POS: [PHI 0.05 | A | B | C]</text>')
            elems.append("</svg>")
            out_svg.write_text("\n".join(elems), encoding="utf-8")
            write_result(args.output, {"status": "EXPORTED", "svg_path": str(out_svg), "annotations": len(items)})
        elif args.command == "import-vsp3":
            spec = read_request(args.input)
            if spec.get("export"):
                xml_txt = export_openvsp_vsp3(spec)
                write_result(args.output, {"status": "EXPORTED", "vsp3_xml": xml_txt})
            else:
                xml_txt = spec.get("xml_text") or Path(spec["vsp3_path"]).read_text(encoding="utf-8")
                write_result(args.output, parse_openvsp_vsp3(xml_txt))
        elif args.command == "export-pvd":
            spec = read_request(args.input)
            out_pvd = Path(spec.get("output_pvd") or (args.output.parent / "transient_collection.pvd"))
            frames = [(float(f["t"]), str(f["file"])) for f in (spec.get("frames") or [{"t": 0.0, "file": "frame_000.vtu"}])]
            xml_txt = export_paraview_pvd(frames, out_pvd)
            write_result(args.output, {"status": "EXPORTED", "pvd_path": str(out_pvd), "frames": len(frames), "bytes": len(xml_txt)})
        elif args.command == "import-legacy":
            raw = read_strict_json(args.input.read_text(encoding="utf-8"))
            project = import_legacy_project(raw)
            payload = project.model_dump(mode="json")
            write_result(args.output, payload)
        elif args.command in ("validate-v2", "migrate-v2"):
            asset_root = args.asset_root or args.input.parent
            doc = inspect_and_validate_document_v2(args.input.read_text(encoding="utf-8"), asset_root)
            payload = doc.model_dump(mode="json")
            args.output.parent.mkdir(parents=True, exist_ok=True)
            write_result(args.output, payload)
        elif args.command == "save-version-v2":
            asset_root = args.asset_root or args.input.parent
            doc = inspect_and_validate_document_v2(args.input.read_text(encoding="utf-8"), asset_root)
            payload = save_and_version_document_v2(doc, asset_root, args.output, create_version=True, note=args.note)
        elif args.command == "list-versions-v2":
            payload = list_document_versions_v2(args.input)
            write_result(args.output, payload)
        elif args.command == "recover-v2":
            payload = recover_last_valid_document_v2(args.input, restore_to=args.restore_to)
            write_result(args.output, payload)
        elif args.command == "fork-v2":
            asset_root = args.asset_root or args.input.parent
            payload = fork_project_document_file(args.input, args.output, asset_root=asset_root, new_name=args.note or None)
        else:
            asset_root = args.asset_root or args.input.parent
            raw_text = args.input.read_text(encoding="utf-8")
            project = inspect_and_validate_project(raw_text, asset_root)
            if args.command == "package":
                args.output.parent.mkdir(parents=True, exist_ok=True)
                copy_assets(project, asset_root, args.output)
                payload = project.model_dump(mode="json")
                write_result(args.output, payload)
                write_recovery_snapshot(project, args.output, asset_root)
            elif args.command == "save-version":
                result = save_and_version_project(project, asset_root, args.output, create_version=True, note=args.note)
                payload = result["project"]
            elif args.command == "run":
                payload = run_project(project)
                write_result(args.output, payload)
            else:
                payload = project.model_dump(mode="json")
                write_result(args.output, payload)
        if args.completion_output:
            write_result(args.completion_output, {"output_sha256": sha256(args.output.read_bytes()).hexdigest()})
    except ProjectWorkflowError as error:
        print(str(error), file=sys.stderr)
        if args.error_output:
            try:
                write_result(
                    args.error_output,
                    {"status": "failed", "category": error.category, "recoverable": error.recoverable, "error": str(error)},
                )
            except OSError as publication_error:
                print(str(publication_error), file=sys.stderr)
        return 2
    except (ValueError, OSError, KeyError, IndexError, TypeError, AttributeError, OverflowError) as error:
        # Nested request shape errors can also be internal model errors. Preserve
        # the exception type and never publish a completion or assume retryability.
        known = isinstance(error, (ValueError, OSError))
        reason = str(error) if known else f"{type(error).__name__} processing {args.command}: {error}"
        print(reason, file=sys.stderr)
        if args.error_output:
            try:
                write_result(args.error_output, {
                    "status": "failed",
                    "category": "workflow_error" if known else "request_processing_error",
                    "recoverable": known,
                    "error": reason,
                })
            except OSError as publication_error:
                print(str(publication_error), file=sys.stderr)
        return 2
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
