"""DO-330 / DO-178C Tool Qualification & Requirement Traceability Kit Generator.

Generates traceable PSAC / TQP / TOR template artifacts and a live
Requirement -> Implementation -> Verification Matrix for Aerodynamics Lab.

IMPORTANT EPISTEMIC BOUNDARY:
These artifacts are structured USER-ENVIRONMENT QUALIFICATION TEMPLATES
(DEVELOPMENT status). They are NOT pre-certified FAA/EASA agency sign-off and
must not replace formal DER/CVE compliance evidence or physical flight tests.
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path
from typing import Any

REPO_ROOT = Path(__file__).resolve().parents[1]
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from packages.physics.autonomy.misra_codegen import REQUIREMENTS  # noqa: E402


TRACEABILITY_LINKS: list[dict[str, Any]] = [
    {
        "req_id": "REQ-FC-001",
        "title": REQUIREMENTS["REQ-FC-001"],
        "implementation": "packages/physics/autonomy/misra_codegen.py :: aero_fc_step",
        "verification": "tests/unit/test_misra_codegen_and_do330.py :: test_sil_compiled_equivalence_and_nan_fail_closed",
        "tql_target": "TQL-5 (Verification) / Template TQL-1",
    },
    {
        "req_id": "REQ-FC-002",
        "title": REQUIREMENTS["REQ-FC-002"],
        "implementation": "packages/physics/autonomy/misra_codegen.py :: aero_fc_step",
        "verification": "tests/unit/test_misra_codegen_and_do330.py :: test_sil_compiled_equivalence_and_nan_fail_closed",
        "tql_target": "TQL-5",
    },
    {
        "req_id": "REQ-FC-003",
        "title": REQUIREMENTS["REQ-FC-003"],
        "implementation": "packages/physics/autonomy/misra_codegen.py :: aero_fc_clamp",
        "verification": "tests/unit/test_misra_codegen_and_do330.py :: test_anti_windup_and_torque_saturation",
        "tql_target": "TQL-5",
    },
    {
        "req_id": "REQ-FC-004",
        "title": REQUIREMENTS["REQ-FC-004"],
        "implementation": "packages/physics/autonomy/misra_codegen.py :: aero_fc_step",
        "verification": "tests/unit/test_misra_codegen_and_do330.py :: test_sil_compiled_equivalence_and_nan_fail_closed",
        "tql_target": "TQL-5",
    },
    {
        "req_id": "REQ-FC-005",
        "title": REQUIREMENTS["REQ-FC-005"],
        "implementation": "packages/physics/autonomy/misra_codegen.py :: aero_fc_clamp",
        "verification": "tests/unit/test_misra_codegen_and_do330.py :: test_anti_windup_and_torque_saturation",
        "tql_target": "TQL-5",
    },
    {
        "req_id": "REQ-FC-006",
        "title": REQUIREMENTS["REQ-FC-006"],
        "implementation": "packages/physics/autonomy/misra_codegen.py :: audit_misra_c2012_rules",
        "verification": "tests/unit/test_misra_codegen_and_do330.py :: test_misra_static_rules_and_traceability",
        "tql_target": "TQL-5",
    },
    {
        "req_id": "REQ-SOLVER-001",
        "title": "FVM RANS PDE, HLLC compressible shock, Mortar load transfer, and CZM/CMS solvers satisfy conservation checks.",
        "implementation": "packages/physics/aerodynamics/rans_and_area_rule.py + packages/engineering-core/src/solver_upgrades_g04_g30.cpp + packages/engineering-core/src/fea_enterprise_pro.cpp",
        "verification": "ctest: engineering_g04_g30_solvers, engineering_enterprise_nx_pro + pytest: test_comprehensive_engineering_suites.py",
        "tql_target": "TQL-5",
    },
]


def build_do330_qualification_bundle() -> dict[str, Any]:
    """Assemble structured DO-330/DO-178C user-environment template package."""
    return {
        "schema": "aerodynamics_lab.do330_qualification_kit.v1",
        "epistemic_status": "USER_ENVIRONMENT_QUALIFICATION_TEMPLATE",
        "certification_disclaimer": (
            "NOT FAA/EASA pre-certified. Provides PSAC/TQP/TOR structure and "
            "bidirectional requirement traceability for user-environment qualification."
        ),
        "documents": {
            "PSAC": {
                "title": "Plan for Software Aspects of Certification (Template)",
                "dal_scope": "DAL-C / DAL-B Template Mapping",
                "target_runtime": "Standalone C++20/C99 deterministic offline execution",
            },
            "TQP": {
                "title": "Tool Qualification Plan (DO-330 TQL-5 Verification / Template)",
                "code_generator": "packages/physics/autonomy/misra_codegen.py",
                "verification_oracle": "verify_sil_compiled_equivalence (< 1e-11 Nm SIL parity)",
            },
            "TOR": {
                "title": "Tool Operational Requirements (MISRA-C:2012 Attitude Controller)",
                "operational_bounds": [
                    "Finite inputs (dt_s > 0, max_torque_nm > 0)",
                    "Zero heap allocation (no malloc/calloc/free)",
                    "No recursion or goto",
                    "Fail-closed torque_cmd_nm = 0.0 with fault_code = 1U on non-finite input",
                ],
            },
        },
        "traceability_matrix": TRACEABILITY_LINKS,
    }


def render_do330_markdown(bundle: dict[str, Any]) -> str:
    lines = [
        "# DO-330 / DO-178C Tool Qualification & Traceability Kit",
        "",
        f"> **Status:** `{bundle['epistemic_status']}` — {bundle['certification_disclaimer']}",
        "",
        "## Core Documents",
        "",
        f"- **PSAC**: {bundle['documents']['PSAC']['title']} (`{bundle['documents']['PSAC']['dal_scope']}`)",
        f"- **TQP**: {bundle['documents']['TQP']['title']} (`{bundle['documents']['TQP']['verification_oracle']}`)",
        f"- **TOR**: {bundle['documents']['TOR']['title']}",
        "",
        "## Bidirectional Requirement Traceability Matrix",
        "",
        "| Requirement | Implementation | Verification | TQL Target |",
        "|---|---|---|---|",
    ]
    for row in bundle["traceability_matrix"]:
        lines.append(
            f"| `{row['req_id']}`: {row['title']} | `{row['implementation']}` | `{row['verification']}` | `{row['tql_target']}` |"
        )
    lines.append("")
    return "\n".join(lines)


def write_do330_kit(out_dir: Path) -> tuple[Path, Path]:
    out_dir.mkdir(parents=True, exist_ok=True)
    bundle = build_do330_qualification_bundle()
    json_path = out_dir / "DO330_QUALIFICATION_KIT.json"
    md_path = out_dir / "DO330_TRACEABILITY_MATRIX.md"
    json_path.write_text(json.dumps(bundle, indent=2) + "\n", encoding="utf-8")
    md_path.write_text(render_do330_markdown(bundle), encoding="utf-8")
    return json_path, md_path


def main() -> int:
    parser = argparse.ArgumentParser(description="Generate DO-330 qualification template kit.")
    parser.add_argument(
        "--out-dir",
        type=Path,
        default=REPO_ROOT / "docs" / "certification",
        help="Destination directory for DO330 JSON + Markdown kit",
    )
    args = parser.parse_args()
    json_path, md_path = write_do330_kit(args.out_dir)
    print(f"Wrote {json_path} and {md_path}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
