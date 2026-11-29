"""P2-004 Acceptance Tests: Frozen Phase 2 DEVELOPMENT Protocols & Integrity Checks."""

from __future__ import annotations

import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]


def test_p2_004_frozen_protocols_and_no_crewed_flight_grant() -> None:
    proto_path = ROOT / "data" / "research" / "phase2_frozen_protocols.json"
    assert proto_path.exists()
    doc = json.loads(proto_path.read_text(encoding="utf-8"))

    assert doc["phase"] == 2
    assert doc["policy_role"] == "DEVELOPMENT"
    assert doc["physical_acceptance_granted"] is False
    assert doc["software_approval_authorizes_human_flight"] is False
    assert len(doc["required_external_reviews"]) >= 3

    protocols = {p["id"]: p for p in doc["protocols"]}
    assert set(protocols.keys()) == {
        "p2_human_scale_evtol_redundancy_and_brs",
        "p2_human_powered_wing_vs_bio_hover",
    }

    for pid, proto in protocols.items():
        assert proto["sources"], f"{pid} must cite sources"
        for src in proto["sources"]:
            assert (ROOT / src["path"]).exists(), f"Missing frozen source {src['path']} for {pid}"
