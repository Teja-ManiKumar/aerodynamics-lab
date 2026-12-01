"""Offline Engineering PDM/PLM Vault: Revision Lifecycle, Check-Out Locks, ECO/ECN Diffs & Multi-Level BOM Where-Used."""

from __future__ import annotations

from hashlib import sha256
import json
from pathlib import Path
from typing import Any

LIFECYCLE_STATES = ("IN_WORK", "IN_REVIEW", "RELEASED", "OBSOLETE")
ALLOWED_TRANSITIONS = {
    "IN_WORK": ("IN_REVIEW", "OBSOLETE"),
    "IN_REVIEW": ("IN_WORK", "RELEASED", "OBSOLETE"),
    "RELEASED": ("OBSOLETE",),
    "OBSOLETE": (),
}


def _canonical_sha256(obj: Any) -> str:
    encoded = json.dumps(obj, sort_keys=True, separators=(",", ":"), ensure_ascii=False).encode("utf-8")
    return sha256(encoded).hexdigest()


class PlmVaultError(ValueError):
    """Fail-closed PDM/PLM lifecycle, locking, or revision integrity violation."""


class PlmEngineeringVault:
    """File-backed deterministic engineering PDM/PLM repository."""

    def __init__(self, vault_dir: Path) -> None:
        self.vault_dir = Path(vault_dir)
        self.vault_dir.mkdir(parents=True, exist_ok=True)
        self.db_path = self.vault_dir / "plm_vault.json"
        if self.db_path.is_file():
            self.db: dict[str, Any] = json.loads(self.db_path.read_text(encoding="utf-8"))
        else:
            self.db = {"schema_version": "1.0", "items": {}, "ecos": []}
            self._save()

    def _save(self) -> None:
        tmp = self.db_path.with_suffix(".tmp")
        tmp.write_text(json.dumps(self.db, indent=2, sort_keys=True) + "\n", encoding="utf-8")
        tmp.replace(self.db_path)

    def register_or_revise(
        self,
        item_id: str,
        *,
        name: str,
        revision: str,
        payload: dict[str, Any],
        bom_children: list[dict[str, Any]] | None = None,
        unit_mass_kg: float = 0.0,
        unit_cost_usd: float = 0.0,
        author: str = "engineer",
        note: str = "",
    ) -> dict[str, Any]:
        clean_id = item_id.strip()
        clean_rev = revision.strip().upper()
        if not clean_id or not clean_rev:
            raise PlmVaultError("item_id and revision must be non-empty")

        items = self.db["items"]
        entry = items.get(clean_id)
        if entry is None:
            entry = {
                "item_id": clean_id,
                "name": name.strip() or clean_id,
                "checked_out_by": None,
                "latest_rev": clean_rev,
                "revisions": {},
            }
            items[clean_id] = entry

        if entry["checked_out_by"] not in (None, author):
            raise PlmVaultError(f"Item {clean_id} is checked out by {entry['checked_out_by']!r}")
        if clean_rev in entry["revisions"]:
            raise PlmVaultError(f"Revision {clean_rev} already exists for {clean_id}; revisions are immutable")

        children = list(bom_children or [])
        content = {
            "item_id": clean_id,
            "revision": clean_rev,
            "payload": payload,
            "bom_children": children,
            "unit_mass_kg": float(unit_mass_kg),
            "unit_cost_usd": float(unit_cost_usd),
        }
        digest = _canonical_sha256(content)
        rev_rec = {
            "revision": clean_rev,
            "lifecycle": "IN_WORK",
            "author": author,
            "note": note,
            "payload": payload,
            "bom_children": children,
            "unit_mass_kg": float(unit_mass_kg),
            "unit_cost_usd": float(unit_cost_usd),
            "content_sha256": digest,
            "verification_digest": None,
            "released_by": None,
        }
        entry["revisions"][clean_rev] = rev_rec
        entry["latest_rev"] = clean_rev
        entry["name"] = name.strip() or entry["name"]
        self._save()
        return rev_rec

    def checkout(self, item_id: str, *, user: str) -> dict[str, Any]:
        entry = self.db["items"].get(item_id)
        if entry is None:
            raise PlmVaultError(f"Unknown item_id {item_id!r}")
        if entry["checked_out_by"] not in (None, user):
            raise PlmVaultError(f"Checkout conflict: {item_id} already locked by {entry['checked_out_by']!r}")
        entry["checked_out_by"] = user
        self._save()
        return {"item_id": item_id, "checked_out_by": user}

    def checkin(
        self,
        item_id: str,
        *,
        user: str,
        new_revision: str,
        payload: dict[str, Any],
        bom_children: list[dict[str, Any]] | None = None,
        unit_mass_kg: float | None = None,
        unit_cost_usd: float | None = None,
        note: str = "",
    ) -> dict[str, Any]:
        entry = self.db["items"].get(item_id)
        if entry is None:
            raise PlmVaultError(f"Unknown item_id {item_id!r}")
        if entry["checked_out_by"] not in (None, user):
            raise PlmVaultError(f"Checkin refused: {item_id} locked by {entry['checked_out_by']!r}")
        prev = entry["revisions"][entry["latest_rev"]]
        rec = self.register_or_revise(
            item_id,
            name=entry["name"],
            revision=new_revision,
            payload=payload,
            bom_children=prev["bom_children"] if bom_children is None else bom_children,
            unit_mass_kg=prev["unit_mass_kg"] if unit_mass_kg is None else unit_mass_kg,
            unit_cost_usd=prev["unit_cost_usd"] if unit_cost_usd is None else unit_cost_usd,
            author=user,
            note=note,
        )
        self.db["items"][item_id]["checked_out_by"] = None
        self._save()
        return rec

    def transition_lifecycle(
        self,
        item_id: str,
        *,
        revision: str,
        target_state: str,
        reviewer: str,
        verification_digest: str | None = None,
    ) -> dict[str, Any]:
        if target_state not in LIFECYCLE_STATES:
            raise PlmVaultError(f"Invalid lifecycle state {target_state!r}")
        entry = self.db["items"].get(item_id)
        if entry is None or revision not in entry["revisions"]:
            raise PlmVaultError(f"Unknown item/revision {item_id}:{revision}")
        rev = entry["revisions"][revision]
        cur = rev["lifecycle"]
        if target_state not in ALLOWED_TRANSITIONS[cur]:
            raise PlmVaultError(f"Forbidden lifecycle transition {cur} -> {target_state} on {item_id}:{revision}")
        if entry["checked_out_by"] is not None:
            raise PlmVaultError(f"Cannot release or promote {item_id}:{revision} while checked out by {entry['checked_out_by']!r}")
        if target_state == "RELEASED":
            if not reviewer.strip() or not verification_digest or len(verification_digest.strip()) < 16:
                raise PlmVaultError("Release gate requires non-empty reviewer sign-off and >=16-char verification digest")
            rev["verification_digest"] = verification_digest.strip()
            rev["released_by"] = reviewer.strip()
        rev["lifecycle"] = target_state
        self._save()
        return rev

    def create_eco_change_order(
        self,
        item_id: str,
        *,
        from_rev: str,
        to_rev: str,
        rationale: str,
        approver: str,
    ) -> dict[str, Any]:
        entry = self.db["items"].get(item_id)
        if entry is None or from_rev not in entry["revisions"] or to_rev not in entry["revisions"]:
            raise PlmVaultError(f"Missing revisions {from_rev}->{to_rev} for {item_id}")
        if not rationale.strip() or not approver.strip():
            raise PlmVaultError("ECO requires rationale and approver sign-off")
        r1 = entry["revisions"][from_rev]
        r2 = entry["revisions"][to_rev]

        p1, p2 = r1["payload"], r2["payload"]
        all_keys = sorted(set(p1.keys()) | set(p2.keys()))
        param_diffs = {k: {"from": p1.get(k), "to": p2.get(k)} for k in all_keys if p1.get(k) != p2.get(k)}

        b1 = {c["child_id"]: float(c.get("qty", 1)) for c in r1["bom_children"]}
        b2 = {c["child_id"]: float(c.get("qty", 1)) for c in r2["bom_children"]}
        added = sorted(set(b2.keys()) - set(b1.keys()))
        removed = sorted(set(b1.keys()) - set(b2.keys()))
        qty_changed = {k: {"from": b1[k], "to": b2[k]} for k in sorted(set(b1) & set(b2)) if b1[k] != b2[k]}

        eco = {
            "eco_id": f"ECO-{len(self.db['ecos']) + 1:04d}",
            "item_id": item_id,
            "from_rev": from_rev,
            "to_rev": to_rev,
            "from_sha256": r1["content_sha256"],
            "to_sha256": r2["content_sha256"],
            "rationale": rationale.strip(),
            "approver": approver.strip(),
            "param_changes": param_diffs,
            "bom_added": added,
            "bom_removed": removed,
            "bom_qty_changes": qty_changed,
            "unit_mass_delta_kg": round(r2["unit_mass_kg"] - r1["unit_mass_kg"], 5),
        }
        eco["eco_sha256"] = _canonical_sha256(eco)
        self.db["ecos"].append(eco)
        self._save()
        return eco

    def compute_where_used_and_bom_rollup(self, root_item_id: str, *, revision: str | None = None) -> dict[str, Any]:
        """Compute recursive multi-level BOM rollup (mass, cost, qty) and inverse where-used index."""
        items = self.db["items"]
        if root_item_id not in items:
            raise PlmVaultError(f"Unknown root_item_id {root_item_id!r}")

        flat_bom: dict[str, dict[str, Any]] = {}
        where_used: dict[str, set[str]] = {}

        def _walk(item_id: str, rev_name: str | None, mult: float, visited: set[str]) -> tuple[float, float]:
            if item_id in visited:
                raise PlmVaultError(f"Cyclic BOM reference detected at {item_id}")
            entry = items.get(item_id)
            if entry is None:
                return 0.0, 0.0
            rn = rev_name or entry["latest_rev"]
            rev = entry["revisions"][rn]
            mass_acc = rev["unit_mass_kg"] * mult
            cost_acc = rev["unit_cost_usd"] * mult
            rec = flat_bom.setdefault(
                item_id,
                {"item_id": item_id, "name": entry["name"], "revision": rn, "lifecycle": rev["lifecycle"], "total_qty": 0.0, "extended_mass_kg": 0.0},
            )
            rec["total_qty"] += mult
            rec["extended_mass_kg"] = round(rec["extended_mass_kg"] + rev["unit_mass_kg"] * mult, 5)
            nxt_vis = visited | {item_id}
            for child in rev["bom_children"]:
                cid = str(child["child_id"])
                qty = float(child.get("qty", 1.0)) * mult
                where_used.setdefault(cid, set()).add(item_id)
                cm, cc = _walk(cid, child.get("revision"), qty, nxt_vis)
                mass_acc += cm
                cost_acc += cc
            return mass_acc, cost_acc

        tot_mass, tot_cost = _walk(root_item_id, revision, 1.0, set())
        return {
            "schema_version": "1.0",
            "root_item_id": root_item_id,
            "total_mass_kg": round(tot_mass, 4),
            "total_cost_usd": round(tot_cost, 2),
            "flattened_bom": list(flat_bom.values()),
            "where_used": {k: sorted(v) for k, v in sorted(where_used.items())},
        }


def run_plm_vault_workflow(spec: dict[str, Any], work_dir: Path) -> dict[str, Any]:
    """Run deterministic offline PDM/PLM lifecycle, check-in/out, ECO diff, and multi-level BOM rollup."""
    db_file = Path(work_dir) / "plm_vault.json"
    if bool(spec.get("reset_vault", True)) and db_file.is_file():
        db_file.unlink()
    vault = PlmEngineeringVault(work_dir)
    wing_span_a = float(spec.get("wingspan_m", 2.0))
    wing_span_b = float(spec.get("revised_wingspan_m", wing_span_a + 0.25))
    mass_a = float(spec.get("mass_kg", 3.5))

    vault.register_or_revise(
        "SPAR-CFRP-01",
        name="Main Carbon Tube Spar",
        revision="A",
        payload={"od_mm": 16.0, "material": "Toray_T700"},
        unit_mass_kg=0.28,
        unit_cost_usd=42.0,
    )
    vault.register_or_revise(
        "MOTOR-2814",
        name="Brushless Propulsion Motor",
        revision="A",
        payload={"kv": 900, "max_power_w": 680},
        unit_mass_kg=0.145,
        unit_cost_usd=54.0,
    )
    rev_a = vault.register_or_revise(
        "AIRFRAME-TOP",
        name=str(spec.get("name", "AerodynamicsLab_UAV")),
        revision="A",
        payload={"wingspan_m": wing_span_a, "airfoil": "NACA2412"},
        bom_children=[{"child_id": "SPAR-CFRP-01", "qty": 1}, {"child_id": "MOTOR-2814", "qty": 2}],
        unit_mass_kg=mass_a - 0.57,
        unit_cost_usd=320.0,
    )
    vault.checkout("AIRFRAME-TOP", user="lead_eng")
    rev_b = vault.checkin(
        "AIRFRAME-TOP",
        user="lead_eng",
        new_revision="B",
        payload={"wingspan_m": wing_span_b, "airfoil": "NACA2412"},
        bom_children=[{"child_id": "SPAR-CFRP-01", "qty": 2}, {"child_id": "MOTOR-2814", "qty": 2}],
        unit_mass_kg=mass_a - 0.45,
        note="Reinforce main spar for higher load factor",
    )
    vault.transition_lifecycle("AIRFRAME-TOP", revision="B", target_state="IN_REVIEW", reviewer="qa_lead")
    rel_b = vault.transition_lifecycle(
        "AIRFRAME-TOP",
        revision="B",
        target_state="RELEASED",
        reviewer="chief_eng",
        verification_digest=rev_b["content_sha256"],
    )
    eco = vault.create_eco_change_order(
        "AIRFRAME-TOP",
        from_rev="A",
        to_rev="B",
        rationale="Increase wingspan & double spar reinforcement for 3.8G margin",
        approver="ccb_chair",
    )
    rollup = vault.compute_where_used_and_bom_rollup("AIRFRAME-TOP", revision="B")
    return {
        "schema_version": "1.0",
        "vault_dir": str(work_dir),
        "rev_a_sha256": rev_a["content_sha256"],
        "rev_b_sha256": rev_b["content_sha256"],
        "rev_b_lifecycle": rel_b["lifecycle"],
        "eco": eco,
        "bom_rollup": rollup,
    }
