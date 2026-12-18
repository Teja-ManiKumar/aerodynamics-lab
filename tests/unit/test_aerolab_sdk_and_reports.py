"""Public Aerolab Python SDK, UnitConverter & Self-Contained HTML Engineering Report Tests."""

from __future__ import annotations

from pathlib import Path

from aerolab import AerolabSession, UnitConverter


def test_sdk_default_workspace_is_private_and_external_to_install(tmp_path: Path, monkeypatch) -> None:
    install = tmp_path / "installed"
    install.mkdir()
    (install / "package_manifest.json").write_text("{}")
    state = tmp_path / "state Ω"
    monkeypatch.setenv("AEROFORGE_STATE_DIR", str(state))
    first = AerolabSession(install)
    second = AerolabSession(install)
    assert first.workspace_dir != second.workspace_dir
    assert first.workspace_dir.parent == second.workspace_dir.parent == state / "sdk_runs"
    assert first.workspace_dir.is_dir() and second.workspace_dir.is_dir()
    assert not (install / ".local").exists()
    explicit = tmp_path / "explicit"
    assert AerolabSession(install, workspace_dir=explicit).workspace_dir == explicit


def test_sdk_default_workspace_without_state_override(tmp_path: Path, monkeypatch) -> None:
    import sys

    install = tmp_path / "install"
    install.mkdir()
    (install / "package_manifest.json").write_text("{}")
    profile = tmp_path / "profile"
    monkeypatch.delenv("AEROFORGE_STATE_DIR", raising=False)
    for variable in ("LOCALAPPDATA", "HOME", "XDG_STATE_HOME"):
        monkeypatch.setenv(variable, str(profile))
    session = AerolabSession(install)
    if sys.platform == "win32":
        expected = profile / "AerodynamicsLab"
    elif sys.platform == "darwin":
        expected = profile / "Library" / "Application Support" / "AerodynamicsLab"
    else:
        expected = profile / "aerodynamics-lab"
    assert session.workspace_dir.parent == expected / "sdk_runs"
    assert not (install / ".local").exists()


def test_sdk_relative_workspace_and_worker_outputs(tmp_path: Path, monkeypatch) -> None:
    monkeypatch.chdir(tmp_path)
    session = AerolabSession(workspace_dir=Path("runs Ω"))
    assert session.workspace_dir == tmp_path / "runs Ω"
    result = session.export_html_report({"project_name": "Workspace check"}, Path("local.html"))
    assert (tmp_path / "local.html").stat().st_size == result["size_bytes"]
    assert len(session.history) == 1


def test_sdk_rejects_nonlocal_request_names_before_dispatch(tmp_path: Path) -> None:
    import pytest

    session = AerolabSession(workspace_dir=tmp_path)
    for name in ("nested/name", "nested\\name", "drive:name"):
        with pytest.raises(ValueError, match="file name"):
            session.run_worker_command("export-html-report", {}, tag=name)
        with pytest.raises(ValueError, match="file name"):
            session.run_worker_command(name, {})
    assert not list(tmp_path.iterdir())
    assert not session.history


def test_empty_report_has_no_invented_verification_or_metrics(tmp_path: Path) -> None:
    from hashlib import sha256
    from desktop_worker.html_report import generate_traceable_html_report

    output = tmp_path / "unverified.html"
    result = generate_traceable_html_report({"validation_status": "PHYSICALLY_ACCEPTED"}, output)
    body = output.read_text(encoding="utf-8")
    assert "PASS" not in body and "ONERA" not in body
    assert "PHYSICALLY_ACCEPTED" not in body and result["validation_status"] == "DEVELOPMENT"
    assert "<svg" not in body and "2.40x" not in body and "2.200 kg" not in body
    assert "No verification records supplied" in body
    assert result["report_sha256"] == sha256(output.read_bytes()).hexdigest()
    assert result["size_bytes"] == output.stat().st_size


def test_report_preserves_supplied_rows_and_refuses_incomplete_curves(tmp_path: Path) -> None:
    import pytest
    from desktop_worker.html_report import generate_traceable_html_report

    output = tmp_path / "signals.html"
    supplied = {"vv_rows": [["<sample>", "FAIL", "A & B"]], "cl": 0.6, "cd": 0}
    generate_traceable_html_report(supplied, output)
    body = output.read_text(encoding="utf-8")
    assert "&lt;sample&gt;" in body and "A &amp; B" in body and "FAIL" in body
    assert "60000.0" not in body and "PASS" not in body
    for bad in ({"curve_alpha_deg": [0, 1]}, {"mass_kg": float("nan")}, {"psd_g2_hz": [1, 2], "psd_freq_hz": [1]}):
        with pytest.raises(ValueError):
            generate_traceable_html_report(bad, output)
        assert output.read_text(encoding="utf-8") == body


def test_unit_converter_exact_identities() -> None:
    assert abs(UnitConverter.meters_to_feet(UnitConverter.feet_to_meters(125.0)) - 125.0) < 1e-9
    assert abs(UnitConverter.mps_to_knots(UnitConverter.knots_to_mps(85.0)) - 85.0) < 1e-9
    assert abs(UnitConverter.kg_to_lbm(1.0) - 2.20462262185) < 1e-9
    assert abs(UnitConverter.newtons_to_lbf(100.0) - 22.480894387) < 1e-6
    assert abs(UnitConverter.mpa_to_ksi(100.0) - 14.50377377) < 1e-6


def test_aerolab_sdk_batch_sweep_and_html_report(tmp_path: Path) -> None:
    session = AerolabSession(workspace_dir=tmp_path / "sdk_ws")
    sweep = session.run_parametric_sweep([24.0, 42.0], alpha_deg=4.5)
    assert len(sweep) == 2
    assert sweep[0]["cl_3d"] > 0.2 and sweep[1]["reynolds"] > sweep[0]["reynolds"]

    ca = session.build_class_a_surface(length_m=1.15, width_m=0.40)
    assert ca["class_a_g2_pass"] is True

    rep_path = tmp_path / "report.html"
    rep = session.export_html_report(
        {
            "project_name": "SDK Validation UAV",
            "aircraft_family": "fixed_wing",
            "mass_kg": 2.45,
            "wingspan_m": 1.80,
            "airspeed_m_s": 32.0,
            "cl": sweep[0]["cl_3d"],
            "cd": sweep[0]["cd_total"],
            "structural_fos": 2.65,
            # A chart requires a supplied series. These are explicit test points.
            "curve_alpha_deg": [0.0, 4.5],
            "curve_cl": [0.1, sweep[0]["cl_3d"]],
        },
        output_html=rep_path,
    )
    assert rep_path.is_file() and rep["size_bytes"] > 1500
    assert len(rep["report_sha256"]) == 64
    html_txt = rep_path.read_text(encoding="utf-8")
    assert "<!DOCTYPE html>" in html_txt
    assert "<svg" in html_txt
    assert "DEVELOPMENT" in html_txt
    assert "SDK Validation UAV" in html_txt
    assert len(session.history) == 4


def test_offline_aeropdm_delta_sync_and_tamper_guard(tmp_path: Path) -> None:
    import json
    import pytest
    from desktop_worker.plm_vault import run_plm_vault_action

    v_src = tmp_path / "vault_site_a"
    v_dst = tmp_path / "vault_site_b"
    pack_p = tmp_path / "sync" / "airframe.aeropdm"

    run_plm_vault_action({"action": "inspect", "item_id": "WING-MAIN", "mass_kg": 1.8}, v_src)
    run_plm_vault_action({"action": "checkout", "item_id": "WING-MAIN", "user": "alice"}, v_src)
    run_plm_vault_action({"action": "checkin", "item_id": "WING-MAIN", "user": "alice", "mass_kg": 1.65}, v_src)
    exp = run_plm_vault_action({"action": "export_delta_pack", "item_id": "WING-MAIN", "pack_path": str(pack_p)}, v_src)
    assert pack_p.is_file() and ".aeropdm" in exp["message"]

    imp = run_plm_vault_action({"action": "import_delta_pack", "item_id": "WING-MAIN", "pack_path": str(pack_p)}, v_dst)
    assert imp["latest_rev"] == "B" and imp["revision_count"] >= 2

    # Tamper detection on offline .aeropdm bundle
    bad_pack = tmp_path / "sync" / "tampered.aeropdm"
    doc = json.loads(pack_p.read_text(encoding="utf-8"))
    doc["item"]["revisions"]["B"]["unit_mass_kg"] = 999.0
    bad_pack.write_text(json.dumps(doc), encoding="utf-8")
    with pytest.raises(ValueError, match="SHA-256 verification failed"):
        run_plm_vault_action({"action": "import_delta_pack", "item_id": "WING-MAIN", "pack_path": str(bad_pack)}, v_dst)


def test_es_ekf15_outage_and_catalog_expansion() -> None:
    from geometry.standard_library import load_standard_library
    from physics.autonomy.ekf_estimator import run_es_ekf15_verification

    ekf_res = run_es_ekf15_verification(seed=11, duration_s=4.0, dt_s=0.01)
    assert ekf_res["states"] == 15
    assert ekf_res["post_outage_mean_err_m"] < 0.75

    cat = load_standard_library()
    assert len(cat["items"]) >= 150
    assert len({it["id"] for it in cat["items"]}) == len(cat["items"])
