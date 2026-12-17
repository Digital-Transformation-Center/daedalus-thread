"""Tests for the three Phase 1 T1-S wing profiles."""

import json
import os

from middleware.profiles import load_wing_profiles, run_configured_profiles
from middleware.sizing.platform import OVONIC_4S_1550_MASS_KG


def test_phase1_profiles_share_the_ovonic_pack():
    """Every published wing names the same 4S 1550 mAh pack."""
    document = load_wing_profiles()
    assert document["battery"]["mass_kg"] == OVONIC_4S_1550_MASS_KG
    assert document["battery"]["capacity_mah"] == 1550
    spans = {wing["id"]: wing["target_span_mm"] for wing in document["wings"]}
    assert spans == {
        "icarus-baseline": 800.0,
        "icarus-compact": 730.0,
        "icarus-endurance": 1000.0,
    }


def test_all_profiles_pass_with_mock_cad(tmp_path):
    """Batch generation records a passing verification report for each wing."""
    code = run_configured_profiles(
        output_root=str(tmp_path),
        offline=True,
        mock_cad=True,
        export_stl=True,
    )
    assert code == 0
    for wing_id in ("icarus-baseline", "icarus-compact", "icarus-endurance"):
        report_path = os.path.join(tmp_path, wing_id, "verification_report.json")
        with open(report_path, "r", encoding="utf-8") as handle:
            report = json.load(handle)
        assert report["overall_pass"] is True
        for side in ("right", "left"):
            side_dir = os.path.join(tmp_path, wing_id, side)
            assert os.path.isfile(os.path.join(side_dir, "wing_section_01.stl"))
            assert os.path.isfile(os.path.join(side_dir, "mount_bracket.stl"))
            assert os.path.isfile(os.path.join(side_dir, "aileron_horn.stl"))
