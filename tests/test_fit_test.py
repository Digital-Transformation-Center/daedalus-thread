"""Tests for the compact multi-feature fit-test plate."""
import json
import os
import subprocess

import pytest

from middleware.bridge_cad import find_freecad_cmd

REPO_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
BUILD_SCRIPT = os.path.join(REPO_ROOT, "cad", "build_fit_test.py").replace("\\", "/")


def _run_freecad_script(script_body, timeout=120):
    """Runs a Python snippet under freecadcmd with cwd at the repo root."""
    freecad_cmd = find_freecad_cmd()
    assert freecad_cmd is not None
    proc = subprocess.run(
        [freecad_cmd, "-c", script_body],
        cwd=REPO_ROOT,
        capture_output=True,
        text=True,
        check=False,
        timeout=timeout,
    )
    if proc.returncode != 0:
        raise AssertionError(
            f"freecadcmd failed ({proc.returncode})\n"
            f"stdout:\n{proc.stdout}\nstderr:\n{proc.stderr}"
        )
    return proc


@pytest.mark.skipif(
    find_freecad_cmd() is None,
    reason="freecadcmd is required for fit-test CAD verification",
)
def test_fit_test_registry_and_resolve():
    """Verifies known feature ids resolve and unknown ids raise."""
    check_script = (
        "import sys; sys.path.insert(0, 'cad'); "
        "from components.fit_test import FEATURES, resolve_feature_ids; "
        "assert list(FEATURES.keys()) == ['servo', 'wire', 'motor', 'spar']; "
        "assert resolve_feature_ids(None) == ['servo', 'wire', 'motor', 'spar']; "
        "assert resolve_feature_ids(['motor', 'servo']) == ['motor', 'servo']; "
        "ok = False\n"
        "try:\n"
        "    resolve_feature_ids(['nope'])\n"
        "except ValueError:\n"
        "    ok = True\n"
        "assert ok, 'expected ValueError for unknown feature'\n"
        "print('FIT_REGISTRY_OK')"
    )
    proc = _run_freecad_script(check_script)
    assert "FIT_REGISTRY_OK" in proc.stdout


@pytest.mark.skipif(
    find_freecad_cmd() is None,
    reason="freecadcmd is required for fit-test CAD verification",
)
def test_fit_test_exports_separate_parts(tmp_path):
    """Verifies each fit-test feature exports as its own standalone STL part."""
    out_dir = str(tmp_path / "fit_test").replace("\\", "/")
    args_list = [
        BUILD_SCRIPT,
        "--output-dir",
        out_dir,
        "--export-stl",
    ]
    args_repr = repr(args_list)
    script_repr = repr(BUILD_SCRIPT)
    python_snippet = (
        f"import sys; "
        f"sys.argv = {args_repr}; "
        f"exec(open({script_repr}).read())"
    )
    proc = _run_freecad_script(python_snippet, timeout=180)

    marker = "__CAD_RESULT_JSON__:"
    payload = None
    for line in proc.stdout.splitlines():
        if marker in line:
            payload = json.loads(line.split(marker, 1)[1].strip())
            break
    assert payload is not None, f"Missing CAD result JSON in:\n{proc.stdout}"
    assert payload["status"] == "success"
    assert payload["features"] == ["servo", "wire", "motor", "spar"]
    env = payload["build_envelope_mm"]
    assert max(env["x"], env["y"]) < 180.0
    assert env["z"] < 20.0
    assert payload["volume_mm3"] > 0.0

    for fid in payload["features"]:
        stl_path = os.path.join(out_dir, f"fit_test_{fid}.stl")
        assert os.path.isfile(stl_path)
        assert os.path.getsize(stl_path) > 0
        assert payload["parts"][fid]["volume_mm3"] > 0.0

    # Verify every exported STL is a closed watertight solid (no dropped faces).
    stl_paths_repr = repr(
        [os.path.join(out_dir, f"fit_test_{fid}.stl").replace("\\", "/") for fid in payload["features"]]
    )
    mesh_check = (
        f"import Mesh\n"
        f"for path in {stl_paths_repr}:\n"
        f"    m = Mesh.Mesh(path)\n"
        f"    assert m.isSolid(), f'Non-watertight STL: {{path}}'\n"
        f"print('STLS_WATERTIGHT_OK')\n"
    )
    mesh_proc = _run_freecad_script(mesh_check, timeout=60)
    assert "STLS_WATERTIGHT_OK" in mesh_proc.stdout


@pytest.mark.skipif(
    find_freecad_cmd() is None,
    reason="freecadcmd is required for fit-test CAD verification",
)
def test_each_feature_removes_material_from_its_cell():
    """Verifies each feature cutter removes measurable volume from its host cell."""
    check_script = r"""
import sys
sys.path.insert(0, 'cad')
import FreeCAD as App
import Part
from components.fit_test import (
    PlateHost,
    build_fit_test_parts,
    build_motor_cell,
    build_servo_cell,
    build_spar_cell,
    build_wire_cell,
)
from components.servo_pocket import ServoPocket
from components.wire_channels import WireChannelGenerator

def removed_vs_bbox(shape):
    bb = shape.BoundBox
    box = Part.makeBox(bb.XLength, bb.YLength, bb.ZLength, App.Vector(bb.XMin, bb.YMin, bb.ZMin))
    return box.Volume - shape.Volume

# Servo pocket cutter must dig a real cavity into a flat host blank.
sp = ServoPocket('HeeWing_FX5G', tolerance=0.12)
thickness = sp.specs['body_thickness_z'] + 2.0
host = PlateHost(thickness)
half_x = sp.specs['ear_span_x'] / 2.0 + 3.0
half_y = sp.specs['body_height_y'] / 2.0 + 25.0
blank = Part.makeBox(2.0 * half_x, 2.0 * half_y, thickness, App.Vector(-half_x, -half_y, 0.0))
cutter, _, _, _ = sp.create_geometry(0.0, 0.0, host)
assert blank.common(cutter).Volume > 50.0
servo_cell = build_servo_cell({})
assert servo_cell.isValid() and servo_cell.Volume > 0.0
assert removed_vs_bbox(servo_cell) > 50.0

# Each production wire profile must remove material from a short straight blank.
wg = WireChannelGenerator()
w_host = PlateHost(7.0)
blank_w = Part.makeBox(40.0, 30.0, 7.0, App.Vector(-2.0, -15.0, 0.0))
profiles = ((2.4, 0.8), (3.2, 2.0), (1.7, 1.0))
expected_depths = (3.9, 4.7, 3.2)
for i, ((ww, wt), exp_depth) in enumerate(zip(profiles, expected_depths)):
    yi = -8.0 + i * 8.0
    ch, _ = wg.create_channel(w_host, (0.0, yi), (35.0, yi), ww, wt)
    cut_vol = blank_w.common(ch)
    assert cut_vol.Volume > 1.0
    assert abs(cut_vol.BoundBox.ZMax - exp_depth) < 1e-4
wire_cell = build_wire_cell({})
assert wire_cell.isValid() and wire_cell.Volume > 0.0
assert removed_vs_bbox(wire_cell) > 5.0

# Motor pilots + peg must leave measurable voids versus the cell bbox.
motor_cell = build_motor_cell({})
assert motor_cell.isValid() and motor_cell.Volume > 0.0
assert removed_vs_bbox(motor_cell) > 5.0

# 4 mm carbon-rod spar bore must remove measurable volume from its block.
spar_cell = build_spar_cell({})
assert spar_cell.isValid() and spar_cell.Volume > 0.0
assert removed_vs_bbox(spar_cell) > 100.0

parts, ids = build_fit_test_parts()
assert ids == ['servo', 'wire', 'motor', 'spar']
assert list(parts.keys()) == ids
prev_xmax = -1.0
for fid in ids:
    part = parts[fid]
    assert part.isValid()
    assert len(part.Solids) == 1
    assert abs(part.BoundBox.ZMin) < 1e-4
    assert part.BoundBox.ZLength < 20.0
    assert part.BoundBox.XMin > prev_xmax
    prev_xmax = part.BoundBox.XMax
assert prev_xmax < 180.0
print('FIT_FEATURES_CUT_OK')
"""
    proc = _run_freecad_script(check_script, timeout=180)
    assert "FIT_FEATURES_CUT_OK" in proc.stdout
