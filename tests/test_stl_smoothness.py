"""Regression tests ensuring exported STLs use smooth OCCT tessellation."""
import os
import subprocess
import sys

import pytest

from middleware.bridge_cad import find_freecad_cmd

REPO_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
CAD_DIR = os.path.join(REPO_ROOT, "cad")


def test_shared_stl_mesh_kwargs_enforce_smooth_occt_deflection():
    """Shared STL mesh settings must use fine OCCT deflection, not MaxLength."""
    if CAD_DIR not in sys.path:
        sys.path.insert(0, CAD_DIR)
    import export_printables

    for name in ("STL_MESH_KWARGS", "SECTION_MESH_KWARGS"):
        kwargs = getattr(export_printables, name)
        assert "MaxLength" not in kwargs, f"{name} must not use MEFISTO_2D MaxLength"
        assert kwargs["Relative"] is False
        assert 0.0 < kwargs["LinearDeflection"] <= 0.05
        assert 0.0 < kwargs["AngularDeflection"] <= 0.12


def test_cad_exporters_do_not_invoke_maxlength_mesher():
    """No production CAD exporter should pass MaxLength to meshFromShape."""
    exporter_files = (
        "build_wing.py",
        "build_mount.py",
        "build_fit_test.py",
        "export_printables.py",
    )
    for filename in exporter_files:
        path = os.path.join(CAD_DIR, filename)
        with open(path, "r", encoding="utf-8") as handle:
            content = handle.read()
        assert "MaxLength=" not in content, f"{filename} still passes MaxLength="
        assert '"MaxLength"' not in content, f"{filename} still passes MaxLength dict key"


@pytest.mark.skipif(
    find_freecad_cmd() is None,
    reason="freecadcmd is required to verify tessellated STL geometry",
)
def test_motor_mount_and_aileron_stls_are_watertight_and_smooth(tmp_path):
    """Motor mount, aileron, and wing STLs must be watertight with smooth rounds."""
    freecad_cmd = find_freecad_cmd()
    output_dir = str(tmp_path / "smooth_stl").replace("\\", "/")
    script = f"""
import math, os, sys
sys.path.insert(0, 'cad')
import FreeCAD as App, Mesh, MeshPart, Part
from components.airfoil import load_airfoil_points
from components.wing_body import WingGeometry
from components.aileron import AileronGenerator, resolve_aileron_span, AILERON_MAX_LENGTH_MM
from components.motor_mount import MotorMount
from export_printables import STL_MESH_KWARGS, write_mirrored_stl_pair

out = r'{output_dir}'

# 1. Verify angular smoothness on small bores (hinge pin) and fillets/shafts.
for radius, label in ((1.2, 'hinge_pin_bore'), (3.0, 'motor_fillet'), (7.0, 'motor_shaft')):
    cyl = Part.makeCylinder(radius, 10.0)
    mesh = MeshPart.meshFromShape(Shape=cyl, **STL_MESH_KWARGS)
    assert mesh.isSolid(), f'{{label}} cylinder mesh is not solid'
    # Count unique angular vertices on the z=0 rim of the cylinder.
    rim_angles = sorted({{
        round(math.atan2(pt.y, pt.x), 5)
        for pt in mesh.Points
        if abs(pt.z) < 1e-4 and math.hypot(pt.x, pt.y) > 0.5 * radius
    }})
    assert len(rim_angles) >= 48, (
        f'{{label}} (r={{radius}} mm) only has {{len(rim_angles)}} angular segments; '
        'expected >= 48 for smooth round surfaces'
    )

# 2. Verify real wing, aileron, and motor clamshell exports are watertight.
raw_pts = load_airfoil_points('cad/airfoils/NACA_2412.dat')
wg = WingGeometry(1400.0, 212.0, 138.0, 3.5, 2.0, raw_pts)
raw_wing = wg.build_solid(num_stations=2)
aspan = resolve_aileron_span(0.20, AILERON_MAX_LENGTH_MM, wg.half_span)
agen = AileronGenerator(wg, start_ratio=aspan['start_ratio'], end_ratio=aspan['end_ratio'])
wing, aileron = agen.build_aileron_and_cutters(raw_wing)
mm = MotorMount()
wing_rec = wing.cut(mm.build_wing_saddle_cutter(wg))
m_top, m_bot, _, _ = mm.build_clamshell_brackets(wg, wing, wing_rec)

for name, shape in (
    ('wing_main.stl', wing_rec),
    ('wing_aileron.stl', aileron),
    ('motor_mount_top.stl', m_top),
    ('motor_mount_bottom.stl', m_bot),
):
    paths = write_mirrored_stl_pair(shape, out, name)
    for stl_path in paths:
        loaded = Mesh.Mesh(stl_path)
        assert loaded.isSolid(), f'{{stl_path}} is not watertight'
        assert not loaded.hasNonManifolds(), f'{{stl_path}} has non-manifold edges'

print('SMOOTH_STL_OK')
"""
    proc = subprocess.run(
        [freecad_cmd, "-c", script],
        cwd=REPO_ROOT,
        capture_output=True,
        text=True,
        check=False,
        timeout=180,
    )
    if proc.returncode != 0 or "SMOOTH_STL_OK" not in proc.stdout:
        raise AssertionError(
            "Smooth STL verification failed\n"
            f"stdout:\n{proc.stdout}\nstderr:\n{proc.stderr}"
        )
