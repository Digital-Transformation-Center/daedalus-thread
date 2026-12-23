"""End-to-end integration tests for the Daedalus Thread pipeline."""

import json
import os
import subprocess

from middleware.bridge_cad import find_freecad_cmd
from middleware.run_pipeline import run_pipeline


def _assert_mirrored_stl_kits(output_dir):
    """Checks that left and right STL kits are span mirrors with outward normals.

    Skips the mesh read when FreeCAD is not installed. The pipeline then wrote
    stand-in text files, which are covered by the path assertions above.
    """
    freecad_cmd = find_freecad_cmd()
    if not freecad_cmd:
        return

    checker = os.path.join(output_dir, "_check_wing_sides.py")
    root = output_dir.replace("\\", "/")
    with open(checker, "w", encoding="utf-8") as handle:
        handle.write(
            "import os\n"
            "import Mesh\n"
            f"ROOT = r'{root}'\n"
            "TOL = 1e-3\n"
            "right_dir = os.path.join(ROOT, 'right')\n"
            "left_dir = os.path.join(ROOT, 'left')\n"
            "names = sorted(n for n in os.listdir(right_dir) if n.endswith('.stl'))\n"
            "left_names = sorted(n for n in os.listdir(left_dir) if n.endswith('.stl'))\n"
            "assert names and names == left_names, (names, left_names)\n"
            "for name in names:\n"
            "    right = Mesh.Mesh(os.path.join(right_dir, name))\n"
            "    left = Mesh.Mesh(os.path.join(left_dir, name))\n"
            "    assert right.CountFacets == left.CountFacets > 0, name\n"
            "    rb, lb = right.BoundBox, left.BoundBox\n"
            "    is_print_oriented = (\n"
            "        name.startswith('wing_section_')\n"
            "        or name.startswith('wing_aileron_0')\n"
            "        or name == 'servo_tray.stl'\n"
            "    )\n"
            "    if is_print_oriented:\n"
            "        assert abs(rb.ZMin) < 0.05, (name, rb.ZMin)\n"
            "        assert abs(lb.ZMin) < 0.05, (name, lb.ZMin)\n"
            "        assert abs(rb.XLength - lb.XLength) < 1e-2, name\n"
            "        assert abs(rb.YLength - lb.YLength) < 1e-2, name\n"
            "        assert abs(rb.ZLength - lb.ZLength) < 1e-2, name\n"
            "    else:\n"
            "        assert abs(lb.YMin - (-rb.YMax)) < TOL, name\n"
            "        assert abs(lb.YMax - (-rb.YMin)) < TOL, name\n"
            "        assert abs(lb.XMin - rb.XMin) < TOL, name\n"
            "        assert abs(lb.XMax - rb.XMax) < TOL, name\n"
            "        assert abs(lb.ZMin - rb.ZMin) < TOL, name\n"
            "        assert abs(lb.ZMax - rb.ZMax) < TOL, name\n"
            "    assert right.Volume > 0, (name, right.Volume)\n"
            "    assert left.Volume > 0, (name, left.Volume)\n"
            "print('WING_SIDES_OK')\n"
        )
    proc = subprocess.run(
        [freecad_cmd, checker],
        capture_output=True,
        text=True,
        check=False,
        timeout=180,
    )
    if proc.returncode != 0 or "WING_SIDES_OK" not in proc.stdout:
        raise AssertionError(
            "Mirrored STL kit check failed\n"
            f"stdout:\n{proc.stdout}\nstderr:\n{proc.stderr}"
        )


def test_end_to_end_pipeline(tmp_path):
    """Executes the complete Digital Thread flow from requirements to CAD and verification."""
    output_dir = str(tmp_path / "test_run")

    exit_code = run_pipeline(
        offline=True,
        mock_cad=False,
        export_step=False,
        export_stl=False,
        output_dir=output_dir
    )

    assert exit_code == 0
    report_file = os.path.join(output_dir, "verification_report.json")
    assert os.path.isfile(report_file)


def test_end_to_end_mission_parameters_stl_export(tmp_path):
    """Validates the T1-S baseline pipeline, including printable sections and the mount."""
    output_dir = str(tmp_path / "test_mission_run")

    exit_code = run_pipeline(
        offline=True,
        mock_cad=False,
        export_step=True,
        export_stl=True,
        output_dir=output_dir,
    )

    assert exit_code == 0

    # Verification report validation
    report_file = os.path.join(output_dir, "verification_report.json")
    assert os.path.isfile(report_file)

    with open(report_file, "r", encoding="utf-8") as f:
        report = json.load(f)

    assert report["overall_pass"] is True
    assert report["total_checks"] == 5
    assert report["passed_checks"] == 5

    # STEP stays at the run root. Printable STLs are a left kit and a right kit.
    asm_step = os.path.join(output_dir, "wing_assembly.step")
    assert os.path.isfile(asm_step)
    assert os.path.isfile(os.path.join(output_dir, "mount_interface.json"))

    stl_names = (
        "wing_main.stl",
        "wing_aileron.stl",
        "motor_mount_top.stl",
        "motor_mount_bottom.stl",
        "wing_assembly.stl",
        "mount_bracket.stl",
    )
    for side in ("right", "left"):
        side_dir = os.path.join(output_dir, side)
        for name in stl_names:
            path = os.path.join(side_dir, name)
            assert os.path.isfile(path)
            assert os.path.getsize(path) > 0
        section_stls = [
            name
            for name in os.listdir(side_dir)
            if name.startswith("wing_section_") and name.endswith(".stl")
        ]
        assert section_stls

    _assert_mirrored_stl_kits(output_dir)


def test_motor_mount_esc_cavity_and_skin_conformance():
    """Validates clamshell bracket B-Rep validity, ESC cavity clearance, and flush wing skin."""
    import subprocess
    from middleware.bridge_cad import find_freecad_cmd

    freecad_cmd = find_freecad_cmd()
    if not freecad_cmd:
        return

    check_script = (
        "import sys; sys.path.insert(0, 'cad'); "
        "import FreeCAD as App, Part; "
        "from components.airfoil import load_airfoil_points; "
        "from components.wing_body import WingGeometry; "
        "from components.motor_mount import MotorMount; "
        "pts = load_airfoil_points('cad/airfoils/NACA_2412.dat'); "
        "wg = WingGeometry(1400.0, 212.0, 138.0, 3.5, 2.0, pts); "
        "raw = wg.build_solid(2); "
        "mm = MotorMount(); "
        "assert mm.pilot_dia == 2.0; "
        "assert mm.peg_offset_from_le == 37.0; "
        "assert mm.saddle_length == 42.0; "
        "rec = raw.cut(mm.build_wing_saddle_cutter(wg)); "
        "top, bot, exit_xy, info = mm.build_clamshell_brackets(wg, raw, rec); "
        "xf, yc, zc, le = mm.get_mount_frame(wg); "
        "x_esc_end = xf + mm.esc_cavity_depth; "
        "esc = Part.makeBox("
        "mm.esc_cavity_depth - mm.front_bulkhead_t, "
        "mm.esc_cavity_width, mm.esc_cavity_height, "
        "App.Vector(xf + mm.front_bulkhead_t, yc - mm.esc_cavity_width / 2.0, zc - mm.esc_cavity_height / 2.0)"
        "); "
        "rear_probe = Part.makeBox(0.5, 12.0, 8.0, App.Vector(x_esc_end + 0.2, yc - 6.0, zc - 4.0)); "
        "aft = Part.makeBox(20.0, 40.0, 60.0, App.Vector(le.x + 36.0, yc - 20.0, zc - 30.0)); "
        "assert rec.isValid() and top.isValid() and bot.isValid(); "
        "assert rec.common(esc).Volume < 1e-3; "
        "assert top.common(esc).Volume < 1e-3; "
        "assert bot.common(esc).Volume < 1e-3; "
        "assert top.common(rear_probe).Volume < 1e-3; "
        "assert bot.common(rear_probe).Volume < 1e-3; "
        "assert rec.common(rear_probe).Volume > rear_probe.Volume * 0.99; "
        "plate_dias = sorted([round(2.0 * f.Surface.Radius, 3) for f in top.Faces + bot.Faces "
        "if hasattr(f.Surface, 'Radius') and abs(f.Surface.Axis.x) > 0.9 and f.Surface.Radius < 2.0]); "
        "assert plate_dias == [2.0, 2.0, 2.0, 2.0], plate_dias; "
        "peg_dias = sorted([round(2.0 * f.Surface.Radius, 3) for f in top.Faces + bot.Faces "
        "if hasattr(f.Surface, 'Radius') and abs(f.Surface.Axis.z) > 0.9 and 0.8 < f.Surface.Radius < 1.5]); "
        "assert peg_dias == [2.0, 2.0], peg_dias; "
        "assert top.common(aft).cut(raw).Volume < 1e-2; "
        "assert bot.common(aft).cut(raw).Volume < 1e-2; "
        "assert abs(exit_xy[0] - (x_esc_end - 6.0)) < 1e-3; "
        "assert abs(exit_xy[1] - (yc - mm.saddle_half_width - 0.5)) < 1e-3; "
        "print('MOTOR_MOUNT_OK')"
    )
    proc = subprocess.run([freecad_cmd, "-c", check_script], capture_output=True, text=True, check=True)
    assert "MOTOR_MOUNT_OK" in proc.stdout
