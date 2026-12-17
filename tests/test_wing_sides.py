"""Tests for left and right printable STL kits."""
import os
import subprocess

import pytest

from middleware.bridge_cad import _mock_cad_properties, find_freecad_cmd


def test_mock_cad_writes_matching_side_kits(tmp_path):
    """The analytical stand-in writes the same STL names under left/ and right/."""
    output_dir = str(tmp_path / "mock_wing")
    result = _mock_cad_properties(
        {"span_mm": 800.0, "root_chord_mm": 180.0, "tip_chord_mm": 120.0},
        output_dir=output_dir,
        export_step=True,
        export_stl=True,
        export_sections=True,
        export_mount=True,
    )
    assert os.path.isfile(os.path.join(output_dir, "wing_assembly.step"))
    assert os.path.isfile(os.path.join(output_dir, "mount_bracket.step"))
    assert os.path.isfile(os.path.join(output_dir, "mount_interface.json"))

    right_names = set(os.listdir(os.path.join(output_dir, "right")))
    left_names = set(os.listdir(os.path.join(output_dir, "left")))
    assert right_names == left_names
    assert "wing_main.stl" in right_names
    assert "aileron_horn.stl" in right_names
    assert "wing_section_01.stl" in right_names
    assert "mount_bracket.stl" in right_names
    stl_paths = [path for path in result["exported_files"] if path.endswith(".stl")]
    assert stl_paths
    assert all(
        os.path.basename(os.path.dirname(path)) in ("left", "right") for path in stl_paths
    )


@pytest.mark.skipif(
    find_freecad_cmd() is None,
    reason="freecadcmd is required to mesh and mirror a solid",
)
def test_mirrored_stl_pair_flips_span_and_keeps_outward_normals(tmp_path):
    """A +Y box meshes to right/ and mirrors to a +volume left/ twin."""
    freecad_cmd = find_freecad_cmd()
    output_dir = str(tmp_path / "box_sides").replace("\\", "/")
    script = (
        "import os, sys; "
        "sys.path.insert(0, 'cad'); "
        "import FreeCAD as App; "
        "import Part, Mesh; "
        "from export_printables import write_mirrored_stl_pair; "
        f"out = r'{output_dir}'; "
        "box = Part.makeBox(10, 20, 6, App.Vector(1, 4, -2)); "
        "paths = write_mirrored_stl_pair(box, out, 'sample.stl', LinearDeflection=0.1); "
        "assert len(paths) == 2; "
        "right = Mesh.Mesh(os.path.join(out, 'right', 'sample.stl')); "
        "left = Mesh.Mesh(os.path.join(out, 'left', 'sample.stl')); "
        "assert right.CountFacets == left.CountFacets > 0; "
        "rb, lb = right.BoundBox, left.BoundBox; "
        "assert abs(lb.YMin - (-rb.YMax)) < 1e-4; "
        "assert abs(lb.YMax - (-rb.YMin)) < 1e-4; "
        "assert abs(lb.XMin - rb.XMin) < 1e-4; "
        "assert abs(lb.ZMin - rb.ZMin) < 1e-4; "
        "assert rb.YMin > 0 and lb.YMax < 0; "
        "assert right.Volume > 0 and left.Volume > 0; "
        "print('MIRROR_PAIR_OK')"
    )
    proc = subprocess.run(
        [freecad_cmd, "-c", script],
        capture_output=True,
        text=True,
        check=False,
        timeout=120,
    )
    if proc.returncode != 0 or "MIRROR_PAIR_OK" not in proc.stdout:
        raise AssertionError(
            "Mirrored STL pair check failed\n"
            f"stdout:\n{proc.stdout}\nstderr:\n{proc.stderr}"
        )
