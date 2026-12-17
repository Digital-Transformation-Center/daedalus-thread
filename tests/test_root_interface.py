"""Pure-Python tests for the shared wing/mount root interface contract."""

import os
import sys

REPO_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
CAD_DIR = os.path.join(REPO_ROOT, "cad")
if CAD_DIR not in sys.path:
    sys.path.insert(0, CAD_DIR)

from components.root_interface import RootInterface


def test_spar_alignment_transform_roundtrip():
    iface = RootInterface(spar_x_from_le=45.0, spar_z_above_chord=1.5)
    wing_pt = (60.0, 0.0, 2.0)
    bracket_pt = iface.wing_point_to_bracket(wing_pt)
    back = iface.bracket_point_to_wing(bracket_pt)
    assert abs(back[0] - wing_pt[0]) < 1e-9
    assert abs(back[1] - wing_pt[1]) < 1e-9
    assert abs(back[2] - wing_pt[2]) < 1e-9


def test_m2_pattern_maps_with_spar_station():
    iface = RootInterface(spar_x_from_le=45.0, spar_z_above_chord=0.0)
    bracket = iface.m2_pattern_bracket_xz()
    wing = iface.m2_pattern_wing_xz()
    assert len(bracket) == 2
    assert len(wing) == 2
    for (xb, zb), (xw, zw) in zip(bracket, wing):
        assert abs(xw - (xb + 45.0)) < 1e-9
        assert abs(zw - zb) < 1e-9


def test_m2_holes_follow_the_clips():
    from components.root_interface import m2_offsets_from_clips

    offsets = m2_offsets_from_clips(-24.9, -1.0, 48.9, 54.6, -0.6)
    assert len(offsets) == 2
    assert abs(offsets[0][0] - (-28.9)) < 1e-9
    assert abs(offsets[1][0] - 51.75) < 1e-9
    assert abs(offsets[0][1] - offsets[1][1]) < 1e-9
    assert abs(offsets[0][1] - (-0.8)) < 1e-9


def test_wire_exits_sit_inside_cavity_mouth():
    iface = RootInterface(spar_x_from_le=45.0)
    mouth = iface.cavity_mouth_wing_rect()
    targets = iface.wire_exit_targets_wing()
    for name in ("esc_power", "esc_data", "servo"):
        x = targets[name]
        assert mouth["xmin"] <= x <= mouth["xmax"], (name, x, mouth)
    assert targets["y_root_out"] < 0.0


def test_y_mating_face_is_the_clip_face():
    iface = RootInterface(y_clip_outboard=-6.6, buffer_thickness=8.0)
    assert abs(iface.y_mating_face - (-6.6)) < 1e-9


def test_span_mirror_seats_clip_face_on_root_and_body_inboard():
    iface = RootInterface(
        spar_x_from_le=45.0,
        spar_z_above_chord=1.0,
        y_clip_outboard=-6.6,
        mirror_span=True,
    )
    dx, dy, dz = iface.bracket_to_wing_translation()
    assert abs(dx - 45.0) < 1e-9
    assert abs(dy - (-6.6)) < 1e-9
    assert abs(dz - 1.0) < 1e-9
    xw, yw, zw = iface.bracket_point_to_wing((0.0, -6.6, 0.0))
    assert abs(xw - 45.0) < 1e-9
    assert abs(yw) < 1e-9
    assert abs(zw - 1.0) < 1e-9
    # A point inboard of that face (toward +Y in the clip file) lands at wing Y < 0.
    _x, y_body, _z = iface.bracket_point_to_wing((0.0, 0.0, 0.0))
    assert y_body < -1.0


def test_cavity_is_centered_on_the_electronics_slot():
    iface = RootInterface()
    slot = iface.electronics_slot_center_xz()
    center = iface.cavity_center_xz()
    assert abs(center[0] - slot[0]) < 1e-9
    assert abs(center[1] - slot[1]) < 1e-9
    # Midpoint of the traced 1.5 mm screws, well forward of the old aft window.
    assert abs(slot[0] - 23.5) < 0.05
    assert slot[0] < 40.0


def test_wing_root_nudge_slides_the_airfoil_around_the_spar():
    iface = RootInterface(
        spar_x_from_le=45.0,
        spar_z_above_chord=1.0,
        wing_root_forward_mm=3.0,
        wing_root_down_mm=2.0,
        y_clip_outboard=-6.6,
        mirror_span=True,
    )
    # Wing moved 3 mm forward and 2 mm down, so the clip hole sits
    # 3 mm further aft and 2 mm higher on the airfoil.
    origin = iface.seat_origin_wing_xz()
    assert abs(origin[0] - 48.0) < 1e-9
    assert abs(origin[1] - 3.0) < 1e-9
    xw, zw = iface.bracket_xz_to_wing_xz((0.0, 0.0))
    assert abs(xw - 48.0) < 1e-9
    assert abs(zw - 3.0) < 1e-9
    dx, dy, dz = iface.bracket_to_wing_translation()
    assert abs(dx - 48.0) < 1e-9
    assert abs(dy - (-6.6)) < 1e-9
    assert abs(dz - 3.0) < 1e-9
    back = iface.wing_xz_to_bracket_xz((48.0, 3.0))
    assert abs(back[0]) < 1e-9
    assert abs(back[1]) < 1e-9
    # A bracket point 10 mm ahead of the spar follows the same nudge.
    ahead = iface.bracket_xz_to_wing_xz((-10.0, 0.0))
    assert abs(ahead[0] - 38.0) < 1e-9
    assert abs(ahead[1] - 3.0) < 1e-9


def test_to_dict_includes_patterns():
    data = RootInterface().to_dict()
    assert "m2_pattern_bracket_xz" in data
    assert "cavity_mouth_wing" in data
    assert len(data["m2_pattern_wing_xz"]) == 2
    assert abs(data["cavity_depth"] - 10.0) < 1e-9


def test_root_interface_defaults():
    iface = RootInterface()
    assert abs(iface.spar_diameter - 4.4) < 1e-9
    assert abs(iface.spar_insertion_depth - 150.0) < 1e-9
    assert abs(iface.insert_od - 3.1) < 1e-9
    assert abs(iface.electronics_screw_dia - 2.0) < 1e-9
