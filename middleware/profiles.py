"""Phase 1 wing profiles for the HeeWing T1-S Ranger."""

import json
import os
from typing import Any, Dict, List, Optional

from middleware.run_pipeline import run_pipeline

DEFAULT_CONFIG = os.path.normpath(
    os.path.join(os.path.dirname(__file__), "..", "configs", "phase1_wings.json")
)


def load_wing_profiles(config_path: Optional[str] = None) -> Dict[str, Any]:
    """Loads the Phase 1 wing profile document.

    Args:
        config_path: JSON file path. Defaults to configs/phase1_wings.json.

    Returns:
        dict: Platform notes and a wings list.
    """
    path = os.path.normpath(config_path or DEFAULT_CONFIG)
    with open(path, "r", encoding="utf-8") as handle:
        return json.load(handle)


def select_profiles(document: Dict[str, Any], profile_id: Optional[str] = None) -> List[Dict[str, Any]]:
    """Returns one profile or every profile in the document.

    Args:
        document: Parsed profile JSON.
        profile_id: Optional id to select. None returns all wings.

    Returns:
        list: Profile dicts.

    Raises:
        KeyError: If profile_id is not in the document.
    """
    wings = list(document.get("wings", []))
    if profile_id is None:
        return wings
    for wing in wings:
        if wing.get("id") == profile_id:
            return [wing]
    known = ", ".join(wing.get("id", "") for wing in wings)
    raise KeyError(f"Unknown wing profile '{profile_id}'. Known profiles: {known}")


def run_configured_profiles(
    config_path: Optional[str] = None,
    profile_id: Optional[str] = None,
    output_root: str = "output/phase1_wings",
    offline: bool = True,
    mock_cad: bool = False,
    export_step: bool = False,
    export_stl: bool = False,
    export_sections: Optional[bool] = None,
    export_mount: Optional[bool] = None,
    server_url: str = "http://localhost:9000",
) -> int:
    """Runs the pipeline once per selected wing profile.

    Args:
        config_path: Profile JSON path.
        profile_id: Single profile id, or None for every wing.
        output_root: Parent directory; each profile writes a subdirectory.
        offline: Skip the SysML v2 server when True.
        mock_cad: Use the analytical CAD stand-in.
        export_step: Write STEP solids.
        export_stl: Write STL meshes. Sections and the mount follow this flag.
        export_sections: Override section export.
        export_mount: Override mount export.
        server_url: SysML v2 API base URL.

    Returns:
        int: 0 when every profile passes verification, otherwise 1.
    """
    document = load_wing_profiles(config_path)
    selected = select_profiles(document, profile_id)
    exit_code = 0
    for wing in selected:
        wing_id = wing["id"]
        print("\n" + "#" * 78)
        print(f"Profile: {wing.get('name', wing_id)}")
        print("#" * 78)
        code = run_pipeline(
            offline=offline,
            mock_cad=mock_cad,
            export_step=export_step,
            export_stl=export_stl,
            export_sections=export_sections,
            export_mount=export_mount,
            output_dir=os.path.join(output_root, wing_id),
            server_url=server_url,
            cruise_speed=float(wing["cruise_speed_mps"]),
            stall_speed=float(wing["stall_speed_mps"]),
            payload_mass=float(wing["payload_mass_kg"]),
            max_span=float(wing["span_limit_mm"]),
            target_span=float(wing["target_span_mm"]),
            duration=float(wing["duration_min"]),
            aspect_ratio=float(wing["aspect_ratio"]),
            sweep_kink_y_mm=wing.get("sweep_kink_y_mm"),
            outboard_sweep_deg=wing.get("outboard_sweep_deg"),
        )
        if code != 0:
            exit_code = code
    return exit_code
