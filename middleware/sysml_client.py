"""SysML v2 Client Interface for the Daedalus Thread Digital Thread.

Supports querying requirements and posting verification verdicts to the OMG
SysML v2 REST API, with an offline fallback for CI/CD and offline development.
"""

import os
import re
import json
from typing import Dict, Any, Optional
import requests

DEFAULT_SERVER_URL = "http://localhost:9000"
DEFAULT_PROJECT_NAME = "Icarus-DT1"

REQUIREMENT_SCALAR_KEYS = {
    "maxStallSpeed",
    "minCruiseSpeed",
    "minPayloadMass",
    "maxWingspan",
    "maxWingMass",
    "minFlightDuration",
    "baselineSpan",
    "totalMass",
    "airfoilMaxCL",
    "airfoilThickness",
    "targetAspectRatio",
}


def extract_requirement_scalars(payload: Any) -> Dict[str, float]:
    """Walks an API payload and collects known numeric requirement names.

    Args:
        payload: JSON object or list returned by the SysML v2 API.

    Returns:
        dict: Requirement name to float value.
    """
    found: Dict[str, float] = {}

    def walk(node: Any) -> None:
        if isinstance(node, dict):
            name = node.get("name") or node.get("declaredName")
            if name in REQUIREMENT_SCALAR_KEYS:
                value = _number_in(node)
                if value is not None:
                    found[str(name)] = value
            for child in node.values():
                walk(child)
        elif isinstance(node, list):
            for child in node:
                walk(child)

    walk(payload)
    return found


def _number_in(node: Dict[str, Any]) -> Optional[float]:
    """Returns the first numeric value stored on a requirement attribute node."""
    for key in ("value", "operator", "amount"):
        raw = node.get(key)
        if isinstance(raw, (int, float)) and not isinstance(raw, bool):
            return float(raw)
        if isinstance(raw, str):
            try:
                return float(raw)
            except ValueError:
                continue
    return None


class SysMLClient:
    """Client for interacting with the OMG SysML v2 REST/JSON API."""

    def __init__(self, base_url: str = DEFAULT_SERVER_URL, offline: bool = False):
        self.base_url = base_url.rstrip("/")
        self.offline = offline
        self.project_id: Optional[str] = None

    def is_server_available(self) -> bool:
        """Checks if the SysML v2 server is online and responding."""
        if self.offline:
            return False
        try:
            resp = requests.get(f"{self.base_url}/projects", timeout=2)
            return resp.status_code == 200
        except requests.exceptions.RequestException:
            return False

    def get_or_create_project(self, name: str = DEFAULT_PROJECT_NAME) -> Optional[Dict[str, Any]]:
        """Retrieves or creates a project on the SysML v2 server."""
        if self.offline or not self.is_server_available():
            return None

        try:
            resp = requests.get(f"{self.base_url}/projects", timeout=5)
            resp.raise_for_status()
            for project in resp.json():
                if project.get("name") == name:
                    self.project_id = project.get("@id")
                    return project

            payload = {
                "@type": "Project",
                "name": name,
                "description": "Daedalus Thread Digital Thread Spine"
            }
            create_resp = requests.post(f"{self.base_url}/projects", json=payload, timeout=5)
            create_resp.raise_for_status()
            project = create_resp.json()
            self.project_id = project.get("@id")
            return project
        except requests.exceptions.RequestException as err:
            print(f"Warning: Failed to reach SysML v2 server: {err}")
            return None

    def load_requirements(self, model_dir: Optional[str] = None) -> Dict[str, Any]:
        """Loads mission and airframe requirements.

        Local SysML files are the numeric source of truth. When the REST API is
        up, numeric attributes found on the server override those file values.
        """
        local_reqs = self._load_requirements_from_local_files(model_dir)
        if self.offline or not self.is_server_available():
            return local_reqs

        server_reqs = self._fetch_requirements_from_server()
        if not server_reqs:
            print("[SysML v2 Client] Server has no numeric requirements; using local SysML files.")
            return local_reqs

        merged = dict(local_reqs)
        merged.update(server_reqs)
        return merged

    def _get_json(self, path: str) -> Optional[Any]:
        """GETs a JSON endpoint and returns None on any HTTP or network error."""
        try:
            resp = requests.get(f"{self.base_url}{path}", timeout=5)
            if resp.status_code != 200:
                return None
            return resp.json()
        except requests.exceptions.RequestException:
            return None

    def _fetch_requirements_from_server(self) -> Optional[Dict[str, Any]]:
        """Queries requirement scalars from the REST API.

        Tries the project element list, then the latest commit element list.
        Returns only known numeric keys so a raw element dump cannot replace
        the pipeline's requirement dictionary.
        """
        if not self.project_id:
            project = self.get_or_create_project()
            if not project:
                return None

        elements = self._get_json(f"/projects/{self.project_id}/elements")
        if not elements:
            commits = self._get_json(f"/projects/{self.project_id}/commits") or []
            if commits:
                commit_id = commits[-1].get("@id")
                if commit_id:
                    elements = self._get_json(
                        f"/projects/{self.project_id}/commits/{commit_id}/elements"
                    )
        scalars = extract_requirement_scalars(elements or [])
        return scalars or None

    def _load_requirements_from_local_files(self, model_dir: Optional[str] = None) -> Dict[str, Any]:
        """Parses local SysML v2 files to extract requirement values."""
        if not model_dir:
            # Anchor to repository root / model
            current_dir = os.path.dirname(os.path.abspath(__file__))
            model_dir = os.path.normpath(os.path.join(current_dir, "..", "model"))

        req_file = os.path.join(model_dir, "requirements", "mission_reqs.sysml")
        arch_file = os.path.join(model_dir, "architecture", "airframe.sysml")
        root_file = os.path.join(model_dir, "root.sysml")

        reqs = {
            "maxStallSpeed": 8.5,       # m/s
            "minCruiseSpeed": 16.0,     # m/s
            "minPayloadMass": 0.08,     # kg
            "maxWingspan": 1100.0,      # mm
            "maxWingMass": 0.28,        # kg
            "minFlightDuration": 20.0,  # minutes
            "baselineSpan": 800.0,      # mm
            "totalMass": 0.66,          # kg nominal all-up weight
            "airfoilDesignation": "NACA 2412",
            "airfoilMaxCL": 1.2,
            "airfoilThickness": 0.12,
            "targetAspectRatio": 5.0,
        }

        # Parse mission_reqs.sysml
        if os.path.isfile(req_file):
            with open(req_file, "r", encoding="utf-8") as f:
                content = f.read()
                m_stall = re.search(r"maxStallSpeed\s*=\s*([0-9.]+)", content)
                if m_stall:
                    reqs["maxStallSpeed"] = float(m_stall.group(1))

                m_cruise = re.search(r"minCruiseSpeed\s*=\s*([0-9.]+)", content)
                if m_cruise:
                    reqs["minCruiseSpeed"] = float(m_cruise.group(1))

                m_payload = re.search(r"minPayloadMass\s*=\s*([0-9.]+)", content)
                if m_payload:
                    reqs["minPayloadMass"] = float(m_payload.group(1))

                m_span = re.search(r"maxWingspan\s*=\s*([0-9.]+)", content)
                if m_span:
                    reqs["maxWingspan"] = float(m_span.group(1))

                m_wmass = re.search(r"maxWingMass\s*=\s*([0-9.]+)", content)
                if m_wmass:
                    reqs["maxWingMass"] = float(m_wmass.group(1))

                m_dur = re.search(r"minFlightDuration\s*=\s*([0-9.]+)", content)
                if m_dur:
                    reqs["minFlightDuration"] = float(m_dur.group(1))

        # Parse airframe.sysml
        if os.path.isfile(arch_file):
            with open(arch_file, "r", encoding="utf-8") as f:
                content = f.read()
                m_foil = re.search(r'designation\s*=\s*"([^"]+)"', content)
                if m_foil:
                    reqs["airfoilDesignation"] = m_foil.group(1)
                m_cl = re.search(r"maxCL\s*=\s*([0-9.]+)", content)
                if m_cl:
                    reqs["airfoilMaxCL"] = float(m_cl.group(1))
                m_thick = re.search(r"thicknessRatio\s*=\s*([0-9.]+)", content)
                if m_thick:
                    reqs["airfoilThickness"] = float(m_thick.group(1))
                m_base = re.search(r"baselineSpan\s*=\s*([0-9.]+)", content)
                if m_base:
                    reqs["baselineSpan"] = float(m_base.group(1))

        # Parse root.sysml
        if os.path.isfile(root_file):
            with open(root_file, "r", encoding="utf-8") as f:
                content = f.read()
                m_mass = re.search(r"totalMass\s*=\s*([0-9.]+)", content)
                if m_mass:
                    reqs["totalMass"] = float(m_mass.group(1))

        return reqs

    def post_verification_result(self, verification_report: Dict[str, Any]) -> bool:
        """Posts a verification record to the SysML v2 API server.

        Tries a verification endpoint first, then a commit whose description
        carries the verdict JSON. Failure is logged and does not raise.
        """
        if self.offline or not self.is_server_available():
            print("[SysML v2 Client] Offline mode: Verification recorded locally.")
            return False
        if not self.project_id:
            self.get_or_create_project()
        if not self.project_id:
            print("[SysML v2 Client] No project id; verification recorded locally.")
            return False

        verdict = "Passed" if verification_report.get("overall_pass") else "Failed"
        payload = {
            "@type": "VerificationRecord",
            "name": "Phase1VerificationExecution",
            "verdict": verdict,
            "details": verification_report,
        }
        try:
            url = f"{self.base_url}/projects/{self.project_id}/verifications"
            resp = requests.post(url, json=payload, timeout=5)
            if resp.status_code in (200, 201):
                return True
            commit_payload = {
                "@type": "Commit",
                "description": json.dumps({"verdict": verdict, "report": verification_report}),
            }
            commit_url = f"{self.base_url}/projects/{self.project_id}/commits"
            commit_resp = requests.post(commit_url, json=commit_payload, timeout=5)
            if commit_resp.status_code in (200, 201):
                return True
            print(
                f"[SysML v2 Client] Verification post was not accepted "
                f"(verifications {resp.status_code}, commits {commit_resp.status_code})."
            )
            return False
        except requests.exceptions.RequestException as err:
            print(f"Warning: Failed to post verification record to SysML v2: {err}")
            return False
