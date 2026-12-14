"""Unit tests for the SysML v2 client module."""

from middleware.sysml_client import SysMLClient


def test_sysml_client_offline_loading():
    """Verifies that the offline fallback correctly extracts requirements from SysML files."""
    client = SysMLClient(offline=True)
    assert not client.is_server_available()

    reqs = client.load_requirements()
    assert reqs["maxStallSpeed"] == 8.5
    assert reqs["minCruiseSpeed"] == 16.0
    assert reqs["minPayloadMass"] == 0.08
    assert reqs["maxWingspan"] == 1100.0
    assert reqs["maxWingMass"] == 0.28
    assert reqs["minFlightDuration"] == 20.0
    assert reqs["baselineSpan"] == 800.0
    assert reqs["totalMass"] == 0.66
    assert reqs["airfoilDesignation"] == "NACA 2412"
    assert reqs["airfoilMaxCL"] == 1.2


def test_sysml_client_post_offline():
    """Verifies posting verification records in offline mode completes without error."""
    client = SysMLClient(offline=True)
    success = client.post_verification_result({"overall_pass": True})
    assert not success  # In offline mode, does not attempt network post


def test_live_server_merges_numeric_requirements_and_posts_verdict():
    """A local HTTP stand-in for the SysML v2 API overrides scalars and accepts a verdict."""
    import json
    import threading
    from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, format, *args):
            return

        def _send(self, code, body):
            raw = json.dumps(body).encode("utf-8")
            self.send_response(code)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(raw)))
            self.end_headers()
            self.wfile.write(raw)

        def do_GET(self):
            if self.path == "/projects":
                self._send(200, [{"name": "Icarus-DT1", "@id": "proj-1"}])
                return
            if self.path == "/projects/proj-1/elements":
                self._send(200, [{"name": "maxStallSpeed", "value": 7.5}])
                return
            self._send(404, {})

        def do_POST(self):
            length = int(self.headers.get("Content-Length", "0"))
            self.rfile.read(length)
            if self.path.endswith("/verifications"):
                self._send(201, {"accepted": True})
                return
            self._send(404, {})

    server = ThreadingHTTPServer(("127.0.0.1", 0), Handler)
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    try:
        port = server.server_address[1]
        client = SysMLClient(base_url=f"http://127.0.0.1:{port}", offline=False)
        reqs = client.load_requirements()
        assert reqs["maxStallSpeed"] == 7.5
        assert reqs["baselineSpan"] == 800.0
        assert client.post_verification_result({"overall_pass": True}) is True
    finally:
        server.shutdown()
