from __future__ import annotations

import shutil
import subprocess
import threading
import re
from http.server import ThreadingHTTPServer
from pathlib import Path
from urllib.error import HTTPError
from urllib.request import urlopen

import pytest


REPOSITORY = Path(__file__).parents[1]


@pytest.fixture
def panel_server():
    import sys

    sys.path.insert(0, str(REPOSITORY / "tools"))
    from gimbal_panel import Handler

    server = ThreadingHTTPServer(("127.0.0.1", 0), Handler)
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    try:
        yield server
    finally:
        server.shutdown()
        server.server_close()
        thread.join(timeout=2)


def test_page_is_markup_with_external_stylesheet_and_native_module_entrypoint() -> None:
    page = (REPOSITORY / "web" / "gimbal_panel.html").read_text(encoding="utf-8")

    assert '<link rel="stylesheet" href="/assets/panel.css">' in page
    assert '<script type="module" src="/assets/js/app.js"></script>' in page
    assert "<style>" not in page
    assert "<script>" not in page


@pytest.mark.parametrize(
    ("url", "content_type", "relative_path"),
    (
        ("/assets/panel.css", "text/css", "web/assets/panel.css"),
        ("/assets/js/app.js", "text/javascript", "web/assets/js/app.js"),
        ("/assets/js/api-client.mjs", "text/javascript", "web/assets/js/api-client.mjs"),
        ("/assets/js/camera-panel.mjs", "text/javascript", "web/assets/js/camera-panel.mjs"),
        ("/assets/js/display-mirror.mjs", "text/javascript", "web/assets/js/display-mirror.mjs"),
        ("/assets/js/fan-panel.mjs", "text/javascript", "web/assets/js/fan-panel.mjs"),
        ("/assets/js/motor/model.mjs", "text/javascript", "web/assets/js/motor/model.mjs"),
        ("/assets/js/motor/panel.mjs", "text/javascript", "web/assets/js/motor/panel.mjs"),
        ("/assets/js/motor/speed-control.mjs", "text/javascript", "web/assets/js/motor/speed-control.mjs"),
        ("/assets/js/readiness.mjs", "text/javascript", "web/assets/js/readiness.mjs"),
        ("/assets/js/system-panel.mjs", "text/javascript", "web/assets/js/system-panel.mjs"),
        ("/assets/js/telemetry/imu-panel.mjs", "text/javascript", "web/assets/js/telemetry/imu-panel.mjs"),
        ("/assets/js/telemetry/scale.mjs", "text/javascript", "web/assets/js/telemetry/scale.mjs"),
        ("/assets/js/telemetry/timeline.mjs", "text/javascript", "web/assets/js/telemetry/timeline.mjs"),
        ("/assets/js/telemetry/timeline-renderer.mjs", "text/javascript", "web/assets/js/telemetry/timeline-renderer.mjs"),
        ("/assets/js/telemetry/imu-readout.mjs", "text/javascript", "web/assets/js/telemetry/imu-readout.mjs"),
    ),
)
def test_panel_serves_only_allowlisted_assets_with_expected_content(
    panel_server, url: str, content_type: str, relative_path: str,
) -> None:
    with urlopen(f"http://127.0.0.1:{panel_server.server_port}{url}", timeout=2) as response:
        assert response.status == 200
        assert response.headers["Content-Type"].startswith(content_type)
        assert response.headers["Cache-Control"] == "no-store"
        assert response.read() == (REPOSITORY / relative_path).read_bytes()


def test_panel_does_not_turn_asset_route_into_a_filesystem_reader(panel_server) -> None:
    for path in ("/assets/../../tools/gimbal_panel.py", "/assets/%2e%2e/tools/gimbal_panel.py", "/assets/unknown.js"):
        with pytest.raises(HTTPError) as error:
            urlopen(f"http://127.0.0.1:{panel_server.server_port}{path}", timeout=2)
        assert error.value.code == 404


def test_runtime_identity_hashes_every_asset_loaded_by_the_server() -> None:
    import sys

    sys.path.insert(0, str(REPOSITORY / "tools"))
    from gimbal_panel import STATIC_ASSETS, _runtime_identity

    identity = _runtime_identity("tailnet-panel")
    for path, (_file_path, _content_type, content) in STATIC_ASSETS.items():
        assert identity["artifacts"][str((_file_path).resolve())]
        assert identity["artifacts"][str((_file_path).resolve())] == __import__("hashlib").sha256(content).hexdigest()


def test_native_module_import_graph_is_allowlisted_and_in_the_release_bundle() -> None:
    import sys

    sys.path.insert(0, str(REPOSITORY / "tools"))
    from gimbal_panel import STATIC_ASSET_SPECS
    from gimbal_release import TAILNET_PANEL_RUNTIME_ARTIFACTS
    from gimbal_tailnet_panel_deploy import RUNTIME_PATHS

    asset_files = {path.resolve() for path, _content_type in STATIC_ASSET_SPECS.values()}
    release_files = {(REPOSITORY / relative).resolve() for relative in TAILNET_PANEL_RUNTIME_ARTIFACTS}
    assert set(TAILNET_PANEL_RUNTIME_ARTIFACTS) == set(RUNTIME_PATHS)

    entrypoint = (REPOSITORY / "web/assets/js/app.js").resolve()
    visited: set[Path] = set()
    pending = [entrypoint]
    while pending:
        module = pending.pop()
        if module in visited:
            continue
        visited.add(module)
        assert module.is_file()
        assert module in asset_files, f"module is not served by the panel: {module}"
        assert module in release_files, f"module is missing from the release bundle: {module}"
        for specifier in re.findall(r"\bfrom\s+['\"]([^'\"]+)['\"]", module.read_text(encoding="utf-8")):
            if not specifier.startswith("."):
                continue
            imported = (module.parent / specifier).resolve()
            assert imported.is_relative_to(REPOSITORY / "web/assets/js")
            pending.append(imported)


@pytest.mark.skipif(shutil.which("node") is None, reason="Node.js is needed to exercise native ES modules")
def test_robust_scale_normalizes_baselines_and_marks_outliers_without_losing_extrema() -> None:
    runtime = f"""
import assert from 'node:assert/strict';
import {{robustScale}} from {str((REPOSITORY / 'web/assets/js/telemetry/scale.mjs').as_uri())!r};

const variation = robustScale([39.8, 39.9, 40, 40.1, 40.2]);
assert.ok(variation.max - variation.min < 1);
assert.ok(variation.min < 40 && variation.max > 40);

const shifted = robustScale([139.8, 139.9, 140, 140.1, 140.2]);
assert.ok(shifted.min > 100);
assert.ok(shifted.max > 140);

const outlier = robustScale([...Array(40).fill(12), 900]);
assert.equal(outlier.actualMax, 900);
assert.equal(outlier.clippedHigh, true);

const fixed = robustScale([3.00001, 3.00002, 3.00001], {{minimumSpan: 0.02}});
assert.ok(fixed.max - fixed.min >= 0.02);

const symmetric = robustScale([-2, -1, 1, 2], {{symmetric: true}});
assert.equal(symmetric.min, -symmetric.max);

const empty = robustScale([null, NaN, Infinity]);
assert.equal(empty.count, 0);
assert.equal(empty.actualMin, null);
assert.throws(() => robustScale([1], {{lowerQuantile: 0.9, upperQuantile: 0.1}}), RangeError);
"""
    result = subprocess.run(
        [shutil.which("node") or "node", "--input-type=module", "-e", runtime],
        check=False, capture_output=True, text=True,
    )
    assert result.returncode == 0, result.stdout + result.stderr


@pytest.mark.skipif(shutil.which("node") is None, reason="Node.js is needed to exercise native ES modules")
def test_api_client_keeps_scoped_idempotency_and_does_not_blindly_retry() -> None:
    api_client = (REPOSITORY / "web/assets/js/api-client.mjs").as_uri()
    runtime = f"""
import assert from 'node:assert/strict';
import {{createApiClient}} from {api_client!r};

const requests = [];
let responseMode = 'ok';
let currentTime = 1000;
const client = createApiClient({{
  now: () => currentTime,
  monotonicNow: () => currentTime,
  fetchImpl: async (path, options) => {{
    requests.push({{path, options}});
    if (responseMode === 'network') throw new Error('network disconnected');
    const body = responseMode === 'unknown' ? {{status: 'pending', outcome_unknown: true}} : {{status: 'ok'}};
    return {{ok: responseMode !== 'unknown', status: responseMode === 'unknown' ? 504 : 200,
      headers: new Headers(), json: async () => body}};
  }},
}});

await client.call('/api/fan/mode', {{method: 'POST', body: JSON.stringify({{mode: 'on'}})}});
assert.equal(requests.at(-1).options.headers.get('Idempotency-Key'), null);
await client.call('/api/camera/power', {{method: 'POST', body: JSON.stringify({{enabled: true}})}});
assert.match(requests.at(-1).options.headers.get('Idempotency-Key'), /^camera\\.[0-9a-z]+\\.[a-f0-9-]{{36}}$/);

client.setControlOwnerFromStatus({{status: 'ok', gimbal: {{
  control_owner_instance_id: '0123456789abcdef0123456789abcdef',
  control_owner_time_unix_ms: 1000,
}}, _client_rtt_ms: 0}});
responseMode = 'unknown';
await assert.rejects(client.call('/api/motor/stop', {{method: 'POST', body: '{{"node_id":1}}'}}), /結果未確認/);
const pendingKey = requests.at(-1).options.headers.get('Idempotency-Key');
responseMode = 'ok';
await client.call('/api/motor/stop', {{method: 'POST', body: '{{"node_id":1}}'}});
assert.equal(requests.at(-1).options.headers.get('Idempotency-Key'), pendingKey);
assert.equal(requests.length, 4);
"""
    result = subprocess.run(
        [shutil.which("node") or "node", "--input-type=module", "-e", runtime],
        check=False, capture_output=True, text=True,
    )
    assert result.returncode == 0, result.stdout + result.stderr


@pytest.mark.skipif(shutil.which("node") is None, reason="Node.js is needed to exercise native ES modules")
def test_fan_panel_native_module_behavior() -> None:
    result = subprocess.run(
        [shutil.which("node") or "node", "--test", str(REPOSITORY / "tests/frontend/fan-panel.test.mjs")],
        check=False, capture_output=True, text=True,
    )
    assert result.returncode == 0, result.stdout + result.stderr


@pytest.mark.skipif(shutil.which("node") is None, reason="Node.js is needed to exercise native ES modules")
def test_browser_modules_behavior() -> None:
    test_files = sorted((REPOSITORY / "tests/frontend").glob("*.test.mjs"))
    assert test_files
    result = subprocess.run(
        [shutil.which("node") or "node", "--test", *(str(path) for path in test_files)],
        check=False, capture_output=True, text=True,
    )
    assert result.returncode == 0, result.stdout + result.stderr
