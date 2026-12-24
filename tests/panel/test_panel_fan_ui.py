from pathlib import Path
import shutil
import subprocess

import pytest
from waiting import LONGER_THAN_A_STOP


@pytest.mark.skipif(shutil.which("node") is None, reason="Node.js is needed to exercise the browser API module")
def test_non_motor_and_legacy_controls_have_scoped_idempotency() -> None:
    client_path = Path(__file__).parents[2] / "web" / "core" / "control-client.mjs"
    runtime = r"""
const assert = require('node:assert/strict');
const {pathToFileURL} = require('node:url');
const requests = [];
const response = () => ({ok: true, status: 200, headers: new Headers(), json: async () => ({status: 'ok'})});
(async () => {
  const {createGimbalControlApiClient} = await import(pathToFileURL(process.argv[1]).href);
  const client = createGimbalControlApiClient({fetchImpl: async (path, options) => {
    requests.push({path, options});
    return response();
  }});
  const setStatus = data => client.observeStatus({...data, _client_rtt_ms: 2});
  await client.call('/api/fan/mode', {method: 'POST', body: JSON.stringify({mode: 'on'})});
  await client.call('/api/camera/power', {method: 'POST', body: JSON.stringify({enabled: true})});
  assert.equal(requests[0].options.headers.get('Idempotency-Key'), null);
  assert.match(requests[1].options.headers.get('Idempotency-Key'), /^camera\.[0-9a-z]+\.[a-f0-9-]{36}$/);
  await assert.rejects(
    client.call('/api/motor/stop', {method: 'POST', body: JSON.stringify({node_id: 1})}),
    /控制服務狀態尚未就緒/,
  );
  assert.equal(requests.length, 2); // fail closed before any CAN mutation request

  setStatus({status: 'ok', gimbal: {axes: []}}); // confirmed legacy monolith response shape
  await client.call('/api/motor/stop', {method: 'POST', body: JSON.stringify({node_id: 1})});
  assert.equal(requests[2].options.headers.get('Idempotency-Key'), null);

  setStatus({status: 'ok', gimbal: {control_owner_instance_id: null}}); // new facade capability, incomplete identity
  await assert.rejects(
    client.call('/api/motor/stop', {method: 'POST', body: JSON.stringify({node_id: 1})}),
    /控制服務狀態尚未就緒/,
  );
  assert.equal(requests.length, 3); // a broken new facade must not downgrade to legacy

  setStatus({
    status: 'ok',
    gimbal: {
      control_owner_instance_id: 'a'.repeat(32),
      control_owner_time_unix_ms: Date.now(),
    },
  });
  await client.call('/api/motor/stop', {method: 'POST', body: JSON.stringify({node_id: 1})});
  assert.match(requests[3].options.headers.get('Idempotency-Key'), /^a{32}\.[0-9a-z]+\.[a-f0-9-]{36}$/);
})().catch(error => { console.error(error); process.exitCode = 1; });
"""
    subprocess.run(
        [shutil.which("node") or "node", "-e", runtime, str(client_path)],
        check=True,
        timeout=LONGER_THAN_A_STOP,
    )



