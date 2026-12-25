from __future__ import annotations

from pathlib import Path
import shutil
import subprocess

import pytest


CLIENT = Path(__file__).parents[2] / "web" / "core" / "control-client.mjs"


@pytest.mark.skipif(shutil.which("node") is None, reason="Node.js is required for browser module contract tests")
def test_api_client_preserves_owner_interlock_retry_and_emergency_stop_contracts() -> None:
    script = r"""
      import assert from 'node:assert/strict';
      import {pathToFileURL} from 'node:url';
      const {createGimbalControlApiClient} = await import(pathToFileURL(process.argv[1]).href);

      const calls = [];
      const responses = [];
      const client = createGimbalControlApiClient({
        fetchImpl: async (path, options) => {
          calls.push({path, options});
          const response = responses.shift();
          if (response instanceof Error) throw response;
          return response;
        },
      });
      const response = (payload, status = 200) => ({
        ok: status >= 200 && status < 300,
        status,
        headers: new Headers({'X-Request-ID': 'request-id'}),
        json: async () => structuredClone(payload),
      });

      await assert.rejects(
        client.call('/api/motor/stop', {method: 'POST', body: '{}'}),
        /控制服務狀態尚未就緒/,
      );
      assert.equal(calls.length, 0, 'unknown owner must block control mutation before transport');

      responses.push(response({status: 'ok'}));
      await client.call('/api/camera/power', {method: 'POST', body: '{"enabled":true}'});
      assert.equal(calls.at(-1).options.headers.get('Idempotency-Key'), null);

      client.observeStatus({status: 'ok', _client_rtt_ms: 20, gimbal: {control_owner_instance_id: 'a'.repeat(32)}});
      client.emergencyStopAll();
      await assert.rejects(client.call('/api/motor/stop', {method: 'POST', body: '{}'}), /控制服務狀態尚未就緒/);
      assert.equal(calls.length, 1, 'an owner without its clock cannot stamp a key');

      const owner = 'a'.repeat(32);
      client.observeStatus({
        status: 'ok',
        _client_rtt_ms: 20,
        gimbal: {control_owner_instance_id: owner, control_owner_time_unix_ms: Date.now()},
      });
      responses.push(response({status: 'pending', outcome_unknown: true}, 503));
      await assert.rejects(
        client.call('/api/motor/stop', {method: 'POST', body: '{"node_id":1}'}),
        /重做相同操作會沿用此識別碼/,
      );
      const firstKey = calls.at(-1).options.headers.get('Idempotency-Key');
      assert.match(firstKey, new RegExp(`^${owner}\\.`));

      responses.push(response({status: 'ok'}));
      const result = await client.call('/api/motor/stop', {method: 'POST', body: '{"node_id":1}'});
      assert.equal(calls.at(-1).options.headers.get('Idempotency-Key'), firstKey);
      assert.equal(result.status, 'ok');
      assert.equal(typeof result._client_rtt_ms, 'number');

      client.emergencyStopAll();
      assert.deepEqual(calls.slice(-2).map(({path}) => path), ['/api/motor/stop', '/api/motor/stop']);
      assert.ok(calls.at(-2).options.keepalive);
      assert.equal(calls.at(-2).options.credentials, 'same-origin');
      assert.match(calls.at(-2).options.headers['Idempotency-Key'], new RegExp(`^${owner}\\.`));
      const stopKey = calls.at(-2).options.headers['Idempotency-Key'];
      client.emergencyStopAll();
      assert.equal(calls.at(-2).options.headers['Idempotency-Key'], stopKey);
      client.clearEmergencyStopKey(1);
      client.emergencyStopAll();
      assert.notEqual(calls.at(-2).options.headers['Idempotency-Key'], stopKey);

      // a status page from the shared cache: its clock stood still since it was built
      responses.push({...response({status: 'ok', gimbal: {control_owner_instance_id: owner, control_owner_time_unix_ms: Date.now() - 900}}),
        headers: new Headers({'X-Response-Age-Seconds': '0.900'})});
      client.observeStatus(await client.call('/api/status'));
      responses.push(response({status: 'ok'}));
      await client.call('/api/motor/zero', {method: 'POST', body: '{"node_id":1}'});
      const stamp = parseInt(calls.at(-1).options.headers.get('Idempotency-Key').split('.')[1], 36);
      assert.ok(Math.abs(stamp - Date.now()) < 500, `stamped ${stamp - Date.now()} ms off`);

      const restarted = 'b'.repeat(32);
      responses.push(response({error: 'stale_control_owner', retry_requires_new_key: true, control_owner_instance_id: restarted}, 409));
      await assert.rejects(client.call('/api/motor/zero', {method: 'POST', body: '{"node_id":1}'}), /再次操作會建立新識別碼/);
      responses.push(response({status: 'ok'}));
      await client.call('/api/motor/zero', {method: 'POST', body: '{"node_id":1}'});
      assert.match(calls.at(-1).options.headers.get('Idempotency-Key'), new RegExp(`^${restarted}\\.`));
    """
    result = subprocess.run(
        [shutil.which("node") or "node", "--input-type=module", "-e", script, str(CLIENT)],
        check=False,
        capture_output=True,
        text=True,
    )

    assert result.returncode == 0, result.stderr
