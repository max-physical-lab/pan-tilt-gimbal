from __future__ import annotations

import shutil
import subprocess
from pathlib import Path

import pytest
from waiting import LONGER_THAN_A_STOP

WEB = Path(__file__).parents[2] / "web"

SCRIPT = f"""
import assert from 'node:assert/strict';

const listeners = [];
globalThis.document = {{
  hidden: false,
  addEventListener: (type, fn) => listeners.push([type, fn]),
  removeEventListener: (type, fn) => {{ const i = listeners.findIndex(l => l[0] === type && l[1] === fn); if (i >= 0) listeners.splice(i, 1); }},
}};
const {{createPoller}} = await import('file://{WEB}/core/poll.mjs');
const {{createApi}} = await import('file://{WEB}/core/api.mjs');
const sleep = ms => new Promise(resolve => setTimeout(resolve, ms));

let calls = 0;
const poller = createPoller(async () => ++calls, 20);
poller.start();
await sleep(70);
assert.ok(calls >= 2, 'visible tab polls');

document.hidden = true;
await sleep(40);
const frozen = calls;
await sleep(100);
assert.equal(calls, frozen, 'hidden tab does not poll');

document.hidden = false;
for (const [type, fn] of [...listeners]) if (type === 'visibilitychange') fn();
await sleep(15);
assert.ok(calls > frozen, 'becoming visible polls immediately');

poller.stop();
assert.equal(listeners.length, 0, 'stop unsubscribes from visibility changes');
const stopped = calls;
await sleep(60);
assert.equal(calls, stopped);

// GETs revalidate with the server's ETag; mutations are never cached.
const seen = [];
globalThis.fetch = async (url, init) => {{ seen.push(init.cache); return {{ok: true, json: async () => ({{status: 'ok'}})}}; }};
const api = createApi('');
await api.get('/api/status');
await api.post('/api/motor/stop', {{}});
assert.deepEqual(seen, ['no-cache', 'no-store']);
"""


@pytest.mark.skipif(shutil.which("node") is None, reason="node is required for the web module tests")
def test_polling_pauses_in_hidden_tabs_and_gets_revalidate() -> None:
    result = subprocess.run(["node", "--input-type=module", "-e", SCRIPT], capture_output=True, text=True, timeout=LONGER_THAN_A_STOP)
    assert result.returncode == 0, result.stderr
