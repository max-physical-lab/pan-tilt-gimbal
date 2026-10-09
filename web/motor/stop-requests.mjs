export function createAxisStopRequestQueue({
  isActionPending,
  waitForAction,
  onAccepted,
  submit,
}) {
  const requests = [];
  const pendingByAxis = new Map();
  const blockedAxes = new Set();
  let draining = false;

  async function drain() {
    if (draining) return;
    draining = true;
    try {
      while (requests.length > 0) {
        const request = requests.shift();
        try {
          while (isActionPending()) await waitForAction();
          const result = await submit(request.nodeId);
          if (result === false) throw new Error('停止尚未確認。');
          blockedAxes.delete(request.nodeId);
          request.resolve(result);
        } catch (error) {
          request.reject(error);
        } finally {
          pendingByAxis.delete(request.nodeId);
        }
      }
    } finally {
      draining = false;
      if (requests.length > 0) void drain();
    }
  }

  function request(nodeId) {
    const existing = pendingByAxis.get(nodeId);
    if (existing) {
      return {accepted: true, queued: true, deduplicated: true, promise: existing.promise};
    }

    let resolve;
    let reject;
    const promise = new Promise((resolvePromise, rejectPromise) => {
      resolve = resolvePromise;
      reject = rejectPromise;
    });
    const queued = isActionPending() || draining || requests.length > 0;
    const entry = {nodeId, promise, resolve, reject};
    blockedAxes.add(nodeId);
    requests.push(entry);
    pendingByAxis.set(nodeId, entry);
    onAccepted(nodeId, {queued});
    void drain();
    return {accepted: true, queued, deduplicated: false, promise};
  }

  return {
    isBlocked: nodeId => blockedAxes.has(nodeId),
    request,
  };
}
