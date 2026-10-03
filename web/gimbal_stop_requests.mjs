export function createAxisStopRequestQueue({
  isActionPending,
  waitForAction,
  onAccepted,
  submit,
}) {
  const requests = [];
  const pendingByAxis = new Map();
  let draining = false;

  async function drain() {
    if (draining) return;
    draining = true;
    try {
      while (requests.length > 0) {
        while (isActionPending()) await waitForAction();
        const request = requests.shift();
        try {
          request.resolve(await submit(request.nodeId));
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
    requests.push(entry);
    pendingByAxis.set(nodeId, entry);
    onAccepted(nodeId, {queued});
    void drain();
    return {accepted: true, queued, deduplicated: false, promise};
  }

  return {request};
}
