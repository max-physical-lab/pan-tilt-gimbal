/**
 * Map a Pi monotonic time onto the browser clock without trusting either clock's origin: every reply
 * says what the Pi's clock read when it answered (`server_monotonic`), so (arrival − server) is the
 * link latency plus a constant, and its smallest recent value is the best estimate of that constant.
 */
export function createClockMap({samples = 40} = {}) {
  const offsets = [];
  return {
    observe(serverMonotonic, arrivalSeconds) {
      if (!Number.isFinite(serverMonotonic)) return;
      offsets.push(arrivalSeconds - serverMonotonic);
      if (offsets.length > samples) offsets.shift();
    },
    /** Add to a Pi time to get browser seconds (performance.now()/1000). */
    offset: () => (offsets.length ? Math.min(...offsets) : 0),
    ready: () => offsets.length > 0,
    reset() { offsets.length = 0; },
  };
}
