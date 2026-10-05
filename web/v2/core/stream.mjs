/** Server-sent events with reconnect and a connection state: connecting | open | stale. */
export function openStream(url, {onMessage, onState = () => {}, staleMs = 1500, retryMs = 2000}) {
  let source;
  let state = 'connecting';
  let lastAt = 0;
  let closed = false;
  const setState = next => {
    if (next !== state) {
      state = next;
      onState(next);
    }
  };

  function connect() {
    source = new EventSource(url);
    source.onopen = () => setState('open');
    source.onmessage = event => {
      lastAt = performance.now();
      setState('open');
      try {
        onMessage(JSON.parse(event.data));
      } catch {
        // a malformed frame is dropped; the next one replaces it
      }
    };
    source.onerror = () => {
      setState('connecting');
      if (source.readyState === EventSource.CLOSED && !closed) setTimeout(connect, retryMs);
    };
  }

  const watchdog = setInterval(() => {
    if (state === 'open' && performance.now() - lastAt > staleMs) setState('stale');
  }, 500);
  connect();
  return {
    close() {
      closed = true;
      clearInterval(watchdog);
      source.close();
    },
  };
}
