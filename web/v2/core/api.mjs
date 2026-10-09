/** The only place the v2 pages touch fetch: JSON in, JSON out, one error type. */
export class ApiError extends Error {
  constructor(message, status = 0) {
    super(message);
    this.status = status;
  }
}

export function createApi(base = '', {timeoutMs = 4000} = {}) {
  async function request(method, path, body) {
    const abort = new AbortController();
    const timer = setTimeout(() => abort.abort(), timeoutMs);
    try {
      const response = await fetch(base + path, {
        method,
        // GETs revalidate (ETag -> 304 when unchanged); a mutation is never cached.
        cache: method === 'GET' ? 'no-cache' : 'no-store',
        signal: abort.signal,
        headers: body === undefined ? undefined : {'Content-Type': 'application/json'},
        body: body === undefined ? undefined : JSON.stringify(body),
      });
      const data = await response.json().catch(() => ({}));
      if (!response.ok || data.status === 'error') {
        throw new ApiError(data.message || `HTTP ${response.status}`, response.status);
      }
      return data;
    } catch (error) {
      if (error instanceof ApiError) throw error;
      throw new ApiError(error?.name === 'AbortError' ? '請求逾時' : '無法連線');
    } finally {
      clearTimeout(timer);
    }
  }
  return {get: path => request('GET', path), post: (path, body = {}) => request('POST', path, body)};
}

/** Send only the newest value, never more than one request in flight (slider-safe). */
export function latestWins(send, onError = () => {}) {
  let busy = false;
  let pending;
  async function drain() {
    if (busy) return;
    busy = true;
    try {
      while (pending !== undefined) {
        const value = pending;
        pending = undefined;
        await send(value).catch(onError);
      }
    } finally {
      busy = false;
    }
  }
  return value => {
    pending = value;
    drain();
  };
}
