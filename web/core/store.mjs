/** Latest-value store plus a bounded sample ring for charts. */
export function createStore(initial) {
  let value = initial;
  const subscribers = new Set();
  return {
    get: () => value,
    set(next) {
      value = next;
      subscribers.forEach(listener => listener(value));
    },
    subscribe(listener) {
      subscribers.add(listener);
      listener(value);
      return () => subscribers.delete(listener);
    },
  };
}

export function createRing(capacity) {
  const items = [];
  return {
    push(item) {
      items.push(item);
      if (items.length > capacity) items.shift();
    },
    items: () => items,
    clear: () => { items.length = 0; },
  };
}
