// NaN/Infinity guards: a single non-finite number written into an object transform or a shader uniform
// poisons the matrices, the bloom pass then renders black squares. Everything that comes from the network
// goes through these before it touches the scene.

export const isNum = (v) => typeof v === 'number' && Number.isFinite(v);
export const finite = (v, fallback = 0) => (isNum(v) ? v : fallback);
export const wrapPi = (a) => Math.atan2(Math.sin(a), Math.cos(a));

// Copies the finite fields of `src` (keys of `keys`) into `dst`; returns false and leaves `dst` untouched
// for the whole object if any field is missing or non-finite (hold the last good value).
export function assignFinite(dst, src, keys) {
  if (!src) return false;
  for (const k of keys) if (!isNum(src[k])) return false;
  for (const k of keys) dst[k] = src[k];
  return true;
}

// Restores any non-finite field of `obj` from `good`, otherwise stores the value as the new good one.
export function sanitize(obj, good, keys) {
  let ok = true;
  for (const k of keys) { if (!isNum(obj[k])) { obj[k] = good[k]; ok = false; } else good[k] = obj[k]; }
  return ok;
}

// Uniform / scalar setters that ignore non-finite input.
export const setValue = (uniform, v) => { if (isNum(v)) uniform.value = v; return isNum(v); };
export const setXYZ = (o, x, y, z) => { if (isNum(x) && isNum(y) && isNum(z)) { o.set(x, y, z); return true; } return false; };

// Stale-stream state for the 'NO DATA' badge: seconds since the last good sample, or null while fresh.
export const staleSeconds = (nowMs, lastGoodMs, limitMs = 1000) => (lastGoodMs == null || nowMs - lastGoodMs > limitMs ? (lastGoodMs == null ? Infinity : (nowMs - lastGoodMs) / 1000) : null);
