// Telemetry timeline: samples carry device timestamps; rendering runs ~50 ms behind the newest
// sample and interpolates (or extrapolates briefly), snapping after a gap > 0.5 s. No allocations
// after construction: sample() writes into a caller-supplied output object.

const FIELDS = ['x', 'y', 'z', 'yaw', 'roll', 'pitch', 'left', 'right'];
const HANDLING = ['lift', 'liftX', 'liftY'];
const ANGLES = new Set(['yaw', 'roll', 'pitch']);
const wrap = (a) => Math.atan2(Math.sin(a), Math.cos(a));

// Interpolate the shortest arc between two unit quaternions in wire order (w, x, y, z).
function interpolateQuaternion(a, b, f, out) {
  const dot = a.qw * b.qw + a.qx * b.qx + a.qy * b.qy + a.qz * b.qz;
  const angle = Math.abs(dot) > 0.9995 ? 0 : Math.acos(Math.abs(dot));
  const sinAngle = Math.sin(angle);
  const wa = angle ? Math.sin((1 - f) * angle) / sinAngle : 1 - f;
  const wb = (dot < 0 ? -1 : 1) * (angle ? Math.sin(f * angle) / sinAngle : f);
  copyQuaternion(out, wa * a.qw + wb * b.qw, wa * a.qx + wb * b.qx, wa * a.qy + wb * b.qy, wa * a.qz + wb * b.qz);
}

function copyQuaternion(out, w, x, y, z) {
  const n = Math.hypot(w, x, y, z);
  out.hasQ = Number.isFinite(n) && n > 1e-6 ? 1 : 0;
  out.qw = out.hasQ ? w / n : 1;
  out.qx = out.hasQ ? x / n : 0;
  out.qy = out.hasQ ? y / n : 0;
  out.qz = out.hasQ ? z / n : 0;
}

// Body-frame components of world up determine which wheel or caster reaches the plane first.
export function floorContact({radius, halfTrack, width, casterX, casterZ, bodySize, bodyCenter}, upX, upY, upZ) {
  const wheel = radius * Math.sqrt(Math.max(0, 1 - upY * upY)) + (halfTrack + width / 2) * Math.abs(upY);
  const caster = radius + casterZ - casterX * upX - casterZ * upZ;
  const body = 0.5 * (bodySize[0] * Math.abs(upX) + bodySize[1] * Math.abs(upY) + bodySize[2] * Math.abs(upZ))
    - (bodyCenter[0] * upX + bodyCenter[1] * upY + bodyCenter[2] * upZ);
  return Math.max(wheel, caster, body) - radius;
}

export class TelemetryBuffer {
  constructor(capacity = 64, delayMs = 50, gapMs = 500, extrapMs = 100) {
    this.cap = capacity; this.delay = delayMs; this.gap = gapMs; this.extrap = extrapMs;
    this.t = new Float64Array(capacity);
    this.v = [...FIELDS, ...HANDLING].map(() => new Float64Array(capacity));
    this.q = Array.from({length: capacity}, () => ({}));
    this.n = 0; this.head = 0;       // ring: newest at (head-1)
    this.offset = null;              // local ms - device ms (tracks the minimum: least-delayed sample)
    this.rejects = 0;
  }
  reset() { this.n = 0; this.head = 0; this.offset = null; this.rejects = 0; }
  push(tMs, localMs, s) {
    if (!Number.isFinite(tMs) || !Number.isFinite(localMs)) return false;
    for (let k = 0; k < FIELDS.length; k++) if (!Number.isFinite(s[FIELDS[k]])) return false;   // never buffer NaN
    const newest = this.n ? this.t[(this.head - 1 + this.cap) % this.cap] : -Infinity;
    if (tMs === newest) return false;                                                     // repeat of the same sample
    if (tMs < newest) {                                                                   // out of order
      // A robot reboot (device clock restarts) or one bad stamp must not freeze the pose for good.
      if (++this.rejects < 5) return false;
      this.reset();
    }
    this.rejects = 0;
    const off = localMs - tMs;
    this.offset = this.offset === null || off < this.offset ? off : this.offset + 0.02 * (off - this.offset);
    const i = this.head;
    this.t[i] = tMs;
    for (let k = 0; k < FIELDS.length; k++) this.v[k][i] = s[FIELDS[k]];
    for (let k = 0; k < HANDLING.length; k++) this.v[FIELDS.length + k][i] = Number.isFinite(s[HANDLING[k]]) ? s[HANDLING[k]] : 0;
    if (Array.isArray(s.q) && s.q.length === 4) copyQuaternion(this.q[i], ...s.q);
    else this.q[i].hasQ = 0;
    this.head = (i + 1) % this.cap; if (this.n < this.cap) this.n++;
    return true;
  }
  idx(k) { return (this.head - 1 - k + 2 * this.cap) % this.cap; }   // k = 0 newest
  // Fills out[field] for the display time `localMs`; returns false while empty.
  sample(localMs, out) {
    if (!this.n) return false;
    const target = localMs - this.offset - this.delay;
    const newest = this.idx(0), tn = this.t[newest];
    if (this.n === 1) { this.copy(newest, out); return true; }
    const prev = this.idx(1);
    if (target >= tn) {                        // ahead of the data: extrapolate a little
      const dt = tn - this.t[prev];
      if (dt > this.gap) { this.copy(newest, out); return true; }
      const e = Math.min(target - tn, this.extrap), f = e / dt;
      for (let k = 0; k < FIELDS.length; k++) {
        const a = this.v[k][prev], b = this.v[k][newest];
        out[FIELDS[k]] = ANGLES.has(FIELDS[k]) ? wrap(b + wrap(b - a) * f) : b + (b - a) * f;
      }
      this.handling(newest, newest, 0, out);
      this.copyOrientation(newest, out);   // Hold orientation during extrapolation.
      return true;
    }
    for (let k = 1; k < this.n; k++) {
      const lo = this.idx(k), hi = this.idx(k - 1);
      if (this.t[lo] <= target) {
        const span = this.t[hi] - this.t[lo];
        if (span > this.gap) { this.copy(hi, out); return true; }     // gap: snap
        const f = (target - this.t[lo]) / span;
        for (let q = 0; q < FIELDS.length; q++) {
          const a = this.v[q][lo], b = this.v[q][hi];
          out[FIELDS[q]] = ANGLES.has(FIELDS[q]) ? wrap(a + wrap(b - a) * f) : a + (b - a) * f;
        }
        this.handling(lo, hi, f, out);
        if (this.q[lo].hasQ && this.q[hi].hasQ) interpolateQuaternion(this.q[lo], this.q[hi], f, out);
        else this.copyOrientation(f < 1 ? lo : hi, out);
        return true;
      }
    }
    this.copy(this.idx(this.n - 1), out);      // older than everything buffered
    return true;
  }
  copy(i, out) {
    for (let k = 0; k < FIELDS.length; k++) out[FIELDS[k]] = this.v[k][i];
    this.handling(i, i, 0, out);
    this.copyOrientation(i, out);
  }
  handling(lo, hi, f, out) {
    for (let k = 0; k < HANDLING.length; k++) {
      const field = this.v[FIELDS.length + k];
      out[HANDLING[k]] = field[lo] + f * (field[hi] - field[lo]);
    }
  }
  copyOrientation(i, out) {
    const {hasQ, qw, qx, qy, qz} = this.q[i];
    out.hasQ = hasQ;
    out.qw = hasQ ? qw : 1;
    out.qx = hasQ ? qx : 0;
    out.qy = hasQ ? qy : 0;
    out.qz = hasQ ? qz : 0;
  }
}

// Linear interpolation of an angle by the shortest way (exported for tests).
export const lerpAngle = (a, b, f) => wrap(a + wrap(b - a) * f);
