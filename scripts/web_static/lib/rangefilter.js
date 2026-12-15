// Display filter for the ultrasonic range: median of the last 3 raw samples rejects single-sample outliers, an exponential
// glide (time constant TAU) smooths the rest, and two consecutive raw samples that agree on a far-away value snap the
// display (a real new obstacle). No allocation after construction; the raw samples are never modified.
export const TAU = 0.12, JUMP = 0.25;       // seconds, metres

export class RangeFilter {
  constructor(tau = TAU, jump = JUMP) { this.tau = tau; this.jump = jump; this.reset(); }
  reset() { this.a = this.b = this.c = 0; this.n = 0; this.value = 0; this.target = 0; this.far = 0; this.has = false; }
  push(r) {                                    // a new raw sample (metres)
    this.c = this.b; this.b = this.a; this.a = r; this.n++;
    if (!this.has) { this.value = this.target = r; this.has = true; this.far = 0; return; }
    const prevFar = this.far;
    if (Math.abs(r - this.value) > this.jump) this.far = r; else this.far = 0;
    if (this.far && prevFar && Math.abs(this.far - prevFar) <= this.jump) { this.value = this.target = r; return; }   // persistent jump: snap
    if (this.n >= 3) { const { a, b, c } = this; this.target = Math.max(Math.min(a, b), Math.min(Math.max(a, b), c)); }   // median of 3
    else this.target = r;
  }
  step(dt) {                                   // advance the glide by dt seconds; returns the displayed range
    this.value += (this.target - this.value) * (1 - Math.exp(-Math.max(0, dt) / this.tau));
    return this.value;
  }
}
