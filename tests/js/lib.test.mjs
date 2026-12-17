// node tests for the page's pure modules; run by tests/test_teleop_web_3d.py (reads JSON fixtures from argv[2])
import { readFileSync } from 'node:fs';
import assert from 'node:assert/strict';
import { TelemetryBuffer, lerpAngle } from '../../scripts/web_static/lib/interp.js';
import { buildFrameTree, worldMatrix, position, sonarHit, transformPoint } from './frames.js';
import { decodeBlock, BlockCache } from '../../scripts/web_static/lib/mapblock.js';
import { RangeFilter } from '../../scripts/web_static/lib/rangefilter.js';
import { mapXrInput } from '../../scripts/web_static/lib/xrinput.js';
import { powerPill } from '../../scripts/web_static/lib/power.js';
import { parkingInterval } from '../../scripts/web_static/lib/proximity.js';
import { isNum, finite, assignFinite, sanitize, setValue, setXYZ, staleSeconds } from '../../scripts/web_static/lib/finite.js';

const fx = JSON.parse(readFileSync(process.argv[2], 'utf8'));
const near = (a, b, tol, msg) => assert.ok(Math.abs(a - b) <= tol, `${msg}: ${a} vs ${b}`);
assert.equal(parkingInterval(null), null);
assert.equal(parkingInterval(0.42), null);
assert.ok(parkingInterval(0.42, true) > parkingInterval(0.25));
assert.ok(parkingInterval(0.25) > parkingInterval(0.10));
assert.equal(parkingInterval(0.08), 150);

// --- frames: composed world positions match Python's URDF composition within 1 mm
const tree = buildFrameTree(fx.frames);
for (const c of fx.cases) {
  const m = worldMatrix(tree, c.link, c.pose, c.roll, c.pitch, c.wheel);
  const p = position(m);
  for (let i = 0; i < 3; i++) near(p[i], c.expect[i], 1e-3, `${c.link} ${c.name}[${i}]`);
}
{ // sonar hit for pose (1, 0, 90 deg), range 0.5: sonar_link 0.1065 ahead (transducer midpoint), heading +y => (1, 0.6065, 0.0605)
  const h = sonarHit(tree, { x: 1, y: 0, yaw: Math.PI / 2 }, 0, 0, 0.5);
  near(h[0], 1.0, 1e-6, 'hit x'); near(h[1], 0.6065, 1e-6, 'hit y'); near(h[2], 0.0605, 1e-6, 'hit z');
}

// --- interpolation: smooth, ~50 ms behind, snaps over a gap, shortest-way angles
{
  const b = new TelemetryBuffer(); const out = {};
  const S = (x, yaw = 0) => ({ x, y: 0, z: x / 10, yaw, roll: 0, pitch: 0, left: x, right: x });
  for (let i = 0; i <= 10; i++) b.push(i * 50, 1000 + i * 50, S(i * 0.05));   // 1 m/s, 20 Hz
  assert.ok(b.sample(1000 + 500 + 50, out));                                  // display = newest + 50 ms - 50 ms delay
  near(out.x, 0.5, 1e-6, 'x at newest');
  b.sample(1000 + 275 + 50, out); near(out.x, 0.275, 1e-6, 'x interpolated');
  near(out.z, 0.0275, 1e-6, 'z interpolated in the same pose sample');
  b.sample(1000 + 500 + 150, out); near(out.x, 0.6, 1e-6, 'extrapolation capped at 100 ms');
  const g = new TelemetryBuffer();
  g.push(0, 0, S(0)); g.push(50, 50, S(0.05)); g.push(1000, 1000, S(2));        // 950 ms gap
  g.sample(1000 - 25, out); near(out.x, 2, 1e-9, 'snap across a gap');
  near(lerpAngle(3.0, -3.0, 0.5), Math.PI, 0.2, 'angle wraps the short way');
  const a = new TelemetryBuffer(); a.push(0, 0, S(0, 3.1)); a.push(100, 100, S(0, -3.1));
  a.sample(100 + 50 - 0, out); assert.ok(Math.abs(Math.abs(out.yaw) - Math.PI) < 0.1, 'yaw via the short arc');
}

// --- map block decode equals Python's encoding
{
  const d = decodeBlock(fx.block.d);
  assert.deepEqual(Array.from(d.sdf), fx.block.sdf); assert.deepEqual(Array.from(d.w), fx.block.w); assert.deepEqual(Array.from(d.occ), fx.block.occ);
  const c = new BlockCache(); const ch = c.apply({ epoch: 1, rev: 3, res: 0.04, trunc: 0.08, blocks: [{ b: fx.block.b, d: fx.block.d }] });
  assert.equal(ch.length, 1); assert.equal(c.apply({ epoch: 1, rev: 2, blocks: [{ b: fx.block.b, d: fx.block.d }] }).length, 0);   // stale diff ignored
  assert.equal(c.apply({ epoch: 2, rev: 0, blocks: [] }).length, 0); assert.equal(c.blocks.size, 0);                              // new epoch clears
  // Measure decoder CPU time independently of runner scheduling and cold JIT startup.
  for (let r = 0; r < 20; r++) decodeBlock(fx.block.d);
  const start = process.cpuUsage(); let n = 0;
  for (let r = 0; r < 100; r++) { const x = decodeBlock(fx.block.d); for (let i = 0; i < 256; i++) if (x.occ[i] >= 6) n++; }
  const cpu = process.cpuUsage(start), ms = (cpu.user + cpu.system) / 1000;
  assert.equal(n, fx.block.occ.filter(v => v >= 6).length * 100);
  console.log(`map decode x100 blocks: ${ms.toFixed(2)} ms CPU`);
  assert.ok(ms < 200, 'decode too slow');
}

// --- XR input mapping: deadman on right grip, A/X stop, deadzone, tracking loss
{
  const o = {}; const pad = (axes, grip, a) => ({ axes, buttons: [{}, { pressed: grip }, {}, {}, { pressed: a }] });
  mapXrInput(pad([0, 0, 0.0, -1.0], true, false), null, o); assert.ok(o.active && o.f > 0.99 && o.t === 0);
  mapXrInput(pad([0, 0, 0.0, -1.0], false, false), null, o); assert.ok(!o.active && o.f === 0, 'no grip -> zero');
  mapXrInput(pad([0, 0, 0.0, -1.0], true, true), null, o); assert.ok(o.stop && !o.active, 'A = stop');
  mapXrInput(pad([0, 0, 0.0, -1.0], true, false), pad([], false, true), o); assert.ok(o.stop, 'X = stop');
  mapXrInput(pad([0, 0, 0.1, -0.1], true, false), null, o); assert.ok(o.active && o.f === 0 && o.t === 0, 'deadzone');
  mapXrInput(null, null, o); assert.ok(!o.active && o.f === 0, 'tracking lost -> zero');
}
// --- ultrasonic display filter: outlier rejection, glide, snap on a persistent jump
{
  const f = new RangeFilter(); f.push(1.0); assert.equal(f.step(0.016), 1.0, 'first sample shows at once');
  f.push(1.0); f.push(1.01); f.push(2.2); f.push(1.0);                       // a single outlier in a steady stream
  let mx = 0; for (let i = 0; i < 20; i++) mx = Math.max(mx, f.step(0.016)); near(mx, 1.0, 0.02, 'outlier rejected');
  const g = new RangeFilter(); for (let i = 0; i < 5; i++) g.push(1.0);
  g.push(1.1); g.push(1.1); g.push(1.1); const a = g.step(0.016); assert.ok(a > 1.0 && a < 1.05, 'small step glides'); for (let i = 0; i < 60; i++) g.step(0.016); near(g.value, 1.1, 0.005, 'settles');
  const h = new RangeFilter(); for (let i = 0; i < 5; i++) h.push(1.0);
  h.push(2.5); near(h.value, 1.0, 1e-9, 'one far sample does not snap'); h.push(2.52); near(h.value, 2.52, 1e-9, 'two far samples snap');
  const k = new RangeFilter(); k.push(1); k.push(1); k.push(1); k.push(1.2); k.push(1.2); const v0 = k.value; let last = v0;
  for (let i = 0; i < 40; i++) { const v = k.step(0.016); assert.ok(v >= last - 1e-12 && v <= 1.2 + 1e-9, 'monotone, no overshoot'); last = v; }
}
console.log('js ok');

// --- power pill: what the top bar shows for the robot's power-state model
{
  assert.equal(powerPill(null).show, false);
  // trustworthy power-only USB with charging: badge + bolt (firmware corroborates: confidence, no conflicts)
  const off = powerPill({ usb: 'power_only', charging: true, chassis_off: true, chassis_conflict: false, confidence: 60, conflicts: 0,
    battery_percent: 70, battery_level: 'ok', battery_v: 4.07, operating_state: 'usb_only_chassis_off', supply: 'usb_charging' });
  assert.equal(off.show, true); assert.equal(off.bolt, true); assert.equal(off.warn, 'CHASSIS OFF'); assert.equal(off.level, 'warn');
  assert.equal(off.usbText, 'USB'); assert.equal(off.usb, 'power_only'); assert.match(off.usbTitle, /charger or idle computer/);
  assert.match(off.title, /4\.07 V/);
  // confirmed host: USB+PC only with positive recent Link evidence; bolt only while charging is corroborated
  const pc = powerPill({ usb: 'host_active', usb_link_age_s: 1, charging: true, confidence: 60, conflicts: 0, battery_level: 'ok', battery_percent: 55 });
  assert.equal(pc.usbText, 'USB+PC'); assert.equal(pc.bolt, true); assert.equal(pc.warn, ''); assert.equal(pc.percent, 55);
  const pcIdle = powerPill({ usb: 'host_active', usb_link_age_s: 30, charging: false, battery_level: 'ok' });
  assert.equal(pcIdle.usbText, ''); assert.equal(pcIdle.bolt, false);
  // host_active without a valid usb_link_age_s is not positive evidence -> badge hidden
  const pcNoAge = powerPill({ usb: 'host_active', charging: true, battery_level: 'ok' });
  assert.equal(pcNoAge.usbText, ''); assert.equal(pcNoAge.bolt, false);
  // the physical report: confidence 0, conflicts 7, usb power_only, charging claimed, cable entirely absent -> nothing shown
  const ghost = powerPill({ usb: 'power_only', charging: true, confidence: 0, conflicts: 7, conflict_names: ['g119', 'g120', 'charge_conflict'], battery_level: 'ok' });
  assert.equal(ghost.usbText, ''); assert.equal(ghost.bolt, false); assert.equal(ghost.warn, '');
  assert.match(ghost.debug, /confidence 0%/); assert.match(ghost.debug, /conflicts 7/);
  // conflicting or untrusted power_only never earns a badge or bolt (no flicker from uncertain input)
  const contested = powerPill({ usb: 'power_only', charging: true, confidence: 80, conflicts: 1 });
  assert.equal(contested.usbText, ''); assert.equal(contested.bolt, false);
  const legacy = powerPill({ usb: 'power_only', charging: true }); // old payload without confidence/conflicts: unknown -> hidden
  assert.equal(legacy.usbText, ''); assert.equal(legacy.bolt, false);
  // power-critical reasons stay; chassis-off only when trustworthy (no mixed votes, corroborated)
  assert.equal(powerPill({ usb: 'none', battery_level: 'low' }).warn, 'LOW BATTERY');
  assert.equal(powerPill({ usb: 'none', battery_level: 'critical' }).level, 'bad');
  const mixed = powerPill({ usb: 'unknown', chassis_off: true, chassis_conflict: true, confidence: 80, conflicts: 1 });
  assert.equal(mixed.warn, ''); // no POWER? header; the conflict lives in the debug diagnostics
  const shakyOff = powerPill({ usb: 'unknown', chassis_off: true, confidence: 20, conflicts: 3 });
  assert.equal(shakyOff.warn, '');
  assert.equal(powerPill({ usb: 'none', battery_percent: null }).percent, null);
}

// --- NaN guards: nothing non-finite may reach a transform or a uniform; the buffer never stores or emits NaN
{
  assert.equal(isNum(NaN), false); assert.equal(isNum(Infinity), false); assert.equal(isNum(null), false); assert.equal(isNum(0), true);
  assert.equal(finite(undefined, 7), 7);
  const dst = { x: 1, y: 2 };
  assert.equal(assignFinite(dst, { x: NaN, y: 5 }, ['x', 'y']), false); assert.deepEqual(dst, { x: 1, y: 2 });   // all or nothing
  assert.equal(assignFinite(dst, { x: 3, y: 5 }, ['x', 'y']), true); assert.deepEqual(dst, { x: 3, y: 5 });
  const good = { a: 1, b: 2 }, o = { a: NaN, b: 5 };
  assert.equal(sanitize(o, good, ['a', 'b']), false); assert.deepEqual(o, { a: 1, b: 5 }); assert.equal(good.b, 5);
  const u = { value: 0.5 }; setValue(u, NaN); setValue(u, Infinity); assert.equal(u.value, 0.5); setValue(u, 2); assert.equal(u.value, 2);
  const v = { set(x, y, z) { this.p = [x, y, z]; } };
  assert.equal(setXYZ(v, 1, NaN, 3), false); assert.equal(v.p, undefined); assert.equal(setXYZ(v, 1, 2, 3), true);
  assert.equal(staleSeconds(5000, 4500), null); assert.equal(staleSeconds(5000, 2000), 3); assert.equal(staleSeconds(5000, null), Infinity);
  const b = new TelemetryBuffer(), out = {};
  const S = (x, o = {}) => Object.assign({ x, y: 0, z: 0, yaw: 0, roll: 0, pitch: 0, left: 0, right: 0 }, o);
  assert.equal(b.push(100, 1000, S(NaN)), false); assert.equal(b.push(null, 1000, S(1)), false); assert.equal(b.n, 0);
  for (let i = 0; i < 10; i++) b.push(1000 + i * 50, 2000 + i * 50, S(i));
  for (let i = 0; i < 40; i++) { b.sample(2000 + i * 13, out); for (const k of Object.keys(out)) assert.ok(Number.isFinite(out[k]), `sample ${k}`); }
  // a stationary robot repeats its stamp: not a rejection streak. A device clock restart (reboot) re-seeds the buffer after 5 old stamps.
  for (let i = 0; i < 20; i++) assert.equal(b.push(1450, 2450, S(9)), false); assert.equal(b.n, 10);
  for (let i = 0; i < 6; i++) b.push(100 + i * 50, 3000 + i * 50, S(100 + i));
  b.sample(3300, out); assert.ok(out.x >= 100, `rebased after reboot: ${out.x}`);
}

{ // A negative-sign packet is the same rotation. Interpolate through vertical, hold through a gap.
  const b = new TelemetryBuffer(8, 0), out = {};
  const sample = (pitch, sign) => ({x: 0, y: 0, z: 0.25, yaw: 0, roll: 0, pitch,
    left: 0, right: 0, q: [sign * Math.cos(pitch / 2), 0, sign * Math.sin(pitch / 2), 0]});
  b.push(100, 100, sample(Math.PI / 3, 1));
  b.push(200, 200, sample(2 * Math.PI / 3, -1));
  assert.equal(b.sample(150, out), true);
  assert.equal(out.hasQ, 1);
  near(out.qy, Math.SQRT1_2, 1e-6, 'middle of pitch rotation');
  assert.equal(b.sample(250, out), true);
  near(Math.abs(out.qy), Math.sqrt(3) / 2, 1e-6, 'quaternion held on extrapolation');
  b.push(300, 300, {...sample(0, 1), q: null});
  b.sample(300, out);
  assert.equal(out.hasQ, 0);
}
