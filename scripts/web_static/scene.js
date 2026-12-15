// 3D background for the teleop page: telemetry timeline, camera, adaptive quality and the frame loop.
// Reads TELE (set by ui.js) and the telemetry stream; never sends commands (XR input goes through TELE.xr).
import { THREE, renderer, scene, camera, rig, key, toThree, Q, tier, $, ACC, reflect, L } from './core.js';
// beams and their hit glow are not mirrored into the floor (the mirrored cone showed as a huge loop)
const noReflect = (o) => o && o.traverse((c) => c.layers.disable(L.refl));
import { TELE, postJson } from './lib/tele.js';
import { isNum, assignFinite, sanitize, finite } from './lib/finite.js';
import { TelemetryBuffer, floorContact } from './lib/interp.js';
import { parkingAlert } from './lib/proximity.js';
import { startStream } from './telemetry.js';
import { N, buildTree, buildRobot, loadMeshes, applyLed, refreshLed, applyEyes, setScreen, takeScreenUpdate } from './robot.js';
import { buildSensors, sensors, resetSensors, hooks, yawMark } from './sensors.js';
import * as W from './world.js';
import * as fx from './fx.js';
import { xr, xrFrame, initXR } from './xr.js';

const buf = new TelemetryBuffer(), disp = { x: 0, y: 0, z: 0, yaw: 0, roll: 0, pitch: 0, left: 0, right: 0, qw: 1, qx: 0, qy: 0, qz: 0, hasQ: 0, lift: 0, liftX: 0, liftY: 0 };   // qw..qz/hasQ: native pose quaternion [w,x,y,z] FLU body->world when pose.q arrives; legacy Euler axes stay for HUD/camera/fallback
const parkButton = $('park-sound');
const park = parkButton ? parkingAlert(parkButton, enabled => postJson('/park', { enabled })) : null;
const cur = { onStand: false, quality: null, stream: null, range: null, colors: null, colorsRaw: null, colorsFresh: false, yawImu: null, mode: 'sim', robotGeneration: 0, led: null, ledDirty: false, eyes: null, screenV: 0 };
let lastS = null, fresh = false, streamAt = 0, mapStats = null, activeAt = 0;
const DISP_KEYS = ['x', 'y', 'z', 'yaw', 'roll', 'pitch', 'left', 'right', 'qw', 'qx', 'qy', 'qz', 'hasQ', 'lift', 'liftX', 'liftY'], goodDisp = { ...disp };
let visualZ = 0, fallSpeed = 0, floor = null;
let goodAt = null;            // performance.now() of the last sample with a usable pose and device time (null: none yet)
const lastGood = { roll: 0, pitch: 0, left: 0, right: 0 };

// ---------------------------------------------------------------- telemetry
// Non-finite numbers reaching a material colour or shader uniform poison the HDR bloom buffer and render
// as a large black rectangle (see lib/finite.js). Pose is guarded below; LED / eye / colour payloads are
// validated here too: the real firmware can send partial or null entries after link loss, the sim never does.
const listOk = (a, n) => Array.isArray(a) && a.length === n && a.every(isNum);
const changed = (a, b) => !b || a.some((value, i) => value !== b[i]);
const rgbOk = (c) => !!c && isNum(c.r) && isNum(c.g) && isNum(c.b);
function onTelemetry(p) {
  const now = performance.now(); streamAt = now;
  if (listOk(p.led, 15) && changed(p.led, cur.led)) { cur.led = p.led; cur.ledDirty = true; }   // 5 LEDs x rgb
  if (p.screen && p.screen !== cur.screenV) { cur.screenV = p.screen; setScreen(p.screen); }
  if (listOk(p.eyes, 8) && changed(p.eyes, cur.eyes)) { cur.eyes = p.eyes; applyEyes(p.eyes); activeAt = now; }
  if (p.mode === undefined) return;                       // lights/screen-only update
  const generation = p.robot_generation ?? 0;
  if (p.mode !== cur.mode || generation !== cur.robotGeneration) {
    cur.robotGeneration = generation;
    cur.mode = p.mode; TELE.mode = p.mode; document.body.dataset.mode = p.mode; fx.setBackdrop(p.mode);
    // Radio pose packets arrive in bursts. Buffer the view only; the control and live range stay immediate.
    buf.delay = p.mode === 'real' ? 150 : 50;
    buf.reset(); park?.reset(); resetSensors(); W.resetMap(); goodAt = null; lastS = null; visualZ = fallSpeed = 0;
  }
  TELE.tel = p; W.setArena(p.arena, p.mode === 'sim');
  const colors = Array.isArray(p.colors) && p.colors.length === 4 && p.colors.every(rgbOk) ? p.colors : null;
  const codes = listOk(p.colors_raw, 4) ? p.colors_raw : null;
  const colorsChanged = !!colors !== !!cur.colors || (colors && colors.some((c, i) =>
    c.r !== cur.colors[i].r || c.g !== cur.colors[i].g || c.b !== cur.colors[i].b));
  if (colorsChanged || !!codes !== !!cur.colorsRaw || (codes && changed(codes, cur.colorsRaw))) activeAt = now;
  cur.colors = colors; cur.colorsRaw = codes;
  cur.yawImu = isNum(p.yaw_imu_odom) ? p.yaw_imu_odom : (isNum(p.yaw_imu) ? p.yaw_imu : null);
  cur.onStand = !!p.on_stand; cur.quality = p.pose_quality || null; cur.stream = p.stream || null;
  const tDev = p.pose_t_us ?? p.t_dev_us ?? (p.mode === 'sim' ? p.t_host_us : null);
  const pose = p.pose;
  const range = isNum(p.range_m) ? p.range_m : null, rangeChanged = range !== cur.range;
  park?.observe(range, p.range_t_us ?? p.t_dev_us ?? p.t_host_us, now, p.mode);
  cur.range = range;
  if (rangeChanged) fresh = true;
  if (pose && isNum(pose.x) && isNum(pose.y) && isNum(pose.yaw) && isNum(tDev)) {
    const w = p.wheel || {};
    // null / NaN roll, pitch and wheel angles hold their last good value instead of becoming 0 or NaN
    if (isNum(pose.roll ?? p.roll)) lastGood.roll = pose.roll ?? p.roll;
    if (isNum(pose.pitch)) lastGood.pitch = pose.pitch; else if (isNum(p.pitch)) lastGood.pitch = p.pitch;
    if (isNum(w.left_rad)) lastGood.left = w.left_rad; if (isNum(w.right_rad)) lastGood.right = w.right_rad;
    const tMs = tDev / 1000, s = { x: pose.x, y: pose.y, z: isNum(pose.z) ? pose.z : 0, lift: finite(pose.lift_m), liftX: finite(pose.lift_x), liftY: finite(pose.lift_y), yaw: pose.yaw,
      roll: lastGood.roll, pitch: lastGood.pitch, left: lastGood.left, right: lastGood.right };
    const qv = listOk(pose.q, 4) && pose.q[0] ** 2 + pose.q[1] ** 2 + pose.q[2] ** 2 + pose.q[3] ** 2 > 1e-8 ? [pose.q[0], pose.q[1], pose.q[2], pose.q[3]] : null;   // native quaternion; absent -> legacy Euler; buffer validates again
    goodAt = now;
    if (buf.push(tMs, now, s)) {       // a stationary robot repeats itself: pulse, paint and stamp only on change
      const moved = !lastS || ['x', 'y', 'z', 'lift', 'liftX', 'liftY', 'yaw', 'roll', 'pitch'].some(k => Math.abs(s[k] - lastS[k]) > 1e-4) || rangeChanged || !!qv !== !!lastS.q || (qv && qv.some((v, i) => v !== lastS.q[i]));
      lastS = s;
      if (moved) {
        fresh = true; cur.colorsFresh = !cur.onStand;
        if (cur.range != null && !cur.onStand && s.lift < 0.025) sensors.addHit(s, cur.range);
      }
    }
  }
  if (p.map) W.onMap(p.map);
  mapStats = p.map_stats;
}
hooks.hit = W.flashAt;

// ---------------------------------------------------------------- camera (chase | top | orbit) and layout
const VIEWS = ['chase', 'top', 'orbit'], camBtn = $('camb');
let view = localStorage.getItem('view'); if (!VIEWS.includes(view)) view = 'chase';
const setView = (v) => { view = v; localStorage.setItem('view', v); camBtn.textContent = { chase: 'Chase', top: 'Top', orbit: 'Orbit' }[v]; };
camBtn.addEventListener('click', () => setView(VIEWS[(VIEWS.indexOf(view) + 1) % 3])); setView(view);
const free = { x: 0, y: 0, w: 1, h: 1 }, freeT = { x: 0, y: 0, w: 1, h: 1 };
function computeFree() {          // the part of the screen not covered by the header, readout, joystick, STOP and docked panel
  const Wd = innerWidth, H = innerHeight; let l = 0, r = Wd, t = 0, b = H;
  const rc = (id) => { const e = $(id); return e ? e.getBoundingClientRect() : null; };
  const hd = rc('hdr'); if (hd) t = hd.bottom + 4;
  const hud = rc('hud3d'); if (hud && hud.width && Wd < 700) t = Math.max(t, hud.bottom + 2);
  const items = [rc('joybase'), rc('stop')], panel = rc('panel');
  if (panel && !document.body.classList.contains('drawer') && panel.left < Wd - 8 && panel.top < H - 8 && panel.right > 8) items.push(panel);
  for (const o of items) {
    if (!o || !o.width || o.right < 1 || o.left > Wd - 1 || o.bottom < 1 || o.top > H - 1) continue;
    const cx = (o.left + o.right) / 2, cy = (o.top + o.bottom) / 2;
    if (o.width < Wd * 0.6 && cx < Wd * 0.4) l = Math.max(l, o.right + 6); else if (o.width < Wd * 0.6 && cx > Wd * 0.6) r = Math.min(r, o.left - 6); else if (cy > H * 0.5) b = Math.min(b, o.top - 6);
  }
  freeT.x = l; freeT.y = t; freeT.w = Math.max(80, r - l); freeT.h = Math.max(80, b - t);
}
const cam = { tx: 0, ty: 0, yaw: 0, D: 1, zoom: 1, dragYaw: 0, dragPitch: 0, dragging: false };
let W_ = 0, H_ = 0, dragId = null, lx = 0, ly = 0;
const canvas = $('scene');
canvas.addEventListener('pointerdown', (e) => { dragId = e.pointerId; lx = e.clientX; ly = e.clientY; canvas.setPointerCapture(dragId); cam.dragging = true; });
canvas.addEventListener('pointermove', (e) => { if (e.pointerId !== dragId) return; cam.dragYaw -= (e.clientX - lx) * 0.008; cam.dragPitch = Math.max(-0.5, Math.min(0.9, cam.dragPitch + (e.clientY - ly) * 0.006)); lx = e.clientX; ly = e.clientY; });
for (const t of ['pointerup', 'pointercancel']) canvas.addEventListener(t, (e) => { if (e.pointerId === dragId) { dragId = null; cam.dragging = false; } });
canvas.addEventListener('wheel', (e) => { cam.zoom = Math.max(0.4, Math.min(3, cam.zoom * Math.exp(e.deltaY * 0.001))); e.preventDefault(); }, { passive: false });
canvas.addEventListener('dblclick', () => { cam.zoom = 1; cam.dragYaw = cam.dragPitch = 0; });
const wrapA = (a) => Math.atan2(Math.sin(a), Math.cos(a)), P3 = new THREE.Vector3(), L3 = new THREE.Vector3(), UP = new THREE.Vector3(0, 1, 0), TOP_UP = new THREE.Vector3(1, 0, 0), QINV = new THREE.Quaternion(), QL = new THREE.Quaternion(), ZAX = new THREE.Vector3(0, 0, 1);
const TAN = Math.tan(THREE.MathUtils.degToRad(camera.fov) / 2);
function updateCamera(dt) {
  const k = 1 - Math.exp(-dt * 9);
  for (const f of ['x', 'y', 'w', 'h']) free[f] += (freeT[f] - free[f]) * k;
  cam.tx += (disp.x + disp.liftX - cam.tx) * (1 - Math.exp(-dt * 12)); cam.ty += (disp.y + disp.liftY - cam.ty) * (1 - Math.exp(-dt * 12)); cam.yaw += wrapA(disp.yaw - cam.yaw) * (1 - Math.exp(-dt * 4));
  if (!cam.dragging && view !== 'orbit') { cam.dragYaw *= Math.exp(-dt * 2.5); cam.dragPitch *= Math.exp(-dt * 2.5); }
  let yaw = cam.yaw + cam.dragYaw, pitch = 0.62 + cam.dragPitch * 0.5;
  if (view === 'top') { yaw = 0; pitch = 1.5; } else if (view === 'orbit') { yaw = cam.dragYaw; pitch = 0.6 + cam.dragPitch; }
  // distance: the robot (0.17 x 0.13 m) spans ~25 % of the free height, or of 1.25x the free width on a narrow screen
  const span = (0.17 * Math.sin(pitch) + 0.07 * Math.cos(pitch)) / 0.25 * cam.zoom, eff = Math.min(free.h, free.w * 1.25);
  cam.D += (span / (2 * TAN) * H_ / eff - cam.D) * k;
  const D = cam.D, cp = Math.cos(pitch), sp = Math.sin(pitch), fx_ = Math.cos(yaw), fz = -Math.sin(yaw), ahead = view === 'chase' ? 0.05 : 0;
  toThree(P3, cam.tx, cam.ty, visualZ + 0.03); L3.set(P3.x + fx_ * ahead, P3.y, P3.z + fz * ahead);
  camera.position.set(L3.x - fx_ * D * cp, L3.y + D * sp, L3.z - fz * D * cp);
  camera.up.copy(view === 'top' ? TOP_UP : UP); camera.lookAt(L3);
  const ox = W_ / 2 - (free.x + free.w / 2), oy = H_ / 2 - (free.y + free.h * (view === 'chase' ? 0.64 : 0.5));
  if (Math.abs(ox) > 0.5 || Math.abs(oy) > 0.5) camera.setViewOffset(W_, H_, ox, oy, W_, H_); else camera.clearViewOffset();
  key.position.set(P3.x + 0.5, 1.4, P3.z + 0.4); key.target.position.copy(P3);
}

// ---------------------------------------------------------------- quality: planar reflection, bloom, shadows, then pixel ratio
const baseDpr = () => Math.min(window.devicePixelRatio || 1, tier === 'phone' ? 1.5 : 2);
function applyQuality() {
  const lv = Q.level, x = xr.active;
  Q.planar = fx.hdr && !x && lv < 1; Q.bloom = fx.hdr && tier === 'desktop' && !x && lv < 2 && !!fx.post; Q.shadows = tier !== 'phone' && !x && lv < 3;
  Q.dpr = x ? 1 : lv >= 5 ? 1 : lv === 4 ? Math.min(baseDpr(), 1.25) : baseDpr();
  renderer.shadowMap.enabled = Q.shadows; key.castShadow = Q.shadows;
  renderer.setPixelRatio(Q.dpr); renderer.setSize(W_, H_, false);
  if (fx.post) { fx.post.setPixelRatio(Q.dpr); fx.post.setSize(W_, H_); }
  refreshLed();
}
function resize() { W_ = innerWidth; H_ = innerHeight; applyQuality(); camera.aspect = W_ / H_; camera.updateProjectionMatrix(); computeFree(); }
addEventListener('resize', resize); if (window.visualViewport) visualViewport.addEventListener('resize', resize);
const perf = { ema: 16, slow: 0, fast: 0, n: 0, t: 0, cpu: 0, cooldown: 0 };
function adapt(ms, cpu, now) {
  perf.ema += (ms - perf.ema) * 0.1; perf.cpu += (cpu - perf.cpu) * 0.1;
  if (perf.ema > 22) { perf.slow++; perf.fast = 0; } else if (perf.ema < 18.5 && perf.cpu < 8) { perf.fast++; perf.slow = 0; } else perf.slow = perf.fast = 0;
  if (perf.slow > 45 && Q.level < 5) { Q.level++; perf.slow = 0; perf.cooldown = 1; applyQuality(); }
  if (perf.fast > 600 * perf.cooldown && Q.level > 0) { Q.level--; perf.fast = 0; perf.cooldown = Math.min(8, perf.cooldown * 2); applyQuality(); }   // restore slowly, back off if it flaps
  perf.n++;
  if (now - perf.t > 1000) { const i = renderer.info.render, P = TELE.perf; P.fps = perf.n; P.ms = +perf.ema.toFixed(1); P.cpu = +perf.cpu.toFixed(1); P.calls = i.calls; P.tris = i.triangles; P.level = Q.level; perf.n = 0; perf.t = now; }
}

// ---------------------------------------------------------------- readout (DOM, 10 Hz) and frame loop
const sw = [...document.querySelectorAll('#hud3d .sw')], deg = (r) => (r * 180 / Math.PI).toFixed(1) + '°';
let hudT = 0, last = performance.now(), lastFree = 0, lastDraw = 0;
function updateHudDom(now) {
  if (now - hudT < 100) return; hudT = now;
  const nd = $('nodata'); if (nd) { const st = cur.mode === 'sim' || !TELE.sceneReady ? null : (goodAt === null ? Infinity : (now - goodAt > 1000 ? (now - goodAt) / 1000 : null)); nd.hidden = st === null; if (st !== null) nd.textContent = st === Infinity ? 'NO DATA' : `NO DATA (stale ${st.toFixed(1)}s)`; }
  const sb = $('standbadge');
  if (sb) {
    sb.hidden = !cur.onStand && disp.lift < 0.02;
    sb.textContent = cur.onStand ? 'ON STAND' : 'IMU LIFT ESTIMATE';
  }
  $('hr').textContent = deg(disp.roll); $('hp').textContent = deg(-disp.pitch); $('hy').textContent = deg(disp.yaw);
  $('hi').textContent = cur.yawImu == null ? '--' : deg(wrapA(cur.yawImu)); $('hd').textContent = cur.range == null ? 'no echo' : cur.range.toFixed(2) + ' m';
  sw.forEach((s, k) => {
    const c = cur.colors?.[k], raw = cur.colorsRaw?.[k];
    s.textContent = raw ?? '';
    s.style.background = c ? `rgb(${c.r},${c.g},${c.b})` : 'transparent';
    s.style.color = c && c.grey > 150 ? '#10171d' : '#f1f5f9';
  });
  if (mapStats) { TELE.mapStats = mapStats; const st = $('mapstat'); if (st) st.textContent = `blocks ${mapStats.blocks}  cells ${mapStats.cells}  ${mapStats.hz} Hz`; }
}
function frame(time, xrFrameObj) {
  renderer.info.reset();
  const t0 = performance.now(), dt = Math.min(0.1, (t0 - last) / 1000), now = t0; last = t0;
  if (document.hidden && !xr.active) return;
  if (now - lastFree > 250) { computeFree(); lastFree = now; }
  const px = disp.x, py = disp.y, pyaw = disp.yaw;
  if (!buf.sample(now, disp) || (cur.mode === 'sim' && now - streamAt > 1500)) {      // simulator without stream: dead-reckon the commanded speed
    if (cur.mode !== 'sim') { Object.assign(disp, goodDisp); }                      // robot: hold the last good pose, never invent motion
    else { const s = TELE.s; let v = 0, w = 0; if (s) { v = TELE.measLin != null ? TELE.measLin : s.linear; w = TELE.measAng != null ? TELE.measAng : s.angular; }
    disp.x += v * Math.cos(disp.yaw) * dt; disp.y += v * Math.sin(disp.yaw) * dt; disp.yaw = wrapA(disp.yaw + w * dt); disp.left += v / 0.0325 * dt; disp.right += v / 0.0325 * dt;
    disp.qw = 1; disp.qx = 0; disp.qy = 0; disp.qz = 0; disp.hasQ = 0; disp.lift = disp.liftX = disp.liftY = 0; }   // dead reckoning is planar: clear stale q
  }
  sanitize(disp, goodDisp, DISP_KEYS);                         // a NaN here would blank the bloom pass
  const moved = Math.abs(disp.x - px) + Math.abs(disp.y - py) + Math.abs(disp.yaw - pyaw) > 1e-5;
  const walls = W.wallsTick(dt, disp.x, disp.y);
  if (moved || fresh || walls || cam.dragging || TELE.cmd.forward || TELE.cmd.turn || xr.active) activeAt = now;
  const lcdUpdated = takeScreenUpdate();
  const idle = now - activeAt > 1500 && !cur.ledDirty && !lcdUpdated;  // never defer changed LCD/LED data
  if (idle && now - lastDraw < 1000) return;
  N.base_footprint.rotation.set(0, 0, disp.yaw);   // footprint keeps legacy yaw (path ribbon + mirror live under it)
  if (disp.hasQ === 1) { QINV.setFromAxisAngle(ZAX, -disp.yaw); N.base_link.quaternion.multiplyQuaternions(QINV, QL.set(disp.qx, disp.qy, disp.qz, disp.qw)); }   // full q on base_link (eyes/LEDs/sonar/screen are its children), cancelling parent yaw
  else N.base_link.rotation.set(disp.roll, disp.pitch, 0, 'ZYX');   // legacy fallback
  // The real dashboard's ground is flat. Integrated wheel climb is reported
  // in telemetry but cannot locate that plane or measure a robot held in the air.
  if (cur.mode === 'real' && floor) {
    const {x, y, z, w} = N.base_link.quaternion;
    const floorZ = floorContact(floor, 2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y));
    fallSpeed += 9.81 * dt;
    const contact = floorZ + Math.max(0, disp.lift);
    visualZ = Math.max(contact, visualZ - fallSpeed * dt);
    if (visualZ === contact) fallSpeed = 0;
  } else visualZ = disp.z;
  N.base_footprint.position.set(disp.x + disp.liftX, disp.y + disp.liftY, visualZ);
  N.left_wheel.rotation.y = disp.left; N.right_wheel.rotation.y = disp.right;
  W.floorTick(disp.x, disp.y, cur.mode, xr.active && xr.mode === 'ar');
  sensors.tick(cur, disp, now, dt, fresh); fresh = false; cur.colorsFresh = false;
  if (cur.ledDirty && cur.led) { cur.ledDirty = false; applyLed(cur.led); }
  yawMark.material.color.copy(ACC[cur.mode] || ACC.real);
  if (xr.active) xrFrame(xrFrameObj, disp, now); else updateCamera(dt);
  updateHudDom(now); lastDraw = now;
  fx.planarTick(now, disp.x, disp.y);
  if (Q.bloom && fx.post && !xr.active) fx.post.render(dt); else renderer.render(scene, camera);
  adapt(dt * 1000, performance.now() - t0, now);
}
xr.onStart = (mode) => { fx.bg.visible = false; renderer.setClearColor(mode === 'ar' ? 0x000000 : 0x080b10, mode === 'ar' ? 0 : 1); W.setGridK(mode === 'ar' ? 0.12 : 1); applyQuality(); };
xr.onEnd = () => { fx.bg.visible = true; renderer.setClearColor(0, 0); W.setGridK(1); camera.clearViewOffset(); resize(); };
addEventListener('visibilitychange', () => { last = performance.now(); });
(async () => {
  let frames; try { frames = await (await fetch('/frames.json')).json(); } catch (e) { return; }
  buildTree(frames);
  floor = frames.floor ?? null;
  buildRobot(); buildSensors(); W.applyMapStyle(); reflect(N.base_footprint); noReflect(N.sonar_link);
  resize(); fx.setBackdrop(cur.mode);
  loadMeshes().then((ok) => { TELE.glb = ok; reflect(N.base_footprint); noReflect(N.sonar_link); });
  if (tier === 'desktop' && fx.hdr) fx.loadPost(W_, H_, Q.dpr).then(applyQuality).catch(() => {});
  startStream(onTelemetry, (snap) => W.onMap(snap)); initXR();
  renderer.setAnimationLoop(frame); TELE.sceneReady = true;
  window.__scene = { xr, session: () => renderer.xr.getSession(), fx, W, THREE, scene, camera, N, rig, disp, cur, view: () => view, setView, free, cam, Q, setLevel: (n) => { Q.level = n; applyQuality(); } };
})();
