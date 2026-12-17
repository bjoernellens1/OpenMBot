// WebXR tabletop VR / MR: the scene sits on a virtual table, the right controller drives through the same
// /cmd loop as the joystick (TELE.xr), and every way out of the session sends an immediate stop.
import { THREE, renderer, scene, camera, rig, world, toThree, TMPV, $ } from './core.js';
import { TELE } from './lib/tele.js';
import { mapXrInput } from './lib/xrinput.js';

export const xr = { active: false, mode: null, onStart: () => {}, onEnd: () => {} };
const out = { active: false, f: 0, t: 0, boost: false, stop: false };
let session = null, tableScale = 3, tableY = 0.8, lastKey = 'stopped';
const hudCanvas = document.createElement('canvas'); hudCanvas.width = 768; hudCanvas.height = 320;
const hudCtx = hudCanvas.getContext('2d'), hudTex = new THREE.CanvasTexture(hudCanvas); hudTex.colorSpace = THREE.SRGBColorSpace;
const hudPanel = new THREE.Mesh(new THREE.PlaneGeometry(0.6, 0.25), new THREE.MeshBasicMaterial({ map: hudTex, transparent: true, depthWrite: false })); hudPanel.visible = false; scene.add(hudPanel);
const vig = new THREE.Mesh(new THREE.PlaneGeometry(1, 1), new THREE.MeshBasicMaterial({ color: 0xef4444, transparent: true, opacity: 0, depthTest: false, depthWrite: false }));
vig.renderOrder = 99; vig.visible = false; vig.position.set(0, 0, -0.3); vig.scale.set(1.2, 1.2, 1); camera.add(vig);
const COL = { driving: '#2fbf71', stopped: '#5b6877', refused: '#f59e0b', nolink: '#ef4444', maint: '#a78bfa' };
let hudKey = '', hudT = 0;
function drawHud(now) {
  const d = TELE.s || {}, g = TELE.d || {}, k = TELE.key, x = hudCtx;
  const sig = [k, TELE.mode, g.rtt_ms | 0, g.battery_percent, (d.linear || 0).toFixed(2), (d.angular || 0).toFixed(2), d.error].join('|');
  if (sig === hudKey || now - hudT < 100) return; hudKey = sig; hudT = now;
  x.clearRect(0, 0, 768, 320); x.fillStyle = 'rgba(14,20,28,0.78)'; x.beginPath(); x.roundRect(4, 4, 760, 312, 28); x.fill();
  x.strokeStyle = 'rgba(255,255,255,0.18)'; x.lineWidth = 3; x.stroke();
  x.fillStyle = COL[k] || COL.stopped; x.beginPath(); x.roundRect(24, 24, 300, 64, 32); x.fill();
  x.fillStyle = k === 'driving' ? '#04210f' : '#fff'; x.font = '800 38px system-ui'; x.textBaseline = 'middle'; x.fillText(TELE.text || '--', 48, 57);
  x.fillStyle = TELE.mode === 'sim' ? '#22e6d6' : '#9fb0c3'; x.font = '700 30px system-ui'; x.fillText(TELE.mode === 'sim' ? 'SIMULATOR' : 'REAL ROBOT', 350, 57);
  x.fillStyle = '#eef3f8'; x.font = '600 30px system-ui';
  x.fillText('link ' + (g.state || '--') + '  ' + (g.rtt_ms == null ? '' : g.rtt_ms.toFixed(0) + ' ms') + '   bat ' + (g.battery_percent == null ? '--' : g.battery_percent + '%'), 24, 130);
  x.fillText('v ' + (d.linear || 0).toFixed(2) + ' m/s   w ' + (d.angular || 0).toFixed(2) + ' rad/s', 24, 175);
  if (d.error) { x.fillStyle = '#ffb4a8'; x.font = '500 26px system-ui'; x.fillText(String(d.error).slice(0, 44), 24, 220); }
  x.fillStyle = '#9fb0c3'; x.font = '500 26px system-ui'; x.fillText('hold right grip + stick to drive   A = stop', 24, 285); hudTex.needsUpdate = true;
}
function haptic(src) {
  const a = src && src.gamepad && ((src.gamepad.hapticActuators && src.gamepad.hapticActuators[0]) || src.gamepad.vibrationActuator);
  try { if (a && a.pulse) a.pulse(0.3, 80); else if (a && a.playEffect) a.playEffect('dual-rumble', { duration: 80, strongMagnitude: 0.3, weakMagnitude: 0.3 }); } catch (e) { /* optional */ }
}
function poll(frame) {
  const sess = renderer.xr.getSession(), ref = renderer.xr.getReferenceSpace(); if (!sess) return;
  let right = null, left = null, rsrc = null;
  for (const s of sess.inputSources) {
    if (!s.gamepad || (frame && ref && s.gripSpace && !frame.getPose(s.gripSpace, ref))) continue;   // tracking loss -> zero
    if (s.handedness === 'right') { right = s.gamepad; rsrc = s; } else if (s.handedness === 'left') left = s.gamepad;
  }
  mapXrInput(right, left, out);
  if (left && left.axes && left.axes.length > 3) {      // left stick: table scale / height
    const sy = Math.abs(left.axes[3]) > 0.2 ? left.axes[3] : 0, sx = Math.abs(left.axes[2]) > 0.2 ? left.axes[2] : 0;
    tableScale = Math.max(1, Math.min(8, tableScale * (1 - sy * 0.02))); tableY = Math.max(0.5, Math.min(1.2, tableY - sx * 0.004));
  }
  TELE.xr = out; if (TELE.key === 'refused' && lastKey !== 'refused') haptic(rsrc); lastKey = TELE.key;
}
const stopNow = () => { TELE.xr = null; if (TELE.sendStop) TELE.sendStop(); };
export function xrFrame(frame, disp, now) {     // per frame while a session runs: input, tabletop placement, HUD
  poll(frame);
  rig.scale.setScalar(tableScale); rig.position.set(0, tableY, -0.8);
  toThree(TMPV, disp.x, disp.y, 0); world.position.set(-TMPV.x, 0, -TMPV.z);
  hudPanel.position.set(0, tableY - 0.38, -0.65); hudPanel.rotation.x = -0.5;
  const red = TELE.key === 'refused' || TELE.key === 'nolink'; vig.visible = red; vig.material.opacity = red ? 0.18 : 0; drawHud(now);
}
async function enter(mode) {
  if (!navigator.xr || session) return;
  try {
    const s = await navigator.xr.requestSession(mode === 'ar' ? 'immersive-ar' : 'immersive-vr', { requiredFeatures: ['local-floor'], optionalFeatures: ['hand-tracking', 'layers'] });
    session = s; renderer.xr.enabled = true; renderer.xr.setReferenceSpaceType('local-floor'); renderer.xr.setFoveation(1); renderer.xr.setFramebufferScaleFactor(1.0);
    s.addEventListener('end', () => { xr.active = false; session = null; rig.position.set(0, 0, 0); rig.scale.setScalar(1); world.position.set(0, 0, 0); hudPanel.visible = vig.visible = false; renderer.xr.enabled = false; stopNow(); xr.onEnd(); });
    s.addEventListener('visibilitychange', () => { if (s.visibilityState !== 'visible') stopNow(); });
    s.addEventListener('inputsourceschange', (e) => { if (e.removed && e.removed.length) stopNow(); });
    xr.mode = mode; xr.onStart(mode); await renderer.xr.setSession(s); xr.active = true; hudPanel.visible = true;
  } catch (e) { session = null; xr.active = false; xr.onEnd(); const el = $('xrmsg'); if (el) el.textContent = 'XR failed: ' + e.message; }
}
export async function initXR() {
  if (!navigator.xr || !window.isSecureContext) return;
  const ok = async (m) => { try { return await navigator.xr.isSessionSupported(m); } catch (e) { return false; } };
  const [vr, ar] = [await ok('immersive-vr'), await ok('immersive-ar')];
  if (vr) { $('xrvr').hidden = false; $('xrvr').addEventListener('click', () => enter('vr')); }
  if (ar) { $('xrmr').hidden = false; $('xrmr').addEventListener('click', () => enter('ar')); }
  $('xrcard').hidden = !(vr || ar);
}
