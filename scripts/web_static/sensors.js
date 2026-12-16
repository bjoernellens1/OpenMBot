// Sensor overlays: the current sonar beam (from sonar_link, the transducer midpoint), colour-sensor
// shafts/discs, recorded floor patches, predicted-path ribbon, trail and compass ring.
import { THREE, odom, HALO, TMPC, TMPV, glow, attr, reflect } from './core.js';
import { N } from './robot.js';
import { TELE, q } from './lib/tele.js';
import { RangeFilter } from './lib/rangefilter.js';

export const hooks = { hit: null };        // (x, y) in odom of the newest sonar hit: wall cell flash
const sonarCol = new THREE.Color();
function ramp(r) {                          // cyan -> amber -> red under 0.3 / 0.15 m
  if (r >= 0.3) return sonarCol.set('#4cc9f0');
  if (r >= 0.15) return sonarCol.set('#4cc9f0').lerp(TMPC.set('#ffb703'), (0.3 - r) / 0.15);
  return sonarCol.set('#ffb703').lerp(TMPC.set('#ef4444'), Math.min(1, (0.15 - r) / 0.1));
}
const sprite = (size, o = 1) => { const s = new THREE.Sprite(new THREE.SpriteMaterial({ map: HALO, color: 0xffffff, transparent: true, depthWrite: false, blending: THREE.AdditiveBlending, opacity: o })); s.scale.setScalar(size); return s; };

// ---------------------------------------------------------------- sonar
// Effective 30-degree beam. The sonar frame is at the tip, with an open rim at the filtered echo range.
const HALF = THREE.MathUtils.degToRad(15), TH = Math.tan(HALF), NOECHO_LEN = 1.0, TAU_S = 0.12;
const HIT_R = 0.025;   // hit glow radius (m)
const beamMat = new THREE.ShaderMaterial({
  transparent: true, depthWrite: false, blending: THREE.AdditiveBlending, side: THREE.DoubleSide,
  uniforms: { uColor: { value: new THREE.Color('#4cc9f0') }, uK: { value: 1 }, uFade: { value: 0 } },
  vertexShader: 'varying vec3 vN; varying vec3 vV; varying float vX; void main(){vec4 mv=modelViewMatrix*vec4(position,1.0);vN=normalize(normalMatrix*normal);vV=-mv.xyz;vX=position.x;gl_Position=projectionMatrix*mv;}',
  fragmentShader: `uniform vec3 uColor; uniform float uK; uniform float uFade; varying vec3 vN; varying vec3 vV; varying float vX;
    void main(){float rim=pow(1.0-abs(dot(normalize(vN),normalize(vV))),2.0);
      float along=smoothstep(0.0,0.12,vX)*mix(1.0-0.55*vX,1.0-vX,uFade)*(1.0-0.8*smoothstep(0.9,1.0,vX)*(1.0-uFade));
      gl_FragColor=vec4(uColor,uK*(0.012+0.07*rim)*along);}`,
});
const sonar = { root: new THREE.Group(), r: NOECHO_LEN, pulse: 0, lastT: 0, txt: '', was: false, filt: new RangeFilter(TAU_S) };
function buildSonar() {
  const cg = new THREE.ConeGeometry(TH, 1, 32, 1, true);
  cg.rotateZ(Math.PI / 2);  // Three.js puts the tip at +Y. It belongs at the sonar origin.
  cg.translate(0.5, 0, 0);  // Tip x=0, far rim x=1 before scaling by range.
  sonar.cone = new THREE.Mesh(cg, beamMat);
  const rimPoints = Array.from({ length: 32 }, (_, i) => {
    const azimuth = 2 * Math.PI * i / 32;
    return new THREE.Vector3(1, TH * Math.cos(azimuth), TH * Math.sin(azimuth));
  });
  sonar.rim = new THREE.LineLoop(new THREE.BufferGeometry().setFromPoints(rimPoints),
    new THREE.LineBasicMaterial({ transparent: true, opacity: 0.23, depthWrite: false }));
  const dg = new THREE.PlaneGeometry(2, 2); dg.rotateY(Math.PI / 2);           // unit-radius patch facing the sensor (+x normal)
  sonar.disc = new THREE.Mesh(dg, new THREE.MeshBasicMaterial({ map: HALO, color: 0x4cc9f0, transparent: true, depthWrite: false, blending: THREE.AdditiveBlending, opacity: 0.8 }));
  const c = document.createElement('canvas'); c.width = 160; c.height = 64; sonar.ctx = c.getContext('2d'); sonar.tex = new THREE.CanvasTexture(c); sonar.tex.colorSpace = THREE.SRGBColorSpace;
  sonar.label = new THREE.Sprite(new THREE.SpriteMaterial({ map: sonar.tex, transparent: true, depthWrite: false, depthTest: false })); sonar.label.scale.set(0.08, 0.032, 1); sonar.label.renderOrder = 10;
  sonar.root.add(sonar.cone, sonar.rim, sonar.disc, sonar.label);
  N.sonar_link.add(sonar.root);
}
function drawLabel(txt) {
  const x = sonar.ctx; x.clearRect(0, 0, 160, 64);
  x.fillStyle = 'rgba(8,12,18,0.55)'; x.beginPath(); x.roundRect(4, 8, 152, 48, 14); x.fill();
  x.fillStyle = '#fff'; x.font = '600 30px system-ui,sans-serif'; x.textAlign = 'center'; x.textBaseline = 'middle'; x.fillText(txt, 80, 33); sonar.tex.needsUpdate = true;
}
function updateSonar(range, now, fresh, dt) {
  const echo = range != null, s = sonar, f = s.filt;
  if (echo && (fresh || !f.has)) { f.push(Math.max(0.03, Math.min(range, 3))); s.pulse = 1; }
  if (echo) s.r = f.step(dt); else {
    if (s.was) f.reset();
    s.r += (NOECHO_LEN - s.r) * (1 - Math.exp(-dt / TAU_S));
  }
  s.was = echo; s.pulse = Math.max(0, s.pulse - dt / 0.15);
  const r = s.r, col = echo ? ramp(r) : sonarCol.set('#6fb8d6');
  s.cone.scale.set(r, r, r); beamMat.uniforms.uColor.value.copy(col); beamMat.uniforms.uFade.value = echo ? 0 : 1; beamMat.uniforms.uK.value = echo ? 1 : 0.6;
  s.rim.visible = echo; s.rim.scale.setScalar(r); s.rim.material.color.copy(col);
  s.disc.visible = s.label.visible = echo;
  const fp = Math.min(HIT_R, 0.18 * TH * r) * (1 + 0.15 * s.pulse);  // echo point leaves the beam rim open
  s.disc.position.x = r - 0.003; s.disc.scale.setScalar(fp); s.disc.material.color.copy(col);
  s.label.position.set(r, 0, TH * r + 0.03);
  if (echo && now - s.lastT > 200) { s.lastT = now; const t = r.toFixed(2) + ' m'; if (t !== s.txt) { s.txt = t; drawLabel(t); } }
}

// Flash a matching map cell. Raw live returns stay attached to the sensor and leave no duplicate point cloud.
const HM = new THREE.Matrix4(), HE = new THREE.Euler(), HV = new THREE.Vector3();
function addHit(pose, range) {
  const s = N.sonar_link.position;
  HE.set(pose.roll, pose.pitch, pose.yaw, 'ZYX'); HM.makeRotationFromEuler(HE); HV.set(s.x + range, s.y, s.z).applyMatrix4(HM);
  if (hooks.hit) hooks.hit(pose.x + HV.x, pose.y + HV.y);
}

// ---------------------------------------------------------------- colour sensor and observed floor pattern
const SPOT = 4, shafts = [], STAMPS = 512 * SPOT;
const stampMesh = new THREE.InstancedMesh(new THREE.PlaneGeometry(0.013, 0.013),
  new THREE.MeshBasicMaterial({ transparent: true, opacity: 0.72, depthWrite: false }), STAMPS);
stampMesh.name = 'floor-pattern';
stampMesh.instanceMatrix.setUsage(THREE.DynamicDrawUsage);
stampMesh.frustumCulled = false;
stampMesh.count = 0;
const SM = new THREE.Matrix4();
let floorEpoch = '', floorRev = -1, floorHead = 0, floorReset = 0, floorBusy = false;
let floorWanted = null, floorTimer = null;
const floorButton = document.querySelector('[data-floor-pattern]');
const floorStatus = document.getElementById('floor-pattern-status');
let floorVisible = localStorage.getItem('floorPattern') !== 'off';
function describeFloor(cols, codes) {
  const count = Math.floor(stampMesh.count / SPOT);
  const observations = count === 1 ? '1 floor observation' : `${count} floor observations`;
  const reading = codes && !cols ? `Raw codes ${codes.join(' · ')}` : cols ? 'RGB floor samples' : 'Waiting for floor readings';
  const message = count ? `${reading} · ${observations}` :
    codes ? `${reading} · waiting for a pose or a change` : reading;
  if (floorStatus.textContent !== message) floorStatus.textContent = message;
}
function showFloor() {
  stampMesh.visible = floorVisible;
  floorButton.setAttribute('aria-pressed', String(floorVisible));
  floorButton.textContent = 'Floor pattern: ' + (floorVisible ? 'On' : 'Off');
  floorStatus.hidden = !floorVisible;
}
floorButton.addEventListener('click', () => {
  floorVisible = !floorVisible;
  localStorage.setItem('floorPattern', floorVisible ? 'on' : 'off');
  showFloor();
  syncFloor(TELE.tel?.floor_rev);
});
showFloor();

function resetFloorView() {
  floorEpoch = '';
  floorRev = -1;
  floorHead = stampMesh.count = 0;
  floorStatus.textContent = '';
  floorReset++;
}

function syncFloor(rev) {
  if (Number.isSafeInteger(rev)) floorWanted = rev;
  if (!floorVisible || floorWanted === null || floorWanted === floorRev || floorBusy || floorTimer !== null) return;
  floorTimer = setTimeout(loadFloor, 250);
}

function loadFloor() {
  floorTimer = null;
  if (!floorVisible) return;
  floorBusy = true;
  const reset = floorReset, requested = floorWanted;
  const params = new URLSearchParams(q);
  params.set('after', Math.max(0, floorRev));
  params.set('epoch', floorEpoch);
  fetch('/map/floor?' + params, { cache: 'no-store' }).then(response => {
    if (!response.ok) throw new Error('floor patterns unavailable');
    return response.json();
  }).then(data => {
    if (reset !== floorReset) return;
    if (data.epoch !== floorEpoch) {
      floorEpoch = data.epoch;
      floorHead = stampMesh.count = 0;
      floorStatus.textContent = '';
    }
    floorRev = data.rev;
    for (const sample of data.samples) {
      for (let k = 0; k < SPOT; k++) {
        const [x, y] = sample.xy[k];
        if (!Number.isFinite(x) || !Number.isFinite(y)) continue;
        const rgb = sample.rgb?.[k];
        if (rgb) {
          TMPC.setRGB(rgb[0] / 255, rgb[1] / 255, rgb[2] / 255, THREE.SRGBColorSpace);
        } else {
          // A stable display colour for each raw code. Keep the four values categorical.
          if (sample.codes[k] === 0) TMPC.set('#a2bac5');
          else TMPC.setHSL((sample.codes[k] * 0.61803398875) % 1, 0.72, 0.56);
        }
        stampMesh.setMatrixAt(floorHead, SM.makeTranslation(x, y, 0.002));
        stampMesh.setColorAt(floorHead, TMPC);
        floorHead = (floorHead + 1) % STAMPS;
        stampMesh.count = Math.min(STAMPS, stampMesh.count + 1);
      }
    }
    if (data.samples.length) {
      if (stampMesh.count > 0) stampMesh.instanceMatrix.needsUpdate = stampMesh.instanceColor.needsUpdate = true;
    }
    describeFloor(TELE.tel?.colors, TELE.tel?.colors_raw);
  }).catch(() => {}).finally(() => {
    floorBusy = false;
    if (floorWanted !== requested || floorReset !== reset) syncFloor();
  });
}
function buildColor() {
  N.base_footprint.updateWorldMatrix(true, true);
  for (let k = 0; k < SPOT; k++) {
    const f = N['quad_spot_' + k]; if (!f) continue;
    const h = f.getWorldPosition(TMPV).y;                        // sensor height above the floor (frame +z points down)
    const sg = new THREE.CylinderGeometry(0.0022, 0.0065, h, 14, 1, true); sg.rotateX(Math.PI / 2); sg.translate(0, 0, h / 2);
    const mat = new THREE.ShaderMaterial({ transparent: true, depthWrite: false, blending: THREE.AdditiveBlending, side: THREE.DoubleSide,
      uniforms: { uColor: { value: new THREE.Color(0) }, uK: { value: 1 } },
      vertexShader: 'varying float vZ; varying vec3 vN; varying vec3 vV; void main(){vZ=position.z;vN=normalize(normalMatrix*normal);vec4 mv=modelViewMatrix*vec4(position,1.0);vV=-mv.xyz;gl_Position=projectionMatrix*mv;}',
      fragmentShader: `uniform vec3 uColor; uniform float uK; varying float vZ; varying vec3 vN; varying vec3 vV;
        void main(){float e=0.35+0.65*pow(1.0-abs(dot(normalize(vN),normalize(vV))),1.5); gl_FragColor=vec4(uColor,uK*e*(0.85-vZ*${(0.6 / h).toFixed(1)}));}` });
    const disc = new THREE.Mesh(new THREE.PlaneGeometry(0.026, 0.026), new THREE.MeshBasicMaterial({ map: HALO, transparent: true, depthWrite: false, blending: THREE.AdditiveBlending, side: THREE.DoubleSide }));
    const bleed = new THREE.Mesh(new THREE.PlaneGeometry(0.085, 0.085), disc.material.clone());
    disc.position.z = bleed.position.z = h - 0.0006; bleed.material.opacity = 0.16;
    const marker = new THREE.Mesh(new THREE.RingGeometry(0.007, 0.010, 16),
      new THREE.MeshBasicMaterial({ color: '#b6d2d9', transparent: true, opacity: 0.65, depthWrite: false, side: THREE.DoubleSide }));
    marker.position.z = h - 0.0007; marker.visible = false;
    const shaft = new THREE.Mesh(sg, mat); f.add(shaft, disc, bleed, marker); shafts.push({ f, mat, disc, bleed, shaft, marker });
  }
  odom.add(stampMesh);
}
const gamma = (v) => Math.pow(Math.max(0, Math.min(1, v)), 1 / 1.6), CV = [0, 0, 0];
function colorVec(c, out) {        // gamma-corrected, normalised so dim readings still read
  const m = Math.max(c.r, c.g, c.b, 1) / 255, s = Math.min(1, Math.max(0.35, m)) / m;
  out[0] = gamma(c.r / 255 * s); out[1] = gamma(c.g / 255 * s); out[2] = gamma(c.b / 255 * s);
}
const plain = (c) => Math.max(c.r, c.g, c.b) - Math.min(c.r, c.g, c.b) < 40 && Math.max(c.r, c.g, c.b) > 90;   // unpainted floor
function updateColor(cols, codes) {
  for (let k = 0; k < shafts.length; k++) {
    const s = shafts[k], on = !!cols; s.marker.visible = !on && !!codes;
    s.shaft.visible = s.disc.visible = s.bleed.visible = on; if (!on) continue;
    colorVec(cols[k], CV); const q = plain(cols[k]) ? 0.3 : 1;
    s.mat.uniforms.uColor.value.setRGB(CV[0], CV[1], CV[2]); s.mat.uniforms.uK.value = 0.9 * q;
    s.disc.material.color.setRGB(CV[0], CV[1], CV[2]); s.disc.material.opacity = 0.9 * q;
    s.bleed.material.color.setRGB(CV[0], CV[1], CV[2]);
  }
}

// ---------------------------------------------------------------- path ribbon, trail, compass ring
const PN = 28, pathGeo = new THREE.BufferGeometry();
pathGeo.setAttribute('position', new THREE.BufferAttribute(new Float32Array((PN + 1) * 6), 3));
{ const a = new Float32Array((PN + 1) * 2), u = new Float32Array((PN + 1) * 2), idx = [];
  for (let i = 0; i <= PN; i++) { a[i * 2] = a[i * 2 + 1] = Math.pow(1 - i / PN, 1.2); u[i * 2] = -1; u[i * 2 + 1] = 1; if (i < PN) idx.push(i * 2, i * 2 + 1, i * 2 + 2, i * 2 + 1, i * 2 + 3, i * 2 + 2); }
  pathGeo.setAttribute('aA', new THREE.BufferAttribute(a, 1)); pathGeo.setAttribute('aU', new THREE.BufferAttribute(u, 1)); pathGeo.setIndex(idx); }
const pathMat = new THREE.ShaderMaterial({
  transparent: true, depthWrite: false, blending: THREE.AdditiveBlending, side: THREE.DoubleSide,
  uniforms: { uColor: { value: new THREE.Color('#2f8bff') }, uOpacity: { value: 1 }, uPhase: { value: 0 } },
  vertexShader: 'attribute float aA; attribute float aU; varying float vA; varying float vU; varying float vS; void main(){vA=aA;vU=aU;vS=1.0-pow(aA,0.83);gl_Position=projectionMatrix*modelViewMatrix*vec4(position,1.0);}',
  fragmentShader: `uniform vec3 uColor; uniform float uOpacity; uniform float uPhase; varying float vA; varying float vU; varying float vS;
    void main(){float soft=1.0-smoothstep(0.55,1.0,abs(vU)); float edge=smoothstep(0.78,0.96,abs(vU))*(1.0-smoothstep(0.96,1.0,abs(vU)));
      float ch=smoothstep(0.30,0.5,abs(fract(vS*7.0-uPhase+abs(vU)*0.35)-0.5));
      gl_FragColor=vec4(uColor,vA*uOpacity*(soft*(0.16+0.5*ch)+edge*0.9));}`,
});
const pathMesh = new THREE.Mesh(pathGeo, pathMat); pathMesh.frustumCulled = false; pathMesh.renderOrder = 1;
const PATH_COL = { refused: '#ffb703', nolink: '#ef4444' };
let pv = 0, pw = 0, pk = 0;
function updatePath(dt) {
  const c = TELE.cmd, v = c.forward * c.speed, w = c.turn * c.turnrate, k = 1 - Math.exp(-dt * 10);
  pv += (v - pv) * k; pw += (w - pw) * k; pk += ((Math.abs(pv) > 0.015 ? 1 : 0) - pk) * (1 - Math.exp(-dt * 8));
  pathMesh.visible = pk > 0.02; pathMat.uniforms.uOpacity.value = pk; pathMat.uniforms.uPhase.value = (pathMat.uniforms.uPhase.value + dt * Math.abs(pv) * 5) % 1;
  if (!pathMesh.visible) return;
  const T = 1.5, p = pathGeo.attributes.position.array, hw = 0.05, sg = Math.sign(pv || 1), straight = Math.abs(pw) < 1e-3;
  for (let i = 0; i <= PN; i++) {
    const ph = pw * T * i / PN, t = T * i / PN, x = straight ? pv * t : pv * Math.sin(ph) / pw, y = straight ? 0 : pv * (1 - Math.cos(ph)) / pw;
    const nx = -Math.sin(ph) * sg, ny = Math.cos(ph) * sg, o = i * 6;
    p[o] = x + nx * hw; p[o + 1] = y + ny * hw; p[o + 2] = 0.004; p[o + 3] = x - nx * hw; p[o + 4] = y - ny * hw; p[o + 5] = 0.004;
  }
  pathGeo.attributes.position.needsUpdate = true;
  pathMat.uniforms.uColor.value.set(PATH_COL[TELE.key] || (TELE.mode === 'sim' ? '#22e6d6' : '#2f8bff'));
}
const TR = 400, trGeo = new THREE.BufferGeometry(), trX = new Float32Array(TR), trY = new Float32Array(TR); let trN = 0;
trGeo.setAttribute('position', new THREE.BufferAttribute(new Float32Array(TR * 6), 3)); trGeo.setAttribute('aA', new THREE.BufferAttribute(new Float32Array(TR * 2), 1)); trGeo.setAttribute('aU', new THREE.BufferAttribute(new Float32Array(TR * 2), 1));
{ const idx = []; for (let i = 0; i < TR - 1; i++) idx.push(i * 2, i * 2 + 1, i * 2 + 2, i * 2 + 1, i * 2 + 3, i * 2 + 2); trGeo.setIndex(idx); }
const trail = new THREE.Mesh(trGeo, glow('#4f9dff', 0.35)); trail.frustumCulled = false;
function pushTrail(x, y) {
  if (trN && Math.hypot(x - trX[trN - 1], y - trY[trN - 1]) < 0.012) return;
  if (trN === TR) { trX.copyWithin(0, 1); trY.copyWithin(0, 1); trN--; }
  trX[trN] = x; trY[trN] = y; trN++;
  const p = trGeo.attributes.position.array, a = trGeo.attributes.aA.array;
  for (let i = 0; i < TR; i++) {
    const j = Math.min(trN - 1, i + 1), k = Math.max(0, i - 1), n = Math.min(i, trN - 1);
    let dx = trX[j] - trX[k], dy = trY[j] - trY[k]; const l = Math.hypot(dx, dy) || 1; dx /= l; dy /= l; const o = i * 6, hw = i < trN ? 0.012 : 0;
    p[o] = trX[n] - dy * hw; p[o + 1] = trY[n] + dx * hw; p[o + 2] = 0.003; p[o + 3] = trX[n] + dy * hw; p[o + 4] = trY[n] - dx * hw; p[o + 5] = 0.003;
    a[i * 2] = a[i * 2 + 1] = i < trN ? (i + 1) / trN : 0;
  }
  trGeo.attributes.position.needsUpdate = trGeo.attributes.aA.needsUpdate = true;
}
const ring = new THREE.Group(), yawArm = new THREE.Group(), imuArm = new THREE.Group();
let compassOn = localStorage.getItem('compass') === 'on';   // the compass ring is optional, off by default
ring.visible = compassOn;
for (const e of document.querySelectorAll('[data-compass]')) {
  e.textContent = 'Compass: ' + (compassOn ? 'On' : 'Off');
  e.addEventListener('click', () => {
    compassOn = !compassOn; localStorage.setItem('compass', compassOn ? 'on' : 'off'); ring.visible = compassOn;
    for (const b of document.querySelectorAll('[data-compass]')) b.textContent = 'Compass: ' + (compassOn ? 'On' : 'Off');
  });
}
const mark = (r, h, c) => new THREE.Mesh(new THREE.ConeGeometry(r, h, 3, 1), new THREE.MeshBasicMaterial({ color: c }));
export const yawMark = mark(0.012, 0.03, 0x4cc9f0), imuMark = mark(0.009, 0.022, 0xffb703);
function buildRing() {
  const c = document.createElement('canvas'); c.width = c.height = 512; const x = c.getContext('2d'); x.translate(256, 256);
  x.strokeStyle = 'rgba(160,200,255,0.5)'; x.lineWidth = 3; x.beginPath(); x.arc(0, 0, 240, 0, Math.PI * 2); x.stroke();
  for (let a = 0; a < 360; a += 10) { const r = a % 30 === 0 ? 20 : 10; x.save(); x.rotate(a * Math.PI / 180); x.strokeStyle = a % 90 === 0 ? 'rgba(255,255,255,0.9)' : 'rgba(160,200,255,0.45)'; x.lineWidth = a % 90 === 0 ? 4 : 2; x.beginPath(); x.moveTo(0, -240); x.lineTo(0, -240 + r); x.stroke(); x.restore(); }
  x.fillStyle = 'rgba(255,255,255,0.8)'; x.font = '600 34px system-ui'; x.textAlign = 'center'; x.textBaseline = 'middle';
  for (const [t, a] of [['N', 0], ['E', 90], ['S', 180], ['W', 270]]) { x.save(); x.rotate(a * Math.PI / 180); x.translate(0, -205); x.fillText(t, 0, 0); x.restore(); }
  const tex = new THREE.CanvasTexture(c); tex.colorSpace = THREE.SRGBColorSpace; tex.anisotropy = 4;
  const m = new THREE.Mesh(new THREE.PlaneGeometry(0.4, 0.4), new THREE.MeshBasicMaterial({ map: tex, transparent: true, depthWrite: false, opacity: 0.8 }));
  m.position.z = 0.002; m.renderOrder = -1; m.rotation.z = -Math.PI / 2; ring.add(m);       // 'N' points along odom +x
  yawMark.rotation.z = -Math.PI / 2; yawMark.position.set(0.2, 0, 0.004); yawArm.add(yawMark);
  imuMark.rotation.z = -Math.PI / 2; imuMark.position.set(0.17, 0, 0.004); imuArm.add(imuMark); ring.add(yawArm, imuArm); odom.add(ring);
}

export function buildSensors() {
  buildSonar(); buildColor(); buildRing();
  N.base_footprint.add(pathMesh); odom.add(trail);
  for (const s of shafts) reflect(s.f); reflect(pathMesh); reflect(trail);
}
export const resetSensors = () => { resetFloorView(); trN = 0; };
export const sensors = { addHit, syncFloor, describeFloor, tick(cur, disp, now, dt, fresh) {
  updatePath(dt); ring.position.set(disp.x, disp.y, 0); yawArm.rotation.z = disp.yaw; imuArm.visible = cur.yawImu != null; imuArm.rotation.z = cur.yawImu || 0;
  if (!cur.onStand) pushTrail(disp.x, disp.y);
  updateSonar(cur.range, now, fresh, dt); updateColor(cur.colors, cur.colorsRaw);
} };
