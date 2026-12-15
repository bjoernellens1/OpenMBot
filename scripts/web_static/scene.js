// 3D background scene for the teleop page: one ROS-frame (REP-103, z up) root group; the single
// conversion to three.js y-up happens at that root and in toThree() for the camera only.
// Reads window.TELE (set by the page) and the /telemetry event stream; never sends commands itself
// (XR input is handed to the page through TELE.xr and goes through the same /cmd path).
import * as THREE from 'three';
import { RoomEnvironment } from 'three/addons/environments/RoomEnvironment.js';
import { RoundedBoxGeometry } from 'three/addons/geometries/RoundedBoxGeometry.js';
import { GLTFLoader } from 'three/addons/loaders/GLTFLoader.js';
import { TelemetryBuffer } from './lib/interp.js';
import { BlockCache } from './lib/mapblock.js';
import { mapXrInput } from './lib/xrinput.js';

const $ = (id) => document.getElementById(id);
const TELE = window.TELE;
const canvas = $('scene');
const small = () => Math.min(innerWidth, innerHeight) < 600;
const TOKEN = new URLSearchParams(location.search).get('token');
const q = TOKEN ? '?token=' + encodeURIComponent(TOKEN) : '';

// ---------------------------------------------------------------- renderer, scene, root
let renderer;
try {
  renderer = new THREE.WebGLRenderer({ canvas, antialias: !small(), alpha: true, powerPreference: 'high-performance' });
} catch (e) { document.body.classList.add('no3d'); throw e; }
renderer.setClearColor(0x000000, 0);
renderer.toneMapping = THREE.ACESFilmicToneMapping;
renderer.toneMappingExposure = 1.05;
renderer.shadowMap.enabled = !small();
renderer.shadowMap.type = THREE.PCFSoftShadowMap;
const scene = new THREE.Scene();
const pm = new THREE.PMREMGenerator(renderer);
scene.environment = pm.fromScene(new RoomEnvironment(), 0.04).texture;
scene.environmentIntensity = 0.55;

const camera = new THREE.PerspectiveCamera(40, 1, 0.01, 60);
const rig = new THREE.Group(); scene.add(rig);          // XR tabletop placement; identity on screen
const world = new THREE.Group();                         // ROS frame: x forward, y left, z up
world.rotation.x = -Math.PI / 2;                         // the one z-up -> y-up conversion
rig.add(world);

const hemi = new THREE.HemisphereLight(0xb8c8e8, 0x0a0d12, 0.35); scene.add(hemi);
const key = new THREE.DirectionalLight(0xdfe9ff, 1.6);
key.castShadow = !small();
key.shadow.mapSize.set(1024, 1024);
Object.assign(key.shadow.camera, { left: -0.6, right: 0.6, top: 0.6, bottom: -0.6, near: 0.1, far: 4 });
key.shadow.bias = -0.0004;
scene.add(key, key.target);

// ---------------------------------------------------------------- shared materials
const ACC = { real: new THREE.Color('#4cc9f0'), sim: new THREE.Color('#22e6d6') };
const glow = (color, opacity = 1, blending = THREE.AdditiveBlending) => new THREE.ShaderMaterial({
  transparent: true, depthWrite: false, blending, side: THREE.DoubleSide,
  uniforms: { uColor: { value: new THREE.Color(color) }, uOpacity: { value: opacity } },
  vertexShader: 'attribute float aA; attribute float aU; varying float vA; varying float vU; void main(){vA=aA;vU=aU;gl_Position=projectionMatrix*modelViewMatrix*vec4(position,1.0);}',
  fragmentShader: 'uniform vec3 uColor; uniform float uOpacity; varying float vA; varying float vU; void main(){float e=smoothstep(0.55,1.0,abs(vU));gl_FragColor=vec4(uColor,vA*uOpacity*(0.3+0.7*e));}',
});
// beam: additive, depth-write off; soft centre, glowing rim (fresnel), falloff along the beam, outward scan band
const beamMat = new THREE.ShaderMaterial({
  transparent: true, depthWrite: false, blending: THREE.AdditiveBlending, side: THREE.DoubleSide,
  uniforms: { uColor: { value: new THREE.Color('#4cc9f0') }, uOpacity: { value: 1 }, uScan: { value: 2 } },
  vertexShader: 'varying vec3 vN; varying vec3 vV; varying float vX; void main(){vec4 mv=modelViewMatrix*vec4(position,1.0);vN=normalize(normalMatrix*normal);vV=-mv.xyz;vX=position.x;gl_Position=projectionMatrix*mv;}',
  fragmentShader: `uniform vec3 uColor; uniform float uOpacity; uniform float uScan; varying vec3 vN; varying vec3 vV; varying float vX;
    void main(){float rim=pow(1.0-abs(dot(normalize(vN),normalize(vV))),2.2);
      float along=smoothstep(0.0,0.12,vX)*(1.0-0.55*smoothstep(0.5,1.0,vX));
      float scan=exp(-pow((vX-uScan)/0.05,2.0))*0.7;
      gl_FragColor=vec4(uColor,(0.05+0.5*rim+scan)*along*uOpacity);}`,
});
const TMPV = new THREE.Vector3(), TMPV2 = new THREE.Vector3(), TMPQ = new THREE.Quaternion(), TMPC = new THREE.Color();
const toThree = (out, x, y, z) => out.set(x, z, -y);     // ROS -> three (camera only; geometry lives in `world`)

// ---------------------------------------------------------------- floor grid + soft shadow
const gridMat = new THREE.ShaderMaterial({
  transparent: true, depthWrite: false,
  uniforms: { uC: { value: new THREE.Vector2() }, uColor: { value: new THREE.Color('#5aa8ff') }, uK: { value: 1 } },
  vertexShader: 'varying vec2 vW; uniform vec2 uC; void main(){vec3 p=position; vW=p.xy+uC; gl_Position=projectionMatrix*modelViewMatrix*vec4(p,1.0);}',
  fragmentShader: `varying vec2 vW; uniform vec2 uC; uniform vec3 uColor; uniform float uK;
    float g(vec2 p,float s){vec2 c=p/s; vec2 w=fwidth(c); vec2 a=abs(fract(c-0.5)-0.5)/max(w,1e-4); return 1.0-min(min(a.x,a.y),1.0);}
    void main(){float d=length(vW-uC); float f=1.0-smoothstep(0.5,4.2,d);
      float v=g(vW,0.1)*0.28+g(vW,0.5)*0.5; gl_FragColor=vec4(uColor,v*f*0.36*uK);}`,
});
// satin ground: tiny noise texture drives roughness; a radial alpha fades it into the background
function noiseTex() {
  const c = document.createElement('canvas'); c.width = c.height = 128; const x = c.getContext('2d'), d = x.createImageData(128, 128);
  for (let i = 0; i < 128 * 128; i++) { const v = 215 + ((Math.sin(i * 12.9898) * 43758.5453) % 1) * 25; d.data[i * 4] = d.data[i * 4 + 1] = d.data[i * 4 + 2] = v; d.data[i * 4 + 3] = 255; }
  x.putImageData(d, 0, 0); const t = new THREE.CanvasTexture(c); t.wrapS = t.wrapT = THREE.RepeatWrapping; t.repeat.set(12, 12); return t;
}
const floorAlpha = radialTex('rgba(255,255,255,1)', 'rgba(0,0,0,1)');
const ground = new THREE.Mesh(new THREE.CircleGeometry(4.2, 48), new THREE.MeshStandardMaterial({ color: 0x0a0f15, metalness: 0.35, roughness: 0.7, roughnessMap: noiseTex(), alphaMap: floorAlpha, transparent: true, opacity: 0.9, depthWrite: false }));
ground.renderOrder = -3; ground.position.z = -0.001; world.add(ground);
const grid = new THREE.Mesh(new THREE.PlaneGeometry(9, 9), gridMat); grid.renderOrder = -2; world.add(grid);
const floorCatch = new THREE.Mesh(new THREE.PlaneGeometry(1.4, 1.4), new THREE.ShadowMaterial({ opacity: 0.45 }));
floorCatch.receiveShadow = true; floorCatch.position.z = 0.0005; world.add(floorCatch);
function radialTex(inner, outer) {
  const c = document.createElement('canvas'); c.width = c.height = 128; const x = c.getContext('2d');
  const g = x.createRadialGradient(64, 64, 4, 64, 64, 62); g.addColorStop(0, inner); g.addColorStop(1, outer);
  x.fillStyle = g; x.fillRect(0, 0, 128, 128); const t = new THREE.CanvasTexture(c); t.colorSpace = THREE.SRGBColorSpace; return t;
}
const blob = new THREE.Mesh(new THREE.PlaneGeometry(0.36, 0.3), new THREE.MeshBasicMaterial({ map: radialTex('rgba(0,0,0,0.6)', 'rgba(0,0,0,0)'), transparent: true, depthWrite: false }));

// ---------------------------------------------------------------- frame tree (from /frames.json)
const FALLBACK_FRAMES = { root: 'base_footprint', joints: [
  { name: 'base_joint', type: 'fixed', parent: 'base_footprint', child: 'base_link', xyz: [0, 0, 0.0325], rpy: [0, 0, 0], axis: [0, 0, 1] },
  { name: 'l', type: 'continuous', parent: 'base_link', child: 'left_wheel', xyz: [0, 0.056, 0], rpy: [0, 0, 0], axis: [0, 1, 0] },
  { name: 'r', type: 'continuous', parent: 'base_link', child: 'right_wheel', xyz: [0, -0.056, 0], rpy: [0, 0, 0], axis: [0, 1, 0] },
  { name: 'c', type: 'fixed', parent: 'base_link', child: 'caster_link', xyz: [-0.065, 0, -0.0225], rpy: [0, 0, 0], axis: [0, 0, 1] },
  { name: 's', type: 'fixed', parent: 'base_link', child: 'sonar_link', xyz: [0.08, 0, 0.05], rpy: [0, 0, 0], axis: [0, 0, 1] },
  { name: 'i', type: 'fixed', parent: 'base_link', child: 'imu_link', xyz: [0, 0, 0.02], rpy: [0, 0, 0], axis: [0, 0, 1] },
  { name: 'q', type: 'fixed', parent: 'base_link', child: 'quad_color_link', xyz: [0.075, 0, -0.02], rpy: [0, 0, 0], axis: [0, 0, 1] },
  ...[0.045, 0.015, -0.015, -0.045].map((y, k) => ({ name: 'cs' + k, type: 'fixed', parent: 'quad_color_link', child: 'color_spot_' + k, xyz: [0, y, 0], rpy: [0, 0, 0], axis: [0, 0, 1] })),
] };
const odom = new THREE.Group(); world.add(odom);
const N = {};            // link name -> Group
const wheelAxis = {};
function buildTree(frames) {
  N.base_footprint = new THREE.Group(); odom.add(N.base_footprint);
  for (const j of frames.joints) {
    const g = new THREE.Group(); N[j.child] = g;
    g.position.set(j.xyz[0], j.xyz[1], j.xyz[2]);
    g.rotation.set(j.rpy[0], j.rpy[1], j.rpy[2], 'ZYX');
    if (j.type === 'continuous') wheelAxis[j.child] = new THREE.Vector3(j.axis[0], j.axis[1], j.axis[2]);
    (N[j.parent] || N.base_footprint).add(g);
  }
  // base_link carries roll/pitch from the IMU below its fixed joint rotation (yaw-pitch-roll)
}
let spotNames = [];
function spotLinks() { return [0, 1, 2, 3].map((k) => N['color_spot_' + k]).filter(Boolean); }

// ---------------------------------------------------------------- procedural mbot2
const mats = {
  body: new THREE.MeshStandardMaterial({ color: 0x1f6fd0, metalness: 0.75, roughness: 0.32 }),
  board: new THREE.MeshStandardMaterial({ color: 0x10151c, metalness: 0.3, roughness: 0.55 }),
  tyre: new THREE.MeshStandardMaterial({ color: 0x0c0c0e, metalness: 0.1, roughness: 0.9 }),
  hub: new THREE.MeshStandardMaterial({ color: 0x9aa7b8, metalness: 0.9, roughness: 0.3 }),
  screen: new THREE.MeshBasicMaterial({ color: 0x4cc9f0 }),
  eye: new THREE.MeshStandardMaterial({ color: 0x101820, metalness: 0.6, roughness: 0.3 }),
  ring: new THREE.MeshBasicMaterial({ color: 0x4cc9f0 }),
};
const wheels = {};
// robot lights/screen mirror (the robot's own LED + display code evaluated on the server)
const ledRig = [];
let screenMesh = null; const screenImg = new Image(), screenTex = new THREE.Texture(screenImg);
screenTex.colorSpace = THREE.SRGBColorSpace; screenTex.flipY = false; screenTex.repeat.x = -1; screenTex.offset.x = 1; screenTex.magFilter = screenTex.minFilter = THREE.NearestFilter; screenTex.generateMipmaps = false;
screenImg.onload = () => { screenTex.needsUpdate = true; };
let haloTex = null;
function registerLed(mat, x, y, z, size = 0.05) {
  haloTex = haloTex || radialTex('rgba(255,255,255,1)', 'rgba(255,255,255,0)');
  const sp = new THREE.Sprite(new THREE.SpriteMaterial({ map: haloTex, color: 0x000000, transparent: true, depthWrite: false, blending: THREE.AdditiveBlending }));
  sp.position.set(x, y, z); sp.scale.setScalar(size); sp.visible = false; N.base_link.add(sp); ledRig.push({ mat, sp });
}
function makeScreen(x, y, z, w, h) {
  screenMesh = new THREE.Mesh(new THREE.PlaneGeometry(w, h), new THREE.MeshBasicMaterial({ map: screenTex, toneMapped: false }));
  screenMesh.position.set(x, y, z); N.base_link.add(screenMesh); return screenMesh;
}
const lg = (v) => Math.pow(Math.max(0, Math.min(1, v / 255)), 0.6);   // dim LEDs stay visible
function applyLed(led) {
  for (let i = 0; i < ledRig.length && i < 5; i++) {
    const r = lg(led[i * 3]), g = lg(led[i * 3 + 1]), b = lg(led[i * 3 + 2]), lum = Math.max(r, g, b), m = ledRig[i].mat;
    if (m.emissive) { m.emissive.setRGB(r, g, b); m.emissiveIntensity = lum ? 1.2 : 0; m.color.setRGB(r * 0.3 + 0.03, g * 0.3 + 0.03, b * 0.3 + 0.03); } else m.color.setRGB(r * 0.9 + 0.05, g * 0.9 + 0.05, b * 0.9 + 0.05);
    const sp = ledRig[i].sp; sp.visible = lum > 0.02; sp.material.color.setRGB(r, g, b); sp.material.opacity = Math.min(1, 0.1 + lum * 0.35);
  }
}
function addMesh(parent, geo, mat, x = 0, y = 0, z = 0, cast = true) {
  const m = new THREE.Mesh(geo, mat); m.position.set(x, y, z); m.castShadow = cast; parent.add(m); return m;
}
function buildProcedural() {
  const body = N.base_link;
  addMesh(body, new RoundedBoxGeometry(0.17, 0.13, 0.05, 3, 0.012), mats.body, 0, 0, 0.0);
  addMesh(body, new RoundedBoxGeometry(0.15, 0.11, 0.01, 2, 0.004), mats.board, -0.004, 0, 0.03);
  makeScreen(0.0, 0, 0.0356, 0.04, 0.04);
  for (let i = 0; i < 5; i++) {      // RGB LED strip along the front edge of the top board
    const m = new THREE.MeshBasicMaterial({ color: 0x4cc9f0 });
    addMesh(body, new THREE.SphereGeometry(0.0055, 10, 8), m, 0.066, -0.04 + i * 0.02, 0.0365, false); registerLed(m, 0.066, -0.04 + i * 0.02, 0.0365, 0.04);
  }
  const caster = N.caster_link; if (caster) addMesh(caster, new THREE.SphereGeometry(0.01, 14, 10), mats.hub);
  for (const side of ['left_wheel', 'right_wheel']) {
    const g = N[side]; if (!g) continue;
    const t = addMesh(g, new THREE.CylinderGeometry(0.0325, 0.0325, 0.02, 36), mats.tyre);
    const hub = addMesh(g, new THREE.CylinderGeometry(0.02, 0.02, 0.0215, 18), mats.hub);
    for (let k = 0; k < 5; k++) {    // spokes make the spin visible
      const sp = addMesh(g, new THREE.BoxGeometry(0.036, 0.0225, 0.004), mats.board);
      sp.rotation.y = k * Math.PI / 5;
    }
    wheels[side] = g; void t; void hub;
  }
  const s = N.sonar_link;
  if (s) for (const y of [-0.013, 0.013]) {
    const eye = addMesh(s, new THREE.CylinderGeometry(0.011, 0.011, 0.014, 20), mats.eye, 0.0, y, 0.0);
    eye.rotation.z = Math.PI / 2;
    const ring = addMesh(s, new THREE.TorusGeometry(0.0095, 0.0013, 8, 24), mats.ring, 0.0075, y, 0, false);
    ring.rotation.y = Math.PI / 2;
  }
}
async function tryMeshes() {
  try {
    const idx = await (await fetch('/meshes/index.json')).json();
    const files = idx.files || [];
    const find = (re) => files.find((f) => re.test(f));
    const bodyF = find(/body|chassis/i), wheelF = find(/wheel/i);
    if (!bodyF || !wheelF) return false;
    const loader = new GLTFLoader();
    const [b, w] = await Promise.all([loader.loadAsync('/meshes/' + bodyF), loader.loadAsync('/meshes/' + wheelF)]);
    for (const g of [N.base_link, ...Object.values(wheels), N.caster_link]) for (const c of [...g.children]) if (c.isMesh) g.remove(c);
    b.scene.traverse((o) => { if (o.isMesh) o.castShadow = true; });
    // GLBs carry the glTF Y-up node transform: undo it once per mesh to sit in the ROS-frame link
    const hold = (obj, link) => { const h = new THREE.Group(); h.rotation.x = Math.PI / 2; h.add(obj); link.add(h); };
    hold(b.scene, N.base_link);
    for (const r of ledRig) { N.base_link.remove(r.sp); r.sp.material.dispose(); } ledRig.length = 0;
    if (screenMesh) { N.base_link.remove(screenMesh); screenMesh = null; }
    N.base_link.updateWorldMatrix(true, true);   // one consistent pass: ancestors and the new meshes
    const bb = new THREE.Box3(), cc = new THREE.Vector3(), byName = {};
    b.scene.traverse((o) => { if (o.isMesh && o.material && o.material.name) byName[o.material.name] = o; });
    for (const nm of ['led_red', 'led_orange', 'led_green', 'led_cyan', 'led_purple']) {
      const o = byName[nm]; if (!o) continue;
      bb.setFromObject(o); bb.getCenter(cc); N.base_link.worldToLocal(cc);    // link-frame centre of the LED
      o.material = o.material.clone(); registerLed(o.material, cc.x, cc.y, cc.z + 0.004, 0.035);
    }
    if (byName.screen_bg) {
      bb.setFromObject(byName.screen_bg); const mn = N.base_link.worldToLocal(bb.min.clone()), mx = N.base_link.worldToLocal(bb.max.clone());
      const m = makeScreen((mn.x + mx.x) / 2, (mn.y + mx.y) / 2, Math.max(mn.z, mx.z) + 0.0004, Math.abs(mx.x - mn.x), Math.abs(mx.y - mn.y));
      m.rotation.z = Math.PI / 2; m.scale.set(1, 1, 1); m.geometry.dispose(); m.geometry = new THREE.PlaneGeometry(Math.abs(mx.y - mn.y), Math.abs(mx.x - mn.x));
    }
    if (cur.led) applyLed(cur.led);
    for (const side of ['left_wheel', 'right_wheel']) { const c = w.scene.clone(true); c.traverse((o) => { if (o.isMesh) o.castShadow = true; }); hold(c, N[side]); }
    return true;
  } catch (e) { return false; }
}

// ---------------------------------------------------------------- sensor overlays
// sonar: translucent cone along sonar_link +x, glowing end disc/rim, pulse, no-echo dashed cone
const HALF = THREE.MathUtils.degToRad(9);   // stylised (the real beam is wider)
function coneGeo() {
  const g = new THREE.ConeGeometry(Math.tan(HALF), 1, 28, 1, true); g.rotateZ(-Math.PI / 2); g.translate(0.5, 0, 0);
  const n = g.attributes.position.count, a = new Float32Array(n), u = new Float32Array(n);
  for (let i = 0; i < n; i++) { a[i] = 0.12 + 0.55 * g.attributes.position.getX(i); u[i] = 0; }
  g.setAttribute('aA', new THREE.BufferAttribute(a, 1)); g.setAttribute('aU', new THREE.BufferAttribute(u, 1));
  return g;
}
const sonar = { root: new THREE.Group(), cone: null, disc: null, rim: null, dash: null, label: null, ctx: null, tex: null, lastTxt: '', lastT: 0, pulse: 0, scan: 2, r: 0.5, hasEcho: false };
const sonarCol = new THREE.Color();
function ramp(r) {       // cyan -> amber -> red under 0.3 / 0.15 m
  if (r >= 0.3) return sonarCol.set('#4cc9f0');
  if (r >= 0.15) return sonarCol.set('#4cc9f0').lerp(TMPC.set('#ffb703'), (0.3 - r) / 0.15);
  return sonarCol.set('#ffb703').lerp(TMPC.set('#ef4444'), Math.min(1, (0.15 - r) / 0.1));
}
function buildSonar() {
  sonar.cone = new THREE.Mesh(coneGeo(), beamMat.clone());
  const discMat = glow('#4cc9f0', 0.22);
  const dg = new THREE.CircleGeometry(Math.tan(HALF), 40); dg.rotateY(Math.PI / 2);
  { const n = dg.attributes.position.count; dg.setAttribute('aA', new THREE.BufferAttribute(new Float32Array(n).fill(0.9), 1)); dg.setAttribute('aU', new THREE.BufferAttribute(new Float32Array(n).fill(0.0), 1)); }
  sonar.disc = new THREE.Mesh(dg, discMat);
  const rg = new THREE.RingGeometry(Math.tan(HALF) * 0.975, Math.tan(HALF), 64); rg.rotateY(Math.PI / 2);
  { const n = rg.attributes.position.count; rg.setAttribute('aA', new THREE.BufferAttribute(new Float32Array(n).fill(1), 1)); rg.setAttribute('aU', new THREE.BufferAttribute(new Float32Array(n).fill(1), 1)); }
  sonar.rim = new THREE.Mesh(rg, glow('#4cc9f0', 1.0));
  // no-echo dashed outline: four generatrices of a short cone
  const pts = []; for (const [cy, cz] of [[1, 0], [-1, 0], [0, 1], [0, -1]]) pts.push(0, 0, 0, 1, cy * Math.tan(HALF), cz * Math.tan(HALF));
  const lg = new THREE.BufferGeometry(); lg.setAttribute('position', new THREE.Float32BufferAttribute(pts, 3));
  sonar.dash = new THREE.LineSegments(lg, new THREE.LineDashedMaterial({ color: 0x6fb8d6, dashSize: 0.03, gapSize: 0.025, transparent: true, opacity: 0.45 }));
  sonar.dash.computeLineDistances();
  const c = document.createElement('canvas'); c.width = 160; c.height = 64; sonar.ctx = c.getContext('2d'); sonar.tex = new THREE.CanvasTexture(c); sonar.tex.colorSpace = THREE.SRGBColorSpace;
  sonar.label = new THREE.Sprite(new THREE.SpriteMaterial({ map: sonar.tex, transparent: true, depthWrite: false, depthTest: false }));
  sonar.label.scale.set(0.11, 0.044, 1); sonar.label.renderOrder = 10;
  sonar.root.add(sonar.cone, sonar.disc, sonar.rim, sonar.dash, sonar.label);
  (N.sonar_link || N.base_link).add(sonar.root);
}
function drawLabel(txt) {
  const x = sonar.ctx; x.clearRect(0, 0, 160, 64);
  x.fillStyle = 'rgba(8,12,18,0.55)'; x.beginPath(); x.roundRect(4, 8, 152, 48, 14); x.fill();
  x.fillStyle = '#fff'; x.font = '600 30px system-ui,sans-serif'; x.textAlign = 'center'; x.textBaseline = 'middle'; x.fillText(txt, 80, 33);
  sonar.tex.needsUpdate = true;
}
function updateSonar(range, nowMs, newSample, dt) {
  const echo = range != null;
  sonar.hasEcho = echo;
  const r = echo ? Math.max(0.03, Math.min(range, 3)) : 0.6;
  sonar.r += (r - sonar.r) * 0.35;
  if (echo && newSample) { sonar.pulse = 1; sonar.scan = 0; }
  sonar.scan = Math.min(2, sonar.scan + dt * 2.2); sonar.cone.material.uniforms.uScan.value = sonar.scan;
  sonar.pulse *= 0.9;
  const col = echo ? ramp(range) : sonarCol.set('#6fb8d6');
  const rr = sonar.r, p = 1 + 0.06 * sonar.pulse;
  sonar.cone.scale.set(rr, rr, rr); sonar.cone.visible = echo;
  sonar.cone.material.uniforms.uColor.value.copy(col); sonar.cone.material.uniforms.uOpacity.value = 1.0;
  sonar.disc.visible = sonar.rim.visible = echo;
  sonar.disc.position.x = sonar.rim.position.x = rr; sonar.disc.scale.setScalar(rr * p); sonar.rim.scale.setScalar(rr * p);
  sonar.disc.material.uniforms.uColor.value.copy(col); sonar.rim.material.uniforms.uColor.value.copy(col);
  sonar.rim.material.uniforms.uOpacity.value = 0.55 + 0.5 * sonar.pulse;
  sonar.dash.visible = !echo; sonar.dash.scale.set(0.6, 0.6, 0.6);
  sonar.label.visible = echo; sonar.label.position.set(rr, 0, Math.tan(HALF) * rr + 0.035);
  if (echo && nowMs - sonar.lastT > 100) {
    sonar.lastT = nowMs; const txt = range.toFixed(2) + ' m';
    if (txt !== sonar.lastTxt) { sonar.lastTxt = txt; drawLabel(txt); }
  }
}

// world-fixed sonar hits ("paint the walls"): transformed into odom with the pose at the sample's time
const HITS = 240, hitT = new Float64Array(HITS); let hitHead = 0;
const hitGeo = new THREE.BufferGeometry();
hitGeo.setAttribute('position', new THREE.BufferAttribute(new Float32Array(HITS * 3), 3));
hitGeo.setAttribute('color', new THREE.BufferAttribute(new Float32Array(HITS * 3), 3));
const hitPts = new THREE.Points(hitGeo, new THREE.PointsMaterial({ size: 0.014, vertexColors: true, transparent: true, depthWrite: false, blending: THREE.AdditiveBlending, sizeAttenuation: true }));
hitPts.frustumCulled = false; odom.add(hitPts);
hitT.fill(-1e9);
const HM = new THREE.Matrix4(), HE = new THREE.Euler(), HV = new THREE.Vector3();
function addHit(tMs, pose, roll, pitch, range) {
  // sonar_link in odom at the sample's pose: R = Rz(yaw) Ry(pitch) Rx(roll) applied to the base_link offset
  const s = N.sonar_link ? N.sonar_link.position : TMPV2.set(0.08, 0, 0.05);
  const bz = N.base_link ? N.base_link.position.z : 0.0325;
  HE.set(roll, pitch, pose.yaw, 'ZYX'); HM.makeRotationFromEuler(HE);
  HV.set(s.x + range, s.y, s.z).applyMatrix4(HM);        // point `range` ahead of the sonar along +x
  const i = hitHead; hitHead = (hitHead + 1) % HITS; hitT[i] = tMs;
  const pos = hitGeo.attributes.position.array;
  pos[i * 3] = pose.x + HV.x; pos[i * 3 + 1] = pose.y + HV.y; pos[i * 3 + 2] = bz + HV.z;
  ramp(range).toArray(hitGeo.attributes.color.array, i * 3);
}
function fadeHits(nowMs) {
  const c = hitGeo.attributes.color, base = hitCol;
  for (let i = 0; i < HITS; i++) {
    const age = (nowMs - hitT[i]) / 3000, k = age >= 1 || age < 0 ? 0 : (1 - age);
    c.array[i * 3] = base[i * 3] * k; c.array[i * 3 + 1] = base[i * 3 + 1] * k; c.array[i * 3 + 2] = base[i * 3 + 2] * k;
  }
  c.needsUpdate = true; hitGeo.attributes.position.needsUpdate = true;
}
const hitCol = new Float32Array(HITS * 3);
// colour discs under the front, beams from the sensor, and floor stamps
const SPOT = 4, discs = [], beamGeo = new THREE.BufferGeometry();
beamGeo.setAttribute('position', new THREE.BufferAttribute(new Float32Array(SPOT * 6), 3));
beamGeo.setAttribute('color', new THREE.BufferAttribute(new Float32Array(SPOT * 6), 3));
const beams = new THREE.LineSegments(beamGeo, new THREE.LineBasicMaterial({ vertexColors: true, transparent: true, opacity: 0.8, blending: THREE.AdditiveBlending, depthWrite: false }));
beams.frustumCulled = false;
const STAMPS = 160, stampMesh = new THREE.InstancedMesh(new THREE.CircleGeometry(0.008, 12), new THREE.MeshBasicMaterial({ transparent: true, blending: THREE.AdditiveBlending, depthWrite: false }), STAMPS);
stampMesh.instanceMatrix.setUsage(THREE.DynamicDrawUsage); stampMesh.frustumCulled = false;
const stampT = new Float64Array(STAMPS).fill(-1e9), stampRGB = new Float32Array(STAMPS * 3); let stampHead = 0, stampX = 1e9, stampY = 1e9;
const SM = new THREE.Matrix4();
function buildColor() {
  for (let k = 0; k < SPOT; k++) {
    const m = new THREE.Mesh(new THREE.CircleGeometry(0.0095, 24), new THREE.MeshBasicMaterial({ color: 0x222222, transparent: true, opacity: 0.0, depthWrite: false }));
    odom.add(m); discs.push(m);
  }
  odom.add(beams, stampMesh);
  SM.makeScale(0, 0, 0); for (let i = 0; i < STAMPS; i++) { stampMesh.setMatrixAt(i, SM); stampMesh.setColorAt(i, TMPC.set(0)); }
}
const gamma = (v) => Math.pow(Math.max(0, Math.min(1, v)), 1 / 1.6);
function colorVec(c, out) {       // gamma-corrected, normalised so dim readings still read
  const m = Math.max(c.r, c.g, c.b, 1) / 255, s = Math.min(1, Math.max(0.35, m)) / m;
  out[0] = gamma(c.r / 255 * s); out[1] = gamma(c.g / 255 * s); out[2] = gamma(c.b / 255 * s);
}
const CV = [0, 0, 0], BW = new THREE.Vector3();
function updateColor(cols, sampled, nowMs, tMs, pose) {
  const links = spotLinks(), has = !!cols;
  const pos = beamGeo.attributes.position.array, col = beamGeo.attributes.color.array;
  for (let k = 0; k < SPOT; k++) {
    const d = discs[k], l = links[k];
    d.visible = has && !!l; if (!has || !l) { col.fill(0, k * 6, k * 6 + 6); continue; }
    l.getWorldPosition(BW); odom.worldToLocal(BW);     // spot link in odom, projected to the floor
    colorVec(cols[k], CV);
    d.position.set(BW.x, BW.y, 0.003); d.material.color.setRGB(CV[0], CV[1], CV[2]); d.material.opacity = 0.7;
    pos[k * 6] = BW.x; pos[k * 6 + 1] = BW.y; pos[k * 6 + 2] = BW.z; pos[k * 6 + 3] = BW.x; pos[k * 6 + 4] = BW.y; pos[k * 6 + 5] = 0.003;
    col[k * 6] = CV[0] * 0.8; col[k * 6 + 1] = CV[1] * 0.8; col[k * 6 + 2] = CV[2] * 0.8; col[k * 6 + 3] = CV[0]; col[k * 6 + 4] = CV[1]; col[k * 6 + 5] = CV[2];
    if (sampled && Math.hypot(BW.x - stampX, BW.y - stampY) > 0.02 && k === 0) { stampX = BW.x; stampY = BW.y; stampGo = true; }
  }
  beamGeo.attributes.position.needsUpdate = beamGeo.attributes.color.needsUpdate = true;
  if (has && stampGo) {
    stampGo = false;
    for (let k = 0; k < SPOT; k++) {
      const d = discs[k]; if (!d.visible) continue;
      const c = cols[k]; if (Math.max(c.r, c.g, c.b) - Math.min(c.r, c.g, c.b) < 40 && Math.max(c.r, c.g, c.b) > 90) continue;   // plain floor: no stamp
      const i = stampHead; stampHead = (stampHead + 1) % STAMPS; stampT[i] = nowMs;
      SM.makeTranslation(d.position.x, d.position.y, 0.0015); stampMesh.setMatrixAt(i, SM);
      colorVec(cols[k], CV); stampRGB[i * 3] = CV[0]; stampRGB[i * 3 + 1] = CV[1]; stampRGB[i * 3 + 2] = CV[2];
    }
    stampMesh.instanceMatrix.needsUpdate = true;
  }
  const arr = stampMesh.instanceColor.array;
  for (let i = 0; i < STAMPS; i++) {
    const age = (nowMs - stampT[i]) / 2000, f = age < 0 || age >= 1 ? 0 : (1 - age) * 0.35;
    arr[i * 3] = stampRGB[i * 3] * f; arr[i * 3 + 1] = stampRGB[i * 3 + 1] * f; arr[i * 3 + 2] = stampRGB[i * 3 + 2] * f;
  }
  stampMesh.instanceColor.needsUpdate = true;
}
let stampGo = false;

// ---------------------------------------------------------------- path ribbon, trail, compass ring
const PN = 28;
const pathGeo = new THREE.BufferGeometry();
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
let pv = 0, pw = 0, pk = 0;
function updatePath(dt) {
  const c = TELE.cmd || {}, v = (c.forward || 0) * (c.speed || 0), w = (c.turn || 0) * (c.turnrate || 0);
  const k = 1 - Math.exp(-dt * 10); pv += (v - pv) * k; pw += (w - pw) * k;
  const moving = Math.abs(pv) > 0.015;
  pk += ((moving ? 1 : 0) - pk) * (1 - Math.exp(-dt * 8));
  pathMesh.visible = pk > 0.02; pathMat.uniforms.uOpacity.value = pk; pathMat.uniforms.uPhase.value = (pathMat.uniforms.uPhase.value + dt * Math.abs(pv) * 5) % 1;
  if (!pathMesh.visible) return;
  const T = 1.5, p = pathGeo.attributes.position.array, hw = 0.05;
  for (let i = 0; i <= PN; i++) {
    const t = T * i / PN, ph = pw * t;
    const x = Math.abs(pw) < 1e-3 ? pv * t : pv * Math.sin(ph) / pw, y = Math.abs(pw) < 1e-3 ? 0 : pv * (1 - Math.cos(ph)) / pw;
    const nx = -Math.sin(ph) * Math.sign(pv || 1), ny = Math.cos(ph) * Math.sign(pv || 1), o = i * 6;
    p[o] = x + nx * hw; p[o + 1] = y + ny * hw; p[o + 2] = 0.004; p[o + 3] = x - nx * hw; p[o + 4] = y - ny * hw; p[o + 5] = 0.004;
  }
  pathGeo.attributes.position.needsUpdate = true;
  const key = TELE.key; pathMat.uniforms.uColor.value.set(key === 'refused' ? '#ffb703' : key === 'nolink' ? '#ef4444' : TELE.mode === 'sim' ? '#22e6d6' : '#2f8bff');
}
const TR = 400, trGeo = new THREE.BufferGeometry(), trX = new Float32Array(TR), trY = new Float32Array(TR); let trN = 0;
trGeo.setAttribute('position', new THREE.BufferAttribute(new Float32Array(TR * 6), 3));
{ const a = new Float32Array(TR * 2), u = new Float32Array(TR * 2), idx = [];
  trGeo.setAttribute('aA', new THREE.BufferAttribute(a, 1)); trGeo.setAttribute('aU', new THREE.BufferAttribute(u, 1));
  for (let i = 0; i < TR - 1; i++) idx.push(i * 2, i * 2 + 1, i * 2 + 2, i * 2 + 1, i * 2 + 3, i * 2 + 2); trGeo.setIndex(idx); }
const trail = new THREE.Mesh(trGeo, glow('#4f9dff', 0.35)); trail.frustumCulled = false;
function pushTrail(x, y) {
  if (trN && Math.hypot(x - trX[trN - 1], y - trY[trN - 1]) < 0.012) return;
  if (trN === TR) { trX.copyWithin(0, 1); trY.copyWithin(0, 1); trN--; }
  trX[trN] = x; trY[trN] = y; trN++;
  const p = trGeo.attributes.position.array, a = trGeo.attributes.aA.array;
  for (let i = 0; i < trN; i++) {
    const j = Math.min(trN - 1, i + 1), k = Math.max(0, i - 1);
    let dx = trX[j] - trX[k], dy = trY[j] - trY[k]; const l = Math.hypot(dx, dy) || 1; dx /= l; dy /= l;
    const hw = 0.012, o = i * 6;
    p[o] = trX[i] - dy * hw; p[o + 1] = trY[i] + dx * hw; p[o + 2] = 0.003; p[o + 3] = trX[i] + dy * hw; p[o + 4] = trY[i] - dx * hw; p[o + 5] = 0.003;
    a[i * 2] = a[i * 2 + 1] = (i + 1) / trN;
  }
  for (let i = trN; i < TR; i++) { const o = i * 6; p[o] = p[o + 3] = trX[trN - 1]; p[o + 1] = p[o + 4] = trY[trN - 1]; p[o + 2] = p[o + 5] = 0.003; a[i * 2] = a[i * 2 + 1] = 0; }
  trGeo.attributes.position.needsUpdate = trGeo.attributes.aA.needsUpdate = true;
}
const ringGroup = new THREE.Group(); odom.add(ringGroup);
const yawMark = new THREE.Mesh(new THREE.ConeGeometry(0.012, 0.03, 3, 1), new THREE.MeshBasicMaterial({ color: 0x4cc9f0 }));
const imuMark = new THREE.Mesh(new THREE.ConeGeometry(0.009, 0.022, 3, 1), new THREE.MeshBasicMaterial({ color: 0xffb703 }));
const yawArm = new THREE.Group(), imuArm = new THREE.Group();
function buildRing() {
  const c = document.createElement('canvas'); c.width = c.height = 512; const x = c.getContext('2d'); x.translate(256, 256);
  x.strokeStyle = 'rgba(160,200,255,0.55)'; x.lineWidth = 3; x.beginPath(); x.arc(0, 0, 240, 0, Math.PI * 2); x.stroke();
  for (let a = 0; a < 360; a += 10) { const r = a % 30 === 0 ? 20 : 10; x.save(); x.rotate(a * Math.PI / 180); x.strokeStyle = a % 90 === 0 ? 'rgba(255,255,255,0.9)' : 'rgba(160,200,255,0.5)'; x.lineWidth = a % 90 === 0 ? 4 : 2; x.beginPath(); x.moveTo(0, -240); x.lineTo(0, -240 + r); x.stroke(); x.restore(); }
  x.fillStyle = 'rgba(255,255,255,0.8)'; x.font = '600 34px system-ui'; x.textAlign = 'center'; x.textBaseline = 'middle';
  for (const [t, a] of [['N', 0], ['E', 90], ['S', 180], ['W', 270]]) { x.save(); x.rotate(a * Math.PI / 180); x.translate(0, -205); x.fillText(t, 0, 0); x.restore(); }
  const tex = new THREE.CanvasTexture(c); tex.colorSpace = THREE.SRGBColorSpace; tex.anisotropy = 4;
  const m = new THREE.Mesh(new THREE.PlaneGeometry(0.4, 0.4), new THREE.MeshBasicMaterial({ map: tex, transparent: true, depthWrite: false, opacity: 0.85 }));
  m.position.z = 0.002; m.renderOrder = -1;
  // compass: N (north) is +x of the odom frame, texture top is +y in the plane -> rotate so 'N' points along +x
  m.rotation.z = -Math.PI / 2; ringGroup.add(m);
  yawMark.rotation.z = -Math.PI / 2; yawMark.position.set(0.2, 0, 0.004); yawArm.add(yawMark);
  imuMark.rotation.z = -Math.PI / 2; imuMark.position.set(0.17, 0, 0.004); imuArm.add(imuMark);
  ringGroup.add(yawArm, imuArm);
}

// ---------------------------------------------------------------- sim arena
const arena = new THREE.Group(); odom.add(arena); arena.visible = false;
let arenaKey = '';
function buildArena(a) {
  const k = JSON.stringify(a); if (k === arenaKey) return; arenaKey = k;
  for (const c of [...arena.children]) { arena.remove(c); c.geometry && c.geometry.dispose(); }
  const wall = new THREE.MeshStandardMaterial({ color: 0x59626f, roughness: 0.6, metalness: 0.2, transparent: true, opacity: 0.55 });
  const block = new THREE.MeshStandardMaterial({ color: 0x7a8594, roughness: 0.45, metalness: 0.3, emissive: 0x16202c });
  const [x0, x1, y0, y1] = a.room, h = 0.12, t = 0.03;
  for (const [cx, cy, sx, sy] of [[(x0 + x1) / 2, y0 - t / 2, x1 - x0 + 2 * t, t], [(x0 + x1) / 2, y1 + t / 2, x1 - x0 + 2 * t, t], [x0 - t / 2, (y0 + y1) / 2, t, y1 - y0], [x1 + t / 2, (y0 + y1) / 2, t, y1 - y0]]) {
    const m = new THREE.Mesh(new THREE.BoxGeometry(sx, sy, h), wall); m.position.set(cx, cy, h / 2); arena.add(m);
  }
  for (const [bx, by, hx, hy] of a.boxes) {
    const m = new THREE.Mesh(new RoundedBoxGeometry(hx * 2, hy * 2, 0.16, 3, 0.012), block); m.position.set(bx, by, 0.08); m.castShadow = !small(); arena.add(m);
  }
  for (const tr of a.track || []) {
    const mat = new THREE.MeshBasicMaterial({ color: new THREE.Color(tr.color), transparent: true, opacity: 0.85, depthWrite: false });
    let m;
    if (tr.type === 'ring') { m = new THREE.Mesh(new THREE.RingGeometry(tr.r - tr.w / 2, tr.r + tr.w / 2, 72), mat); m.position.set(tr.x, tr.y, 0.0012); }
    else {
      const dx = tr.x2 - tr.x1, dy = tr.y2 - tr.y1, len = Math.hypot(dx, dy);
      m = new THREE.Mesh(new THREE.PlaneGeometry(len, tr.w), mat); m.position.set((tr.x1 + tr.x2) / 2, (tr.y1 + tr.y2) / 2, 0.0012); m.rotation.z = Math.atan2(dy, dx);
    }
    arena.add(m);
  }
}

// ---------------------------------------------------------------- live map: voxels | tsdf | off
const cache = new BlockCache();
let mapStyle = localStorage.getItem('mapStyle') || 'voxels';
const MAXV0 = 4096, WALL_H = 0.15;   // wall blocks extruded to a fixed height, scaled by confidence
let vox = null, voxCount = 0, voxDirty = true;
const tiles = new Map();
const tileGroup = new THREE.Group(); odom.add(tileGroup);
const VM = new THREE.Matrix4();
function makeVox(cap) {
  if (vox) { odom.remove(vox); vox.dispose(); }
  vox = new THREE.InstancedMesh(new THREE.BoxGeometry(1, 1, 1), new THREE.MeshStandardMaterial({ transparent: true, opacity: 0.78, roughness: 0.3, metalness: 0.15, emissive: 0x0a1c30 }), cap);
  vox.instanceMatrix.setUsage(THREE.DynamicDrawUsage); vox.frustumCulled = false; vox.count = 0; vox.setColorAt(0, TMPC.set(0)); odom.add(vox); vox.userData.cap = cap;
}
const COOL = new THREE.Color('#3b82f6'), WARM = new THREE.Color('#ffa066'), MIDC = new THREE.Color('#9be7ff');
let rx = 0, ry = 0;      // robot position for map colouring
function rebuildVox() {
  voxDirty = false;
  const step = (small() || xrActive) ? 2 : 1, res = cache.res, B = 16;
  let n = 0;
  for (const b of cache.blocks.values()) for (let i = 0; i < 256; i++) if (b.occ[i] >= 6) n++;
  if (!vox || vox.userData.cap < n) makeVox(Math.max(MAXV0, 2 ** Math.ceil(Math.log2(n + 1))));
  const m = vox.instanceMatrix.array, col = vox.instanceColor.array; let k = 0;
  for (const b of cache.blocks.values()) {
    for (let i = 0; i < 256; i++) {
      if (b.occ[i] < 6) continue;
      const cx = b.bx * B + (i % B), cy = b.by * B + ((i / B) | 0);
      if (step > 1 && ((cx + cy) & 1)) continue;
      const conf = Math.min(1, b.w[i] / 40), h = WALL_H * (0.45 + 0.55 * conf), s = res * 0.92 * (step > 1 ? 1.4 : 1);
      const x = (cx + 0.5) * res, y = (cy + 0.5) * res, o = k * 16;
      m[o] = s; m[o + 1] = 0; m[o + 2] = 0; m[o + 3] = 0; m[o + 4] = 0; m[o + 5] = s; m[o + 6] = 0; m[o + 7] = 0; m[o + 8] = 0; m[o + 9] = 0; m[o + 10] = h; m[o + 11] = 0;
      m[o + 12] = x; m[o + 13] = y; m[o + 14] = h / 2; m[o + 15] = 1;
      const d = Math.min(1, Math.hypot(x - rx, y - ry) / 2.5);
      TMPC.copy(WARM).lerp(MIDC, Math.min(1, d * 2)).lerp(COOL, Math.max(0, d * 2 - 1)).multiplyScalar(0.5 + 0.6 * conf);
      col[k * 3] = TMPC.r; col[k * 3 + 1] = TMPC.g; col[k * 3 + 2] = TMPC.b; k++;
    }
  }
  vox.count = k; vox.instanceMatrix.needsUpdate = true; vox.instanceColor.needsUpdate = true;
}
function updateTile(b) {
  let t = tiles.get(b.key);
  const B = 16;
  if (!t) {
    const data = new Uint8Array(256 * 4), tex = new THREE.DataTexture(data, B, B, THREE.RGBAFormat);
    tex.magFilter = tex.minFilter = THREE.NearestFilter; tex.colorSpace = THREE.SRGBColorSpace; tex.needsUpdate = true;
    const mesh = new THREE.Mesh(new THREE.PlaneGeometry(B * cache.res, B * cache.res), new THREE.MeshBasicMaterial({ map: tex, transparent: true, depthWrite: false }));
    mesh.position.set((b.bx + 0.5) * B * cache.res, (b.by + 0.5) * B * cache.res, 0.0008); mesh.renderOrder = -1;
    tileGroup.add(mesh); t = { mesh, tex, data }; tiles.set(b.key, t);
  }
  const d = t.data;
  for (let i = 0; i < 256; i++) {          // row 0 of the texture is the lowest y: same order as cells
    const w = b.w[i], s = b.sdf[i] / 127, o = i * 4;
    if (!w) { d[o + 3] = 0; continue; }
    const near = Math.exp(-Math.pow(s / 0.18, 2));
    if (s >= 0) { d[o] = 40 + 200 * near; d[o + 1] = 150 + 90 * near; d[o + 2] = 190 + 60 * near; d[o + 3] = 22 + 220 * near; }
    else { d[o] = 255; d[o + 1] = 140 - 90 * near; d[o + 2] = 60; d[o + 3] = 22 + 220 * near; }
  }
  t.tex.needsUpdate = true;
}
function applyMapStyle() {
  tileGroup.visible = mapStyle === 'tsdf'; if (vox) vox.visible = mapStyle === 'voxels';
  const lab = { voxels: 'Map: Voxels', tsdf: 'Map: TSDF', off: 'Map: Off' }[mapStyle];
  for (const e of document.querySelectorAll('[data-mapstyle]')) e.textContent = lab;
  if (mapStyle === 'voxels') voxDirty = true;
  if (mapStyle === 'tsdf') for (const b of cache.blocks.values()) updateTile(b);
}
function onMapChanged(changed) {
  if (!changed.length) return;
  if (mapStyle === 'tsdf') for (const b of changed) updateTile(b);
  voxDirty = true;
}
function clearMapView() {
  for (const t of tiles.values()) { tileGroup.remove(t.mesh); t.mesh.geometry.dispose(); t.mesh.material.dispose(); t.tex.dispose(); }
  tiles.clear(); if (vox) vox.count = 0; voxDirty = true; hitT.fill(-1e9); stampT.fill(-1e9); trN = 0;
}
for (const e of document.querySelectorAll('[data-mapstyle]')) e.addEventListener('click', () => {
  mapStyle = { voxels: 'tsdf', tsdf: 'off', off: 'voxels' }[mapStyle]; localStorage.setItem('mapStyle', mapStyle); applyMapStyle();
});
for (const e of document.querySelectorAll('[data-mapclear]')) e.addEventListener('click', () => {
  fetch('/map/clear' + q, { method: 'POST', body: JSON.stringify({ token: TOKEN }) }).catch(() => {});
});

// ---------------------------------------------------------------- telemetry stream
const buf = new TelemetryBuffer();
const disp = { x: 0, y: 0, yaw: 0, roll: 0, pitch: 0, left: 0, right: 0 };
const cur = { pose: null, roll: 0, pitch: 0, range: null, colors: null, yawImu: null, mode: 'sim', leds: null };
let lastSeq = 0, sampleFlag = false, lastMapStats = null, streamAt = 0, haveFrames = false, es = null, mapEpoch = -1;
const rate = { n: 0, t: 0, hz: 0 };
function onTelemetry(p) {
  const nowMs = performance.now();
  streamAt = nowMs;
  if (p.led) { cur.led = p.led; cur.ledDirty = true; }
  if (p.screen && p.screen !== cur.screenV) { cur.screenV = p.screen; screenImg.src = '/screen.png?v=' + p.screen + (TOKEN ? '&token=' + encodeURIComponent(TOKEN) : ''); }
  if (p.mode === undefined) return;   // lights/screen-only update
  if (p.mode !== cur.mode) { cur.mode = p.mode; TELE.mode = p.mode; document.body.dataset.mode = p.mode; buf.reset(); trN = 0; clearMapView(); cache.clear(); hitT.fill(-1e9); }
  TELE.tel = p; cur.mode = p.mode;
  arena.visible = p.mode === 'sim' && !!p.arena; if (p.arena) buildArena(p.arena);
  cur.colors = p.colors; cur.yawImu = p.yaw_imu;
  if (p.pose) {
    const tMs = (p.t_dev_us != null ? p.t_dev_us : p.t_host_us) / 1000;
    const w = p.wheel || {};
    const s = { x: p.pose.x, y: p.pose.y, yaw: p.pose.yaw, roll: p.roll || 0, pitch: p.pitch || 0, left: w.left_rad || 0, right: w.right_rad || 0 };
    if (buf.push(tMs, nowMs, s)) {
      sampleFlag = true; cur.range = p.range_m;
      if (p.range_m != null) addHit(tMs, s, s.roll, s.pitch, p.range_m);
      cur.sampleTms = tMs; cur.sampleRoll = s.roll; cur.samplePitch = s.pitch; cur.samplePose = p.pose;
      cur.colorsFresh = true;
    }
    rate.n++; if (nowMs - rate.t > 1000) { rate.hz = rate.n * 1000 / (nowMs - rate.t); rate.n = 0; rate.t = nowMs; }
  }
  if (p.map) onMapChanged(cache.apply(p.map));
  lastMapStats = p.map_stats;
}
async function startStream() {
  try {
    const snap = await (await fetch('/map' + q)).json(); onMapChanged(cache.apply(snap));
  } catch (e) { /* map optional */ }
  es = new EventSource('/telemetry' + q);
  es.onmessage = (e) => { try { onTelemetry(JSON.parse(e.data)); } catch (err) { /* ignore a bad frame */ } };
}

// ---------------------------------------------------------------- camera (chase | top | orbit) + layout
const VIEWS = ['chase', 'top', 'orbit'];
let view = localStorage.getItem('view') || 'chase';
if (!VIEWS.includes(view)) view = 'chase';
const camBtn = $('camb');
function setView(v) { view = v; localStorage.setItem('view', v); camBtn.textContent = { chase: 'Chase', top: 'Top', orbit: 'Orbit' }[v]; camBtn.dataset.v = v; }
camBtn.addEventListener('click', () => setView(VIEWS[(VIEWS.indexOf(view) + 1) % 3]));
setView(view);
const free = { x: 0, y: 0, w: 1, h: 1 }, freeT = { x: 0, y: 0, w: 1, h: 1 };
function computeFree() {
  const W = innerWidth, H = innerHeight;
  let l = 0, r = W, t = 0, b = H;
  const rc = (id) => { const e = $(id); return e ? e.getBoundingClientRect() : null; };
  const hd = rc('hdr'); if (hd) t = Math.max(t, hd.bottom + 4);
  const hud = rc('hud3d'); if (hud && hud.width && W < 700) t = Math.max(t, hud.bottom + 2);
  const items = [rc('joybase'), rc('stop')];
  const panel = rc('panel'); if (panel && !document.body.classList.contains('drawer') && panel.left < W - 8 && panel.top < H - 8 && panel.right > 8) items.push(panel);
  for (const o of items) {
    if (!o || !o.width || o.right < 1 || o.left > W - 1 || o.bottom < 1 || o.top > H - 1) continue;
    const cx = (o.left + o.right) / 2, cy = (o.top + o.bottom) / 2;
    if (o.width < W * 0.6 && cx < W * 0.4) l = Math.max(l, o.right + 6);
    else if (o.width < W * 0.6 && cx > W * 0.6) r = Math.min(r, o.left - 6);
    else if (cy > H * 0.5) b = Math.min(b, o.top - 6);
  }
  freeT.x = l; freeT.y = t; freeT.w = Math.max(80, r - l); freeT.h = Math.max(80, b - t);
}
const cam = { tx: 0, ty: 0, yaw: 0, D: 1, vyaw: 0, vpitch: 0.5, zoom: 1, dragYaw: 0, dragPitch: 0, dragging: false };
let W = 0, H = 0;
function resize() {
  W = innerWidth; H = innerHeight;
  const dpr = Math.min(window.devicePixelRatio || 1, small() ? 1.5 : 2);
  renderer.setPixelRatio(dpr); renderer.setSize(W, H, false);
  camera.aspect = W / H; camera.updateProjectionMatrix(); computeFree();
}
addEventListener('resize', resize); if (window.visualViewport) visualViewport.addEventListener('resize', resize);
// drag on the background orbits; the joystick captures its own pointer so it never reaches here
let dragId = null, lx = 0, ly = 0;
canvas.addEventListener('pointerdown', (e) => { dragId = e.pointerId; lx = e.clientX; ly = e.clientY; canvas.setPointerCapture(dragId); cam.dragging = true; });
canvas.addEventListener('pointermove', (e) => { if (e.pointerId !== dragId) return; cam.dragYaw -= (e.clientX - lx) * 0.008; cam.dragPitch = Math.max(-0.5, Math.min(0.9, cam.dragPitch + (e.clientY - ly) * 0.006)); lx = e.clientX; ly = e.clientY; });
for (const t of ['pointerup', 'pointercancel']) canvas.addEventListener(t, (e) => { if (e.pointerId === dragId) { dragId = null; cam.dragging = false; } });
canvas.addEventListener('wheel', (e) => { cam.zoom = Math.max(0.4, Math.min(3, cam.zoom * Math.exp(e.deltaY * 0.001))); e.preventDefault(); }, { passive: false });
canvas.addEventListener('dblclick', () => { cam.zoom = 1; cam.dragYaw = 0; cam.dragPitch = 0; });
const wrapA = (a) => Math.atan2(Math.sin(a), Math.cos(a));
const P3 = new THREE.Vector3(), L3 = new THREE.Vector3(), UP = new THREE.Vector3(0, 1, 0);
function updateCamera(dt) {
  const k = 1 - Math.exp(-dt * 9);
  for (const f of ['x', 'y', 'w', 'h']) free[f] += (freeT[f] - free[f]) * k;
  cam.tx += (disp.x - cam.tx) * (1 - Math.exp(-dt * 12)); cam.ty += (disp.y - cam.ty) * (1 - Math.exp(-dt * 12));
  cam.yaw += wrapA(disp.yaw - cam.yaw) * (1 - Math.exp(-dt * 4));
  if (!cam.dragging && view !== 'orbit') { cam.dragYaw *= Math.exp(-dt * 2.5); cam.dragPitch *= Math.exp(-dt * 2.5); }
  const portrait = H > W, R = (view === 'top' ? 0.8 : portrait ? 0.36 : 0.34) * cam.zoom;
  const tanH = Math.tan(THREE.MathUtils.degToRad(camera.fov) / 2), fit = H / Math.min(free.h, free.w);
  cam.D += (R / tanH * fit - cam.D) * k;
  const D = cam.D;
  let yaw, pitch;
  if (view === 'chase') { yaw = cam.yaw + cam.dragYaw; pitch = 0.5 + cam.dragPitch * 0.5; }
  else if (view === 'top') { yaw = 0; pitch = 1.5; }
  else { yaw = cam.vyaw + cam.dragYaw; pitch = 0.6 + cam.dragPitch; }
  toThree(P3, cam.tx, cam.ty, 0.03);
  const fx = Math.cos(yaw), fz = -Math.sin(yaw), cp = Math.cos(pitch), sp = Math.sin(pitch);
  const ahead = view === 'chase' ? 0.07 : 0;
  L3.set(P3.x + fx * ahead, P3.y, P3.z + fz * ahead);
  camera.position.set(L3.x - fx * D * cp, L3.y + D * sp, L3.z - fz * D * cp);
  camera.up.copy(view === 'top' ? TMPV.set(1, 0, 0) : UP);
  camera.lookAt(L3);
  const ox = W / 2 - (free.x + free.w / 2), oy = H / 2 - (free.y + free.h / 2) + (view === 'chase' ? -free.h * 0.06 : 0);
  if (Math.abs(ox) > 0.5 || Math.abs(oy) > 0.5) camera.setViewOffset(W, H, ox, oy, W, H); else camera.clearViewOffset();
  key.position.set(P3.x + 0.5, 1.4, P3.z + 0.4); key.target.position.copy(P3);
}

// ---------------------------------------------------------------- WebXR (tabletop VR / MR)
let xrActive = false, xrMode = null, xrSession = null, tableScale = 3, tableY = 0.8;
const xrOut = { active: false, f: 0, t: 0, boost: false, stop: false };
const hudCanvas = document.createElement('canvas'); hudCanvas.width = 768; hudCanvas.height = 320;
const hudCtx = hudCanvas.getContext('2d'), hudTex = new THREE.CanvasTexture(hudCanvas); hudTex.colorSpace = THREE.SRGBColorSpace;
const hudPanel = new THREE.Mesh(new THREE.PlaneGeometry(0.6, 0.25), new THREE.MeshBasicMaterial({ map: hudTex, transparent: true, depthWrite: false }));
hudPanel.visible = false; scene.add(hudPanel);
const vig = new THREE.Mesh(new THREE.PlaneGeometry(1, 1), new THREE.MeshBasicMaterial({ color: 0xef4444, transparent: true, opacity: 0, depthTest: false, depthWrite: false }));
vig.renderOrder = 99; vig.visible = false; camera.add(vig); vig.position.set(0, 0, -0.3); vig.scale.set(1.2, 1.2, 1); scene.add(camera);
let hudKey = '', hudT = 0, lastKey = 'stopped';
function drawHud(nowMs) {
  const d = (TELE.s || {}), diag = TELE.d || {}, k = TELE.key;
  const sig = [k, TELE.mode, diag.rtt_ms | 0, diag.battery_percent, (d.linear || 0).toFixed(2), (d.angular || 0).toFixed(2), d.error].join('|');
  if (sig === hudKey || nowMs - hudT < 100) return; hudKey = sig; hudT = nowMs;
  const x = hudCtx, col = { driving: '#2fbf71', stopped: '#5b6877', refused: '#f59e0b', nolink: '#ef4444', maint: '#a78bfa' }[k] || '#5b6877';
  x.clearRect(0, 0, 768, 320); x.fillStyle = 'rgba(14,20,28,0.78)'; x.beginPath(); x.roundRect(4, 4, 760, 312, 28); x.fill();
  x.strokeStyle = 'rgba(255,255,255,0.18)'; x.lineWidth = 3; x.stroke();
  x.fillStyle = col; x.beginPath(); x.roundRect(24, 24, 300, 64, 32); x.fill();
  x.fillStyle = k === 'driving' ? '#04210f' : '#fff'; x.font = '800 38px system-ui'; x.textBaseline = 'middle'; x.fillText(TELE.text || '--', 48, 57);
  x.fillStyle = TELE.mode === 'sim' ? '#22e6d6' : '#9fb0c3'; x.font = '700 30px system-ui'; x.fillText(TELE.mode === 'sim' ? 'SIMULATOR' : 'REAL ROBOT', 350, 57);
  x.fillStyle = '#eef3f8'; x.font = '600 30px system-ui';
  x.fillText('link ' + (diag.state || '--') + '  ' + (diag.rtt_ms == null ? '' : diag.rtt_ms.toFixed(0) + ' ms') + '   bat ' + (diag.battery_percent == null ? '--' : diag.battery_percent + '%'), 24, 130);
  x.fillText('v ' + (d.linear || 0).toFixed(2) + ' m/s   w ' + (d.angular || 0).toFixed(2) + ' rad/s', 24, 175);
  if (d.error) { x.fillStyle = '#ffb4a8'; x.font = '500 26px system-ui'; x.fillText(String(d.error).slice(0, 44), 24, 220); }
  x.fillStyle = '#9fb0c3'; x.font = '500 26px system-ui'; x.fillText('hold right grip + stick to drive   A = stop', 24, 285);
  hudTex.needsUpdate = true;
}
function haptic(src) {
  const g = src && src.gamepad; if (!g) return;
  const a = (g.hapticActuators && g.hapticActuators[0]) || g.vibrationActuator;
  try { if (a && a.pulse) a.pulse(0.3, 80); else if (a && a.playEffect) a.playEffect('dual-rumble', { duration: 80, strongMagnitude: 0.3, weakMagnitude: 0.3 }); } catch (e) { /* optional */ }
}
function xrPoll(frame) {
  const sess = renderer.xr.getSession(); if (!sess) return;
  let right = null, left = null, rsrc = null;
  const ref = renderer.xr.getReferenceSpace();
  for (const s of sess.inputSources) {
    if (!s.gamepad) continue;
    const tracked = !frame || !ref || !s.gripSpace || !!frame.getPose(s.gripSpace, ref);   // tracking loss -> zero
    if (!tracked) continue;
    if (s.handedness === 'right') { right = s.gamepad; rsrc = s; } else if (s.handedness === 'left') left = s.gamepad;
  }
  mapXrInput(right, left, xrOut);
  if (left && left.axes && left.axes.length > 3) {      // left stick: scale / table height
    const sy = Math.abs(left.axes[3]) > 0.2 ? left.axes[3] : 0, sx = Math.abs(left.axes[2]) > 0.2 ? left.axes[2] : 0;
    tableScale = Math.max(1, Math.min(8, tableScale * (1 - sy * 0.02))); tableY = Math.max(0.5, Math.min(1.2, tableY - sx * 0.004));
  }
  TELE.xr = xrOut;
  if (TELE.key === 'refused' && lastKey !== 'refused') haptic(rsrc);
  lastKey = TELE.key;
}
function xrStopNow() { TELE.xr = null; if (TELE.sendStop) TELE.sendStop(); }
async function enterXR(mode) {
  if (!navigator.xr || xrSession) return;
  try {
    const session = await navigator.xr.requestSession(mode === 'ar' ? 'immersive-ar' : 'immersive-vr', { requiredFeatures: ['local-floor'], optionalFeatures: ['hand-tracking', 'layers'] });
    xrSession = session; xrMode = mode;
    renderer.xr.enabled = true; renderer.xr.setReferenceSpaceType('local-floor'); renderer.xr.setFoveation(1);
    renderer.xr.setFramebufferScaleFactor(1.0);
    renderer.shadowMap.enabled = false; key.castShadow = false;
    session.addEventListener('end', () => { xrActive = false; xrSession = null; rig.position.set(0, 0, 0); rig.scale.setScalar(1); world.position.set(0, 0, 0); hudPanel.visible = false; vig.visible = false; renderer.xr.enabled = false; renderer.setClearColor(0, 0); renderer.shadowMap.enabled = !small(); key.castShadow = !small(); gridMat.uniforms.uK.value = 1; xrStopNow(); resize(); });
    session.addEventListener('visibilitychange', () => { if (session.visibilityState !== 'visible') xrStopNow(); });
    session.addEventListener('inputsourceschange', (e) => { if (e.removed && e.removed.length) xrStopNow(); });
    await renderer.xr.setSession(session);
    xrActive = true; hudPanel.visible = true;
    if (mode === 'ar') { renderer.setClearColor(0, 0); gridMat.uniforms.uK.value = 0.12; } else { renderer.setClearColor(0x080b10, 1); gridMat.uniforms.uK.value = 1; }
    voxDirty = true;
  } catch (e) { xrSession = null; xrActive = false; const el = $('xrmsg'); if (el) el.textContent = 'XR failed: ' + e.message; }
}
async function initXR() {
  if (!navigator.xr || !window.isSecureContext) return;
  let vr = false, ar = false;
  try { vr = await navigator.xr.isSessionSupported('immersive-vr'); } catch (e) { /* none */ }
  try { ar = await navigator.xr.isSessionSupported('immersive-ar'); } catch (e) { /* none */ }
  if (vr) { $('xrvr').hidden = false; $('xrvr').addEventListener('click', () => enterXR('vr')); }
  if (ar) { $('xrmr').hidden = false; $('xrmr').addEventListener('click', () => enterXR('ar')); }
  $('xrcard').hidden = !(vr || ar);
}
function xrPlace() {
  // tabletop: robot kept at the table centre; scene scrolls under it. Camera-space HUD below the table.
  rig.scale.setScalar(tableScale); rig.position.set(0, tableY, -0.8);
  toThree(TMPV, disp.x, disp.y, 0); world.position.set(-TMPV.x, 0, TMPV.z * 0 + (-TMPV.z));
  hudPanel.position.set(0, tableY - 0.38, -0.65); hudPanel.rotation.x = -0.5;
  const red = TELE.key === 'refused' || TELE.key === 'nolink'; vig.visible = red; vig.material.opacity = red ? 0.18 : 0;
}

// ---------------------------------------------------------------- HUD readout (DOM, 10 Hz) + frame loop
const hudEl = $('hud3d'), swatches = [...document.querySelectorAll('#hud3d .sw')];
let hudDomT = 0;
const deg = (r) => (r * 180 / Math.PI).toFixed(1) + '°';
function updateHudDom(nowMs) {
  if (nowMs - hudDomT < 100 || !hudEl) return; hudDomT = nowMs;
  const p = TELE.tel;
  $('hr').textContent = cur.pose || disp ? deg(disp.roll) : '--'; $('hp').textContent = deg(disp.pitch); $('hy').textContent = deg(disp.yaw);
  $('hi').textContent = cur.yawImu == null ? '--' : deg(cur.yawImu);
  $('hd').textContent = cur.range == null ? 'no echo' : cur.range.toFixed(2) + ' m';
  swatches.forEach((s, k) => { const c = cur.colors && cur.colors[k]; s.style.background = c ? `rgb(${c.r},${c.g},${c.b})` : 'transparent'; });
  const st = $('mapstat'); if (st && lastMapStats) st.textContent = `blocks ${lastMapStats.blocks}  cells ${lastMapStats.cells}  ${lastMapStats.hz} Hz`;
  const dm = window.setMapStats; if (dm && lastMapStats) dm(lastMapStats);
  void p;
  const poseSrc = $('tpose'); if (poseSrc && TELE.tel) poseSrc.textContent = TELE.tel.pose_source || 'none';
}
let last = performance.now();
// adaptive quality: drop pixel ratio, then shadows, when frames are slow; restore with hysteresis
const perf = { ema: 16, slow: 0, fast: 0, level: 0, n: 0, t: 0 };
TELE.perf = { fps: 0, ms: 0, calls: 0, tris: 0 };
function adapt(ms, now) {
  perf.ema += (ms - perf.ema) * 0.1;
  if (perf.ema > 22) { perf.slow++; perf.fast = 0; } else if (perf.ema < 13) { perf.fast++; perf.slow = 0; } else perf.slow = perf.fast = 0;
  if (perf.slow > 45 && perf.level < 2) { perf.level++; perf.slow = 0; applyQuality(); }
  if (perf.fast > 240 && perf.level > 0) { perf.level--; perf.fast = 0; applyQuality(); }
  perf.n++; if (now - perf.t > 1000) { const i = renderer.info.render; TELE.perf.fps = perf.n; TELE.perf.ms = +perf.ema.toFixed(1); TELE.perf.calls = i.calls; TELE.perf.tris = i.triangles; perf.n = 0; perf.t = now; }
}
function applyQuality() {
  const base = Math.min(window.devicePixelRatio || 1, small() ? 1.5 : 2);
  renderer.setPixelRatio(perf.level === 0 ? base : perf.level === 1 ? Math.min(base, 1.25) : 1);
  const sh = perf.level === 0 && !small() && !xrActive; renderer.shadowMap.enabled = sh; key.castShadow = sh;
  renderer.setSize(W, H, false);
}
function frame(time, xrFrame) {
  const now = performance.now(), dt = Math.min(0.1, (now - last) / 1000); last = now;
  if (document.hidden && !xrActive) return;
  if (xrActive) xrPoll(xrFrame);
  if (now - lastCompute > 250) { computeFree(); lastCompute = now; }
  // pose: telemetry timeline when streaming; fall back to dead-reckoning of the measured/commanded speed
  const have = buf.sample(now, disp);
  if (!have || now - streamAt > 1500) {
    const s = TELE.s; let v = 0, w = 0;
    if (s) { v = TELE.measLin != null ? TELE.measLin : s.linear; w = TELE.measAng != null ? TELE.measAng : s.angular; }
    disp.x += v * Math.cos(disp.yaw) * dt; disp.y += v * Math.sin(disp.yaw) * dt; disp.yaw = wrapA(disp.yaw + w * dt);
    disp.left += v / 0.0325 * dt; disp.right += v / 0.0325 * dt;
  }
  rx = disp.x; ry = disp.y;
  const bf = N.base_footprint, bl = N.base_link;
  bf.position.set(disp.x, disp.y, 0); bf.rotation.set(0, 0, disp.yaw);
  bl.rotation.set(disp.roll, disp.pitch, 0, 'ZYX');
  if (N.left_wheel) N.left_wheel.rotation.y = disp.left; if (N.right_wheel) N.right_wheel.rotation.y = disp.right;
  gridMat.uniforms.uC.value.set(disp.x, disp.y); grid.position.set(disp.x, disp.y, 0); gridMat.uniforms.uC.value.set(disp.x, disp.y);
  floorCatch.position.set(disp.x, disp.y, 0.0005); ground.position.set(disp.x, disp.y, -0.001); ground.visible = !(xrActive && xrMode === 'ar'); blob.position.set(0, 0, 0.001);
  updatePath(dt); ringGroup.position.set(disp.x, disp.y, 0); yawArm.rotation.z = disp.yaw;
  imuArm.visible = cur.yawImu != null; imuArm.rotation.z = cur.yawImu || 0;
  pushTrail(disp.x, disp.y);
  updateSonar(cur.range, now, sampleFlag, dt);
  updateColor(cur.colors, cur.colorsFresh, now, 0, disp); cur.colorsFresh = false; sampleFlag = false;
  fadeHits(now);
  if (voxDirty && mapStyle === 'voxels') rebuildVox();
  if (cur.ledDirty && cur.led) { cur.ledDirty = false; applyLed(cur.led); }
  const accent = ACC[cur.mode] || ACC.real; mats.screen.color.copy(accent); mats.ring.color.copy(accent); yawMark.material.color.copy(accent);
  gridMat.uniforms.uColor.value.set(cur.mode === 'sim' ? '#4de6d8' : '#5aa8ff');
  if (xrActive) { xrPlace(); drawHud(now); } else { updateCamera(dt); }
  updateHudDom(now);
  renderer.render(scene, camera);
  adapt(dt * 1000, now);
}
let lastCompute = 0;
document.addEventListener('visibilitychange', () => { last = performance.now(); });
(async () => {
  let frames = FALLBACK_FRAMES;
  try { const f = await (await fetch('/frames.json')).json(); if (f.joints && f.joints.length) frames = f; } catch (e) { /* nominal offsets */ }
  buildTree(frames); N.base_footprint.add(blob);
  buildProcedural(); buildSonar(); buildColor(); buildRing();
  N.base_footprint.add(pathMesh); odom.add(trail);
  resize(); applyMapStyle();
  // when cache-hit meshes exist they replace the procedural body
  tryMeshes().then((ok) => { TELE.glb = ok; });
  startStream(); initXR();
  renderer.setAnimationLoop(frame);
  TELE.sceneReady = true;
  window.__scene = { THREE, scene, camera, N, odom, buf, disp, cur, cache, get view() { return view; }, setView, free };
})();
