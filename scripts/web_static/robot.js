// The robot: frame tree from /frames.json (generated from the one robot spec), GLB or procedural body,
// and the lights / eyes / screen mirrored at the spec's cyberpi_led_*, sonar_eye_* and cyberpi_screen frames.
import { THREE, odom, Q, HALO, TMPC } from './core.js';
import { RoundedBoxGeometry } from 'three/addons/geometries/RoundedBoxGeometry.js';
import { GLTFLoader } from 'three/addons/loaders/GLTFLoader.js';
import { TOKEN } from './lib/tele.js';

export const N = {};            // link name -> Group (ROS frame tree under odom)
export const J = {};            // link name -> joint record (xyz, rpy, kind, meta)
const leds = [], eyes = [], wheelSides = ['left_wheel', 'right_wheel'];
export function buildTree(frames) {
  N.base_footprint = new THREE.Group(); odom.add(N.base_footprint);
  for (const j of frames.joints) {
    const g = new THREE.Group(); N[j.child] = g; J[j.child] = j;
    g.position.fromArray(j.xyz); g.rotation.set(j.rpy[0], j.rpy[1], j.rpy[2], 'ZYX');   // URDF fixed-axis rpy = Rz Ry Rx
    (N[j.parent] || N.base_footprint).add(g);
  }
}

const mats = {
  body: new THREE.MeshStandardMaterial({ color: 0x1f6fd0, metalness: 0.75, roughness: 0.32 }),
  dark: new THREE.MeshStandardMaterial({ color: 0x10151c, metalness: 0.3, roughness: 0.55 }),
  tyre: new THREE.MeshStandardMaterial({ color: 0x0c0c0e, metalness: 0.1, roughness: 0.9 }),
  hub: new THREE.MeshStandardMaterial({ color: 0x9aa7b8, metalness: 0.9, roughness: 0.3 }),
};
const mesh = (parent, geo, mat, x = 0, y = 0, z = 0) => { const m = new THREE.Mesh(geo, mat); m.position.set(x, y, z); m.castShadow = true; parent.add(m); return m; };

// ---- lights, eyes, screen at their frames
const screenTex = new THREE.Texture();
let screenMesh = null, screenDirty = false, requestedScreen = 0;
screenTex.colorSpace = THREE.SRGBColorSpace; screenTex.magFilter = screenTex.minFilter = THREE.NearestFilter; screenTex.generateMipmaps = false;
export function setScreen(v) {
  const request = ++requestedScreen, image = new Image();
  image.onload = () => {
    if (request !== requestedScreen) return;
    screenTex.image = image; screenTex.needsUpdate = true; screenDirty = true;
    if (screenMesh) screenMesh.visible = true;
  };
  image.src = '/screen.png?v=' + v + (TOKEN ? '&token=' + encodeURIComponent(TOKEN) : '');
}
export function takeScreenUpdate() { const dirty = screenDirty; screenDirty = false; return dirty; }
export const accentMats = [];   // materials tinted with the backend accent colour (sim cyan / real blue)

function buildLights() {
  const bar = N.cyberpi_led_2;
  if (bar) {
    const bezel = new THREE.MeshStandardMaterial({ color: 0x18202b, metalness: 0.25, roughness: 0.42 });
    mesh(bar, new RoundedBoxGeometry(0.037, 0.0052, 0.001, 2, 0.00045), bezel, 0, 0, -0.0004).castShadow = false;
  }
  const lightSegment = new RoundedBoxGeometry(0.0058, 0.0030, 0.00085, 2, 0.0004);
  for (let k = 0; k < 5; k++) {
    const f = N['cyberpi_led_' + k]; if (!f) continue;
    const m = new THREE.MeshBasicMaterial({ color: 0x050607 });
    mesh(f, lightSegment, m).castShadow = false;
    const sp = new THREE.Sprite(new THREE.SpriteMaterial({ map: HALO, color: 0, transparent: true, depthWrite: false, blending: THREE.AdditiveBlending }));
    sp.position.z = 0.002; sp.scale.setScalar(0.017); sp.visible = false; f.add(sp); leds.push({ m, sp });
  }
  for (let k = 0; k < 8; k++) {
    const f = N['sonar_eye_' + k]; if (!f) continue;
    const m = new THREE.MeshBasicMaterial({ color: 0x0b1118 }); const e = mesh(f, new THREE.SphereGeometry(0.0036, 10, 8), m); e.castShadow = false; e.scale.x = 0.5;
    eyes.push(m);
  }
  const s = N.cyberpi_screen, sz = (J.cyberpi_screen && J.cyberpi_screen.size_m) || [0.03, 0.03];
  if (s) {
    screenMesh = new THREE.Mesh(new THREE.PlaneGeometry(sz[0], sz[1]),
      new THREE.MeshBasicMaterial({ map: screenTex, toneMapped: false }));
    screenMesh.visible = !!screenTex.image;
    s.add(screenMesh);
  }
}
const lg = (v) => Math.pow(Math.max(0, Math.min(1, v / 255)), 0.6);          // dim LEDs stay visible
let lastLed = null;
export function applyLed(led) {
  lastLed = led;
  const gain = Q.bloom ? 1.6 : 1.0;                                          // above the bloom threshold only when lit
  for (let i = 0; i < leds.length; i++) {
    const r = lg(led[i * 3]), g = lg(led[i * 3 + 1]), b = lg(led[i * 3 + 2]), lum = Math.max(r, g, b), { m, sp } = leds[i];
    m.color.setRGB(lum ? r * gain : 0.02, lum ? g * gain : 0.02, lum ? b * gain : 0.02);
    sp.visible = lum > 0.02; sp.material.color.setRGB(r, g, b); sp.material.opacity = Math.min(1, 0.1 + lum * 0.35);
  }
}
export const refreshLed = () => lastLed && applyLed(lastLed);
// The sonar board reports one brightness value (0–100) for each of its eight blue segments.
export function applyEyes(levels) {
  for (let i = 0; i < eyes.length; i++) {
    const intensity = lg(levels[i] * 2.55);
    eyes[i].color.setRGB(0.04 + intensity * 0.20, 0.05 + intensity * 0.85, 0.07 + intensity * 2);
  }
}

// ---- bodies
function procedural() {
  const b = N.base_link;
  mesh(b, new RoundedBoxGeometry(0.17, 0.12, 0.045, 3, 0.012), mats.body, 0, 0, 0.0025);
  mesh(b, new RoundedBoxGeometry(0.084, 0.058, 0.0095, 2, 0.003), mats.dark, 0.0, 0, 0.03);
  mesh(b, new RoundedBoxGeometry(0.007, 0.068, 0.03, 2, 0.002), new THREE.MeshStandardMaterial({ color: 0x1b57c8, roughness: 0.45 }), 0.0735, 0, 0.032);
  if (N.caster_link) mesh(N.caster_link, new THREE.SphereGeometry(0.01, 14, 10), mats.hub);
  for (const w of wheelSides) {
    if (!N[w]) continue;
    mesh(N[w], new THREE.CylinderGeometry(0.0325, 0.0325, 0.02, 36), mats.tyre);
    mesh(N[w], new THREE.CylinderGeometry(0.02, 0.02, 0.0215, 18), mats.hub);
    for (let k = 0; k < 5; k++) mesh(N[w], new THREE.BoxGeometry(0.036, 0.0225, 0.004), mats.dark).rotation.y = k * Math.PI / 5;   // spokes show the spin
  }
}
// GLB meshes (generated from the same spec) replace the procedural body; the glTF Y-up node transform is undone once per mesh
export async function loadMeshes() {
  try {
    const { files = [], version } = await (await fetch('/meshes/index.json')).json();
    const body = files.find((f) => /body|chassis/i.test(f)), wheel = files.find((f) => /wheel/i.test(f));
    if (!body || !wheel) return false;
    const loader = new GLTFLoader(), asset = (name) => '/meshes/' + name + (version ? '?v=' + version : '');
    const [b, w] = await Promise.all([loader.loadAsync(asset(body)), loader.loadAsync(asset(wheel))]);
    for (const g of [N.base_link, N.caster_link, ...wheelSides.map((s) => N[s])]) for (const c of [...g.children]) if (c.isMesh) g.remove(c);
    const hold = (obj, link) => { const h = new THREE.Group(); h.rotation.x = Math.PI / 2; h.add(obj); link.add(h); };
    b.scene.traverse((o) => { if (o.isMesh) { o.castShadow = true; if (/^led_/.test(o.material.name)) o.visible = false; } });
    hold(b.scene, N.base_link);
    for (const s of wheelSides) { const c = w.scene.clone(true); c.traverse((o) => { if (o.isMesh) o.castShadow = true; }); hold(c, N[s]); }
    return true;
  } catch (e) { return false; }
}
export function buildRobot() { procedural(); buildLights(); }
