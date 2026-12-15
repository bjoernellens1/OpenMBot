// The environment: satin floor, ghost outline of the true sim arena, and the live sparse map as rising
// frosted-glass wall blocks (instanced, 200 ms rise/sink, emissive top edge in the distance ramp, hit flash)
// plus a floor tint of the known free space (or the TSDF heat map).
import { THREE, odom, world, radialTex, reflect, L } from './core.js';
import { RoundedBoxGeometry } from 'three/addons/geometries/RoundedBoxGeometry.js';
import { BlockCache } from './lib/mapblock.js';
import { TOKEN, q } from './lib/tele.js';

// ---------------------------------------------------------------- floor
const gridMat = new THREE.ShaderMaterial({
  transparent: true, depthWrite: false,
  uniforms: { uC: { value: new THREE.Vector2() }, uColor: { value: new THREE.Color('#5aa8ff') }, uK: { value: 0.7 } },
  vertexShader: 'varying vec2 vW; uniform vec2 uC; void main(){vW=position.xy+uC; gl_Position=projectionMatrix*modelViewMatrix*vec4(position,1.0);}',
  fragmentShader: `varying vec2 vW; uniform vec2 uC; uniform vec3 uColor; uniform float uK;
    float g(vec2 p,float s){vec2 c=p/s; vec2 w=fwidth(c); vec2 a=abs(fract(c-0.5)-0.5)/max(w,1e-4); return 1.0-min(min(a.x,a.y),1.0);}
    void main(){float f=1.0-smoothstep(0.5,4.2,length(vW-uC)); gl_FragColor=vec4(uColor,(g(vW,0.1)*0.28+g(vW,0.5)*0.5)*f*0.36*uK);}`,
});
function noiseTex() {          // tiny noise drives the floor roughness (satin look)
  const c = document.createElement('canvas'); c.width = c.height = 128; const x = c.getContext('2d'), d = x.createImageData(128, 128);
  for (let i = 0; i < 128 * 128; i++) { const v = 215 + ((Math.sin(i * 12.9898) * 43758.5453) % 1) * 25; d.data[i * 4] = d.data[i * 4 + 1] = d.data[i * 4 + 2] = v; d.data[i * 4 + 3] = 255; }
  x.putImageData(d, 0, 0); const t = new THREE.CanvasTexture(c); t.wrapS = t.wrapT = THREE.RepeatWrapping; t.repeat.set(12, 12); return t;
}
export const ground = new THREE.Mesh(new THREE.CircleGeometry(4.2, 48), new THREE.MeshStandardMaterial({ color: 0x0a0f15, metalness: 0.2, roughness: 0.85, envMapIntensity: 0.45, roughnessMap: noiseTex(), alphaMap: radialTex('rgba(255,255,255,1)', 'rgba(0,0,0,1)'), transparent: true, opacity: 0.9, depthWrite: false }));
ground.renderOrder = -3;
const grid = new THREE.Mesh(new THREE.PlaneGeometry(9, 9), gridMat); grid.renderOrder = -2;
const catcher = new THREE.Mesh(new THREE.PlaneGeometry(1.4, 1.4), new THREE.ShadowMaterial({ opacity: 0.45 })); catcher.receiveShadow = true;
world.add(ground, grid, catcher);
export function floorTick(x, y, mode, ar) {
  gridMat.uniforms.uC.value.set(x, y); grid.position.set(x, y, 0); catcher.position.set(x, y, 0.0005); ground.position.set(x, y, -0.001); ground.visible = !ar;
  gridMat.uniforms.uColor.value.set(mode === 'sim' ? '#4de6d8' : '#5aa8ff');
}
export const setGridK = (k) => { gridMat.uniforms.uK.value = k * 0.7; };

// ---------------------------------------------------------------- sim arena: ghost outline of the true obstacles
const arena = new THREE.Group(); odom.add(arena); arena.visible = false;
let arenaKey = '', ghost = localStorage.getItem('ghost') !== 'off';
const TRACK_COL = { '#101010': '#323a46' };     // the black practice ring reads as charcoal, not as a hole in the floor
export function setArena(a, sim) {
  arena.visible = !!(sim && a && ghost);
  const k = JSON.stringify(a); if (!a || k === arenaKey) return; arenaKey = k;
  for (const c of [...arena.children]) { arena.remove(c); c.traverse((o) => o.geometry && o.geometry.dispose()); }
  const line = new THREE.LineBasicMaterial({ color: 0x6fe3dc, transparent: true, opacity: 0.55 }), fill = new THREE.MeshBasicMaterial({ color: 0x6fe3dc, transparent: true, opacity: 0.06, depthWrite: false, side: THREE.BackSide });
  const [x0, x1, y0, y1] = a.room, outline = (geo, x, y, z, solid) => { const g = new THREE.Group(); g.add(new THREE.LineSegments(new THREE.EdgesGeometry(geo), line)); if (solid) g.add(new THREE.Mesh(geo, fill)); g.position.set(x, y, z); arena.add(g); };
  outline(new THREE.BoxGeometry(x1 - x0, y1 - y0, 0.12), (x0 + x1) / 2, (y0 + y1) / 2, 0.06, false);
  for (const [bx, by, hx, hy] of a.boxes) outline(new RoundedBoxGeometry(hx * 2, hy * 2, 0.16, 2, 0.01), bx, by, 0.08, true);
  for (const t of a.track || []) {
    const mat = new THREE.MeshBasicMaterial({ color: new THREE.Color(TRACK_COL[t.color] || t.color), transparent: true, opacity: 0.8, depthWrite: false });
    const m = t.type === 'ring' ? new THREE.Mesh(new THREE.RingGeometry(t.r - t.w / 2, t.r + t.w / 2, 72), mat) : new THREE.Mesh(new THREE.PlaneGeometry(Math.hypot(t.x2 - t.x1, t.y2 - t.y1), t.w), mat);
    if (t.type === 'ring') m.position.set(t.x, t.y, 0.0012); else { m.position.set((t.x1 + t.x2) / 2, (t.y1 + t.y2) / 2, 0.0012); m.rotation.z = Math.atan2(t.y2 - t.y1, t.x2 - t.x1); }
    arena.add(m);
  }
}

// ---------------------------------------------------------------- live map
export const cache = new BlockCache();
export let mapStyle = localStorage.getItem('mapStyle') || 'voxels';
const B = 16, WALL_H = 0.15, OCC_SHOW = 6, PROV_SHOW = 3;
let vox = null, cap = 0, top = 0, epoch = -1, busy = false;
let hc, ht, fl, alive, ck, sx, sy;
const slotOf = new Map(), freeSlots = [], tiles = new Map(), tileGroup = new THREE.Group(); odom.add(tileGroup);
const wallMat = new THREE.MeshStandardMaterial({ transparent: true, opacity: 0.32, roughness: 0.45, metalness: 0, envMapIntensity: 0.3, depthWrite: false });
const uRobot = { value: new THREE.Vector2() };
wallMat.onBeforeCompile = (sh) => {      // distance ramp (warm near -> cool far), emissive top edge, flash, fresnel-frosted rim
  sh.uniforms.uRobot = uRobot;
  sh.vertexShader = sh.vertexShader.replace('#include <common>', '#include <common>\nattribute float aFl; varying float vTop; varying float vD; varying float vFl; uniform vec2 uRobot;')
    .replace('#include <begin_vertex>', '#include <begin_vertex>\nvTop=position.z; vFl=aFl; vD=length((instanceMatrix*vec4(position,1.0)).xy-uRobot);');
  sh.fragmentShader = sh.fragmentShader.replace('#include <common>', `#include <common>
    varying float vTop; varying float vD; varying float vFl;
    vec3 ramp(float d){vec3 w=vec3(1.0,0.62,0.22),m=vec3(0.3,0.85,1.0),c=vec3(0.12,0.3,1.0);return mix(mix(w,m,clamp(d/1.2,0.0,1.0)),c,clamp((d-1.2)/1.8,0.0,1.0));}`)
    .replace('#include <color_fragment>', '#include <color_fragment>\ndiffuseColor.rgb=mix(vec3(0.55,0.75,0.95),ramp(vD),0.5)*(0.05+0.10*vColor.r);')
    .replace('#include <emissivemap_fragment>', '#include <emissivemap_fragment>\ntotalEmissiveRadiance+=ramp(vD)*(smoothstep(0.93,1.0,vTop)*(0.45+0.6*vColor.r)+vFl*1.6);')
    .replace('#include <opaque_fragment>', '#include <opaque_fragment>\ngl_FragColor.a=mix(gl_FragColor.a,0.95,pow(1.0-abs(dot(normalize(vNormal),normalize(vViewPosition))),2.0)*0.55+smoothstep(0.9,1.0,vTop)*0.4+vFl*0.4)*vColor.g;');
};
function makeVox(n) {
  if (vox) { odom.remove(vox); vox.dispose(); }
  cap = n; top = 0; slotOf.clear(); freeSlots.length = 0;
  [hc, ht, fl, sx, sy] = [0, 1, 2, 3, 4].map(() => new Float32Array(n)); alive = new Uint8Array(n); ck = new Float64Array(n);
  const g = new THREE.BoxGeometry(1, 1, 1); g.translate(0, 0, 0.5);
  g.setAttribute('aFl', new THREE.InstancedBufferAttribute(fl, 1).setUsage(THREE.DynamicDrawUsage));
  vox = new THREE.InstancedMesh(g, wallMat, n); vox.instanceMatrix.setUsage(THREE.DynamicDrawUsage); vox.setColorAt(0, new THREE.Color(0));
  vox.instanceColor.setUsage(THREE.DynamicDrawUsage); vox.frustumCulled = false; vox.count = 0; vox.renderOrder = 2; vox.visible = mapStyle === 'voxels';
  reflect(vox, L.wall); odom.add(vox);
}
const cellKey = (cx, cy) => (cx + 32768) * 65536 + (cy + 32768);
function updateBlock(b) {
  const m = vox.instanceMatrix.array, col = vox.instanceColor.array, s = cache.res * 0.94;
  for (let i = 0; i < 256; i++) {
    const cx = b.bx * B + (i % B), cy = b.by * B + ((i / B) | 0), k = cellKey(cx, cy); let slot = slotOf.get(k);
    if (b.occ[i] >= PROV_SHOW) {
      const conf = Math.min(1, Math.max(0, (1 / (1 + Math.exp(-b.occ[i] / cache.occScale)) - 0.7) / 0.3));   // probability 0.7 -> 1 maps to 0 -> 1
      const confirmed = b.occ[i] >= OCC_SHOW;
      if (slot === undefined) {
        slot = freeSlots.length ? freeSlots.pop() : top++;
        if (slot >= cap) { makeVox(cap * 2); for (const bb of cache.blocks.values()) updateBlock(bb); return; }
        slotOf.set(k, slot); alive[slot] = 1; ck[slot] = k; hc[slot] = 0; fl[slot] = 0.5; sx[slot] = (cx + 0.5) * cache.res; sy[slot] = (cy + 0.5) * cache.res;
        const o = slot * 16; m.fill(0, o, o + 16); m[o] = m[o + 5] = s; m[o + 10] = 1e-4; m[o + 12] = sx[slot]; m[o + 13] = sy[slot]; m[o + 15] = 1;
      }
      const height = confirmed ? WALL_H * (0.45 + 0.55 * conf) : 0.04;
      if (height !== ht[slot]) { ht[slot] = height; busy = true; }
      col[slot * 3] = confirmed ? conf : 0;
      col[slot * 3 + 1] = confirmed ? 1 : 0.48;
      col[slot * 3 + 2] = 0;
    } else if (slot !== undefined) { ht[slot] = 0; busy = true; }
  }
  vox.count = top; vox.instanceMatrix.needsUpdate = vox.instanceColor.needsUpdate = true;
}
const upload = (a, n) => { a.clearUpdateRanges(); a.addUpdateRange(0, n); a.needsUpdate = true; };   // only the used part
export function wallsTick(dt, rx, ry) {
  uRobot.value.set(rx, ry);
  if (!busy || !vox) return false;
  const m = vox.instanceMatrix.array, k = 1 - Math.exp(-dt / 0.055), dec = Math.exp(-dt * 5); let any = false;
  for (let i = 0; i < top; i++) {
    if (!alive[i]) continue;
    const d = ht[i] - hc[i];
    if (d !== 0) {
      hc[i] += d * k; any = true;
      if (Math.abs(ht[i] - hc[i]) < 0.0006) { hc[i] = ht[i]; if (!ht[i]) { alive[i] = 0; slotOf.delete(ck[i]); freeSlots.push(i); m[i * 16] = m[i * 16 + 5] = 0; } }
      m[i * 16 + 10] = Math.max(hc[i], 1e-4);
    }
    if (fl[i] > 0.01) { fl[i] *= dec; any = true; } else fl[i] = 0;
  }
  busy = any; upload(vox.instanceMatrix, top * 16); upload(vox.geometry.attributes.aFl, top);
  return true;
}
export function flashAt(x, y) {          // the cell a sonar echo just hit (and its neighbours) lights up
  if (!vox) return;
  const cx = Math.floor(x / cache.res), cy = Math.floor(y / cache.res);
  for (let a = -1; a <= 1; a++) for (let b = -1; b <= 1; b++) { const s = slotOf.get(cellKey(cx + a, cy + b)); if (s !== undefined && ht[s] > 0) { fl[s] = a || b ? 0.5 : 1; busy = true; } }
}
function updateTile(b) {
  let t = tiles.get(b.key);
  if (!t) {
    const data = new Uint8Array(256 * 4), tex = new THREE.DataTexture(data, B, B, THREE.RGBAFormat); tex.colorSpace = THREE.SRGBColorSpace;
    const mesh = new THREE.Mesh(new THREE.PlaneGeometry(B * cache.res, B * cache.res), new THREE.MeshBasicMaterial({ map: tex, transparent: true, depthWrite: false }));
    mesh.position.set((b.bx + 0.5) * B * cache.res, (b.by + 0.5) * B * cache.res, 0.0008); mesh.renderOrder = -1;
    tileGroup.add(mesh); t = { mesh, tex, data }; tiles.set(b.key, t);
  }
  const d = t.data, heat = mapStyle === 'tsdf'; t.tex.magFilter = t.tex.minFilter = heat ? THREE.NearestFilter : THREE.LinearFilter;
  for (let i = 0; i < 256; i++) {          // texture row 0 is the lowest y: same order as the cells
    const w = b.w[i], s = b.sdf[i] / 127, o = i * 4;
    // free tint only where p(free) >= ~0.7; the TSDF heat map only where its weight passes 1.0
    if (!w || (heat ? w < 4 : b.occ[i] > -OCC_SHOW)) { d[o] = 60; d[o + 1] = 215; d[o + 2] = 235; d[o + 3] = 0; continue; }
    if (!heat) { d[o] = 120; d[o + 1] = 205; d[o + 2] = 225; d[o + 3] = 11; continue; }      // free space tint
    const near = Math.exp(-Math.pow(s / 0.18, 2));
    if (s >= 0) { d[o] = 40 + 200 * near; d[o + 1] = 150 + 90 * near; d[o + 2] = 190 + 60 * near; } else { d[o] = 255; d[o + 1] = 140 - 90 * near; d[o + 2] = 60; }
    d[o + 3] = 22 + 220 * near;
  }
  t.tex.needsUpdate = true;
}
// Only complete device wall cycles reach this layer; transform updates reuse its geometry.
const slamWalls = new THREE.LineSegments(new THREE.BufferGeometry(), new THREE.LineBasicMaterial({ color: 0xffc167 }));
slamWalls.name = 'onboard-slam-walls'; odom.add(slamWalls); slamWalls.visible = false;
let slamCycle = '';
export function onSlamWalls(msg) {
  const cycle = msg?.cycle.join('/') || '';
  if (cycle !== slamCycle) {
    slamCycle = cycle;
    slamWalls.geometry.dispose();
    slamWalls.geometry = new THREE.BufferGeometry();
    if (msg) {
      const vertices = msg.rows.flatMap(([x0, y0, x1, y1]) => [x0, y0, 0.17, x1, y1, 0.17]);
      slamWalls.geometry.setAttribute('position', new THREE.Float32BufferAttribute(vertices, 3));
    }
  }
  if (msg) {
    slamWalls.position.set(msg.transform[0], msg.transform[1], 0);
    slamWalls.rotation.z = msg.transform[2];
  }
  slamWalls.visible = !!msg && mapStyle !== 'off';
}
export function clearMapView() {
  for (const t of tiles.values()) { tileGroup.remove(t.mesh); t.mesh.geometry.dispose(); t.mesh.material.dispose(); t.tex.dispose(); }
  tiles.clear(); if (vox) makeVox(cap);
}
export function applyMapStyle() {
  slamWalls.visible = !!slamCycle && mapStyle !== 'off';
  tileGroup.visible = mapStyle !== 'off'; if (vox) vox.visible = mapStyle === 'voxels';
  for (const e of document.querySelectorAll('[data-mapstyle]')) e.textContent = { voxels: 'Map: Voxels', tsdf: 'Map: TSDF', off: 'Map: Off' }[mapStyle];
  for (const e of document.querySelectorAll('[data-ghost]')) e.textContent = 'Arena: ' + (ghost ? 'Ghost' : 'Hidden');
  if (mapStyle !== 'off') for (const b of cache.blocks.values()) { updateTile(b); if (mapStyle === 'voxels') updateBlock(b); }
}
export function onMap(msg) {
  const changed = cache.apply(msg);
  if (cache.epoch !== epoch) { epoch = cache.epoch; clearMapView(); for (const b of cache.blocks.values()) changed.includes(b) || changed.push(b); }
  if (mapStyle === 'off') return;
  for (const b of changed) { updateTile(b); if (mapStyle === 'voxels') updateBlock(b); }
}
export function resetMap() { cache.clear(); epoch = -1; clearMapView(); onSlamWalls(null); }
makeVox(8192);
for (const e of document.querySelectorAll('[data-mapstyle]')) e.addEventListener('click', () => { mapStyle = { voxels: 'tsdf', tsdf: 'off', off: 'voxels' }[mapStyle]; localStorage.setItem('mapStyle', mapStyle); clearMapView(); applyMapStyle(); });
for (const e of document.querySelectorAll('[data-ghost]')) e.addEventListener('click', () => { ghost = !ghost; localStorage.setItem('ghost', ghost ? 'on' : 'off'); arena.visible = ghost && arenaKey !== ''; applyMapStyle(); });
for (const e of document.querySelectorAll('[data-mapclear]')) e.addEventListener('click', () => fetch('/map/clear' + q, { method: 'POST', body: JSON.stringify({ token: TOKEN }) }).catch(() => {}));
