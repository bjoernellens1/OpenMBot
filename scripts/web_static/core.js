// Renderer, scene graph roots and helpers shared by the scene modules. One ROS-frame root: `world`
// (REP-103, x forward, y left, z up) carries the single z-up -> y-up rotation; `odom` is its child.
import * as THREE from 'three';
import { RoomEnvironment } from 'three/addons/environments/RoomEnvironment.js';
import { $ } from './lib/tele.js';
export { THREE, $ };

export const small = () => Math.min(innerWidth, innerHeight) < 600;
export const tier = small() ? 'phone' : matchMedia('(pointer:coarse)').matches ? 'tablet' : 'desktop';
// adaptive quality: planar reflection, then bloom, then shadows, then pixel ratio are dropped (scene.js)
export const Q = { level: 0, planar: false, bloom: false, shadows: false, dpr: 1 };
export const L = { refl: 1, wall: 2 };      // camera layers drawn into the planar reflection

export let renderer;
try { renderer = new THREE.WebGLRenderer({ canvas: $('scene'), antialias: tier === 'desktop', alpha: true, powerPreference: 'high-performance' }); } catch (e) { document.body.classList.add('no3d'); throw e; }
renderer.setClearColor(0x000000, 0);
renderer.toneMapping = THREE.ACESFilmicToneMapping;
renderer.toneMappingExposure = 1.1;
renderer.shadowMap.type = THREE.PCFSoftShadowMap;
renderer.info.autoReset = false;      // composer and reflection passes render several times per frame: scene.js resets once

export const scene = new THREE.Scene();
{ const pm = new THREE.PMREMGenerator(renderer); scene.environment = pm.fromScene(new RoomEnvironment(), 0.04).texture; pm.dispose(); }
scene.environmentIntensity = 0.6;
export const camera = new THREE.PerspectiveCamera(40, 1, 0.01, 60);
export const rig = new THREE.Group(); scene.add(rig, camera);   // XR tabletop placement; identity on screen
export const world = new THREE.Group(); world.rotation.x = -Math.PI / 2; rig.add(world);
export const odom = new THREE.Group(); world.add(odom);

export const hemi = new THREE.HemisphereLight(0xb8c8e8, 0x0a0d12, 0.35);
export const key = new THREE.DirectionalLight(0xdfe9ff, 1.6);
Object.assign(key.shadow.camera, { left: -0.6, right: 0.6, top: 0.6, bottom: -0.6, near: 0.1, far: 4 });
key.shadow.mapSize.set(1024, 1024); key.shadow.bias = -0.0004;
scene.add(hemi, key, key.target);
for (const l of [hemi, key]) { l.layers.enable(L.refl); l.layers.enable(L.wall); }

export const toThree = (out, x, y, z) => out.set(x, z, -y);       // ROS -> three (camera only; geometry lives in `world`)
export const reflect = (o, layer = L.refl) => o.traverse((c) => c.layers.enable(layer));
export const TMPV = new THREE.Vector3(), TMPC = new THREE.Color();
export const ACC = { real: new THREE.Color('#4cc9f0'), sim: new THREE.Color('#22e6d6') };

export function radialTex(inner, outer, size = 128) {
  const c = document.createElement('canvas'); c.width = c.height = size; const x = c.getContext('2d');
  const g = x.createRadialGradient(size / 2, size / 2, 2, size / 2, size / 2, size / 2 - 2); g.addColorStop(0, inner); g.addColorStop(1, outer);
  x.fillStyle = g; x.fillRect(0, 0, size, size); const t = new THREE.CanvasTexture(c); t.colorSpace = THREE.SRGBColorSpace; return t;
}
export const HALO = radialTex('rgba(255,255,255,1)', 'rgba(255,255,255,0)');
// additive glow material for ribbons: attributes aA (alpha along the strip) and aU (-1..1 across it)
export const glow = (color, opacity = 1) => new THREE.ShaderMaterial({
  transparent: true, depthWrite: false, blending: THREE.AdditiveBlending, side: THREE.DoubleSide,
  uniforms: { uColor: { value: new THREE.Color(color) }, uOpacity: { value: opacity } },
  vertexShader: 'attribute float aA; attribute float aU; varying float vA; varying float vU; void main(){vA=aA;vU=aU;gl_Position=projectionMatrix*modelViewMatrix*vec4(position,1.0);}',
  fragmentShader: 'uniform vec3 uColor; uniform float uOpacity; varying float vA; varying float vU; void main(){float e=smoothstep(0.55,1.0,abs(vU));gl_FragColor=vec4(uColor,vA*uOpacity*(0.3+0.7*e));}',
});
export const attr = (geo, name, fill) => geo.setAttribute(name, new THREE.BufferAttribute(new Float32Array(geo.attributes.position.count).fill(fill), 1));
