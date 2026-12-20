// Look: tone-mapped gradient background, selective bloom (desktop, loaded on demand) and the planar floor
// reflection of the dynamic layers (robot, lights, beams, walls) at reduced resolution and rate.
import { THREE, renderer, scene, camera, rig, world, tier, L, Q } from './core.js';

const TONE = '#include <tonemapping_fragment>\n#include <colorspace_fragment>';
export const bg = new THREE.Mesh(new THREE.PlaneGeometry(2, 2), new THREE.ShaderMaterial({
  depthTest: false, depthWrite: false,
  uniforms: { uTop: { value: new THREE.Color('#1a2634') }, uBot: { value: new THREE.Color('#06080c') }, uTint: { value: new THREE.Color('#22e6d6') }, uK: { value: 0.04 } },
  vertexShader: 'varying vec2 vUv; void main(){vUv=uv; gl_Position=vec4(position.xy,1.0,1.0);}',
  fragmentShader: `uniform vec3 uTop,uBot,uTint; uniform float uK; varying vec2 vUv;
    void main(){vec2 p=vUv-vec2(0.5,0.72); vec3 c=mix(uBot,uTop,smoothstep(0.0,1.0,vUv.y)*0.9)+uTint*uK*exp(-dot(p,p)*5.0);
      gl_FragColor=vec4(c,1.0);\n${TONE}\n}`,
})); bg.renderOrder = -10; bg.frustumCulled = false;
scene.add(bg);
export const setBackdrop = (mode) => { bg.material.uniforms.uK.value = mode === 'sim' ? 0.05 : 0.02; };

// ---- selective bloom: only HDR emissives (LEDs, wall top edges, hit cores) exceed the threshold
export const hdr = renderer.extensions.has("EXT_color_buffer_float");
export let post = null;
export async function loadPost(w, h, dpr) {
  const [{ EffectComposer }, { RenderPass }, { UnrealBloomPass }, { OutputPass }] = await Promise.all([
    import('three/addons/postprocessing/EffectComposer.js'), import('three/addons/postprocessing/RenderPass.js'),
    import('three/addons/postprocessing/UnrealBloomPass.js'), import('three/addons/postprocessing/OutputPass.js')]);
  const rt = new THREE.WebGLRenderTarget(w, h, { type: THREE.HalfFloatType });
  const composer = new EffectComposer(renderer, rt); composer.setPixelRatio(dpr); composer.setSize(w, h);
  composer.addPass(new RenderPass(scene, camera)); composer.addPass(new UnrealBloomPass(new THREE.Vector2(w, h), 0.5, 0.55, 0.9)); composer.addPass(new OutputPass());
  post = composer; return post;
}

// ---- planar reflection: the dynamic layers are drawn mirrored (rig.scale.y = -1) into a small target and
// sampled in screen space by a floor overlay: fresnel weighted, blurred more with distance, faded out.
const rt = new THREE.WebGLRenderTarget(4, 4, { type: THREE.HalfFloatType, generateMipmaps: true, minFilter: THREE.LinearMipmapLinearFilter });
const SCALE = tier === 'phone' ? 0.33 : 0.5, PERIOD = tier === 'phone' ? 66 : 33, MASK = (1 << L.refl) | (tier === 'phone' ? 0 : 1 << L.wall);
const mat = new THREE.ShaderMaterial({
  transparent: true, depthWrite: false, blending: THREE.AdditiveBlending,
  uniforms: { uTex: { value: rt.texture }, uRes: { value: new THREE.Vector2(1, 1) }, uC: { value: new THREE.Vector3() }, uK: { value: 1 } },
  vertexShader: 'varying vec3 vW; void main(){vec4 w=modelMatrix*vec4(position,1.0); vW=w.xyz; gl_Position=projectionMatrix*viewMatrix*w;}',
  fragmentShader: `uniform sampler2D uTex; uniform vec2 uRes; uniform vec3 uC; uniform float uK; varying vec3 vW;
    void main(){vec3 vd=cameraPosition-vW; float c=abs(vd.y)/length(vd), d=length(vW.xz-uC.xz);
      float k=(0.06+0.8*pow(1.0-c,2.2))*(1.0-smoothstep(0.15,1.7,d))*uK; if(k<0.002){discard;}
      vec2 uv=gl_FragCoord.xy/uRes; float lod=0.8+d*1.8; vec3 s=vec3(0.0); float t=0.0;
      for(int i=-3;i<=3;i++){float w=1.0/(1.0+abs(float(i))); vec2 o=vec2(float(i)*0.3,float(i)*1.6)*lod/uRes*2.0; s+=textureLod(uTex,uv+o,lod).rgb*w; t+=w;}   // soft, streaked downwards
      gl_FragColor=vec4(s/t*k,1.0);\n${TONE}\n}`,
});
export const plane = new THREE.Mesh(new THREE.PlaneGeometry(8, 8), mat); plane.renderOrder = -1; plane.position.z = 0.0004; world.add(plane);
let lastT = 0; const size = new THREE.Vector2();
export function planarTick(now, x, y) {
  plane.visible = Q.planar; if (!Q.planar) return;
  plane.position.x = x; plane.position.y = y; mat.uniforms.uC.value.set(x, 0, -y);
  renderer.getDrawingBufferSize(size); mat.uniforms.uRes.value.copy(size);
  const w = Math.max(16, Math.round(size.x * SCALE)), h = Math.max(16, Math.round(size.y * SCALE));
  if (rt.width !== w || rt.height !== h) rt.setSize(w, h);
  if (now - lastT < PERIOD) return; lastT = now;
  const mask = camera.layers.mask, au = renderer.shadowMap.autoUpdate;
  camera.layers.mask = MASK; renderer.shadowMap.autoUpdate = false; rig.scale.set(1, -1, 1); rig.updateMatrixWorld(true);
  renderer.setRenderTarget(rt); renderer.clear(); renderer.render(scene, camera); renderer.setRenderTarget(null);
  rig.scale.set(1, 1, 1); rig.updateMatrixWorld(true); camera.layers.mask = mask; renderer.shadowMap.autoUpdate = au;
}
