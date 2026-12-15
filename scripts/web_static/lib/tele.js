// State shared by the DOM controls (ui.js), the telemetry client and the 3D scene modules.
export const TOKEN = new URLSearchParams(location.search).get('token');
export const q = TOKEN ? '?token=' + encodeURIComponent(TOKEN) : '';
export const $ = (id) => document.getElementById(id);
export const TELE = window.TELE = {
  s: null, d: null, tel: null, measLin: null, measAng: null, key: 'stopped', text: '', mode: 'sim', xr: null, reachable: true,
  cmd: { forward: 0, turn: 0, speed: 0, turnrate: 0 }, perf: { fps: 0, ms: 0, cpu: 0, calls: 0, tris: 0, level: 0 },
};
export const postJson = (path, obj) => fetch(path, { method: 'POST', body: JSON.stringify(Object.assign({}, obj, TOKEN ? { token: TOKEN } : {})) });
