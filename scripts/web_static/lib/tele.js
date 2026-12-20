// State shared by the DOM controls (ui.js), the telemetry client and the 3D scene modules.
export const TOKEN = new URLSearchParams(location.search).get('token');
export const q = TOKEN ? '?token=' + encodeURIComponent(TOKEN) : '';
// Per page, including tabs opened from each other. getRandomValues is available on localhost and LAN HTTP.
export const CLIENT_ID = Array.from(crypto.getRandomValues(new Uint8Array(16)), b => b.toString(16).padStart(2, '0')).join('');
export const $ = (id) => document.getElementById(id);
export const TELE = window.TELE = {
  s: null, d: null, tel: null, measLin: null, measAng: null, key: 'stopped', text: '', mode: 'sim', xr: null, reachable: true,
  cmd: { forward: 0, turn: 0, speed: 0, turnrate: 0 }, perf: { fps: 0, ms: 0, cpu: 0, calls: 0, tris: 0, level: 0 },
};
export const postJson = (path, obj, signal) => fetch(path, { signal, method: 'POST', body: JSON.stringify(Object.assign({ client_id: CLIENT_ID }, obj, TOKEN ? { token: TOKEN } : {})) });
