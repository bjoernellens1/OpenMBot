// OpenMBot Drive service worker: caches the app shell (page, scripts, three.js, icons, meshes).
// Live control and telemetry (/cmd, /state, /telemetry, /map, /mode, /sim) are never intercepted,
// cached or served from cache: a lost link must show NO LINK, not stale data.
const CACHE = 'openmbot-drive-__VERSION__';
const LIVE = ['/cmd', '/state', '/telemetry', '/map', '/mode', '/sim', '/screen.png', '/robot/address', '/ws', '/api'];
const SHELL = ['/static/ui.js', '/static/scene.js', '/static/core.js', '/static/robot.js', '/static/sensors.js', '/static/world.js', '/static/fx.js', '/static/xr.js', '/static/telemetry.js',
  '/static/lib/tele.js', '/static/lib/interp.js', '/static/lib/rangefilter.js', '/static/lib/mapblock.js', '/static/lib/xrinput.js', '/static/lib/power.js', '/static/lib/proximity.js',
  '/static/three/three.module.min.js', '/static/three/three.core.min.js', '/static/icons/icon-192.png', '/static/icons/icon-512.png', '/frames.json'];

self.addEventListener('install', (event) => {
  event.waitUntil(caches.open(CACHE).then((c) => c.addAll(SHELL.map((url) => new Request(url, { cache: 'reload' }))))
    .then(() => self.skipWaiting()));
});
self.addEventListener('activate', (event) => {
  event.waitUntil(caches.keys().then((keys) => Promise.all(keys.filter((k) => k !== CACHE).map((k) => caches.delete(k)))).then(() => self.clients.claim()));
});
self.addEventListener('fetch', (event) => {
  const req = event.request, url = new URL(req.url);
  if (req.method !== 'GET' || url.origin !== location.origin) return;
  if (LIVE.some((p) => url.pathname === p || url.pathname.startsWith(p + '/'))) return;   // never touch live endpoints
  // The page, the app's own scripts and frames: network first so an update is never hidden behind a stale
  // cache; the cached copy only serves offline. Big, versioned assets (three.js, icons, meshes) stay cache first.
  const appCode = url.pathname === '/frames.json' || (url.pathname.startsWith('/static/') && !url.pathname.startsWith('/static/three/')
    && !url.pathname.startsWith('/static/icons/'));
  if (req.mode === 'navigate' || appCode) {
    event.respondWith(fetch(req, { cache: 'reload' }).then((r) => {
      if (r.ok) { const copy = r.clone(); caches.open(CACHE).then((c) => c.put(req, copy)); }
      return r;
    })
      .catch(() => caches.match(req, { ignoreSearch: true }).then((r) => r || Response.error())));
    return;
  }
  if (url.pathname === '/meshes/index.json' || url.pathname === '/manifest.webmanifest') return;   // always fresh
  event.respondWith(caches.match(req).then((hit) => hit || fetch(req).then((r) => {
    if (r.ok) { const copy = r.clone(); caches.open(CACHE).then((c) => c.put(req, copy)); }
    return r;
  })));
});
