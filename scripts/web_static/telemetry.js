// Telemetry client: map snapshot, then the /telemetry Server-Sent-Events stream (same keys for sim and robot).
import { q } from './lib/tele.js';

export async function startStream(onSample, onMap) {
  try { onMap(await (await fetch('/map' + q)).json()); } catch (e) { /* map is optional */ }
  const es = new EventSource('/telemetry' + q);
  es.onmessage = (e) => { try { onSample(JSON.parse(e.data)); } catch (err) { /* ignore one bad frame */ } };
  return es;
}
