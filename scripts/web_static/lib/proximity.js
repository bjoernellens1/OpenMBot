// Local playback for the current echo. The real robot computes its own alert from its sonar.
export function parkingInterval(range, alreadyNear = false) {
  if (!Number.isFinite(range) || range <= 0 || range > (alreadyNear ? 0.44 : 0.40)) return null;
  const fraction = Math.max(0, Math.min(1, (range - 0.08) / 0.32));
  return 150 + 700 * fraction;
}

export function parkingAlert(button, setRobotSound) {
  let enabled = localStorage.getItem('parkSound') === 'on', audio = null;
  let range = null, stamp = null, received = -Infinity, next = 0, near = false;
  let real = false, leaseRequested = false, leaseBusy = false, renewAt = 0;
  function show() {
    button.textContent = 'Park sound: ' + (enabled ? 'On' : 'Off');
    button.setAttribute('aria-pressed', String(enabled));
  }
  function unlock() {
    if (!enabled || !window.AudioContext) return;
    audio ??= new AudioContext();
    if (audio.state === 'suspended') audio.resume().catch(() => {});
  }
  async function renew(now) {
    const wanted = real && enabled && !document.hidden;
    if (leaseBusy || (wanted ? now < renewAt : !leaseRequested)) return;
    leaseBusy = true; leaseRequested = wanted;
    try {
      const response = await setRobotSound(wanted);
      renewAt = now + (response.ok ? 650 : 5000);
      button.title = wanted && !response.ok ? 'Robot speaker unavailable. Browser sound is on.' : '';
    } catch {
      renewAt = now + 1500;
    } finally {
      leaseBusy = false;
    }
  }
  button.addEventListener('click', () => {
    enabled = !enabled;
    localStorage.setItem('parkSound', enabled ? 'on' : 'off');
    next = 0; renewAt = 0; show(); unlock();
  });
  document.addEventListener('pointerdown', unlock);
  document.addEventListener('keydown', unlock);
  show();
  setInterval(() => {
    const now = performance.now(), interval = parkingInterval(range, near);
    void renew(now);
    near = interval !== null && now - received <= 500;
    if (!enabled || document.hidden || !near || audio?.state !== 'running') {
      next = 0;
      return;
    }
    if (now < next) return;
    next = now + interval;
    const oscillator = audio.createOscillator(), gain = audio.createGain(), start = audio.currentTime;
    oscillator.frequency.value = 880;
    gain.gain.setValueAtTime(0.001, start);
    gain.gain.exponentialRampToValueAtTime(0.10, start + 0.012);
    gain.gain.exponentialRampToValueAtTime(0.001, start + 0.09);
    oscillator.connect(gain); gain.connect(audio.destination);
    oscillator.start(start); oscillator.stop(start + 0.1);
  }, 50);
  return {
    reset() { range = stamp = null; received = -Infinity; next = 0; near = false; },
    observe(value, sampleStamp, now, backend) {
      range = value; real = backend === 'real';
      if (value !== null && sampleStamp != null && sampleStamp !== stamp) {
        stamp = sampleStamp; received = now;
      }
    },
  };
}
