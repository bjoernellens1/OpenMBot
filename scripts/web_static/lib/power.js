// Power pill inputs -> what to show (pure, tested by tests/js/lib.test.mjs). `power` is the robot's power-state model
// (docs/POWER.md "Power state"), the `power` object of the telemetry payload, or null when the robot does not send it.
const CREDIBLE_CONFIDENCE = 40;
const USB_HOST_WINDOW_S = 10;  // firmware/core/power_state_logic.c

export function powerPill(power) {
  if (!power) return { show: false };
  const usb = power.usb || 'unknown';
  const confidence = typeof power.confidence === 'number' ? power.confidence : null;
  const conflicts = typeof power.conflicts === 'number' ? power.conflicts : null;
  // Positive recent host evidence: the firmware reports host_active only while Link traffic arrives, and
  // usb_link_age_s carries how recent it is (null means it was never seen -> not positive evidence).
  const age = power.usb_link_age_s;
  const hostActive = usb === 'host_active' && Number.isFinite(age) && age >= 0 && age <= USB_HOST_WINDOW_S;
  const credible = confidence != null && confidence >= CREDIBLE_CONFIDENCE && conflicts === 0;
  const powerOnly = usb === 'power_only' && credible;
  // The USB badge is hidden by default: only a corroborated verdict earns a badge; unknown/conflicting shows nothing.
  let usbText = '', usbTitle = '';
  if (hostActive) { usbText = 'USB+PC'; usbTitle = 'USB: a computer is talking to the robot'; }
  else if (powerOnly) { usbText = 'USB'; usbTitle = 'USB power (charger or idle computer)'; }
  // Charger/bolt only for credible power-only USB or confirmed host; never implied by a contested snapshot.
  const bolt = !!power.charging && credible && (hostActive || powerOnly);
  let warn = '';
  let level = 'ok';
  // Battery warnings stay unconditional: the firmware holds CRITICAL/LOW with hysteresis, so they cannot flicker.
  // The chassis-off warning stays for trustworthy verdicts only: no mixed chassis votes and corroborated confidence.
  if (power.chassis_off && !power.chassis_conflict && credible) { warn = 'CHASSIS OFF'; level = 'warn'; }
  else if (power.battery_level === 'critical') { warn = 'BATTERY CRITICAL'; level = 'bad'; }
  else if (power.battery_level === 'low') { warn = 'LOW BATTERY'; level = 'warn'; }
  return {
    show: !!(usbText || bolt || warn), bolt, usb, usbText, usbTitle, warn, level,
    percent: power.battery_percent == null ? null : power.battery_percent,
    title: [power.operating_state, power.supply, power.battery_v == null ? null : power.battery_v.toFixed(2) + ' V']
      .filter(Boolean).join(' / '),
    // Genuine conflict/confidence diagnostics for the debug panel, kept out of the header badges.
    debug: [usb, confidence == null ? null : 'confidence ' + confidence + '%',
      conflicts ? 'conflicts ' + conflicts + (Array.isArray(power.conflict_names) && power.conflict_names.length
        ? ' (' + power.conflict_names.join(', ') + ')' : '') : null,
      power.usb_link_age_s == null ? null : 'usb link age ' + power.usb_link_age_s + ' s']
      .filter(Boolean).join('; '),
  };
}
