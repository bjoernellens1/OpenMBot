// Power pill inputs -> what to show (pure, tested by tests/js/lib.test.mjs). `power` is the robot's power-state model
// (docs/POWER.md "Power state"), the `power` object of the telemetry payload, or null when the robot does not send it.
export function powerPill(power) {
  if (!power) return { show: false };
  const usb = power.usb || 'unknown';
  // No VBUS sense exists: a computer that is plugged in without an open port looks like a charger.
  const usbText = usb === 'host_active' ? 'USB+PC' : usb === 'power_only' ? 'USB' : usb === 'none' ? 'USB' : 'USB?';
  const usbTitle = usb === 'host_active' ? 'USB: a computer is talking to the robot'
    : usb === 'power_only' ? 'USB power (charger or idle computer)' : usb === 'none' ? 'no USB' : 'USB unknown';
  let warn = '';
  let level = 'ok';
  if (power.chassis_off) { warn = 'CHASSIS OFF'; level = 'warn'; }
  else if (power.battery_level === 'critical') { warn = 'BATTERY CRITICAL'; level = 'bad'; }
  else if (power.battery_level === 'low') { warn = 'LOW BATTERY'; level = 'warn'; }
  else if (power.chassis_conflict) { warn = 'POWER?'; level = 'warn'; }
  return {
    show: true, bolt: !!power.charging, usb, usbText, usbTitle, warn, level,
    percent: power.battery_percent == null ? null : power.battery_percent,
    title: [power.operating_state, power.supply, power.battery_v == null ? null : power.battery_v.toFixed(2) + ' V']
      .filter(Boolean).join(' / '),
  };
}
