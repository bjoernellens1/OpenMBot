// WebXR Touch-controller mapping (xr-standard): right stick axes[2]/[3] -> forward/turn, drive only
// while the right grip (buttons[1]) is held, A/X (buttons[4]) = stop. Pure functions.
export const DEADZONE = 0.15;
const dz = (v) => Math.abs(v) <= DEADZONE ? 0 : (Math.abs(v) - DEADZONE) / (1 - DEADZONE) * Math.sign(v);
const clamp = (v) => Math.max(-1, Math.min(1, v));

// right/left: {axes:[], buttons:[{pressed,value}]} or null (controller missing / tracking lost).
// Returns {active, f, t, boost, stop}. Anything unusable yields a stop-safe zero command.
export function mapXrInput(right, left, out) {
  out.active = false; out.f = 0; out.t = 0; out.boost = false; out.stop = false;
  const pressed = (g, i) => !!(g && g.buttons && g.buttons[i] && (g.buttons[i].pressed || g.buttons[i].value > 0.5));
  if (pressed(right, 4) || pressed(left, 4)) out.stop = true;      // A (right) or X (left)
  if (!right || !right.axes || out.stop) return out;
  const grip = pressed(right, 1);
  if (!grip) return out;                                            // deadman: release = zero immediately
  const ax = right.axes, f = dz(-(ax[3] || 0)), t = dz(-(ax[2] || 0));
  out.active = true; out.f = clamp(f); out.t = clamp(t);
  out.boost = pressed(right, 0);                                    // trigger = full speed
  return out;
}
