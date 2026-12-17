// Frame tree from /frames.json (expanded URDF, REP-103: x forward, y left, z up, metres, radians).
// Pure math on 4x4 row-major arrays so it can be tested under node without three.js.

export function mat4() { return [1,0,0,0, 0,1,0,0, 0,0,1,0, 0,0,0,1]; }

export function mul(a, b) {
  const o = new Array(16);
  for (let r = 0; r < 4; r++) for (let c = 0; c < 4; c++) {
    let s = 0;
    for (let k = 0; k < 4; k++) s += a[r*4+k] * b[k*4+c];
    o[r*4+c] = s;
  }
  return o;
}

// URDF rpy: fixed-axis roll (x), pitch (y), yaw (z): R = Rz(yaw) Ry(pitch) Rx(roll).
export function fromXyzRpy(xyz, rpy) {
  const [r, p, y] = rpy, cr = Math.cos(r), sr = Math.sin(r), cp = Math.cos(p), sp = Math.sin(p), cy = Math.cos(y), sy = Math.sin(y);
  return [cy*cp, cy*sp*sr - sy*cr, cy*sp*cr + sy*sr, xyz[0],
          sy*cp, sy*sp*sr + cy*cr, sy*sp*cr - cy*sr, xyz[1],
          -sp,   cp*sr,            cp*cr,            xyz[2],
          0, 0, 0, 1];
}

export function rotAxis(axis, angle) {
  const [x, y, z] = axis, c = Math.cos(angle), s = Math.sin(angle), t = 1 - c;
  return [t*x*x + c,   t*x*y - s*z, t*x*z + s*y, 0,
          t*x*y + s*z, t*y*y + c,   t*y*z - s*x, 0,
          t*x*z - s*y, t*y*z + s*x, t*z*z + c,   0,
          0, 0, 0, 1];
}

export function buildFrameTree(frames) {
  const nodes = new Map();
  nodes.set(frames.root, { name: frames.root, parent: null, joint: null });
  for (const j of frames.joints) nodes.set(j.child, { name: j.child, parent: j.parent, joint: j });
  return { root: frames.root, nodes };
}

// Pose of `link` in odom. pose = {x, y, yaw}; roll/pitch from the IMU are applied at base_link
// (yaw-pitch-roll, ZYX); wheel = {left_wheel: rad, right_wheel: rad} about each joint axis.
export function worldMatrix(tree, link, pose, roll = 0, pitch = 0, wheel = null) {
  const chain = [];
  for (let n = tree.nodes.get(link); n; n = n.parent ? tree.nodes.get(n.parent) : null) chain.push(n);
  let m = fromXyzRpy([pose.x, pose.y, 0], [0, 0, pose.yaw]);        // odom -> base_footprint
  for (let i = chain.length - 1; i >= 0; i--) {
    const j = chain[i].joint;
    if (!j) continue;
    m = mul(m, fromXyzRpy(j.xyz, j.rpy));
    if (j.child === 'base_link') m = mul(m, fromXyzRpy([0, 0, 0], [roll, pitch, 0]));
    if (j.type === 'continuous' && wheel && wheel[j.child] != null) m = mul(m, rotAxis(j.axis, wheel[j.child]));
  }
  return m;
}

export const position = (m) => [m[3], m[7], m[11]];
export function transformPoint(m, p) {
  return [m[0]*p[0] + m[1]*p[1] + m[2]*p[2] + m[3], m[4]*p[0] + m[5]*p[1] + m[6]*p[2] + m[7], m[8]*p[0] + m[9]*p[1] + m[10]*p[2] + m[11]];
}
// Hit point of a sonar echo in odom: the sonar_link +x axis at `range` metres.
export function sonarHit(tree, pose, roll, pitch, range) {
  return transformPoint(worldMatrix(tree, 'sonar_link', pose, roll, pitch), [range, 0, 0]);
}
