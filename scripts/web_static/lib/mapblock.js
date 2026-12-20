// Sparse map blocks (16x16 cells): base64 of sdf int8[256] + weight uint8[256] (quarter units) +
// occupancy int8[256] (display log-odds x occ_scale); matches openmbot/sparse_map.py encode_block().
export const BLOCK = 16, CELLS = 256;

export function decodeBlock(b64) {
  const bin = atob(b64);
  if (bin.length !== 3 * CELLS) throw new Error('bad block length');
  const raw = new Uint8Array(3 * CELLS);
  for (let i = 0; i < raw.length; i++) raw[i] = bin.charCodeAt(i);
  return { sdf: new Int8Array(raw.buffer, 0, CELLS), w: raw.subarray(CELLS, 2 * CELLS), occ: new Int8Array(raw.buffer, 2 * CELLS, CELLS) };
}

export class BlockCache {
  constructor() { this.blocks = new Map(); this.epoch = -1; this.rev = -1; this.res = 0.04; this.trunc = 0.08; this.occScale = 6; this.version = 0; }
  key(bx, by) { return bx + ',' + by; }
  apply(msg) {            // snapshot ({epoch, blocks, res...}) or diff ({epoch, rev, blocks})
    if (msg.epoch !== this.epoch) { this.blocks.clear(); this.epoch = msg.epoch; this.rev = -1; }
    if (msg.res) { this.res = msg.res; this.trunc = msg.trunc; if (msg.occ_scale) this.occScale = msg.occ_scale; }
    if (msg.rev !== undefined && msg.rev < this.rev) return [];
    const changed = [];
    for (const b of msg.blocks) {
      const k = this.key(b.b[0], b.b[1]);
      const d = decodeBlock(b.d); d.bx = b.b[0]; d.by = b.b[1]; d.key = k;
      this.blocks.set(k, d); changed.push(d);
    }
    if (msg.rev !== undefined) this.rev = msg.rev;
    if (changed.length) this.version++;
    return changed;
  }
  clear() { this.blocks.clear(); this.version++; }
}
