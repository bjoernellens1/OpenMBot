import { copyFile, mkdir, cp } from 'node:fs/promises';
const out = '../web_static/studio/assets/';
const mp = 'node_modules/@micropython/micropython-webassembly-pyscript/';
await mkdir(out, { recursive: true });
for (const name of ['micropython.mjs', 'micropython.wasm']) {
  await copyFile(mp + name, out + name);
}
await cp('node_modules/blockly/media', out + 'media', { recursive: true });
