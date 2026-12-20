// Fresh MicroPython VM per run; only typed requests are forwarded by Studio.
import { loadMicroPython } from './assets/micropython.mjs';
let next = 0;
const pending = new Map();
function rpc(op, ...args) {
    return new Promise((resolve, reject) => {
        const id = ++next;
        pending.set(id, { resolve, reject });
        self.postMessage({ rpc: op, id, args });
    });
}
self.onmessage = async ({ data }) => {
    if (data.reply !== undefined) {
        const p = pending.get(data.reply);
        pending.delete(data.reply);
        if (p) data.error ? p.reject(new Error(data.error)) : p.resolve(data.value);
        return;
    }
    try {
        const mp = await loadMicroPython({
            url: new URL('./assets/micropython.wasm', import.meta.url).href,
            stdout: s => self.postMessage({ output: String(s) }),
            stderr: s => self.postMessage({ output: String(s) }),
        });
        mp.registerJsModule('robot', {
            range_m: () => rpc('range'),
            move: (linear, angular, seconds) => rpc('move', linear, angular, seconds),
        });
        // Keep v1 projects that use the snapshot range_m variable working.
        await mp.runPythonAsync('range_m = ' + (Number.isFinite(data.range) ? String(data.range) : 'None') + '\n' + data.code);
        self.postMessage({ done: true });
    } catch (error) {
        self.postMessage({ done: true, error: String(error) });
    }
};
