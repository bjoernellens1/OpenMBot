// Fresh MicroPython VM per run, same upstream WASM distribution used by ViperIDE.
import { loadMicroPython } from './assets/micropython.mjs';
self.onmessage = async ({ data: { code, range } }) => {
    try {
        const mp = await loadMicroPython({
            url: new URL('./assets/micropython.wasm', import.meta.url).href,
            stdout: s => self.postMessage({ output: String(s) }),
            stderr: s => self.postMessage({ output: String(s) }),
        });
        mp.runPython('range_m = ' + (Number.isFinite(range) ? String(range) : 'None') + '\n' + code);
        self.postMessage({ done: true });
    } catch (error) {
        self.postMessage({ done: true, error: String(error) });
    }
};
