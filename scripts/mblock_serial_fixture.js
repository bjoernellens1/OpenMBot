// Install only in a disposable browser context before the editor loads.
(() => {
    const version = globalThis.openmbotFixtureVersion;
    if (!/^\d{2}\.\d{2}\.\d{3}$/.test(version)) throw new Error('Invalid CyberPi test version');

    const encoder = new TextEncoder();
    const checksum = bytes => bytes.reduce((sum, byte) => (sum + byte) & 255, 0);
    function frame(body) {
        const length = [body.length & 255, body.length >> 8];
        return Uint8Array.of(0xf3, checksum([0xf3, ...length]), ...length, ...body, checksum(body), 0xf4);
    }

    class CyberPiFixture extends EventTarget {
        getInfo() { return {usbVendorId: 0x1a86, usbProductId: 0x7523}; }
        async getSignals() { return {dataCarrierDetect: true, clearToSend: true, dataSetReady: true, ringIndicator: false}; }
        async setSignals() {}
        async forget() {}
        async open() {
            this.pending = [];
            this.readable = new ReadableStream({start: controller => { this.receive = controller; }});
            this.writable = new WritableStream({write: bytes => this.accept(bytes)});
        }
        async close() {
            try { this.receive.close(); } catch (error) {
                if (!(error instanceof TypeError)) throw error;
            }
            this.readable = null;
            this.writable = null;
        }
        accept(bytes) {
            const chunk = bytes instanceof ArrayBuffer ? new Uint8Array(bytes) :
                new Uint8Array(bytes.buffer, bytes.byteOffset, bytes.byteLength);
            this.pending.push(...chunk);
            while (this.pending.length >= 4) {
                const [start, check, low, high] = this.pending;
                const size = low + 256 * high;
                if (start !== 0xf3 || check !== checksum([start, low, high]) || size > 4096) {
                    this.pending.shift();
                    continue;
                }
                if (this.pending.length < size + 6) return;
                const packet = this.pending.splice(0, size + 6);
                const body = packet.slice(4, -2);
                if (packet.at(-1) !== 0xf4 || packet.at(-2) !== checksum(body)) continue;
                if (body[0] === 0x0d) {
                    this.receive.enqueue(frame(body));
                    continue;
                }
                if (body.length === 1 && body[0] === 0x06) {
                    const receive = this.receive;
                    setTimeout(() => {
                        if (this.readable && this.receive === receive) receive.enqueue(frame([0x06, ...encoder.encode(version)]));
                    }, 75);
                    continue;
                }
            }
        }
    }

    const port = new CyberPiFixture();
    const fixture = new EventTarget();
    fixture.getPorts = async () => [port];
    fixture.requestPort = async () => port;
    Object.defineProperty(navigator, 'serial', {configurable: true, value: fixture});
})();
