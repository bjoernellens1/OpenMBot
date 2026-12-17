import * as Blockly from 'blockly';
import 'blockly/blocks';
import { pythonGenerator, Order } from 'blockly/python';
import { createNewEditor } from './editor.js';
import { q, $ } from '../../web_static/lib/tele.js';

$('drive').href = '/' + q;
const storage = 'openmbot-studio-v1';
const initial = {
    blocks: { languageVersion: 0, blocks: [{ type: 'text_print', x: 30, y: 30,
        inputs: { TEXT: { block: { type: 'openmbot_range' } } } }] },
};
Blockly.defineBlocksWithJsonArray([{
    type: 'openmbot_range', message0: 'range (m)', output: 'Number', colour: 165,
    tooltip: 'Latest dashboard range at Run time; None when unavailable.',
}]);
pythonGenerator.forBlock.openmbot_range = () => ['range_m', Order.ATOMIC];
const workspace = Blockly.inject('blocks', {
    media: '/static/studio/assets/media/',
    sounds: false,
    toolbox: { kind: 'flyoutToolbox', contents: [
        'openmbot_range', 'text_print', 'text', 'math_number', 'math_arithmetic',
        'controls_repeat_ext', 'controls_if', 'logic_compare',
    ].map(type => ({ kind: 'block', type })) },
});
let saved;
try { saved = JSON.parse(localStorage.getItem(storage)); } catch {}
try { Blockly.serialization.workspaces.load(saved?.blocks ?? initial, workspace); }
catch { Blockly.serialization.workspaces.load(initial, workspace); }
let code = typeof saved?.code === 'string' ? saved.code : pythonGenerator.workspaceToCode(workspace);
function save() {
    try { localStorage.setItem(storage, JSON.stringify({
        blocks: Blockly.serialization.workspaces.save(workspace), code,
    })); } catch {}
}
const editor = createNewEditor($('editor'), code, value => { code = value; save(); });
workspace.addChangeListener(event => { if (!event.isUiEvent) save(); });
new ResizeObserver(() => Blockly.svgResize(workspace)).observe($('blocks'));
$('generate').onclick = () => {
    if (code !== pythonGenerator.workspaceToCode(workspace) && !confirm('Replace the Python editor with generated blocks?')) return;
    editor.dispatch({ changes: { from: 0, to: editor.state.doc.length, insert: pythonGenerator.workspaceToCode(workspace) } });
};
let range = null, lastSample = 0, worker;
const stream = new EventSource('/telemetry' + q);
stream.onmessage = event => {
    try {
        const payload = JSON.parse(event.data);
        range = Number.isFinite(payload.range_m) ? payload.range_m : null;
        lastSample = Date.now();
        $('status').textContent = 'Dashboard connected';
        $('range').textContent = 'Range: ' + (range === null ? '—' : range.toFixed(2) + ' m');
    } catch {}
};
stream.onerror = () => { range = null; lastSample = 0; $('status').textContent = 'Telemetry unavailable'; $('range').textContent = 'Range: —'; };
function finish(message) {
    worker?.terminate(); worker = null;
    $('run').disabled = false; $('stop').disabled = true;
    if (message) $('output').textContent += '\n' + message;
}
$('run').onclick = () => {
    $('output').textContent = '';
    $('run').disabled = true; $('stop').disabled = false;
    worker = new Worker(new URL('/static/studio/worker.js', location.origin), { type: 'module' });
    worker.onmessage = ({ data }) => {
        if (typeof data.output === 'string') {
            $('output').textContent = ($('output').textContent + data.output + '\n').slice(-20000);
        }
        if (data.done) finish(data.error ?? 'Finished.');
    };
    worker.onerror = event => finish(event.message || 'MicroPython worker failed');
    worker.postMessage({ code, range: Date.now() - lastSample < 2000 ? range : null });
};
$('stop').onclick = () => finish('Stopped.');
$('download').onclick = () => {
    const url = URL.createObjectURL(new Blob([code], { type: 'text/plain' }));
    const anchor = Object.assign(document.createElement('a'), { href: url, download: 'program.py' });
    anchor.click(); setTimeout(() => URL.revokeObjectURL(url), 1000);
};
for (const id of ['generate', 'run', 'download']) $(id).disabled = false;
$('output').textContent = 'Ready.';
