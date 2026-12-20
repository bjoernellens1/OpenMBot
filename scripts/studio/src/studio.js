import * as Blockly from 'blockly';
import { pythonGenerator } from 'blockly/python';
import { toolbox, theme } from './blocks.js';
import { createNewEditor } from './editor.js';
import { setCollapsed } from './layout.js';
import { q, $, postJson } from '../../web_static/lib/tele.js';

$('drive').href = '/' + q;
$('viewer').src = '/viewer' + q;
const storage = 'openmbot-studio-v1';
const initial = {
    blocks: { languageVersion: 0, blocks: [{ type: 'text_print', x: 30, y: 30,
        inputs: { TEXT: { block: { type: 'openmbot_range' } } } }] },
};
const workspace = Blockly.inject('blocks', {
    media: '/static/studio/assets/media/', sounds: false, toolbox, theme,
});
let saved;
try { saved = JSON.parse(localStorage.getItem(storage)); } catch {}
try { Blockly.serialization.workspaces.load(saved?.blocks ?? initial, workspace); }
catch { Blockly.serialization.workspaces.load(initial, workspace); }
let generated = pythonGenerator.workspaceToCode(workspace);
let code = typeof saved?.code === 'string' ? saved.code : generated;
// v1 drafts were editable; never overwrite a stored draft unless known to be generated.
let manual = saved?.manual ?? (typeof saved?.code === 'string' && saved.code !== generated);
let syncing = false;
function save() {
    try { localStorage.setItem(storage, JSON.stringify({
        blocks: Blockly.serialization.workspaces.save(workspace), code, manual,
    })); } catch {}
}
function showMode() {
    $('source').textContent = manual ? 'Python draft · blocks preserved' : 'Live block preview';
    $('generate').disabled = !manual;
}
const editor = createNewEditor($('editor'), code, value => {
    code = value;
    if (!syncing) manual = code !== generated;
    showMode(); save();
});
function updateEditor() {
    syncing = true;
    try {
        editor.dispatch({ changes: { from: 0, to: editor.state.doc.length, insert: generated } });
    } finally { syncing = false; }
    showMode();
}
workspace.addChangeListener(event => {
    if (event.isUiEvent) return;
    generated = pythonGenerator.workspaceToCode(workspace);
    if (!manual && code !== generated) updateEditor();
    $('preview').textContent = generated;
    save();
});
new ResizeObserver(() => { if ($('blocks').clientWidth && $('blocks').clientHeight) Blockly.svgResize(workspace); }).observe($('blocks'));
$('generate').onclick = () => {
    if (manual && !confirm('Replace the Python draft with generated blocks?')) return;
    manual = false; updateEditor(); save();
};
$('preview').textContent = generated;
showMode();

let range = null, lastSample = 0, run = null;
const stream = new EventSource('/telemetry' + q);
stream.onmessage = event => {
    try {
        const payload = JSON.parse(event.data);
        if (payload.mode === undefined) return;
        range = Number.isFinite(payload.range_m) ? payload.range_m : null;
        lastSample = Date.now();
        $('range').textContent = 'Range: ' + (range === null ? 'no echo' : range.toFixed(2) + ' m');
    } catch {}
};
stream.onerror = () => { range = null; lastSample = 0; $('range').textContent = 'Telemetry unavailable'; };
const freshRange = () => Date.now() - lastSample < 2000 ? range : null;
const sleep = ms => new Promise(resolve => setTimeout(resolve, ms));
async function getState() {
    const response = await fetch('/state' + q, { cache: 'no-store', signal: AbortSignal.timeout(1000) });
    if (!response.ok) throw new Error('Dashboard unavailable');
    return response.json();
}
async function capability() {
    try {
        const s = await getState();
        $('status').textContent = s.studio_sim ? 'Isolated simulator' : 'Preview only · launch --sim-only for motion';
    } catch { $('status').textContent = 'Dashboard unavailable · Python preview'; }
}
capability();

async function command(r, forward, turn, speed, turnrate) {
    if (run !== r || document.hidden) throw new Error('Stopped');
    // Same controller lease and deadman as Drive; no parallel command API.
    const response = await postJson('/cmd', { studio_sim: true, forward, turn, speed, turnrate, visible: true }, AbortSignal.timeout(1000));
    if (!response.ok) throw new Error('Simulator command refused');
    const s = await response.json();
    if (!s.studio_sim || !s.control_active) throw new Error('Simulator unavailable or another controller has control');
    r.acquired = true;
}
async function move(r, linear, angular, seconds) {
    if (![linear, angular, seconds].every(Number.isFinite) || seconds < 0 || seconds > 30)
        throw new Error('Expected finite velocities and duration 0–30 s');
    const s = await getState();
    if (!s.studio_sim) throw new Error('Motion requires --sim-only');
    if (Math.abs(linear) > s.max_speed || Math.abs(angular) > s.max_turn)
        throw new Error('Velocity exceeds robot limits');
    const send = (v, w) => r.inflight = command(r, v / s.max_speed, w / s.max_turn, s.max_speed, s.max_turn);
    // Acquire/clear neutral latch before a new motion sequence.
    await send(0, 0);
    const end = performance.now() + seconds * 1000;
    while (run === r && performance.now() < end) {
        await send(linear, angular);
        await sleep(Math.min(50, Math.max(0, end - performance.now())));
    }
    if (run === r) await send(0, 0);
}
async function finish(r, message) {
    if (run !== r) return;
    run = null; r.worker.terminate(); $('stop').disabled = true;
    // Let an already issued command settle before the existing stop endpoint.
    try { await r.inflight; } catch {}
    if (r.acquired) {
        try { await postJson('/stop', { studio_sim: true }, AbortSignal.timeout(1000)); } catch {}
    }
    for (const id of ['run', 'run-blocks']) $(id).disabled = false;
    $('run-status').textContent = r.source + ' · ' + (message || 'Finished.');
    appendOutput(message ? '\n' + message : '');
}
function appendOutput(text) {
    const output = $('output');
    const follow = output.scrollHeight - output.scrollTop - output.clientHeight < 24;
    output.textContent = (output.textContent + text).slice(-20000);
    if (follow) output.scrollTop = output.scrollHeight;
}
function start(source, program) {
    setCollapsed($('console'), false);
    $('output').textContent = '';
    $('run-status').textContent = 'Running ' + source + '…';
    for (const id of ['run', 'run-blocks']) $(id).disabled = true;
    $('stop').disabled = false;
    const r = run = { source, worker: new Worker('/static/studio/worker.js', { type: 'module' }) };
    r.worker.onmessage = async ({ data }) => {
        if (run !== r) return;
        if (typeof data.output === 'string')
            appendOutput(data.output + '\n');
        if (data.rpc) {
            try {
                let value;
                if (data.rpc === 'range') value = freshRange();
                else if (data.rpc === 'move') {
                    if (r.moving) throw new Error('Wait for the previous motion to finish');
                    r.moving = true;
                    try { await move(r, ...data.args); } finally { r.moving = false; }
                }
                else throw new Error('Unknown robot operation');
                if (run === r) r.worker.postMessage({ reply: data.id, value: value ?? null });
            } catch (error) {
                if (run === r) r.worker.postMessage({ reply: data.id, error: String(error) });
            }
        }
        if (data.done) finish(r, data.error ?? 'Finished.');
    };
    r.worker.onerror = event => finish(r, event.message || 'MicroPython worker failed');
    r.worker.postMessage({ code: program, range: freshRange() });
}
$('run').onclick = () => start('Python', code);
$('run-blocks').onclick = () => start('Blocks', pythonGenerator.workspaceToCode(workspace));
$('stop').onclick = () => { if (run) finish(run, 'Stopped.'); };
document.addEventListener('visibilitychange', () => { if (document.hidden && run) finish(run, 'Stopped (page hidden).'); });
$('download').onclick = () => {
    const url = URL.createObjectURL(new Blob([code], { type: 'text/plain' }));
    const anchor = Object.assign(document.createElement('a'), { href: url, download: 'program.py' });
    anchor.click(); setTimeout(() => URL.revokeObjectURL(url), 1000);
};
for (const id of ['run', 'run-blocks', 'download']) $(id).disabled = false;
$('output').textContent = 'Ready.';
