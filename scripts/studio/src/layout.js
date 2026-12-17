// Flex panes share the available viewport; no extra layout dependency.
const panes = [...document.querySelectorAll('.pane')];
const splits = [...document.querySelectorAll('.splitter')];
const narrow = matchMedia('(max-width:800px)');
const isCollapsed = pane => pane.classList.contains('collapsed');
const vertical = split => split.id === 'console-split' || narrow.matches;

function sides(split) {
    const left = split.previousElementSibling;
    if (isCollapsed(left)) return null;
    let right = split.nextElementSibling;
    while (right && (right.classList.contains('splitter') || isCollapsed(right))) right = right.nextElementSibling;
    return right ? [left, right] : null;
}
function refresh() {
    for (const split of splits) {
        split.hidden = !sides(split);
        split.setAttribute('aria-orientation', vertical(split) ? 'horizontal' : 'vertical');
    }
}
export function setCollapsed(pane, collapsed) {
    pane.classList.toggle('collapsed', collapsed);
    const button = pane.querySelector('.toggle');
    button.setAttribute('aria-expanded', String(!collapsed));
    button.setAttribute('aria-label', (collapsed ? 'Expand ' : 'Collapse ') + pane.querySelector('h2').textContent);
    button.textContent = collapsed ? '+' : '−';
    refresh();
}
for (const pane of panes) {
    pane.querySelector('.toggle').onclick = () => setCollapsed(pane, !isCollapsed(pane));
}
function measure(split) {
    const pair = sides(split);
    if (!pair) return null;
    const axis = vertical(split) ? 'height' : 'width';
    const [a, b] = pair.map(pane => pane.getBoundingClientRect()[axis]);
    const weight = pair.reduce((total, pane) => total + Number(getComputedStyle(pane).flexGrow), 0);
    const minimum = axis === 'width' ? 140 : (split.id === 'console-split' ? 90 : 145);
    return { pair, axis, a, total: a + b, weight, minimum };
}
function resize(m, delta) {
    const min = Math.min(m.minimum, m.total / 2);
    const fraction = Math.max(min, Math.min(m.total - min, m.a + delta)) / m.total;
    if (!Number.isFinite(fraction)) return;
    m.pair[0].style.flexGrow = String(m.weight * fraction);
    m.pair[1].style.flexGrow = String(m.weight * (1 - fraction));
}
for (const split of splits) {
    let drag;
    const pos = (event, m) => m.axis === 'width' ? event.clientX : event.clientY;
    split.addEventListener('pointerdown', event => {
        if (event.button !== 0) return;
        const m = measure(split);
        if (!m) return;
        event.preventDefault();
        drag = { m, start: pos(event, m), id: event.pointerId };
        split.setPointerCapture(event.pointerId);
    });
    split.addEventListener('pointermove', event => {
        if (drag?.id === event.pointerId) resize(drag.m, pos(event, drag.m) - drag.start);
    });
    split.addEventListener('lostpointercapture', () => { drag = null; });
    split.addEventListener('keydown', event => {
        const m = measure(split);
        if (!m) return;
        const keys = m.axis === 'width' ? ['ArrowLeft', 'ArrowRight'] : ['ArrowUp', 'ArrowDown'];
        if (!keys.includes(event.key)) return;
        event.preventDefault();
        resize(m, event.key === keys[0] ? -24 : 24);
    });
}
narrow.addEventListener('change', refresh);
refresh();
