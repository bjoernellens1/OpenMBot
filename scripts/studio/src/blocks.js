import * as Blockly from 'blockly';
import 'blockly/blocks';
import { pythonGenerator, Order } from 'blockly/python';

const number = (block, name, fallback) => pythonGenerator.valueToCode(block, name, Order.NONE) || fallback;
Blockly.defineBlocksWithJsonArray([
    { type: 'openmbot_range', message0: 'range (m)', output: 'Number', colour: 165,
        tooltip: 'Latest dashboard range in metres; None when no echo or stale.' },
    { type: 'openmbot_move', message0: 'move %1 m/s turn %2 rad/s for %3 s',
        args0: ['LINEAR', 'ANGULAR', 'SECONDS'].map(name => ({ type: 'input_value', name, check: 'Number' })),
        previousStatement: null, nextStatement: null, colour: 200 },
    { type: 'openmbot_wait', message0: 'wait %1 s',
        args0: [{ type: 'input_value', name: 'SECONDS', check: 'Number' }],
        previousStatement: null, nextStatement: null, colour: 200 },
]);
function robotImport(generator) { generator.definitions_.import_robot = 'import robot'; }
pythonGenerator.forBlock.openmbot_range = (block, generator) => {
    robotImport(generator); return ['(await robot.range_m())', Order.ATOMIC];
};
pythonGenerator.forBlock.openmbot_move = (block, generator) => {
    robotImport(generator);
    return 'await robot.move(' + ['LINEAR', 'ANGULAR', 'SECONDS'].map((name, i) => number(block, name, i === 2 ? '1' : '0')).join(', ') + ')\n';
};
pythonGenerator.forBlock.openmbot_wait = (block, generator) => {
    robotImport(generator); return 'await robot.move(0, 0, ' + number(block, 'SECONDS', '1') + ')\n';
};
const category = (name, colour, types) => ({ kind: 'category', name, colour,
    contents: types.map(type => ({ kind: 'block', type })) });
const num = n => ({ shadow: { type: 'math_number', fields: { NUM: n } } });
const motion = category('Motion', '200', ['openmbot_move', 'openmbot_wait']);
motion.contents[0].inputs = { LINEAR: num(0.15), ANGULAR: num(0), SECONDS: num(1) };
motion.contents[1].inputs = { SECONDS: num(1) };
export const toolbox = { kind: 'categoryToolbox', contents: [
    motion, category('Sensors', '165', ['openmbot_range']),
    category('Control', '120', ['controls_repeat_ext', 'controls_whileUntil', 'controls_if']),
    category('Logic', '210', ['logic_compare', 'logic_operation', 'logic_boolean', 'logic_negate', 'logic_null']),
    category('Math', '230', ['math_number', 'math_arithmetic']),
    category('Text', '160', ['text_print', 'text']),
    { kind: 'category', name: 'Variables', custom: 'VARIABLE', colour: '330' },
] };
export const theme = Blockly.Theme.defineTheme('openmbot', {
    base: Blockly.Themes.Classic,
    componentStyles: { workspaceBackgroundColour: '#172127', toolboxBackgroundColour: '#202e35',
        toolboxForegroundColour: '#e3e9ee', flyoutBackgroundColour: '#263a42',
        flyoutForegroundColour: '#e3e9ee', flyoutOpacity: 1, scrollbarColour: '#56717a' },
});
