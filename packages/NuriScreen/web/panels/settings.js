// 패널 "자동 설정": 툴이 고른 값과 이유를 보이고, 자동을 끄면 값을 직접 적게 한다. 목록은 조작 case_settings가 준다.

import { call } from '../operations.js';
import { make, refill, short } from '../dom.js';

const UNITS = { m: ['mm', 1e-3], Pa: ['MPa', 1e6] };
const CHOICE_TEXTS = { on: '켬', off: '끔', uniform: '고르게', developed: '발달한 층류', octree: '자리마다 다른 칸', steady: '멈춘 흐름 (정상)', transient: '시간에 따라 바뀜', quick: 'QUICK', central: '중심 차분' };
const exact = (value) => Number(value.toPrecision(12));

export function show(body, app) {
  const file = app.case;
  const opened = new Set(); // 자동을 껐지만 아직 값을 적지 않은 설정
  let found = null, turn = 0;

  const unitOf = (setting) => UNITS[setting.unit] ?? [setting.unit, 1];
  function valueText(setting, value) {
    const [unit, scale] = unitOf(setting);
    if (typeof value === 'boolean') return value ? '켬' : '끔';
    const text = (part) => (typeof part === 'number' ? short(part / scale) : CHOICE_TEXTS[part] ?? String(part));
    return `${Array.isArray(value) ? value.map(text).join(', ') : text(value)}${unit ? ` ${unit}` : ''}`;
  }

  const save = (setting, value) => file.edit({ set: setting.path, value }).then((done) => { if (done) opened.delete(setting.path); });

  function toggle(setting, isAutomatic) {
    if (isAutomatic) {
      opened.delete(setting.path);
      return setting.automatic ? draw() : save(setting, 'auto');
    }
    const first = setting.value ?? (setting.type === 'boolean' ? false : setting.choices?.[0]);
    if (first !== undefined && first !== null) return save(setting, typeof first === 'number' ? Number(first.toPrecision(3)) : first);
    opened.add(setting.path); // 툴이 아직 값을 모른다. 사용자가 적을 때까지 파일은 그대로 둔다.
    draw();
  }

  function editor(setting) {
    const [unit, scale] = unitOf(setting), name = setting.description;
    const options = setting.type === 'boolean' ? [[true, '켬'], [false, '끔']] : setting.choices?.map((choice) => [choice, CHOICE_TEXTS[choice] ?? choice]);
    if (options) return make('select', { 'aria-label': name, onchange: (event) => save(setting, options[event.target.selectedIndex][0]) }, ...options.map(([value, text]) => make('option', { selected: value === setting.value }, text)));
    const isList = setting.type.startsWith('list');
    const shown = setting.automatic ? '' : isList ? setting.value.map((part) => exact(part / scale)).join(', ') : typeof setting.value === 'number' ? String(exact(setting.value / scale)) : setting.value;
    const change = (event) => {
      const parts = event.target.value.split(',').map((part) => (part.trim() === '' ? NaN : exact(Number(part) * scale)));
      if (parts.some(Number.isNaN) || (!isList && parts.length > 1)) return app.notice(isList ? '수를 쉼표로 나누어 적으십시오.' : '수를 적으십시오.', true);
      save(setting, isList ? parts : parts[0]);
    };
    return make('div', { className: 'row keep' }, make('input', { type: isList ? 'text' : 'number', step: 'any', value: shown, className: 'grow', 'aria-label': name, onchange: change }), unit ? make('span', {}, unit) : null);
  }

  function draw() {
    if (!file.data) return refill(body, make('p', { className: 'weak' }, '해석을 만들거나 열면 툴이 고른 설정과 이유가 나옵니다.'));
    if (!found) return refill(body, make('p', { className: 'weak' }, '설정을 읽는 중입니다…'));
    refill(body, found.note ? make('p', { className: 'weak' }, found.note) : null, ...found.settings.map((setting) => {
      const isAutomatic = setting.automatic && !opened.has(setting.path);
      return make('div', { className: 'card' },
        make('div', { className: 'row keep' }, make('span', { className: 'grow', title: setting.path }, setting.description),
          make('label', {}, make('input', { type: 'checkbox', checked: isAutomatic, 'aria-label': `자동: ${setting.description}`, onchange: (event) => toggle(setting, event.target.checked) }), '자동')),
        isAutomatic ? (setting.value === null ? null : make('strong', {}, valueText(setting, setting.value))) : editor(setting),
        isAutomatic ? make('p', { className: 'weak' }, setting.reason) : null,
        !isAutomatic && setting.automatic_value !== undefined ? make('p', { className: 'weak' }, `자동이면 ${valueText(setting, setting.automatic_value)}: ${setting.automatic_reason}`) : null,
        setting.advice ? make('p', { className: 'warning' }, setting.advice) : null);
    }));
  }

  async function read() {
    const now = ++turn;
    if (!file.data) { found = null; opened.clear(); return draw(); }
    if (found?.path !== file.path) { found = null; opened.clear(); draw(); }
    try {
      const answer = await call('case_settings', { path: file.path });
      if (now !== turn) return;
      found = answer;
      draw();
    } catch (error) {
      if (now === turn) app.fail(error);
    }
  }

  app.on('case', read);
  draw();
}
