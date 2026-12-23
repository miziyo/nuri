// 패널 "고른 블록": 고른 블록의 이름, 값, 단자를 보이고 고친다. 칸은 블록 목록의 values로 만든다. 비운 칸은 기본값이다.

import { make, refill } from '../dom.js';
import { siText } from '../graph_plot.js';

const GRID = 20;        // 그림의 격자 (px)
const FEW_VALUES = 15;  // 이보다 많으면 파일에 적은 값만 먼저 보인다.
const FILTER_FROM = 20; // 이보다 많으면 찾는 칸을 둔다.
const DOMAINS = {
  electrical: '전기', translational: '직선 운동', translational_position: '직선 운동 (위치)', rotational: '회전', rotational_angle: '회전 (각도)', thermal: '열', magnetic: '자기',
  isothermal_liquid: '등온 액체', hydraulic: '유압', thermal_liquid: '열 액체', gas: '기체', moist_air: '습공기', moist_air_source: '습공기 (수분 공급)', two_phase: '2상 유체', signal: '신호',
};
const SUFFIXES = { f: -15, p: -12, n: -9, u: -6, 'µ': -6, 'μ': -6, m: -3, k: 3, K: 3, M: 6, G: 9, T: 12 };

const button = (text, onclick, settings = {}) => make('button', { type: 'button', textContent: text, onclick, ...settings });
const weak = (text) => make('p', { className: 'weak' }, text);
const same = (one, other) => JSON.stringify(one) === JSON.stringify(other);

// ---- 글을 값으로 읽기 ----

// 수를 읽는다: 1e-3, 4.7u, 2M, 10m. 뒤에 그 값의 단위를 붙여도 된다 (4.7uF). 수가 아니면 null.
export function parseNumber(text, unit = '') {
  const read = (part) => {
    const found = part.trim().match(/^([+-]?(?:\d+\.?\d*|\.\d+))(?:[eE]([+-]?\d+)|\s*([fpnuµμmkKMGT]))?$/);
    if (!found) return null;
    const value = Number(`${found[1]}e${found[3] ? SUFFIXES[found[3]] : found[2] ?? 0}`); // 곱하지 않고 지수로 읽어 끝자리 오차가 없다.
    return Number.isFinite(value) ? value : null;
  };
  const plain = text.trim();
  return read(plain) ?? (unit && plain.endsWith(unit) ? read(plain.slice(0, -unit.length)) : null);
}

// 목록과 행렬을 읽는다: 1, 2, 3 / [1, 2m] / [[1, 0], [0, 1]] / ["a", "b"]. 틀리면 오류를 던진다.
export function parseList(text, unit = '') {
  const plain = text.trim(), source = plain.startsWith('[') && !/^\[[^[\]]*\]\s*,/.test(plain) ? plain : `[${plain}]`;
  const tokens = source.match(/"(?:[^"\\]|\\.)*"|[[\],]|[^\s[\],"]+|"/g) ?? [];
  let at = 0;
  const list = () => {
    const values = [];
    at++; // [
    if (tokens[at] === ']') { at++; return values; }
    for (;;) {
      const token = tokens[at];
      if (token === undefined) throw new Error('닫는 괄호 ]가 없습니다.');
      if (token === '[') values.push(list());
      else if (token === ',' || token === ']') throw new Error('쉼표 사이에 빠진 값이 있습니다.');
      else { values.push(scalar(token)); at++; }
      if (tokens[at] === ',') { at++; continue; }
      if (tokens[at] === ']') { at++; return values; }
      throw new Error(tokens[at] === undefined ? '닫는 괄호 ]가 없습니다.' : '값 사이에 쉼표를 적으십시오.');
    }
  };
  const scalar = (token) => {
    if (token === 'true' || token === 'false') return token === 'true';
    const number = parseNumber(token, unit);
    if (number !== null) return number;
    try {
      if (token.startsWith('"')) return JSON.parse(token);
    } catch { /* 아래의 오류로 알린다. */ }
    throw new Error(`${token}을(를) 읽을 수 없습니다. 글은 "큰따옴표" 안에 적으십시오.`);
  };
  const value = list();
  if (at !== tokens.length) throw new Error('괄호의 짝이 맞지 않습니다.');
  return value;
}

const listText = (value) => (Array.isArray(value) ? `[${value.map(listText).join(', ')}]` : JSON.stringify(value));
const valueText = (value) => (typeof value === 'boolean' ? (value ? '켬' : '끔') : typeof value === 'object' && value !== null ? listText(value) : String(value));

// 값의 종류. 기본값을 모르면 파일의 값이나 처음 값을 본다.
function kindOf(entry, value) {
  if (entry.choices?.length) return 'choice';
  const known = [value, entry.default, entry.initial].find((one) => one !== undefined && one !== null);
  if (known === undefined) return entry.unit ? 'number' : 'any';
  if (known === value && typeof value === 'string' && !entry.unit) return 'any'; // 파일의 값만으로는 글만 받는지 알 수 없다.
  return Array.isArray(known) ? 'list' : typeof known;
}

// 칸에 적은 글을 값으로 바꾼다. 틀리면 사람이 읽는 오류를 던진다.
function readValue(text, kind, unit) {
  if (kind === 'string') return text;
  const number = parseNumber(text, unit);
  if (text.startsWith('[')) return parseList(text, unit); // 수 하나를 받는 값에 목록도 받는 블록이 있다.
  if (number !== null) return number;
  if (kind === 'list') return parseList(text, unit);
  if (kind === 'any') {
    if (text === 'true' || text === 'false') return text === 'true';
    return text.includes(',') ? parseList(text, unit) : text;
  }
  throw new Error(/^[+-]?[\d.]+,\d/.test(text) ? '소수점은 마침표로 적으십시오. 예: 1.5' : '수를 적으십시오. 예: 0.5, 1e-3, 4.7u, 2M');
}

// ---- 패널 ----

// 누르는 동안 내용을 다시 만들면 단추가 바뀌어 클릭이 사라진다 (칸에 값을 적고 바로 단추를 누를 때). 그래서 뗄 때까지 미룬다.
export function whenReleased(body, draw) {
  let isPressed = false, isLate = false;
  body.addEventListener('pointerdown', (event) => { isPressed = !event.target.closest('select'); }, true);
  const release = () => setTimeout(() => {
    isPressed = false;
    if (isLate) draw();
    isLate = false;
  });
  for (const name of ['pointerup', 'pointercancel']) addEventListener(name, release, true);
  return () => { if (isPressed) isLate = true; else draw(); };
}

export function show(body, app) {
  const file = app.diagram;
  const drafts = new Map(); // 틀린 값을 적은 칸: 키 -> { text, error }
  let shownId = null, filter = '', isRestOpen = false, isRenaming = false;

  // 지금 자리에서 새 자리를 만든다. 앞의 고치기가 끝난 뒤에 읽어야 빨리 눌러도 어긋나지 않는다.
  function move(ids, change) {
    const { path } = file;
    return file.waiting.then(() => {
      const blocks = file.path === path ? ids.map((id) => file.block(id)).filter(Boolean) : [];
      return blocks.length ? file.edit(...blocks.map((block) => ({ move: block.id, place: change(block.place) }))) : null;
    });
  }
  const remove = (ids) => file.edit(...ids.map((id) => ({ remove: id })));

  async function rename(block, input) {
    const name = input.value.trim();
    input.defaultValue = input.value;
    if (name === block.name) { input.value = input.defaultValue = block.name; return; }
    const error = !name ? '이름을 적으십시오.' : /[/:]/.test(name) ? '이름에 / 와 : 는 쓸 수 없습니다.' : '';
    if (error) {
      drafts.set('', { text: input.value, error });
      return draw();
    }
    drafts.delete('');
    isRenaming = true; // 이름이 바뀌면 고르기가 풀린다. 다시 고를 때까지 그리지 않는다.
    const reply = await file.edit({ rename: block.id, name });
    const id = block.id.slice(0, block.id.length - block.name.length) + name;
    isRenaming = false;
    if (reply && !file.selected.size && file.block(id)) {
      shownId = `${file.path}|${id}`; // 같은 블록이다. 펴 둔 목록과 찾던 말을 지킨다.
      file.select([id]);
    } else draw();
  }

  // ---- 값 ----

  function note(value, unit, text) {
    if (typeof value !== 'number') return '';
    const shown = siText(value, unit);
    return shown === `${text}${unit ? ` ${unit}` : ''}` || shown === text ? '' : `= ${shown}`;
  }

  function valueRow(block, entry) {
    const { key, unit = '' } = entry, value = block.values[key], kind = kindOf(entry, value), draft = drafts.get(key);
    const label = `값 ${key}`, hint = make('p', { className: 'weak field-note' }), problem = make('p', { className: 'warning field-note', hidden: !draft }, draft?.error ?? '');
    const standard = entry.default === null || entry.default === undefined ? null : valueText(entry.default);
    const isMissing = entry.required && value === undefined && standard === null;
    const save = (next) => file.edit({ set: block.id, key, value: next });
    let control;
    if (kind === 'choice' || kind === 'boolean') {
      const options = kind === 'boolean' ? [true, false] : entry.choices;
      const shown = value === undefined || options.some((option) => same(option, value)) ? options : [value, ...options];
      control = make('select', { 'aria-label': label, onchange: (event) => save(event.target.value === '' ? null : shown[Number(event.target.value)]) },
        make('option', { value: '', selected: value === undefined, disabled: isMissing }, standard === null ? (entry.required ? '고르십시오' : '정하지 않음') : `기본값 ${standard}`),
        ...shown.map((option, index) => make('option', { value: String(index), selected: value !== undefined && same(option, value) }, valueText(option))));
    } else if (kind === 'object') {
      control = make('input', { type: 'text', readOnly: true, defaultValue: JSON.stringify(value ?? entry.default), 'aria-label': label });
      hint.textContent = '이 값은 케이스 파일에서 고치십시오.';
    } else {
      const text = draft?.text ?? (value === undefined ? '' : valueText(value));
      const complain = (error) => { problem.textContent = error; problem.hidden = !error; control.setAttribute('aria-invalid', String(Boolean(error))); };
      const parsed = (typed) => (typed === '' ? null : readValue(typed, kind, unit));
      const showHint = () => {
        let next = null;
        try { next = parsed(control.value.trim()); } catch { /* 다 적은 뒤에 알린다. */ }
        hint.textContent = Array.isArray(next) ? '' : note(next, unit, control.value.trim());
      };
      control = make('input', { type: 'text', autocomplete: 'off', spellcheck: false, defaultValue: text, 'aria-label': label, 'aria-invalid': String(Boolean(draft)),
        placeholder: standard === null ? (entry.required ? '꼭 적는 값' : '') : `기본값 ${standard}`,
        oninput: showHint,
        onkeydown: (event) => {
          if (event.key !== 'Escape') return;
          event.stopPropagation();
          drafts.delete(key);
          control.value = control.defaultValue = value === undefined ? '' : valueText(value);
          complain('');
          showHint();
        },
        onchange: () => {
          const typed = control.value.trim();
          control.defaultValue = control.value;
          try {
            if (typed === '' && entry.required && standard === null) throw new Error('꼭 적어야 하는 값입니다.');
            const next = parsed(typed);
            drafts.delete(key);
            complain('');
            if (next === null ? value !== undefined : !same(next, value)) save(next);
            else draw();
          } catch (error) {
            drafts.set(key, { text: control.value, error: error.message });
            complain(error.message);
          }
        } });
      showHint();
    }
    const isLong = Array.isArray(value) || kind === 'list';
    return make('div', { className: `field${isLong ? ' long' : ''}`, 'data-key': key, 'data-search': `${key} ${entry.text ?? ''}`.toLowerCase() },
      make('span', { className: 'field-name', title: key }, ...(entry.text ? [entry.text, ' ', make('small', { className: 'weak' }, `(${key})`)] : [key])),
      control, make('span', { className: 'field-unit' }, unit), hint, isMissing && !draft ? make('p', { className: 'warning field-note' }, '꼭 적어야 하는 값입니다.') : problem);
  }

  function valuesOf(block) {
    const entries = file.entry(block)?.values ?? [], known = new Set(entries.map((entry) => entry.key));
    // 목록에 없는 값도 파일에 있으면 보인다.
    return [...entries, ...Object.keys(block.values).filter((key) => !known.has(key)).map((key) => ({ key, default: null, unit: '', text: '', required: false, choices: [] }))];
  }

  function drawValues(block) {
    const entries = valuesOf(block);
    const heading = make('h3', {}, '값');
    if (!file.entries) return make('div', { className: 'group' }, heading, weak('값의 이름과 단위를 읽는 중입니다…'));
    if (!entries.length) return make('div', { className: 'group' }, heading, weak('정할 값이 없습니다.'));
    const isMany = entries.length > FEW_VALUES;
    const isFirst = (entry) => !isMany || entry.key in block.values || drafts.has(entry.key) || (entry.required && (entry.default ?? null) === null);
    const first = entries.filter(isFirst).map((entry) => valueRow(block, entry)), others = entries.filter((entry) => !isFirst(entry)).map((entry) => valueRow(block, entry));
    const rest = others.length ? make('details', { open: isRestOpen || Boolean(filter) }, make('summary', { 'aria-label': '나머지 값', onclick: () => { if (!filter) isRestOpen = !rest.open; } }, `나머지 값 ${others.length}개`), ...others) : null;
    const none = make('p', { className: 'weak', hidden: true }, '맞는 값이 없습니다.');
    const apply = () => {
      const words = filter.toLowerCase().split(/\s+/).filter(Boolean);
      const fits = (row) => { row.hidden = !words.every((word) => row.dataset.search.includes(word)); return !row.hidden; };
      const shown = [first.filter(fits).length, others.filter(fits).length];
      if (rest) { rest.hidden = !shown[1]; rest.open = words.length ? true : isRestOpen; }
      none.hidden = shown[0] + shown[1] > 0;
    };
    const search = entries.length > FILTER_FROM ? make('input', { type: 'search', defaultValue: filter, placeholder: `값 ${entries.length}개에서 찾기`, 'aria-label': '값 찾기', oninput: (event) => { filter = event.target.value.trim(); apply(); } }) : null;
    apply();
    return make('div', { className: 'group' }, heading, search, none, ...first, !first.length && !filter ? weak('모두 기본값입니다.') : null, rest);
  }

  // ---- 단자 ----

  function drawTerminals(block) {
    const isAt = (end, side, index) => end?.block === block.id && end.side === side && end.index === index;
    const { wires, grounds } = file.data;
    const nameOf = (end) => {
      const other = file.block(end.block), list = { port: 'ports', input: 'inputs', output: 'outputs' }[end.side], terminal = other?.[list]?.[end.index - 1]?.name;
      return `${other?.name ?? end.block}${terminal ? ` ${terminal}` : ''}`;
    };
    function peers(side, index) {
      const ends = wires.flatMap((wire) => {
        if (wire.kind === 'port') return wire.ends.some((end) => isAt(end, side, index)) ? wire.ends.filter((end) => !isAt(end, side, index)) : [];
        return isAt(wire.from, side, index) ? [wire.to] : isAt(wire.to, side, index) ? [wire.from] : [];
      }).map(nameOf);
      return [...(side === 'port' && grounds.some((end) => isAt(end, side, index)) ? ['접지'] : []), ...ends];
    }
    const rows = [['port', block.ports, '포트'], ['input', block.inputs, '입력'], ['output', block.outputs, '출력']].flatMap(([side, terminals, text]) => (terminals ?? []).map((terminal, at) => {
      const others = peers(side, at + 1), about = side === 'port' ? DOMAINS[terminal.domain] ?? terminal.domain : `${text}${terminal.unit ? ` (${terminal.unit})` : ''}`;
      return make('li', {}, make('span', {}, terminal.name || `${text} ${at + 1}`), make('span', { className: 'weak' }, about),
        make('span', { className: others.length ? '' : side === 'input' ? 'warning' : 'weak', title: others.join(', ') }, others.length ? `→ ${others.slice(0, 2).join(', ')}${others.length > 2 ? ` 외 ${others.length - 2}` : ''}` : '이어지지 않음'));
    }));
    return rows.length ? make('div', { className: 'group' }, make('h3', {}, '단자'), make('ul', { className: 'terminals' }, ...rows)) : null;
  }

  // ---- 고른 수마다 ----

  function drawOne(block) {
    const entry = file.entry(block), draft = drafts.get('');
    const problems = [...new Set([block.problem, ...file.data.problems.filter((problem) => problem.block === block.id).map((problem) => problem.message)].filter(Boolean))];
    const input = make('input', { type: 'text', defaultValue: draft?.text ?? block.name, 'aria-label': '블록 이름', 'aria-invalid': String(Boolean(draft)), autocomplete: 'off', spellcheck: false, maxLength: 80, className: 'grow',
      onchange: (event) => rename(block, event.target) });
    return [make('div', { className: 'group' },
      make('div', { className: 'row' }, input,
        button('돌리기', () => move([block.id], ([x, y, turn]) => [x, y, (turn + 90) % 360]), { title: '시계 방향으로 90° 돌립니다', 'aria-label': '돌리기' }),
        button('지우기', () => remove([block.id]), { 'aria-label': '지우기' })),
      draft ? make('p', { className: 'warning' }, draft.error) : null,
      make('p', {}, make('strong', {}, block.label || block.type), ' ', make('small', { className: 'weak' }, block.model ? `${block.type} (${block.model})` : block.type)),
      entry?.text && entry.text !== block.label ? weak(entry.text) : null,
      ...problems.map((text) => make('p', { className: 'warning', role: 'alert' }, text))), drawValues(block), drawTerminals(block)];
  }

  function drawMany(ids) {
    const step = (text, name, x, y) => button(text, () => move(ids, ([left, top, turn]) => [left + x * GRID, top + y * GRID, turn]), { 'aria-label': `${name}으로 옮기기`, title: `${name}으로 한 칸` });
    return [make('p', {}, `블록 ${ids.length}개를 골랐습니다.`),
      make('div', { className: 'row' }, step('←', '왼쪽', -1, 0), step('↑', '위쪽', 0, -1), step('↓', '아래쪽', 0, 1), step('→', '오른쪽', 1, 0), button('모두 지우기', () => remove(ids), { 'aria-label': '모두 지우기' })),
      weak('값을 고치려면 블록 하나만 고르십시오.')];
  }

  const drawHelp = () => [weak('고른 블록이 없습니다.'), make('ol', { className: 'todo' },
    make('li', {}, '"블록" 목록에서 블록을 그림으로 끌어 놓습니다.'),
    make('li', {}, '단자에서 단자로 끌어 선을 잇습니다. 전기 회로에는 접지가 하나 있어야 합니다.'),
    make('li', {}, '블록을 눌러 값을 정하고, "풀이"에서 풉니다. 보고 싶은 곳에는 센서를 놓습니다.'))];

  const draw = whenReleased(body, () => {
    if (isRenaming) return;
    if (!file?.data) return refill(body, weak('1D 케이스를 열고 블록을 고르면 값이 나옵니다.'));
    const ids = [...file.selected], id = ids.length === 1 ? `${file.path}|${ids[0]}` : null;
    if (id !== shownId) {
      shownId = id;
      drafts.clear();
      filter = '';
      isRestOpen = false;
      body.replaceChildren(); // 앞 블록의 같은 이름 칸에 적던 글이 새 블록으로 넘어오지 않게 한다.
    }
    const scroll = body.scrollTop, block = ids.length === 1 ? file.block(ids[0]) : null;
    refill(body, ...(block ? drawOne(block) : ids.length ? drawMany(ids) : drawHelp()));
    body.scrollTop = scroll;
  });

  let isAsked = false;
  function changed() {
    draw();
    if (!file?.data || isAsked) return;
    isAsked = true;
    file.catalog().then(draw, () => { isAsked = false; }); // 오류는 "블록" 패널이 보인다.
  }

  app.on('diagram', changed);
  app.on('diagram-selection', draw);
  changed();
}
