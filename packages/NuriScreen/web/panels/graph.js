// 패널 "그래프": 풀이 결과의 출력을 시간 그래프로 보인다. 처음에는 고른 블록의 출력, 고른 것이 없으면 앞의 출력 몇 개를 보인다.

import { make, refill } from '../dom.js';
import { whenReleased } from './block.js';
import { SERIES_LIMIT, TimePlot, colorName, dashOf, siText, valueAt } from '../graph_plot.js';

const FIRST_COUNT = 4;   // 아무것도 고르지 않았을 때 보이는 출력의 수
const ROWS_LIMIT = 200;  // 한 번에 늘어놓는 나머지 출력의 수
const button = (text, onclick, settings = {}) => make('button', { type: 'button', textContent: text, onclick, ...settings });

export function show(body, app) {
  body.classList.add('graph-body');
  const slots = new Map(); // 출력 이름 -> 색의 번호. 보이는 동안 바뀌지 않는다.
  let shown = new Set();   // 지금 보이는 출력의 이름
  let picked = null;       // 직접 고른 출력의 이름들. null이면 블록을 따라간다.
  let isOpen = false, filter = '', values = new Map(), shownPath = '';

  const moment = make('span', { className: 'graph-moment' });
  const spoken = make('span', { className: 'graph-spoken', role: 'status' });
  const old = make('span', { className: 'warning' }, '값이 예전 그림의 것입니다');
  const whole = button('처음 범위', () => plot.resetZoom(), { hidden: true, title: '그래프를 두 번 눌러도 됩니다' });
  const follow = button('고른 블록 따라가기', () => { picked = null; draw(); });
  const save = button('CSV 저장', () => saveTable());
  const bar = make('div', { className: 'graph-bar' }, moment, old, make('span', { className: 'graph-gap' }), whole, follow, save);
  const list = make('div', { className: 'graph-list' });
  const plot = new TimePlot({ cursorMoved: showValues, zoomed: (isZoomed) => { whole.hidden = !isZoomed; } });
  const main = make('div', { className: 'graph-main' }, list, plot.element);
  const note = make('p', { className: 'weak' });
  body.append(note, bar, main, spoken);
  plot.element.addEventListener('keyup', (event) => { if (event.key.startsWith('Arrow')) speak(); });

  const result = () => (app.diagram?.data && app.diagram.result?.path === app.diagram.path ? app.diagram.result : null);
  const placeOf = (name) => { const at = name.lastIndexOf(':'); return { id: name.slice(0, at), number: Number(name.slice(at + 1)) }; };

  function label(name) {
    const { id, number } = placeOf(name), block = app.diagram.block(id);
    if (!block) return name;
    const isAlone = app.diagram.data.blocks.filter((other) => other.name === block.name).length === 1;
    const output = block.outputs?.[number - 1]?.name;
    return `${isAlone ? block.name : id}${output ? ` · ${output}` : block.outputs?.length > 1 ? `:${number}` : ''}`;
  }

  // 보일 출력의 이름. 결과의 차례를 따른다.
  function chosen(found) {
    const names = found.series.map((one) => one.name);
    if (picked) return names.filter((name) => picked.has(name));
    const { selected } = app.diagram;
    const own = names.filter((name) => selected.has(placeOf(name).id)).slice(0, SERIES_LIMIT);
    return own.length ? own : names.slice(0, FIRST_COUNT);
  }

  // 앞에 쓰던 색이 비어 있으면 그 색을 다시 준다. 그래서 다른 블록을 골랐다가 돌아와도 색이 같다.
  function giveSlots(names) {
    const taken = new Set(names.filter((name) => slots.has(name) && shown.has(name)).map((name) => slots.get(name)));
    for (const name of names) {
      if (slots.has(name) && shown.has(name)) continue;
      let slot = slots.get(name) ?? 0;
      if (taken.has(slot) || !slots.has(name)) for (slot = 0; taken.has(slot);) slot++;
      taken.add(slot);
      slots.set(name, slot);
    }
    shown = new Set(names);
  }

  function toggle(name, isOn) {
    const names = new Set(chosen(result()));
    if (isOn && names.size >= SERIES_LIMIT) {
      app.notice(`한 번에 ${SERIES_LIMIT}개까지 봅니다. 다른 출력을 먼저 끄십시오.`, true);
      return draw();
    }
    if (isOn) names.add(name); else names.delete(name);
    picked = names;
    draw();
  }

  function sample(slot) {
    const line = document.createElementNS('http://www.w3.org/2000/svg', 'svg');
    line.setAttribute('class', 'graph-key');
    line.setAttribute('viewBox', '0 0 22 8');
    line.setAttribute('aria-hidden', 'true');
    const path = document.createElementNS('http://www.w3.org/2000/svg', 'path');
    path.setAttribute('d', 'M0 4H22');
    path.setAttribute('stroke-dasharray', dashOf(slot).join(' '));
    path.style.stroke = `var(${colorName(slot)})`;
    line.append(path);
    return line;
  }

  function row(one, isOn) {
    const value = make('span', { className: 'graph-value' });
    if (isOn) values.set(one, value);
    return make('label', { className: 'graph-row', title: one.name }, make('input', { type: 'checkbox', checked: isOn, 'aria-label': `${one.name} 보이기`, onchange: (event) => toggle(one.name, event.target.checked) }),
      isOn ? sample(slots.get(one.name)) : null, make('span', { className: 'graph-name' }, label(one.name)), isOn ? value : make('span', { className: 'weak' }, one.unit));
  }

  function restRows(rest) {
    const wanted = filter.trim().toLowerCase();
    const found = rest.filter((one) => !wanted || `${one.name} ${label(one.name)} ${one.unit}`.toLowerCase().includes(wanted));
    return [...found.slice(0, ROWS_LIMIT).map((one) => row(one, false)),
      found.length > ROWS_LIMIT ? make('p', { className: 'weak' }, `${found.length - ROWS_LIMIT}개가 더 있습니다. 이름으로 찾으십시오.`) : null,
      found.length ? null : make('p', { className: 'weak' }, '찾는 출력이 없습니다.')].filter(Boolean);
  }

  function drawList(on, rest) {
    values = new Map();
    const scroll = list.scrollTop, rows = make('div', { className: 'graph-rest' });
    const search = rest.length > 12 ? make('input', { type: 'search', defaultValue: filter, placeholder: '출력 찾기', 'aria-label': '출력 찾기', oninput: (event) => { filter = event.target.value; rows.replaceChildren(...restRows(rest)); } }) : null;
    const fill = () => { if (isOpen) rows.replaceChildren(...restRows(rest)); };
    const more = rest.length ? make('details', { open: isOpen }, make('summary', { 'aria-label': '다른 출력', onclick: () => { isOpen = !more.open; fill(); } }, `다른 출력 ${rest.length}개`), search, rows) : null;
    fill();
    refill(list, ...on.map((one) => row(one, true)), on.length ? null : make('p', { className: 'weak' }, '볼 출력을 아래에서 고르십시오.'), more);
    list.scrollTop = scroll;
  }

  function showValues() {
    const found = result();
    if (!found) return;
    const time = plot.cursor;
    for (const [one, element] of values) element.textContent = siText(time === null ? one.values.at(-1) : valueAt(one, time), one.unit);
    moment.textContent = time === null ? '마지막 값' : `${siText(time, 's')}의 값`;
  }

  function speak() {
    if (plot.cursor === null) return;
    spoken.textContent = [`${siText(plot.cursor, 's')}`, ...[...values].slice(0, 6).map(([one, element]) => `${label(one.name)} ${element.textContent}`)].join(', ');
  }

  // 시간이 같은 출력은 시간 열을 함께 쓴다.
  function saveTable() {
    const found = result(), names = chosen(found), kept = found.series.filter((one) => names.includes(one.name));
    const quote = (text) => `"${text.replaceAll('"', '""')}"`, columns = [];
    let times = null;
    for (const one of kept) {
      if (one.times !== times) columns.push({ title: 'time [s]', numbers: times = one.times });
      columns.push({ title: `${one.name}${one.unit ? ` [${one.unit}]` : ''}`, numbers: one.values });
    }
    const lines = [columns.map((column) => quote(column.title)).join(',')];
    const length = Math.max(...columns.map((column) => column.numbers.length));
    for (let index = 0; index < length; index++) lines.push(columns.map(({ numbers }) => (index < numbers.length && Number.isFinite(numbers[index]) ? String(numbers[index]) : '')).join(','));
    // 앞의 표시 (BOM)가 있어야 Excel이 한글 이름을 바르게 읽는다.
    const address = URL.createObjectURL(new Blob([`\uFEFF${lines.join('\r\n')}\r\n`], { type: 'text/csv' }));
    make('a', { href: address, download: `${app.diagram.path.split('/').at(-1).replace(/\.toml$/i, '')}.csv` }).click();
    setTimeout(() => URL.revokeObjectURL(address), 10000);
  }

  const draw = whenReleased(list, () => {
    const found = result(), hasSeries = Boolean(found?.series.length);
    if (shownPath !== (app.diagram?.path ?? '')) {
      shownPath = app.diagram?.path ?? '';
      picked = null;
      filter = '';
      slots.clear();
      shown.clear();
    }
    for (const element of [bar, main]) element.hidden = !hasSeries;
    note.hidden = hasSeries;
    if (!hasSeries) {
      plot.setSeries([]);
      note.textContent = !app.diagram?.data ? '1D 케이스를 열면 여기에 시간 그래프가 나옵니다.'
        : found ? '결과에 출력이 없습니다. 센서를 놓고 다시 푸십시오.' : '풀고 나면 여기에 출력의 시간 그래프가 나옵니다.';
      return;
    }
    const names = chosen(found);
    giveSlots(names);
    old.hidden = found.revision === app.diagram.data.revision;
    follow.hidden = !picked;
    save.disabled = !names.length;
    const on = found.series.filter((one) => names.includes(one.name));
    drawList(on, found.series.filter((one) => !names.includes(one.name)));
    plot.setSeries(on.map((one) => ({ ...one, slot: slots.get(one.name) })));
    showValues();
  });

  for (const name of ['diagram', 'diagram-selection', 'diagram-result']) app.on(name, draw);
  draw();
}
