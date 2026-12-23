// 패널 "블록": 놓을 수 있는 블록을 찾고, 그림으로 끌거나 눌러서 놓는다. 목록은 조작 block_catalog가 준다.

import { make } from '../dom.js';

const DRAG_PX = 5; // 이보다 많이 움직이면 끌기다.
const FOUND_LIMIT = 30; // 찾을 때 묶음 하나에서 먼저 보이는 수
// 처음 보는 사람이 가장 먼저 찾는 블록. 목록에 없는 이름은 건너뛴다.
const COMMON = ['resistor', 'capacitor', 'inductor', 'dc_voltage_source', 'voltage_sensor', 'current_sensor', 'mass', 'translational_spring', 'translational_damper', 'constant', 'step', 'sine_wave', 'gain', 'sum', 'integrator'];

export function show(body, app) {
  const search = make('input', { type: 'search', placeholder: '블록 찾기 (예: 저항, sensor)', 'aria-label': '블록 찾기', className: 'grow' });
  const note = make('p', { className: 'weak', role: 'status' });
  const list = make('div', { className: 'block-groups' });
  const opened = new Set(['자주 쓰는 블록']); // 사용자가 연 묶음의 제목
  let groups = null, drawSymbol = null, waiting, state = '';

  // 기호는 다른 파일이 그린다. 없으면 자리만 비워 둔다.
  const symbols = import('../diagram_symbols.js').then((module) => { drawSymbol = module.drawSymbol; }, () => {});

  function symbol(entry) {
    const slot = make('span', { className: 'block-symbol', 'aria-hidden': 'true' });
    try {
      const drawing = drawSymbol?.(entry);
      if (drawing) slot.append(drawing);
    } catch (error) {
      console.error(error);
    }
    return slot;
  }

  async function add(entry) {
    const file = app.diagram;
    if (!file.data) return app.notice('1D 케이스를 먼저 여십시오.', true);
    const { path } = file;
    await file.waiting; // 앞에 놓은 블록의 자리를 알아야 겹치지 않는다.
    if (file.path === path) await file.addBlock(entry, file.view?.freePlace(entry) ?? [0, 0, 0]);
  }

  // 블록을 그림으로 끈다. 브라우저의 끌어 놓기는 브라우저마다 다르게 움직이므로 쓰지 않는다. 손가락으로 끌면 목록이 구르므로 터치에서는 눌러서 놓는다.
  function dragItem(row, entry, press) {
    let shadow = null;
    const view = () => (app.diagram.data ? app.diagram.view : null);
    const move = (event) => {
      if (!shadow && Math.hypot(event.clientX - press.clientX, event.clientY - press.clientY) < DRAG_PX) return;
      if (!shadow) {
        row.wasDragged = true;
        shadow = make('div', { className: 'block-shadow', 'aria-hidden': 'true' }, symbol(entry), make('span', {}, entry.label || entry.type));
        document.body.append(shadow);
      }
      shadow.style.translate = `${event.clientX}px ${event.clientY}px`;
      shadow.classList.toggle('possible', Boolean(view()?.covers(event)));
    };
    const stop = () => {
      shadow?.remove();
      for (const [name, work] of works) row.removeEventListener(name, work);
      document.removeEventListener('keydown', cancel, true);
    };
    const drop = (event) => {
      stop();
      if (shadow && view()?.covers(event)) view().drop(entry, event);
    };
    const cancel = (event) => {
      if (event.key !== 'Escape') return;
      event.stopPropagation();
      stop();
    };
    const works = [['pointermove', move], ['pointerup', drop], ['pointercancel', stop]];
    for (const [name, work] of works) row.addEventListener(name, work);
    document.addEventListener('keydown', cancel, true);
    row.setPointerCapture(press.pointerId);
  }

  function item(entry) {
    const type = entry.model ? `${entry.type} (${entry.model})` : entry.type;
    const row = make('div', { className: 'block-item', role: 'button', tabIndex: 0, title: `${entry.text || entry.label}\n끌거나 눌러서 놓습니다.`, 'data-type': entry.type,
      onclick: () => { if (!row.wasDragged) add(entry); },
      onpointerdown: (event) => {
        row.wasDragged = false;
        if (event.button === 0 && event.pointerType !== 'touch') dragItem(row, entry, event);
      } }, symbol(entry), make('span', { className: 'block-words' }, make('span', {}, entry.label || entry.type), make('small', { className: 'weak' }, type)));
    row.entry = entry;
    return row;
  }

  function group({ title, blocks }, isOpen, limit = Infinity) {
    const inside = make('div', { className: 'block-list' });
    const fill = () => {
      inside.replaceChildren(...blocks.slice(0, limit).map(item));
      if (blocks.length > limit) inside.append(make('button', { type: 'button', textContent: `${blocks.length - limit}개 더 보기`, onclick: () => { const at = limit; limit = Infinity; fill(); inside.children[at].focus(); } }));
    };
    const details = make('details', { open: isOpen, ontoggle: () => {
      if (details.open && !inside.childElementCount) fill(); // 열 때 만든다.
      if (search.value.trim()) return;
      if (details.open) opened.add(title); else opened.delete(title);
    } }, make('summary', {}, title, ' ', make('small', { className: 'weak' }, String(blocks.length))), inside);
    if (isOpen) fill();
    return details;
  }

  // 이름의 앞이 맞는 것을 위에 둔다. 0이면 찾는 말이 없는 블록이다.
  function match(entry, words) {
    const label = entry.label.toLowerCase(), type = `${entry.type} ${entry.model}`.toLowerCase(), plain = type.replaceAll('_', ' ');
    const text = `${label} ${label.replaceAll(' ', '')} ${type} ${plain} ${entry.text.toLowerCase()}`;
    if (!words.every((word) => text.includes(word))) return 0;
    if (label === words.join(' ') || plain.trim() === words.join(' ')) return 4;
    if (label.startsWith(words[0]) || type.startsWith(words[0])) return 3;
    return words.every((word) => label.includes(word) || plain.includes(word)) ? 2 : 1;
  }

  function draw() {
    const words = search.value.trim().toLowerCase().split(/\s+/).filter(Boolean);
    if (!words.length) {
      note.textContent = '그림으로 끌거나 눌러서 놓으십시오.';
      const all = groups.flatMap((one) => one.blocks);
      const common = COMMON.map((type) => all.find((entry) => entry.type === type)).filter(Boolean);
      list.replaceChildren(...[...(common.length ? [{ title: '자주 쓰는 블록', blocks: common }] : []), ...groups].map((one) => group(one, opened.has(one.title))));
      return;
    }
    const found = groups.map((one) => {
      const ranked = one.blocks.map((entry) => [match(entry, words), entry]).filter(([rank]) => rank).sort((a, b) => b[0] - a[0]);
      return { title: one.title, best: ranked[0]?.[0] ?? 0, blocks: ranked.map(([, entry]) => entry) };
    }).filter((one) => one.blocks.length).sort((a, b) => b.best - a.best);
    const count = found.reduce((sum, one) => sum + one.blocks.length, 0);
    note.textContent = count ? `${count}개를 찾았습니다.` : '맞는 블록이 없습니다. 영어 이름으로도 찾아 보십시오.';
    list.replaceChildren(...found.map((one) => group(one, true, FOUND_LIMIT)));
  }

  async function read() {
    state = 'reading';
    body.replaceChildren(make('p', { className: 'weak', role: 'status' }, '블록 목록을 읽는 중입니다…'));
    try {
      const [reply] = await Promise.all([app.diagram.catalog(), symbols]);
      groups = reply.groups.map((one) => ({ title: one.title || one.name, blocks: one.blocks.map((entry) => ({ ...entry, label: entry.label ?? '', text: entry.text ?? '', model: entry.model ?? '' })) }));
      state = 'ready';
      if (!app.diagram.data) return follow();
      body.replaceChildren(search, note, list);
      draw();
    } catch (error) {
      state = 'failed';
      console.error(error);
      body.replaceChildren(make('p', { className: 'warning', role: 'alert' }, `블록 목록을 읽지 못했습니다. ${error.message}`), make('div', { className: 'row' }, make('button', { type: 'button', textContent: '다시 읽기', onclick: read })));
    }
  }

  // 1D 케이스를 처음 열 때 목록을 읽는다.
  function follow() {
    if (!app.diagram?.data) {
      if (state !== 'reading') body.replaceChildren(make('p', { className: 'weak' }, '1D 케이스를 열면 놓을 수 있는 블록이 나옵니다.'));
      return;
    }
    if (state === '') return read();
    if (state === 'ready' && search.parentElement !== body) {
      body.replaceChildren(search, note, list);
      draw();
    }
  }

  search.addEventListener('input', () => { clearTimeout(waiting); waiting = setTimeout(() => { list.scrollTop = 0; draw(); }, 120); });
  body.addEventListener('keydown', (event) => {
    const row = event.target.closest?.('.block-item');
    if (row && (event.key === 'Enter' || event.key === ' ') && !event.ctrlKey && !event.metaKey) {
      event.preventDefault();
      if (!event.repeat) add(row.entry);
    } else if ((event.key === 'ArrowDown' || event.key === 'ArrowUp') && (row || event.target === search)) {
      const rows = [...list.querySelectorAll('details[open] .block-item')], next = rows[rows.indexOf(row) + (event.key === 'ArrowDown' ? 1 : -1)];
      event.preventDefault();
      (next ?? (event.key === 'ArrowUp' ? search : row))?.focus();
    }
  });
  app.on('diagram', follow);
  follow();
}
