// 패널 "면 목록": 모든 면을 보이고, 누르면 3D에서도 고른다.

import { make } from '../dom.js';
import { areaText, kindText } from '../face_text.js';

const MANY_ROWS = 500;

export function show(body, app) {
  const search = make('input', { type: 'search', placeholder: '번호, 이름, 종류로 찾기', 'aria-label': '면 찾기' });
  const list = make('ul', { className: 'list' });
  const note = make('p', { className: 'weak', textContent: '부품을 열면 면이 여기에 나옵니다.' });
  body.append(search, note, list);
  let rows = new Map();

  function draw() {
    const wanted = search.value.trim().toLowerCase();
    const faces = (app.shape?.shapes ?? []).flatMap((shape, index) => shape.faces.map((face) => ({ face, shape, place: { shape: index, number: face.number } })))
      .filter(({ face, shape }) => `${face.number} ${face.name} ${kindText(face)} ${shape.name}`.toLowerCase().includes(wanted));
    const several = (app.shape?.shapes.length ?? 0) > 1;
    rows = new Map();
    list.replaceChildren(...faces.slice(0, MANY_ROWS).map(({ face, shape, place }) => {
      const title = [several ? shape.name.replace(/^part /, '') : '', face.name ? `${face.number} ${face.name}` : `면 ${face.number}`].filter(Boolean).join(' · ');
      const button = make('button', { type: 'button', onclick: (event) => app.toggleFace(place, event.shiftKey || event.ctrlKey || event.metaKey || app.addsFaces) },
        make('span', {}, `${title} · ${kindText(face)}`), make('span', { className: 'weak' }, areaText(face)));
      button.addEventListener('pointerenter', () => app.view.setHover(place));
      button.addEventListener('pointerleave', () => app.view.setHover(null));
      rows.set(`${place.shape}:${place.number}`, button);
      return make('li', {}, button);
    }));
    note.textContent = faces.length > MANY_ROWS ? `면 ${faces.length}개 가운데 ${MANY_ROWS}개만 보입니다. 찾기를 쓰십시오.` : '';
    note.hidden = !note.textContent;
    mark();
  }

  function mark() {
    const keys = new Set(app.selected.map((face) => `${face.shape}:${face.number}`));
    for (const [key, button] of rows) button.setAttribute('aria-pressed', String(keys.has(key)));
    const last = app.selected.at(-1);
    const row = last && rows.get(`${last.shape}:${last.number}`);
    // 패널 안에서만 움직인다. scrollIntoView는 휴대폰에서 화면 전체를 움직인다.
    if (row && !row.matches(':hover')) {
      const [box, seen] = [row.getBoundingClientRect(), body.getBoundingClientRect()];
      if (box.top < seen.top || box.bottom > seen.bottom) body.scrollTop += box.top - seen.top - seen.height / 2;
    }
  }

  search.addEventListener('input', draw);
  app.on('shape', draw);
  app.on('selection', mark);
}
