// 패널 "부품": 프로젝트 폴더의 형상과 케이스를 보이고, 고른 것을 연다.

import { call } from '../operations.js';
import { facts, make, short } from '../dom.js';

export function show(body, app) {
  const opened = make('div', { hidden: true });
  const search = make('input', { type: 'search', placeholder: '이름으로 찾기', 'aria-label': '부품 찾기', className: 'grow' });
  const list = make('ul', { className: 'list' });
  const note = make('p', { className: 'weak' });
  body.append(opened, make('div', { className: 'row' }, search, make('button', { type: 'button', textContent: '새로 읽기', onclick: () => read() })), note, list);
  let waiting;

  async function read() {
    try {
      const found = await call('file_list', { search: search.value.trim() });
      const files = found.files.filter((file) => file.has_shape); // 1D 케이스에는 그릴 형상이 없다.
      note.textContent = files.length ? `${found.project} 폴더: ${files.length}개${found.total > found.files.length ? ' (파일이 많아 일부만 보임. 이름으로 찾으십시오)' : ''}`
        : 'STEP, STL, 케이스 파일이 없습니다. 프로젝트 폴더에 파일을 넣으십시오.';
      list.replaceChildren(...files.map((file) => make('li', {}, make('button', { type: 'button', title: file.path, onclick: () => app.open(file.path), 'data-path': file.path },
        make('span', {}, file.path.split('/').at(-1), make('small', { className: 'weak' }, file.path.split('/').slice(0, -1).join('/'))), make('span', { className: 'weak' }, file.kind === 'case' ? '케이스' : '형상')))));
      mark();
    } catch (error) {
      app.fail(error);
    }
  }

  function mark() {
    for (const button of list.querySelectorAll('button')) button.setAttribute('aria-pressed', String(button.dataset.path === app.shape?.path));
  }

  search.addEventListener('input', () => { clearTimeout(waiting); waiting = setTimeout(read, 200); });
  app.on('shape', () => {
    mark();
    opened.hidden = false;
    opened.replaceChildren(facts([['파일', app.shape.path], ...app.shape.shapes.flatMap((shape) => [
      [shape.name.replace(/^part /, '').replace(/^geometry$/, '') || '크기', `${shape.size_m.map((size) => short(size * 1000)).join(' × ')} mm`], ['면', `${shape.faces.length}개`]])]));
  });
  app.on('files', read);
  read();
}
