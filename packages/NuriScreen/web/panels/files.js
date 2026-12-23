// 패널 "부품": 프로젝트 폴더의 형상과 케이스를 보이고, 고른 것을 연다.

import { call } from '../operations.js';
import { facts, make, short } from '../dom.js';

const KIND_TEXTS = { case: '케이스', shape: '형상', model: 'CAD 모델', assembly: '조립품', diagram: '1D 회로' };
const kindOf = (file) => (file.is_diagram ? 'diagram' : file.kind);

export function show(body, app) {
  const opened = make('div', { hidden: true });
  const search = make('input', { type: 'search', placeholder: '이름으로 찾기', 'aria-label': '부품 찾기', className: 'grow' });
  const list = make('ul', { className: 'list' });
  const note = make('p', { className: 'weak' });
  const name = make('input', { type: 'text', placeholder: '새 파일의 이름 (영문)', 'aria-label': '새 파일의 이름', className: 'grow', pattern: '[A-Za-z][A-Za-z0-9_\\-]*', required: true, maxLength: 60 });
  const create = make('form', { className: 'row new-file', onsubmit: async (event) => {
    event.preventDefault();
    const makers = { diagram: createDiagram, assembly: (text) => app.assembly.create(text), model: (text) => app.model.create(text) };
    if (await (makers[event.submitter?.value] ?? makers.model)(name.value)) { name.value = ''; read(); }
  } }, name, make('button', { type: 'submit', value: 'model' }, '새 CAD 모델'), make('button', { type: 'submit', value: 'assembly' }, '새 조립품'), make('button', { type: 'submit', value: 'diagram' }, '새 1D 회로'));
  body.append(opened, make('div', { className: 'row' }, search, make('button', { type: 'button', textContent: '새로 읽기', onclick: () => read() })), create, note, list);
  let waiting;

  async function createDiagram(text) {
    try {
      const { path } = await call('diagram_create', { path: `cases/${text}.toml`, name: text, author: 'gui' });
      await app.open(path);
      return true;
    } catch (error) {
      app.fail(error);
      return false;
    }
  }

  async function read() {
    try {
      const found = await call('file_list', { search: search.value.trim() });
      const files = found.files.filter((file) => file.has_shape || file.is_diagram);
      note.textContent = files.length ? `${found.project} 폴더: ${files.length}개${found.total > found.files.length ? ' (파일이 많아 일부만 보임. 이름으로 찾으십시오)' : ''}`
        : 'STEP, STL, 케이스, CAD 모델 파일이 없습니다. 프로젝트 폴더에 파일을 넣거나 새 CAD 모델이나 1D 회로를 만드십시오.';
      list.replaceChildren(...files.map((file) => make('li', {}, make('button', { type: 'button', title: file.path, onclick: () => app.open(file.path), 'data-path': file.path },
        make('span', {}, file.path.split('/').at(-1), make('small', { className: 'weak' }, file.path.split('/').slice(0, -1).join('/'))), make('span', { className: 'weak' }, KIND_TEXTS[kindOf(file)])))));
      mark();
    } catch (error) {
      app.fail(error);
    }
  }

  function mark() {
    for (const button of list.querySelectorAll('button')) button.setAttribute('aria-pressed', String(button.dataset.path === (app.diagram.path || app.shape?.path)));
  }

  // 연 형상이나 케이스의 STEP을 고치는 단추. STEP을 만든 CAD 모델이 옆에 있으면 그 모델을 연다.
  async function offerModel() {
    const { shape } = app, step = [shape.path, ...shape.shapes.flatMap((mesh) => mesh.files)].find((file) => /\.(step|stp)$/i.test(file));
    if (shape.is_model || shape.is_assembly || !step) return;
    const beside = step.replace(/\.[^.]*$/, '.toml');
    try {
      const { files } = await call('file_list', { search: beside });
      if (shape !== app.shape) return;
      const maker = files.find((file) => file.path === beside && ['model', 'assembly'].includes(file.kind));
      if (step.endsWith('.step') && maker) { // 모델은 늘 <이름>.step에 쓴다. 이름이 같은 .stp는 그 모델이 만든 파일이 아니다.
        opened.append(make('button', { type: 'button', textContent: `${KIND_TEXTS[maker.kind]} 고치기`, title: `${beside}을 엽니다. 형상을 고치면 이 해석에도 새 형상이 쓰입니다.`, onclick: () => app.open(beside) }));
      } else if (shape.path === step) {
        opened.append(make('button', { type: 'button', textContent: '이 부품 고치기', title: '원본은 그대로 두고, 고치는 CAD 모델을 옆에 만듭니다.', onclick: () => app.model.createFrom(step) }));
      }
    } catch (error) {
      app.fail(error);
    }
  }

  search.addEventListener('input', () => { clearTimeout(waiting); waiting = setTimeout(read, 200); });
  app.on('shape', () => {
    mark();
    opened.hidden = false;
    opened.replaceChildren(facts([['파일', app.shape.path], ...app.shape.shapes.flatMap((shape) => [
      [shape.name.replace(/^part /, '').replace(/^geometry$/, '') || '크기', `${shape.size_m.map((size) => short(size * 1000)).join(' × ')} mm`], ['면', `${shape.faces.length}개`]])]));
    offerModel();
  });
  app.on('diagram', () => {
    if (app.diagram.data) opened.hidden = true;
    mark();
  });
  app.on('files', read);
  read();
}
