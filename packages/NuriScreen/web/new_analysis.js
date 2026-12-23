// 형상에서 해석 케이스를 만들고, 그 형상으로 이미 만든 해석을 연다. 조건 패널 (STEP, STL)과 CAD 모델 패널이 함께 쓴다.

import { call } from './operations.js';
import { make } from './dom.js';
import { button, weak } from './condition_cards.js';
import { ANALYSES } from './analyses.js';

const stemOf = (path) => path.split('/').at(-1).replace(/\.[^.]*$/, '');

async function createCase(app, shapePath, name, solver) {
  const plain = name.replace(/[\\/:*?"<>|\u0000-\u001f]+/g, '_').replace(/^\.+/, '_'), quoted = JSON.stringify;
  const key = shapePath.toLowerCase().endsWith('.stl') ? 'stl' : 'step';
  const text = `[case]\nname = ${quoted(name)}\nsolver = "${solver}"\n\n[geometry]\n${key} = ${quoted(shapePath)}\n${key === 'stl' ? 'stl_scale = 1.0   # STL을 mm로 썼으면 0.001\n' : ''}${ANALYSES[solver].firstLines ?? ''}`;
  for (let number = 1; number < 100; number++) {
    const path = `cases/${plain}${number > 1 ? `-${number}` : ''}.toml`;
    try {
      await call('case_create', { path, text, author: 'gui' });
      await app.open(path);
      app.tell('files');
      return;
    } catch (error) {
      if (error.code !== 'already_exists') return app.fail(error);
    }
  }
}

// { element, show(형상 파일의 경로) }. 형상이 바뀔 때만 새로 그려서, 적던 이름이 지워지지 않는다.
export function analysisStart(app) {
  const element = make('div', { className: 'group' }), made = make('div', {});
  let shown = null, shownShape = null, shownSpace = null;

  // 지금 형상이 쇠가 아니라 관의 속 공간인지. 끈 작업과, 돌아가서 아직 하지 않은 작업은 세지 않는다.
  const isSpace = () => Boolean(app.shape.is_model) && (app.model.read?.features ?? []).some((feature) => feature.type === 'inner_space' && feature.state === 'on');

  // 같은 형상 파일을 쓰는 케이스
  async function readMade() {
    const path = shown;
    if (!path) return;
    try {
      const { files } = await call('file_list', { kind: 'case' });
      if (path !== shown) return;
      const cases = files.filter((file) => file.shape_file === path);
      made.replaceChildren(...(cases.length ? [weak('이 형상으로 만든 해석'), make('div', { className: 'row' }, ...cases.map((file) => button(stemOf(file.path), () => app.open(file.path), { title: file.path })))] : []));
    } catch (error) {
      app.fail(error);
    }
  }

  function draw() {
    const isAssembly = app.shape.shapes.some((shape) => new Set(shape.faces.map((face) => face.solid)).size > 1);
    const path = shown, stem = stemOf(path);
    const name = make('input', { type: 'text', value: `${stem}_해석`, maxLength: 60, className: 'grow', 'aria-label': '해석의 이름' });
    const choices = Object.entries(ANALYSES).filter(([solver, analysis]) => Boolean(analysis.isAssembly) === isAssembly && (!isSpace() || solver === 'flow3d')).map(([solver, { title, about }]) => make('div', { className: 'row keep' }, make('span', { className: 'grow' }, about),
      button(`${title} 만들기`, () => createCase(app, path, name.value.trim() || stem, solver), { className: 'main' })));
    // 관 속 흐름은 쇠가 아니라 유체가 채우는 공간을 푼다.
    const pipe = isAssembly || isSpace() || !/\.(step|stp)$/i.test(path) ? [] : [weak('속이 빈 관이면 흐름을 풀기 전에 속 공간을 뽑으십시오. 통로의 끝은 스스로 찾습니다. 다른 통로를 원하면 끝 면을 먼저 고르십시오.'),
      button('속 공간 뽑기', () => app.model.createInnerSpace(path), { title: '원본은 그대로 두고, 속 공간의 CAD 모델을 옆에 만듭니다.' })];
    element.replaceChildren(weak(isSpace() ? '유체가 채우는 속 공간입니다. 흐름을 풉니다.' : isAssembly ? '부품이 여럿인 조립품입니다. 맞닿은 면은 해석을 만들면 찾습니다.' : '이 부품에서 무엇을 알고 싶은지 고르십시오.'), make('label', { className: 'row keep' }, '이름', name), ...choices, ...pipe, made);
  }

  function show(path) {
    if (path === shown && app.shape === shownShape && isSpace() === shownSpace) return;
    const isNew = path !== shown;
    [shown, shownShape, shownSpace] = [path, app.shape, isSpace()];
    if (!path) return element.replaceChildren();
    if (isNew) made.replaceChildren();
    draw();
    readMade();
  }

  app.on('files', readMade);
  return { element, show };
}
