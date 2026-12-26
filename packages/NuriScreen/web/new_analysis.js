// 형상에서 해석 케이스를 만들고, 그 형상으로 이미 만든 해석을 연다. 조건 패널 (STEP, STL)과 CAD 모델 패널이 함께 쓴다.

import { call } from './operations.js';
import { make } from './dom.js';
import { icon } from './tool_icons.js';
import { button, weak } from './condition_cards.js';
import { analysesOf } from './analyses.js';
import { isAssemblyShape } from './conditions.js';

const stemOf = (path) => path.split('/').at(-1).replace(/\.[^.]*$/, '');

async function createCase(shape, shapePath, name, solver) {
  const plain = name.replace(/[\\/:*?"<>|\u0000-\u001f]+/g, '_').replace(/^\.+/, '_'), quoted = JSON.stringify;
  const key = shapePath.toLowerCase().endsWith('.stl') ? 'stl' : 'step';
  const text = `[case]\nname = ${quoted(name)}\nsolver = "${solver}"\n\n[geometry]\n${key} = ${quoted(shapePath)}\n${key === 'stl' ? 'stl_scale = 1.0   # STL을 mm로 썼으면 0.001\n' : ''}${analysesOf(shape)[solver].firstLines ?? ''}`;
  for (let number = 1; number < 100; number++) {
    const path = `cases/${plain}${number > 1 ? `-${number}` : ''}.toml`;
    try {
      await call('case_create', { path, text, author: 'gui' });
      return path;
    } catch (error) {
      if (error.code !== 'already_exists') throw error;
    }
  }
  throw new Error('같은 이름의 파일이 많습니다. 다른 이름을 입력하십시오.');
}

// { element, show(형상 파일의 경로) }. 형상이 바뀔 때만 새로 그려서, 적던 이름이 지워지지 않는다.
export function analysisStart(app) {
  const element = make('div', { className: 'group analysis-start' }), made = make('div', {});
  let shown = null, shownShape = null, shownSpace = null;
  const pending = new Map();
  let name, buttons, status, listRequest = 0;

  // 파일을 바꾸거나 패널이 다시 그려져도 만드는 중인 형상의 단추만 잠근다.
  function showProgress() {
    const busy = pending.has(shown);
    name.disabled = busy;
    for (const choice of buttons) choice.disabled = busy;
    status.hidden = !busy;
  }

  async function start(path, solver) {
    const { opening, target, shape } = app;
    if (pending.has(path) || target !== shape?.path) return;
    const stillHere = () => opening === app.opening && target === app.target;
    pending.set(path, name.value);
    showProgress();
    try {
      const created = await createCase(shape, path, name.value.trim() || stemOf(path), solver);
      // 새 파일은 목록에 남기되, 그 사이 사용자가 연 파일을 가리지 않는다.
      app.tell('files');
      if (stillHere()) await app.open(created);
    } catch (error) {
      if (stillHere()) app.notice(['해석을 만들지 못했습니다.', error.message, error.hint].filter(Boolean).join(' '), true);
    } finally {
      pending.delete(path);
      if (shown === path) showProgress();
    }
  }

  // 지금 형상이 쇠가 아니라 관의 속 공간인지. 끈 작업과, 돌아가서 아직 하지 않은 작업은 세지 않는다.
  const isSpace = () => Boolean(app.shape.is_model) && (app.model.read?.features ?? []).some((feature) => feature.type === 'inner_space' && feature.state === 'on');

  // 같은 형상 파일을 쓰는 케이스
  async function readMade() {
    const path = shown;
    if (!path) return;
    const request = ++listRequest;
    try {
      const { files } = await call('file_list', { kind: 'case' });
      if (path !== shown || request !== listRequest) return;
      const cases = files.filter((file) => file.shape_file === path);
      made.replaceChildren(...(cases.length ? [weak('이 형상으로 만든 해석'), make('div', { className: 'row' }, ...cases.map((file) => button(stemOf(file.path), () => app.open(file.path), { title: file.path })))] : []));
    } catch (error) {
      if (path === shown && request === listRequest) app.fail(error);
    }
  }

  function draw(previousName) {
    const isAssembly = isAssemblyShape(app.shape);
    const path = shown, stem = stemOf(path);
    name = make('input', { type: 'text', value: pending.get(path) ?? previousName ?? `${stem}_해석`, maxLength: 60, className: 'grow', 'aria-label': '해석의 이름' });
    status = make('p', { role: 'status' }, '해석 파일을 만드는 중입니다…');
    buttons = [];
    const choices = Object.entries(analysesOf(app.shape)).filter(([solver]) => !isSpace() || solver === 'flow3d').map(([solver, { title, about }]) => {
      const label = title + ' 만들기';
      const choice = make('button', { type: 'button', className: 'choice', onclick: () => start(path, solver),
        'aria-label': label, 'aria-description': about, title: about },
        icon(solver), make('strong', {}, label), make('small', { className: 'weak' }, about),
        make('span', { className: 'go', 'aria-hidden': 'true' }, '›'));
      buttons.push(choice);
      return choice;
    });
    showProgress();
    // 관 속 흐름은 쇠가 아니라 유체가 채우는 공간을 푼다.
    const pipe = isAssembly || isSpace() || !/\.(step|stp)$/i.test(path) ? [] : [weak('속이 빈 관이면 흐름을 풀기 전에 속 공간을 뽑으십시오. 통로의 끝은 스스로 찾습니다. 다른 통로를 원하면 끝 면을 먼저 고르십시오.'),
      button('속 공간 뽑기', () => app.model.createInnerSpace(path), { title: '원본은 그대로 두고, 속 공간의 CAD 모델을 옆에 만듭니다.' })];
    element.replaceChildren(weak(isSpace() ? '유체가 채우는 속 공간입니다. 흐름을 풉니다.' : isAssembly ? '부품이 여럿인 조립품입니다. 맞닿은 면은 해석을 만들면 찾습니다.' : '이 부품에서 무엇을 알고 싶은지 고르십시오.'), make('label', { className: 'row keep' }, '이름', name), status, make('div', { className: 'choices' }, ...choices), ...pipe, made);
  }

  function show(path) {
    if (path === shown && app.shape === shownShape && isSpace() === shownSpace) return;
    const isNew = path !== shown;
    [shown, shownShape, shownSpace] = [path, app.shape, isSpace()];
    if (!path) return element.replaceChildren();
    if (isNew) made.replaceChildren();
    draw(isNew ? undefined : name?.value);
    readMade();
  }

  app.on('files', readMade);
  return { element, show };
}
