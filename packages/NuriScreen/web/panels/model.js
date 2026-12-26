// 패널 "CAD 모델": 치수를 고치고, 작업의 차례를 보고, 작업을 더하거나 지운다. 작업 하나의 칸은 panels/feature.js에 있다.

import { facts, make, short } from '../dom.js';
import { errorTexts } from '../built_file.js';
import { analysisStart } from '../new_analysis.js';

export const TYPE_TEXTS = { sketch: '스케치', import: 'STEP 가져오기', extrude: '돌출', revolve: '회전', loft: '스케치 잇기', sweep: '길 따라 밀기', hole: '구멍', fillet: '둥글기', chamfer: '모따기', shell: '껍질', draft: '빼기 기울기', text: '글자', plane: '기준 평면', pattern: '되풀이', mirror: '거울', split: '자르기', remove: '면 지우기', inner_space: '속 공간 뽑기' };
const button = (text, onclick, settings = {}) => make('button', { type: 'button', textContent: text, onclick, ...settings });
const group = (title, ...children) => make('div', { className: 'group' }, make('h3', {}, title), ...children);

// 면을 골랐을 때 그 면에 바로 할 수 있는 작업. 값은 작업 칸의 처음 값이다.
function actionsOn(names, isFlat) {
  if (names.length === 1) {
    const [face] = names;
    const drawings = [['이 면에 스케치', 'sketch', { face }], ['구멍', 'hole', { face }], ['살 더하기', 'extrude', { face, operation: 'add' }], ['파내기', 'extrude', { face, operation: 'cut' }],
      ['면 그대로 밀기', 'extrude', { outline: face }], ['글자', 'text', { face }]];
    return [...(isFlat ? drawings : []), ['둘레 둥글기', 'fillet', { around: [face] }], ['둘레 모따기', 'chamfer', { around: [face] }], ['이 면을 열어 껍질', 'shell', { open: [face] }], ['빼기 기울기', 'draft', { faces: names }], ['면 지우기', 'remove', { faces: names }]];
  }
  if (names.length === 2) return [['사이 모서리 둥글기', 'fillet', { between: [names] }], ['사이 모서리 모따기', 'chamfer', { between: [names] }], ['이 면들을 열어 껍질', 'shell', { open: names }], ['면 지우기', 'remove', { faces: names }]];
  return names.length ? [['둘레 둥글기', 'fillet', { around: names }], ['이 면들을 열어 껍질', 'shell', { open: names }], ['면 지우기', 'remove', { faces: names }]] : [];
}

export function show(body, app) {
  const model = app.model;
  const state = make('div', { className: 'group state' }), parameters = make('div', { className: 'group' }), features = make('ol', { className: 'list' });
  const onFaces = make('div', { className: 'group' });
  const start = analysisStart(app), analyses = make('div', { className: 'group' }, make('h3', {}, '해석하기'), start.element);
  const toAnalyses = button('해석하기', () => analyses.scrollIntoView({ block: 'nearest' }), { title: '이 형상으로 해석을 만들거나 엽니다' }); // 패널이 길어서 바로 내려간다.
  const automatic = make('input', { type: 'checkbox', id: 'builds-itself', checked: true, onchange: () => { model.buildsItself = automatic.checked; if (automatic.checked && model.read?.step.state !== 'current') model.build(); } });
  const name = make('input', { type: 'text', placeholder: '이름 (영문)', className: 'grow', 'aria-label': '새 치수의 이름', required: true, maxLength: 60 });
  const value = make('input', { type: 'text', placeholder: '10 mm', className: 'grow', 'aria-label': '새 치수의 값', required: true });
  const add = make('form', { className: 'row tight', onsubmit: async (event) => {
    event.preventDefault();
    if (name.value.trim() in model.parameters) return app.notice(`${name.value.trim()}은(는) 이미 있는 치수입니다.`, true);
    if (await model.setParameter(name.value.trim(), value.value.trim())) name.value = value.value = '';
  } }, name, value, make('button', { type: 'submit' }, '더하기'));
  const addable = Object.entries(TYPE_TEXTS).filter(([type]) => !['import', 'sketch', 'extrude', 'revolve'].includes(type)); // 가져오기는 첫 작업으로만 쓴다. 나머지 셋은 단추가 따로 있다.
  const types = make('select', { 'aria-label': '더할 작업', className: 'grow' }, ...addable.map(([type, text]) => make('option', { value: type }, text)));
  const undo = button('되돌리기', () => model.undo(), { title: 'Ctrl+Z' });
  const redo = button('다시 하기', () => model.redo(), { title: 'Ctrl+Y' });
  const build = button('다시 만들기', () => model.build());
  const removeLast = button('마지막 작업 지우기', () => model.features.length && askThenRemove(model.features.at(-1).id, removeLast));
  const question = make('div', { className: 'card question', role: 'alertdialog', hidden: true,
    'aria-labelledby': 'model-question-title', 'aria-describedby': 'model-question-users' });

  // 그려 둔 스케치로 3D를 만든다. 고른 스케치, 없으면 아직 쓰지 않은 마지막 스케치를 쓴다.
  function makeSolid(type) {
    const used = new Set(model.features.map((feature) => feature.profile));
    const sketches = model.features.filter((feature) => feature.type === 'sketch').map((feature) => feature.id);
    const chosen = sketches.includes(model.feature?.id) ? model.feature.id : sketches.filter((id) => !used.has(id)).at(-1) ?? sketches.at(-1);
    if (chosen) return model.useSketch(type, chosen);
    app.notice('먼저 스케치를 그리십시오. 그린 뒤에 돌출이나 회전을 누릅니다.');
    app.guide.startSketch();
  }
  body.append(state, make('div', { className: 'row' }, undo, redo, toAnalyses),
    group('만들기', make('div', { className: 'row' }, button('스케치', () => app.guide.startSketch(), { className: 'main' }), button('돌출', () => makeSolid('extrude')), button('회전', () => makeSolid('revolve'))),
      make('div', { className: 'row tight' }, types, button('작업 더하기', () => model.startFeature(types.value)))),
    group('작업 이력 (위에서 아래로 만듭니다)', question, features, make('div', { className: 'row' }, removeLast)), onFaces, group('치수', parameters, add),
    make('div', { className: 'row' }, build, make('span', { className: 'row' }, automatic, make('label', { htmlFor: 'builds-itself' }, '고치면 바로 만들기'))), analyses);

  function drawState() {
    const { built, problem, building, read } = model;
    const lines = [];
    if (building) lines.push(make('p', { role: 'status' }, '형상을 만드는 중입니다…'));
    else if (problem) {
      const { text, detail } = errorTexts(problem);
      lines.push(make('p', { className: 'warning', role: 'alert' }, text), detail ? make('details', { className: 'weak' }, make('summary', {}, '자세히'), detail) : null,
        make('p', { className: 'weak' }, '3D에는 앞에 만든 형상이 보입니다.'));
    }
    else if (read && !model.features.length) lines.push(make('p', {}, '빈 모델입니다. 3D에서 평면을 눌러 스케치부터 그리십시오.'));
    else if (read && read.check.ok && !read.has_shape) lines.push(make('p', {}, '아직 입체가 없습니다. 스케치를 고르고 "돌출"이나 "회전"을 누르십시오.'));
    else if (read?.step.state === 'old') lines.push(make('p', { className: 'weak' }, 'STEP이 모델 파일보다 오래되었습니다. "다시 만들기"를 누르십시오.'));
    if (built && !problem) {
      lines.push(facts([['부피', `${short(built.volume_mm3, 6)} mm³`], ['크기', `${built.size_mm.map((size) => short(size)).join(' × ')} mm`]]));
      if (built.warnings.length) lines.push(make('p', { className: 'warning' }, '형상이 서로 떨어진 여러 덩어리입니다.'));
    }
    state.replaceChildren(...lines.filter(Boolean));
    state.hidden = !lines.length;
    build.disabled = building || !read?.has_shape;
    undo.disabled = !read?.can_undo;
    redo.disabled = !read?.can_redo;
  }

  function drawParameters() {
    const values = new Map((model.read?.parameters ?? []).map((entry) => [entry.name, entry]));
    parameters.replaceChildren(...Object.entries(model.parameters).map(([name, text]) => {
      const input = make('input', { type: 'text', value: String(text), className: 'grow', 'aria-label': `치수 ${name}`, onchange: () => input.value.trim() && input.value.trim() !== String(text) && model.setParameter(name, input.value.trim()) });
      const known = values.get(name), isPlain = known && String(text).replace(/\s+/g, ' ').trim() === `${known.value} ${known.unit}`.trim();
      return make('div', { className: 'row tight' }, make('span', { className: 'grow name' }, name), input,
        known && !isPlain ? make('span', { className: 'weak' }, `= ${short(known.value)} ${known.unit}`) : null,
        button('×', () => model.removeParameter(name), { title: '지우기', 'aria-label': `치수 ${name} 지우기` }));
    }));
    if (!parameters.children.length) parameters.append(make('p', { className: 'weak' }, '아직 치수가 없습니다.'));
  }

  // 만든 STEP이 지금의 모델일 때만 해석을 만든다.
  function drawAnalyses() {
    const { step, is_model: isModel, shapes } = app.shape ?? {};
    const isReady = Boolean(isModel && shapes.length && model.read?.has_shape && model.read.step.state === 'current' && !model.building && !model.problem);
    analyses.hidden = toAnalyses.hidden = !isReady;
    if (isReady) start.show(step);
  }

  // ---- 작업 이력 ----

  const textOf = (id) => {
    const feature = model.features.find((entry) => entry.id === id);
    return `${id} (${TYPE_TEXTS[feature?.type] ?? feature?.type})`;
  };
  const usersOf = (id) => model.read?.features?.find((entry) => entry.id === id)?.used_by ?? [];
  let pending = null;
  const current = (request) => request.path === app.target && request.path === model.path && request.revision === model.read?.revision;

  // 목록은 다시 그릴 때마다 새 단추가 된다. 작업 이름과 조작이 모두 같은 단추를 찾는다.
  function restoreFocus(trigger) {
    if (trigger === removeLast) return removeLast.focus();
    const label = trigger.getAttribute('aria-label');
    const replacement = [...features.querySelectorAll('[aria-label]')].find((node) => node.getAttribute('aria-label') === label);
    replacement?.focus();
  }

  function dismiss() {
    pending = null;
    question.hidden = true;
    question.replaceChildren();
  }

  function finish(request, action) {
    // 파일을 읽는 중이거나 다른 질문으로 바뀐 뒤에는 이전 단추의 응답을 쓰지 않는다.
    if (request !== pending) return;
    dismiss();
    drawFeatures();
    if (!current(request)) return;
    if (action) action();
    else restoreFocus(request.trigger);
  }

  question.addEventListener('keydown', (event) => {
    if (event.key !== 'Escape' || !pending) return;
    event.preventDefault();
    event.stopPropagation();
    finish(pending);
  });

  // 기대는 작업이 있으면 무엇이 함께 영향을 받는지 먼저 보인다. act(withUsers)가 실제로 한다.
  function ask(trigger, text, users, together, alone, act) {
    if (!trigger.isConnected || !model.read || model.path !== app.target) return;
    if (!users.length) return act(false);
    const request = { path: model.path, revision: model.read.revision, trigger, users };
    pending = request;
    const answer = (withUsers) => () => finish(request, () => act(withUsers));
    const cancel = button('그만두기', () => finish(request));
    question.replaceChildren(make('p', { id: 'model-question-title' }, text),
      make('ul', { id: 'model-question-users', className: 'list' }, ...users.map((id) => make('li', {}, `· ${textOf(id)}`))),
      make('div', { className: 'row' }, button(together, answer(true), { className: 'main' }), button(alone, answer(false)), cancel));
    question.hidden = false;
    drawFeatures();
    question.scrollIntoView({ block: 'nearest' });
    cancel.focus();
  }

  function askThenRemove(id, trigger) {
    ask(trigger, `${textOf(id)}을(를) 지우면 이 작업도 만들 수 없습니다.`, usersOf(id), '함께 지우기', '이것만 지우기', (withUsers) => model.removeFeature(id, withUsers));
  }

  function askThenSwitch(id, off, trigger) {
    const states = new Map((model.read.features ?? []).map((entry) => [entry.id, entry.state]));
    const users = usersOf(id).filter((user) => (states.get(user) === 'off') !== off);
    if (off) ask(trigger, `${textOf(id)}을(를) 끄면 이 작업도 만들 수 없습니다.`, users, '함께 끄기', '이것만 끄기', (withUsers) => model.switchFeature(id, true, withUsers));
    else ask(trigger, `${textOf(id)}에 기대는 작업도 꺼져 있습니다.`, users, '함께 켜기', '이것만 켜기', (withUsers) => model.switchFeature(id, false, withUsers));
  }

  // 고른 작업에 할 수 있는 일
  function featureActions(feature, index) {
    const { id } = feature, list = model.features, move = (after) => () => model.moveFeature(id, after);
    return make('div', { className: 'row' },
      feature.type === 'sketch' ? button('스케치 고치기', () => model.editSketch(id)) : null,
      model.read.until === id || (!model.read.until && index === list.length - 1) ? null : button('여기까지 돌아가기', () => model.rewind(id), { title: '이 작업까지만 만든 모습을 봅니다. 뒤의 작업은 지워지지 않습니다.' }),
      button('▲', move(list[index - 2]?.id ?? ''), { disabled: index === 0, title: '위로 옮기기', 'aria-label': `작업 ${id} 위로` }),
      button('▼', move(list[index + 1]?.id ?? ''), { disabled: index === list.length - 1, title: '아래로 옮기기', 'aria-label': `작업 ${id} 아래로` }));
  }

  function drawFeatures() {
    if (pending && !current(pending)) dismiss();
    const wrong = model.problem?.where?.match(/^feature\.([^.]+)/)?.[1];
    const states = new Map((model.read?.features ?? []).map((entry) => [entry.id, entry.state]));
    features.replaceChildren(...model.features.map((feature, index) => {
      const { id } = feature, isChosen = model.feature?.id === id && !model.feature.isNew, state = states.get(id) ?? 'on';
      const isOn = make('input', { type: 'checkbox', checked: !feature.off, 'aria-label': `작업 ${id} 켜기`, title: '끄면 형상에서 빠지고 파일에는 남습니다.' });
      isOn.addEventListener('change', () => { const off = !isOn.checked; isOn.checked = !off; askThenSwitch(id, off, isOn); });
      const kind = feature.operation === 'cut' ? `${TYPE_TEXTS[feature.type]} 파내기` : TYPE_TEXTS[feature.type] ?? String(feature.type);
      return make('li', { className: `feature ${state}${pending?.users.includes(id) ? ' affected' : ''}` },
        make('div', { className: 'row tight' }, isOn,
          make('button', { type: 'button', className: 'grow', 'data-feature': id, 'aria-pressed': String(isChosen), title: feature.type === 'sketch' ? '두 번 누르면 스케치를 고칩니다.' : '', onclick: (event) => (event.detail === 2 && feature.type === 'sketch' ? model.editSketch(id) : model.chooseFeature(id)) },
            make('span', { className: id === wrong ? 'name warning' : 'name' }, `${index + 1}. ${id}${id === wrong ? ' (문제)' : ''}`),
            make('span', { className: 'weak' }, kind)),
          button('×', (event) => askThenRemove(id, event.currentTarget), { title: '지우기', 'aria-label': `작업 ${id} 지우기` })),
        isChosen ? featureActions(feature, index) : null);
    }));
    removeLast.hidden = !model.features.length;
    const until = model.read?.until;
    if (until) {
      features.querySelector(`[data-feature="${until}"]`)?.closest('.feature').after(make('li', { className: 'here' },
        make('p', {}, '여기까지 만든 모습입니다. 아래의 작업은 지워지지 않았습니다. 새 작업은 이 자리에 들어갑니다.'),
        make('div', { className: 'row' }, button('끝까지 다시 만들기', () => model.rewind(''), { className: 'main' }))));
    }
  }

  // 3D에서 면을 고르면 할 일이 보이는 자리로 내린다. 목록에서 작업을 골랐을 때는 목록을 그대로 둔다.
  function showActions() {
    drawActions();
    if (onFaces.hidden || model.selectedNames().every((name) => name.startsWith(`${model.feature?.id}.`))) return;
    const below = onFaces.getBoundingClientRect().bottom - body.getBoundingClientRect().bottom;
    if (below > 0) body.scrollTop += below;
  }

  function drawActions() {
    const names = model.path ? model.selectedNames() : [];
    onFaces.hidden = !names.length;
    onFaces.replaceChildren(make('h3', {}, names.length === 1 ? `면 ${names[0]}에` : `고른 면 ${names.length}개에`),
      make('div', { className: 'row' }, ...actionsOn(names, names.length > 0 && Boolean(app.face(app.selected[0])?.normal)).map(([text, type, values]) => button(text, () => (type === 'sketch' ? app.guide.place(values) : model.startFeature(type, values))))));
  }

  // 치수 칸을 고른 동안에는 치수 칸을 다시 만들지 않는다. 고른 자리나 적던 글을 잃기 때문이다.
  let isWaiting = false;
  function draw() {
    if (!model.path) return dismiss();
    drawState();
    drawFeatures();
    drawActions();
    drawAnalyses();
    isWaiting = parameters.contains(document.activeElement) && document.activeElement.matches('input');
    if (!isWaiting) drawParameters();
  }

  parameters.addEventListener('focusout', () => { if (isWaiting) setTimeout(draw); });
  app.on('shape', drawAnalyses);
  app.on('model', draw);
  app.on('feature', drawFeatures);
  app.on('selection', showActions);
}
