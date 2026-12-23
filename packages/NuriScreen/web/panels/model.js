// 패널 "CAD 모델": 치수를 고치고, 작업의 차례를 보고, 작업을 더하거나 지운다. 작업 하나의 칸은 panels/feature.js에 있다.

import { facts, make, short } from '../dom.js';
import { errorTexts } from '../model.js';

export const TYPE_TEXTS = { import: 'STEP 가져오기', extrude: '돌출', revolve: '회전', hole: '구멍', fillet: '둥글기', chamfer: '모따기', shell: '껍질', pattern: '되풀이', mirror: '거울', remove: '면 지우기' };
const button = (text, onclick, settings = {}) => make('button', { type: 'button', textContent: text, onclick, ...settings });
const group = (title, ...children) => make('div', { className: 'group' }, make('h3', {}, title), ...children);

// 면을 골랐을 때 그 면에 바로 할 수 있는 작업. 값은 작업 칸의 처음 값이다.
function actionsOn(names) {
  if (names.length === 1) {
    const [face] = names;
    return [['구멍', 'hole', { face }], ['살 더하기', 'extrude', { face, operation: 'add' }], ['파내기', 'extrude', { face, operation: 'cut' }],
      ['둘레 둥글기', 'fillet', { around: [face] }], ['둘레 모따기', 'chamfer', { around: [face] }], ['이 면을 열어 껍질', 'shell', { open: [face] }], ['면 지우기', 'remove', { faces: names }]];
  }
  if (names.length === 2) return [['사이 모서리 둥글기', 'fillet', { between: [names] }], ['사이 모서리 모따기', 'chamfer', { between: [names] }], ['이 면들을 열어 껍질', 'shell', { open: names }], ['면 지우기', 'remove', { faces: names }]];
  return names.length ? [['둘레 둥글기', 'fillet', { around: names }], ['이 면들을 열어 껍질', 'shell', { open: names }], ['면 지우기', 'remove', { faces: names }]] : [];
}

export function show(body, app) {
  const model = app.model;
  const state = make('div', { className: 'group state' }), parameters = make('div', { className: 'group' }), features = make('ol', { className: 'list' });
  const onFaces = make('div', { className: 'group' });
  const automatic = make('input', { type: 'checkbox', id: 'builds-itself', checked: true, onchange: () => { model.buildsItself = automatic.checked; if (automatic.checked && model.read?.step.state !== 'current') model.build(); } });
  const name = make('input', { type: 'text', placeholder: '이름 (영문)', className: 'grow', 'aria-label': '새 치수의 이름', required: true, maxLength: 60 });
  const value = make('input', { type: 'text', placeholder: '10 mm', className: 'grow', 'aria-label': '새 치수의 값', required: true });
  const add = make('form', { className: 'row tight', onsubmit: async (event) => {
    event.preventDefault();
    if (name.value.trim() in model.parameters) return app.notice(`${name.value.trim()}은(는) 이미 있는 치수입니다.`, true);
    if (await model.setParameter(name.value.trim(), value.value.trim())) name.value = value.value = '';
  } }, name, value, make('button', { type: 'submit' }, '더하기'));
  const addable = Object.entries(TYPE_TEXTS).filter(([type]) => type !== 'import'); // 가져오기는 첫 작업으로만 쓴다.
  const types = make('select', { 'aria-label': '더할 작업', className: 'grow' }, ...addable.map(([type, text]) => make('option', { value: type }, text)));
  const undo = button('되돌리기', () => model.undo()), build = button('다시 만들기', () => model.build());
  body.append(state, make('div', { className: 'row' }, undo, build, make('span', { className: 'row' }, automatic, make('label', { htmlFor: 'builds-itself' }, '고치면 바로 만들기'))),
    onFaces, group('치수', parameters, add), group('작업 (위에서 아래로 만듭니다)', features, make('div', { className: 'row tight' }, types, button('작업 더하기', () => model.startFeature(types.value)))));

  function drawState() {
    const { built, problem, building, read } = model;
    const lines = [];
    if (building) lines.push(make('p', { role: 'status' }, '형상을 만드는 중입니다…'));
    else if (problem) {
      const { text, detail } = errorTexts(problem);
      lines.push(make('p', { className: 'warning', role: 'alert' }, text), detail ? make('details', { className: 'weak' }, make('summary', {}, '자세히'), detail) : null,
        make('p', { className: 'weak' }, '3D에는 앞에 만든 형상이 보입니다.'));
    }
    else if (read?.step.state === 'old') lines.push(make('p', { className: 'weak' }, 'STEP이 모델 파일보다 오래되었습니다. "다시 만들기"를 누르십시오.'));
    if (built && !problem) {
      lines.push(facts([['부피', `${short(built.volume_mm3, 6)} mm³`], ['크기', `${built.size_mm.map((size) => short(size)).join(' × ')} mm`]]));
      if (built.warnings.length) lines.push(make('p', { className: 'warning' }, '형상이 서로 떨어진 여러 덩어리입니다.'));
    }
    state.replaceChildren(...lines.filter(Boolean));
    state.hidden = !lines.length;
    build.disabled = building;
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

  function drawFeatures() {
    const wrong = model.problem?.where?.match(/^feature\.([^.]+)/)?.[1];
    features.replaceChildren(...model.features.map((feature, index) => make('li', { className: 'row tight' },
      make('button', { type: 'button', className: 'grow', 'data-feature': feature.id, 'aria-pressed': String(model.feature?.id === feature.id && !model.feature.isNew), onclick: () => model.chooseFeature(feature.id) },
        make('span', { className: feature.id === wrong ? 'warning' : '' }, `${index + 1}. ${feature.id}${feature.id === wrong ? ' (문제)' : ''}`),
        make('span', { className: 'weak' }, feature.operation === 'cut' ? `${TYPE_TEXTS[feature.type]} 파내기` : TYPE_TEXTS[feature.type] ?? String(feature.type))),
      button('×', () => model.removeFeature(feature.id), { title: '지우기', 'aria-label': `작업 ${feature.id} 지우기` }))));
  }

  function drawActions() {
    const names = model.path ? model.selectedNames() : [];
    onFaces.hidden = !names.length;
    onFaces.replaceChildren(make('h3', {}, names.length === 1 ? `면 ${names[0]}에` : `고른 면 ${names.length}개에`),
      make('div', { className: 'row' }, ...actionsOn(names).map(([text, type, values]) => button(text, () => model.startFeature(type, values)))));
  }

  // 다른 칸을 적는 동안에는 치수 칸을 다시 만들지 않는다. 적던 글이 지워지기 때문이다.
  let isWaiting = false;
  function draw() {
    if (!model.path) return;
    drawState();
    drawFeatures();
    drawActions();
    isWaiting = parameters.contains(document.activeElement) && document.activeElement.value !== document.activeElement.defaultValue;
    if (!isWaiting) drawParameters();
  }

  parameters.addEventListener('focusout', () => { if (isWaiting) setTimeout(draw); });
  app.on('model', draw);
  app.on('feature', drawFeatures);
  app.on('selection', drawActions);
}
