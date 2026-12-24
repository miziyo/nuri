// 패널 "작업 고치기": 작업 하나의 칸. 칸의 목록과 설명은 조작 feature_describe에서 온다.

import { call } from '../operations.js';
import { make } from '../dom.js';
import { dot, faceFrame, placeFrame } from '../face_frame.js';
import { TYPE_TEXTS } from './model.js';

const KEY_TEXTS = {
  operation: '하는 일', plane: '평면', offset: '평면에서 띄운 거리', face: '면', lines: '선', rectangle: '사각형', circle: '원', ellipse: '타원', sketch: '스케치', distance: '길이', direction: '방향',
  profile: '그려 둔 스케치', profiles: '이을 스케치 (둘 이상)', axis: '회전축', axis_at: '회전축의 자리', angle: '각도 (도)', features: '작업', count: '개수', move: '이동 (x, y, z)', center: '회전축이 지나는 점', open: '열어 둘 면', openings: '통로의 끝 면 (비우면 스스로 찾음)', thickness: '두께',
  points: '평면이 지나는 세 점 (x, y, z)', at: '구멍의 중심', inset: '테두리에서 들어온 거리', diameter: '지름', depth: '깊이', counterbore: '볼트 머리 자리의 지름', counterbore_depth: '볼트 머리 자리의 깊이', countersink: '접시머리 자리의 지름', countersink_angle: '접시머리의 각 (도)', between: '두 면 사이의 모서리', around: '면 둘레의 모서리', radius: '반지름',
  step: 'STEP 파일', faces: '면',
  outline: '테두리를 쓸 면', twist: '비트는 각 (도)', twist_at: '비트는 축의 자리', smooth: '매끈하게 잇기', path: '길을 그린 스케치', helix: '감아 올라가는 길', from: '크기가 그대로인 면', through: '축이 지나는 점 (x, y, z)',
  text: '글자', size: '글자의 크기', turn: '글자를 돌리는 각 (도)', font: '글꼴', bold: '굵게', side: '벽을 두는 쪽', corners: '벌어지는 모서리',
  until: '이 면까지', widen: '바깥으로 띄우는 거리 (음수는 안으로)', band: '테두리를 따라 도는 띠의 폭 (음수는 바깥쪽)', widen_corners: '띄운 모퉁이', keep: '남길 쪽',
};
const CHOICE_TEXTS = {
  add: '살 더하기', cut: '파내기', positive: '+ 방향', negative: '− 방향', both: '양쪽', outward: '바깥으로', inward: '안으로',
  through: '끝까지', next: '다음 면까지', common: '겹친 곳만 남기기', inside: '안쪽', outside: '바깥쪽', sharp: '뾰족하게', round: '둥글게', across: '스케치의 가로', up: '스케치의 세로',
  xy: 'xy (위에서 봄)', xz: 'xz (앞에서 봄)', yz: 'yz (옆에서 봄)', x: 'x축', y: 'y축', z: 'z축',
};
// 함께 쓸 수 없는 키. 하나를 고르면 그 칸만 보인다.
const SHAPES = { rectangle: ['rectangle'], circle: ['circle'], ellipse: ['ellipse'], lines: ['lines'], sketch: ['sketch'] };
const PROFILE = ['윤곽', { profile: ['profile'], ...SHAPES }];
const FACE_PROFILE = ['윤곽', { ...PROFILE[1], outline: ['outline'] }];
const DRAWN = ['profile', 'outline']; // 평면이 이미 정해져 있는 윤곽
const PLACE_KEYS = ['plane', 'offset', 'face']; // 그려 둔 스케치를 쓰면 평면은 그 스케치에 있다.
const PLACE = ['그릴 자리', { plane: ['plane', 'offset'], face: ['face'] }];
const EITHER = {
  sketch: [PLACE, ['윤곽', { sketch: ['sketch'], ...SHAPES }]],
  plane: [['처음 평면', { plane: ['plane'], face: ['face'], points: ['points'] }]],
  extrude: [FACE_PROFILE, PLACE, ['미는 데까지', { distance: ['distance'], until: ['until'] }]],
  hole: [['구멍의 자리', { at: ['at'], inset: ['inset'] }]],
  split: [['자르는 평면', PLACE[1]]],
  sweep: [['길', { path: ['path'], helix: ['helix'] }]],
  text: [PLACE],
  mirror: [['거울', PLACE[1]]],
  revolve: [PROFILE],
  pattern: [['반복', { move: ['move'], axis: ['axis', 'center', 'angle'] }]],
};
const EITHER_TEXTS = { outline: '면의 테두리 그대로', path: '그려 둔 스케치', helix: '나선', plane: '평면', face: '면 위', rectangle: '사각형', circle: '원', ellipse: '타원', lines: '선', sketch: '이 작업 안의 스케치', profile: '그려 둔 스케치', move: '곧게', axis: '축 둘레로', distance: '길이나 다음 면', until: '고른 면까지', at: '중심을 적기', inset: '면의 모퉁이마다', points: '세 점을 지나게' };
const DEFAULTS = {
  sketch: { plane: 'xy' },
  extrude: { plane: 'xy', rectangle: { corner: ['0', '0'], size: ['20 mm', '20 mm'] }, distance: '10 mm' },
  revolve: { plane: 'xz', axis: 'z', rectangle: { corner: ['10 mm', '0'], size: ['10 mm', '10 mm'] } },
  hole: { diameter: '5 mm' }, fillet: { radius: '2 mm' }, chamfer: { distance: '1 mm' }, shell: { thickness: '2 mm' }, pattern: { count: '2', axis: 'z' }, mirror: { plane: 'yz' },
  split: { plane: 'xy' }, plane: { plane: 'xy', axis: 'y', angle: '30' }, draft: { angle: '3' }, text: { plane: 'xy', at: ['0', '0'], size: '10 mm', depth: '1 mm' },
};

const button = (text, onclick, settings = {}) => make('button', { type: 'button', textContent: text, onclick, ...settings });
const textBox = (value, label, placeholder = '') => make('input', { type: 'text', value: value === undefined ? '' : String(value), 'aria-label': label, placeholder, className: 'grow' });
const written = (input) => input.value.trim() || undefined;
const EVERY = '간격'; // 꺾이는 자리를 간격으로 적을 때 앞에 쓰는 말
const isEmpty = (value) => value === undefined || (Array.isArray(value) && !value.length);

// 고르지 않았을 때의 글: 기본값이 정해져 있으면 그 값을 보인다.
const autoText = (key) => {
  const value = key.default.replaceAll('"', '');
  if (!value) return '고르지 않음';
  return key.choices.includes(value) ? `기본 (${CHOICE_TEXTS[value] ?? value})` : '자동';
};

// 면 위의 좌표로 적은 가운데 점 (mm)
function faceCenter(app, name) {
  const face = app.shape?.shapes[0]?.faces.find((entry) => entry.name === name);
  if (!face?.normal) return ['0', '0'];
  const { across, up } = faceFrame(face.normal);
  return [across, up].map((way) => `${Number((dot(face.center_m, way) * 1000).toFixed(3))} mm`);
}

// 이 작업보다 앞에 있는 작업
function earlier(app, id) {
  const list = app.model.features, end = list.findIndex((feature) => feature.id === id);
  return list.slice(0, end < 0 ? list.length : end);
}

const sketchNames = (app, id) => earlier(app, id).filter((feature) => feature.type === 'sketch').map((feature) => feature.id);
const nameList = (names, value, label) => make('select', { 'aria-label': label, className: 'grow' }, ...names.map((name) => make('option', { value: name, selected: name === value }, name)));

// 값의 꼴 (FeatureKey의 kind)마다 칸을 만든다. 돌려주는 것은 { element, read }이고, read는 적힌 값이나 undefined다.
const FIELDS = {
  length: (value, label, { key }) => { const input = textBox(value, label, key.default || '10 mm'); return { element: input, read: () => written(input) }; },
  file: (value, label) => {
    const input = textBox(value, label, '부품.step');
    return { element: input, read: () => written(input) };
  },
  sketch_id: (value, label, { app, id }) => {
    const names = sketchNames(app, id);
    if (value && !names.includes(value)) names.push(value);
    const input = nameList(names, value, label);
    const edit = button('스케치 고치기', () => input.value && app.model.editSketch(input.value));
    return { element: make('div', { className: 'row tight' }, input, edit), read: () => input.value || undefined };
  },
  sketch_ids: (value, label, { app, id }) => {
    const names = sketchNames(app, id);
    // 새 작업에는 마지막에 그린 두 스케치를 넣는다.
    return table(value ?? names.slice(-2), (chosen, index) => {
      const input = nameList(names, chosen, `${label} ${index + 1}`);
      return { element: input, read: () => input.value || undefined };
    }, () => names.at(-1), '스케치 더하기');
  },
  flag: (value, label) => {
    const input = make('input', { type: 'checkbox', checked: value === true, 'aria-label': label });
    return { element: input, read: () => input.checked || undefined };
  },
  text: (value, label, { key }) => { const input = textBox(value, label, key.default.replaceAll('"', '')); return { element: input, read: () => written(input) }; },
  helix: (value, label) => {
    const box = (name, start, placeholder) => { const input = textBox(value?.[name] ?? start, `${label} ${name}`, placeholder); return { element: input, read: () => written(input) }; };
    const axis = nameList(['z', 'y', 'x'], value?.axis, `${label} axis`), left = make('input', { type: 'checkbox', checked: value?.left === true, 'aria-label': `${label} left` });
    return parts([['반지름', 'radius', box('radius', '10 mm')], ['한 바퀴에 오르는 길이', 'pitch', box('pitch', '5 mm')], ['전체 높이', 'height', box('height', '20 mm')],
      ['축', 'axis', { element: axis, read: () => (axis.value === 'z' && !value?.axis ? undefined : axis.value) }], ['축의 자리', 'center', numbers(value?.center, `${label} center`, ['가로', '세로'])], ['시작 높이', 'start', box('start', undefined, '0')], ['시작 각 (도)', 'from', box('from', undefined, '0')],
      ['왼쪽으로 감기', 'left', { element: left, read: () => left.checked || undefined }]]);
  },
  number: (value, label, { key }) => { const input = textBox(value, label, key.default); return { element: input, read: () => written(input) }; },
  depth: (value, label, { key }) => {
    // 길이 대신 쓸 수 있는 낱말마다 확인란을 하나 둔다. 하나를 켜면 나머지는 꺼진다.
    const input = textBox(key.choices.includes(value) ? '' : value, label, '10 mm');
    const boxes = key.choices.map((word) => [word, make('input', { type: 'checkbox', checked: value === word, 'aria-label': `${label} ${CHOICE_TEXTS[word]}`, onchange: (event) => {
      for (const [, box] of boxes) if (box !== event.target) box.checked = false;
      input.disabled = event.target.checked;
    } })]);
    input.disabled = key.choices.includes(value);
    return { element: make('div', { className: 'row tight' }, input, ...boxes.map(([word, box]) => make('label', { className: 'row tight' }, box, CHOICE_TEXTS[word]))),
      read: () => boxes.find(([, box]) => box.checked)?.[0] ?? written(input) };
  },
  choice: (value, label, { key }) => {
    const input = make('select', { 'aria-label': label, className: 'grow' }, ...(key.required ? [] : [make('option', { value: '' }, autoText(key))]),
      ...key.choices.map((choice) => make('option', { value: choice, selected: choice === value }, CHOICE_TEXTS[choice] ?? choice)));
    return { element: input, read: () => input.value || undefined };
  },
  face: (value, label, { app, key, id }) => {
    const input = textBox(value, label, '면 이름');
    // 기준 평면의 이름은 3D에서 고를 수 없으므로 목록으로 보인다.
    const planes = make('datalist', { id: `planes-${key.name}` }, ...earlier(app, id).filter((feature) => feature.type === 'plane').map((feature) => make('option', { value: feature.id })));
    input.setAttribute('list', planes.id);
    return { element: make('div', { className: 'row tight' }, input, planes, button('고른 면', () => withSelected(app, 1, ([name]) => { input.value = name; input.dispatchEvent(new Event('change', { bubbles: true })); }))), read: () => written(input) };
  },
  faces: (value, label, { app }) => rows(value ?? [], (name) => name, '고른 면 더하기', (add, now) => withSelected(app, 0, (names) => names.filter((name) => !now().includes(name)).forEach(add)), label),
  face_pairs: (value, label, { app }) => rows(value ?? [], (pair) => pair.join(' · '), '고른 두 면 더하기', (add) => withSelected(app, 2, add), label),
  features: (value, label, { app, id }) => {
    const chosen = new Set(value ?? []);
    const copyable = earlier(app, id).filter((feature) => ['extrude', 'revolve', 'loft', 'sweep', 'hole', 'text', 'pattern', 'fillet', 'chamfer'].includes(feature.type) || (feature.type === 'mirror' && feature.features));
    const boxes = copyable.map((feature) => [feature.id, make('input', { type: 'checkbox', checked: chosen.has(feature.id), 'aria-label': `${label} ${feature.id}` })]);
    return { element: make('div', { className: 'row' }, ...boxes.map(([name, box]) => make('label', { className: 'row tight' }, box, name))), read: () => boxes.filter(([, box]) => box.checked).map(([name]) => name) };
  },
  point: (value, label) => numbers(value, label, ['가로', '세로']),
  move: (value, label) => numbers(value, label, ['x', 'y', 'z']),
  space_points: (value, label) => {
    const fields = [0, 1, 2].map((index) => numbers(value?.[index], `${label} ${index + 1}`, ['x', 'y', 'z']));
    const read = () => { const points = fields.map((field) => field.read()); return points.some(Boolean) ? points.map((point) => point ?? ['0', '0', '0']) : undefined; };
    return { element: make('div', { className: 'group' }, ...fields.map((field) => field.element)), read };
  },
  points: (value, label, { app, faceNow }) => table(value ?? [faceCenter(app, faceNow())], (point) => numbers(point, label, ['가로', '세로']), () => faceCenter(app, faceNow()), '중심 더하기'),
  rectangle: (value, label) => parts([['모퉁이', 'corner', numbers(value?.corner ?? ['0', '0'], `${label} 모퉁이`, ['가로', '세로'])], ['크기', 'size', numbers(value?.size ?? ['20 mm', '20 mm'], `${label} 크기`, ['가로', '세로'])]]),
  ellipse: (value, label, { app, faceNow }) => parts([['중심', 'center', numbers(value?.center ?? faceCenter(app, faceNow()), `${label} 중심`, ['가로', '세로'])], ['전체 크기', 'size', numbers(value?.size ?? ['20 mm', '10 mm'], `${label} 크기`, ['가로', '세로'])]]),
  circle: (value, label, { app, faceNow }) => {
    const diameter = textBox(value?.diameter ?? '10 mm', `${label} 지름`);
    return parts([['중심', 'center', numbers(value?.center ?? faceCenter(app, faceNow()), `${label} 중심`, ['가로', '세로'])], ['지름', 'diameter', { element: diameter, read: () => written(diameter) }]]);
  },
  sketch: (value, label, { app, id, isNew, placeNow, sketchRules }) => {
    let now = value, isMine = false;
    const count = make('span', { className: 'weak grow' });
    const show = () => {
      const edges = (now?.edges?.length ?? 0) + (now?.circles?.length ?? 0);
      count.textContent = now ? `변 ${edges}개, 조건 ${now.rules?.length ?? 0}개` : '아직 그리지 않았습니다.';
    };
    // 그리는 중이면 그린 데까지 가져오고 그리기를 닫는다.
    const read = () => {
      if (isMine && app.sketch.isOpen) now = app.sketch.take();
      isMine = false;
      show();
      return now;
    };
    const cancel = () => {
      isMine = false;
      app.sketch.close();
    };
    const start = make('button', { type: 'button', className: 'main', textContent: '그리기', 'aria-label': '스케치 그리기' });
    const draw = () => {
      const place = placeNow();
      if ('face' in place && !place.face) return app.notice('그릴 면을 먼저 고르십시오.', true);
      if (place.face && !placeFrame(app, place)) {
        // 뒤의 작업이 그 면을 없앴다. 스케치를 그린 때로 돌아가면 면이 있다.
        const back = button('이 스케치까지 돌아가기', () => { app.notice(''); app.model.rewind(id); });
        return app.notice(`면 ${place.face}이(가) 지금 형상에 없습니다.`, true, ...(isNew ? [] : [back]));
      }
      isMine = true;
      app.sketch.start({ table: now, place, kinds: sketchRules, finish: () => start.form.requestSubmit(), cancel });
    };
    start.addEventListener('click', draw);
    show();
    return { element: make('div', { className: 'row tight' }, count, start), read, draw };
  },
  lines: (value, label) => table(value ?? [['bottom', '20 mm', '0'], ['slope', '0', '20 mm'], ['left', '0', '0']].map(([id, ...to]) => ({ id, to })), (line, index) => {
    const id = textBox(line.id, `${label} ${index + 1} 이름`), to = numbers(line.to, `${label} ${index + 1} 끝점`, ['가로', '세로']);
    const through = numbers(line.through, `${label} ${index + 1} 지나는 점`, ['원호: 가로', '세로']);
    const ellipse = numbers(line.ellipse, `${label} ${index + 1} 타원의 중심`, ['타원 중심: 가로', '세로']);
    const spline = textBox(line.spline?.map((point) => point.join(', ')).join('; '), `${label} ${index + 1} 매끈한 곡선이 지나는 점`, '매끈한 곡선: 가로, 세로; 가로, 세로');
    // 베지에 곡선은 파일에서 고친다. 여기서는 적힌 대로 둔다.
    const bezier = line.bezier && { bezier: line.bezier, ...(line.weights ? { weights: line.weights } : {}) };
    const formula = numbers(line.formula, `${label} ${index + 1} 식`, ['가로: 20 mm * cos(t)', '세로: 10 mm * sin(t)']);
    const range = numbers(line.range, `${label} ${index + 1} t의 범위`, ['처음 t', '마지막 t']);
    // 꺾이는 자리는 t의 목록이나, 숫자 하나로 적은 간격이다.
    const corners = textBox(Array.isArray(line.corners) ? line.corners.join('; ') : line.corners === undefined ? undefined : `${EVERY} ${line.corners}`, `${label} ${index + 1} 꺾이는 t`, `꺾이는 t: 90; 180 또는 ${EVERY} 60`);
    const readCorners = () => {
      const text = written(corners);
      if (!text) return {};
      return { corners: text.startsWith(EVERY) ? text.slice(EVERY.length).trim() : text.split(';').map((part) => part.trim()).filter(Boolean) };
    };
    const kind = make('select', { 'aria-label': `${label} ${index + 1} 종류`, onchange: () => choose() }, ...[['line', '선'], ['formula', '식으로 정한 곡선']].map(([name, text]) => make('option', { value: name, selected: (name === 'formula') === Boolean(line.formula) }, text)));
    const drawn = make('div', { className: 'line-part' }, to.element, ...(bezier ? [make('span', { className: 'weak' }, `베지에 곡선 (조절점 ${line.bezier.length}개)`)] : [through.element, ellipse.element, spline]));
    const computed = make('div', { className: 'line-part' }, formula.element, range.element, corners);
    const choose = () => { drawn.hidden = kind.value === 'formula'; computed.hidden = !drawn.hidden; };
    choose();
    const read = () => (kind.value === 'formula' ? { id: written(id), formula: formula.read(), range: range.read(), ...readCorners() } : { id: written(id), to: to.read(), ...(through.read() ? { through: through.read() } : {}), ...(ellipse.read() ? { ellipse: ellipse.read() } : {}),
      ...(written(spline) ? { spline: spline.value.split(';').filter((point) => point.trim()).map((point) => point.split(',').map((part) => part.trim())) } : {}), ...bezier });
    return { element: make('div', { className: 'line-part' }, make('div', { className: 'row tight' }, id, kind), drawn, computed), read };
  }, (index) => ({ id: `line${index + 1}`, to: ['0', '0'] }), '선 더하기'),
};

function withSelected(app, count, use) {
  const names = app.model.selectedNames();
  if (count ? names.length !== count : !names.length) return app.notice(count === 2 ? '3D에서 면 두 개를 고르십시오 (Shift를 누르고 누르기).' : count ? '3D에서 면 하나를 고르십시오.' : '3D에서 면을 고르십시오.', true);
  use(names);
}

function numbers(value, label, names) {
  const inputs = names.map((name, index) => textBox(value?.[index], `${label} ${name}`, name));
  // 하나도 적지 않으면 없는 값이고, 일부만 적으면 나머지는 0이다.
  return { element: make('div', { className: 'row tight' }, ...inputs), read: () => (inputs.some(written) ? inputs.map((input) => written(input) ?? '0') : undefined) };
}

function parts(entries) {
  return {
    element: make('div', { className: 'group' }, ...entries.map(([text, , field]) => make('div', { className: 'row' }, make('span', { className: 'weak' }, text), make('div', { className: 'grow' }, field.element)))),
    read: () => Object.fromEntries(entries.map(([, name, field]) => [name, field.read()]).filter(([, value]) => value !== undefined)),
  };
}

// 지우고 더할 수 있는 이름의 목록
function rows(values, text, addText, more, label) {
  let now = [...values];
  const list = make('div', { className: 'group', 'aria-label': label });
  const draw = () => list.replaceChildren(...now.map((value, index) => make('div', { className: 'row tight' }, make('code', { className: 'grow' }, text(value)),
    button('×', () => { now.splice(index, 1); draw(); }, { 'aria-label': `${text(value)} 빼기` }))), button(addText, () => more((value) => { now.push(value); draw(); }, () => now)));
  draw();
  return { element: list, read: () => now };
}

// 지우고 더할 수 있는 칸의 목록
function table(values, makeField, next, addText) {
  let fields = values.map(makeField);
  const list = make('div', { className: 'group' });
  const draw = () => list.replaceChildren(...fields.map((field) => make('div', { className: 'row tight' }, make('div', { className: 'grow' }, field.element),
    button('×', () => { fields = fields.filter((other) => other !== field); draw(); }, { 'aria-label': '이 줄 빼기' }))), button(addText, () => { fields.push(makeField(next(fields.length), fields.length)); draw(); }));
  draw();
  return { element: list, read: () => fields.map((field) => field.read()).filter((value) => value !== undefined) };
}

export function show(body, app) {
  const model = app.model;
  let types, sketchRules; // feature_describe의 답

  // 그리는 동안 다른 작업을 고르거나 파일이 바뀌면 그리기를 닫는다. 그린 것은 다시 열 수 있다.
  function leaveSketch() {
    if (!app.sketch?.isOpen || !shownFeature) return;
    const { path, isChanged } = app.sketch, values = readForm(), left = { id: values.id, values, isNew: shownFeature.isNew, isFilled: true };
    if (!isChanged) return;
    app.notice('그리던 스케치를 적용하지 않고 닫았습니다.', true, make('button', { type: 'button', textContent: '그린 것 되살리기', onclick: () => {
      if (model.path !== path) return app.notice('그 스케치를 그리던 모델을 먼저 여십시오.', true);
      app.notice('');
      model.choose(left);
    } }));
  }

  let shownFeature = null, readForm = null; // 칸이 보이는 작업과, 칸에 적힌 값을 읽는 함수. 읽으면 스케치는 그린 데까지 가져오고 닫는다.
  async function draw() {
    leaveSketch();
    const chosen = shownFeature = model.feature;
    if (!chosen) {
      body.replaceChildren(make('p', { className: 'weak' }, 'CAD 모델 패널에서 작업을 누르거나, 3D에서 면을 고르고 할 일을 누르십시오.'));
      return;
    }
    try {
      if (!types) {
        const known = await call('feature_describe');
        types = new Map(known.features.map((entry) => [entry.type, entry]));
        sketchRules = known.sketch_rules;
      }
    } catch (error) {
      return app.fail(error);
    }
    if (chosen !== model.feature) return;
    const type = types.get(chosen.values.type);
    if (!type) return body.replaceChildren(make('p', { className: 'warning' }, `모르는 작업입니다: ${chosen.values.type}`));
    drawForm(chosen, type);
  }

  function drawForm(chosen, type) {
    // 새 작업에는 처음 값을 넣되, 3D에서 고른 면과 함께 쓸 수 없는 처음 값은 뺀다. 되살린 작업 (isFilled)에는 이미 다 적혀 있다.
    const isFresh = chosen.isNew && !chosen.isFilled, start = isFresh ? { ...DEFAULTS[type.type], ...chosen.values } : { ...chosen.values };
    if (isFresh && DRAWN.some((key) => start[key])) for (const key of ['plane', 'rectangle']) delete start[key];
    if (isFresh && start.face) delete start.plane;
    if (isFresh && start.face && start.operation === 'cut' && !chosen.values.distance) start.distance = 'through';
    if (isFresh && start.face && type.type === 'extrude' && !chosen.values.rectangle) { delete start.rectangle; start.circle = undefined; }
    if (isFresh && start.face && type.type === 'text') start.at = faceCenter(app, start.face);
    // 길 따라 밀기: 마지막에 그린 두 스케치를 윤곽과 길로 본다.
    if (isFresh && type.type === 'sweep') [start.profile, start.path] = [...sketchNames(app, chosen.id).slice(-2)];
    const keys = new Map(type.keys.map((key) => [key.name, key]));
    const fields = new Map();
    const faceNow = () => fields.get('face')?.read() ?? start.face;
    const placeNow = () => (active.has('face') ? { face: fields.get('face').read() } : { plane: fields.get('plane')?.read() ?? 'xy' });
    const line = (key, isGrouped = false) => {
      const text = type.type === 'text' && key.name === 'at' ? '글자의 가운데' : KEY_TEXTS[key.name] ?? key.name;
      const field = FIELDS[key.kind](start[key.name], text, { app, key, faceNow, placeNow, sketchRules, id: chosen.id, isNew: chosen.isNew });
      fields.set(key.name, field);
      return make('div', { className: 'group', title: key.text, 'data-key': key.name }, make('span', { className: 'weak' }, `${text}${isGrouped || key.required || key.default ? '' : ' (선택)'}`), field.element);
    };
    let usesDrawn = DRAWN.some((key) => key in start);
    const elements = [], groups = EITHER[type.type] ?? [], active = new Set();
    const grouped = new Map(groups.flatMap((entry) => Object.values(entry[1]).flat().map((name) => [name, entry])));
    const done = new Set();
    for (const key of keys.values()) {
      const entry = grouped.get(key.name);
      if (!entry) { elements.push(line(key)); active.add(key.name); continue; }
      if (done.has(entry)) continue;
      done.add(entry);
      const [title, choices] = entry, names = Object.keys(choices);
      const first = names.find((name) => name in start) ?? names[0];
      const boxes = new Map(names.map((name) => [name, make('div', { className: 'group' }, ...choices[name].map((member) => line(keys.get(member), true)))]));
      const choose = (picked) => {
        if (title === '윤곽') usesDrawn = DRAWN.includes(picked);
        for (const [name, box] of boxes) {
          box.hidden = name !== picked;
          for (const member of choices[name]) if (name === picked) active.add(member); else active.delete(member);
        }
      };
      const change = () => {
        choose(select.value);
        hidePlace();
        // 세 점이 기울기를 정한다. 새 평면에 넣어 둔 처음 기울기 (y축 둘레로 30도)는 비운다.
        if (isFresh && select.value === 'points') for (const name of ['axis', 'angle']) fields.get(name).element.value = '';
      };
      const select = make('select', { 'aria-label': title, className: 'grow', onchange: change }, ...names.map((name) => make('option', { value: name, selected: name === first }, EITHER_TEXTS[name])));
      choose(first);
      elements.push(make('div', { className: 'group', 'data-either': entry === PLACE ? 'place' : '' }, make('div', { className: 'row tight' }, make('span', { className: 'weak' }, title), select), ...boxes.values()));
    }
    // 그려 둔 스케치를 쓰면 평면을 고르는 칸을 감춘다.
    function hidePlace() {
      if (type.type === 'sketch') return;
      for (const element of elements) {
        if (element.dataset.either === 'place' || PLACE_KEYS.includes(element.dataset.key)) element.hidden = usesDrawn;
      }
    }
    hidePlace();
    const id = make('input', { type: 'text', value: chosen.id, readOnly: !chosen.isNew, className: 'grow', 'aria-label': '작업의 이름', required: true, maxLength: 60 });
    readForm = () => {
      const values = { id: id.value.trim(), type: type.type };
      if (chosen.values.off) values.off = true;
      for (const key of type.keys) {
        if (usesDrawn && type.type !== 'sketch' && PLACE_KEYS.includes(key.name)) continue;
        const value = active.has(key.name) ? fields.get(key.name).read() : undefined;
        if (!isEmpty(value)) values[key.name] = value;
      }
      return values;
    };
    const save = make('button', { type: 'submit', className: 'main' }, chosen.isNew ? '작업 더하기' : '적용');
    const form = make('form', { className: 'group', onsubmit: async (event) => {
      event.preventDefault();
      if (chosen.isNew && model.features.some((feature) => feature.id === id.value.trim())) return app.notice(`${id.value.trim()}은(는) 이미 있는 작업입니다.`, true);
      const values = readForm();
      save.disabled = true;
      await model.saveFeature(values);
      save.disabled = false;
    } }, make('div', { className: 'row tight' }, make('strong', {}, TYPE_TEXTS[type.type] ?? type.type), id), ...elements,
      make('div', { className: 'row' }, save, button('닫기', () => model.choose(null))));
    form.addEventListener('change', () => {
      if (!app.sketch.isOpen) return;
      if (!fields.has('sketch')) return;
      if (!active.has('sketch')) { // 윤곽을 사각형 같은 다른 종류로 바꾸었다. 그린 것은 칸에 남겨 두고 그리기를 닫는다.
        fields.get('sketch').read();
        return;
      }
      app.sketch.setPlace(placeNow());
      app.sketch.fit();
    });
    body.replaceChildren(make('p', { className: 'weak' }, '길이에는 단위를 씁니다 ("8 mm"). 치수 이름과 + - * / ( ), sin( ), sqrt( )도 됩니다. 좌표는 부품의 좌표입니다.'), form);
    if (chosen.drawsNow) {
      chosen.drawsNow = false;
      if (active.has('sketch')) fields.get('sketch').draw();
    }
  }

  app.on('feature', draw);
  app.on('model', () => { if (!model.path) draw(); });
  draw();
}
