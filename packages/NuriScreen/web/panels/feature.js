// 패널 "작업 고치기": 작업 하나의 칸. 칸의 목록과 설명은 조작 feature_describe에서 온다.

import { call } from '../operations.js';
import { make } from '../dom.js';
import { dot, faceFrame } from '../face_frame.js';
import { TYPE_TEXTS } from './model.js';

const KEY_TEXTS = {
  operation: '하는 일', plane: '평면', offset: '평면에서 띄운 거리', face: '면', lines: '선', rectangle: '사각형', circle: '원', ellipse: '타원', sketch: '스케치', distance: '길이', direction: '방향',
  profile: '그려 둔 스케치', profiles: '이을 스케치 (둘)', axis: '회전축', axis_at: '회전축의 자리', angle: '각도 (도)', features: '작업', count: '개수', move: '이동 (x, y, z)', center: '회전축이 지나는 점', open: '열어 둘 면', openings: '통로의 끝 면 (비우면 스스로 찾음)', thickness: '두께',
  at: '구멍의 중심', diameter: '지름', depth: '깊이', counterbore: '볼트 머리 자리의 지름', counterbore_depth: '볼트 머리 자리의 깊이', countersink: '접시머리 자리의 지름', countersink_angle: '접시머리의 각 (도)', between: '두 면 사이의 모서리', around: '면 둘레의 모서리', radius: '반지름',
  step: 'STEP 파일', faces: '지울 면',
};
const CHOICE_TEXTS = {
  add: '살 더하기', cut: '파내기', positive: '+ 방향', negative: '− 방향', both: '양쪽', outward: '바깥으로', inward: '안으로',
  xy: 'xy (위에서 봄)', xz: 'xz (앞에서 봄)', yz: 'yz (옆에서 봄)', x: 'x축', y: 'y축', z: 'z축',
};
// 함께 쓸 수 없는 키. 하나를 고르면 그 칸만 보인다.
const PROFILE = ['윤곽', { profile: ['profile'], rectangle: ['rectangle'], circle: ['circle'], ellipse: ['ellipse'], lines: ['lines'], sketch: ['sketch'] }];
const PLACE_KEYS = ['plane', 'offset', 'face']; // 그려 둔 스케치를 쓰면 평면은 그 스케치에 있다.
const PLACE = ['그릴 자리', { plane: ['plane', 'offset'], face: ['face'] }];
const EITHER = {
  sketch: [PLACE],
  extrude: [PROFILE, PLACE],
  revolve: [PROFILE],
  pattern: [['반복', { move: ['move'], axis: ['axis', 'center', 'angle'] }]],
};
const EITHER_TEXTS = { plane: '평면', face: '면 위', rectangle: '사각형', circle: '원', ellipse: '타원', lines: '선', sketch: '이 작업 안의 스케치', profile: '그려 둔 스케치', move: '곧게', axis: '축 둘레로' };
const DEFAULTS = {
  sketch: { plane: 'xy' },
  extrude: { plane: 'xy', rectangle: { corner: ['0', '0'], size: ['20 mm', '20 mm'] }, distance: '10 mm' },
  revolve: { plane: 'xz', axis: 'z', rectangle: { corner: ['10 mm', '0'], size: ['10 mm', '10 mm'] } },
  hole: { diameter: '5 mm' }, fillet: { radius: '2 mm' }, chamfer: { distance: '1 mm' }, shell: { thickness: '2 mm' }, pattern: { count: '2', axis: 'z' }, mirror: { plane: 'yz' },
};

const button = (text, onclick, settings = {}) => make('button', { type: 'button', textContent: text, onclick, ...settings });
const textBox = (value, label, placeholder = '') => make('input', { type: 'text', value: value === undefined ? '' : String(value), 'aria-label': label, placeholder, className: 'grow' });
const written = (input) => input.value.trim() || undefined;
const isEmpty = (value) => value === undefined || (Array.isArray(value) && !value.length);

// 고르지 않았을 때의 글: 기본값이 정해져 있으면 그 값을 보인다.
const autoText = (key) => {
  const value = key.default.replaceAll('"', '');
  return key.choices.includes(value) ? `기본 (${CHOICE_TEXTS[value] ?? value})` : '자동';
};

// 면 위의 좌표로 적은 가운데 점 (mm)
function faceCenter(app, name) {
  const face = app.shape?.shapes[0]?.faces.find((entry) => entry.name === name);
  if (!face?.normal) return ['0', '0'];
  const { across, up } = faceFrame(face.normal);
  return [across, up].map((way) => `${Number((dot(face.center_m, way) * 1000).toFixed(3))} mm`);
}

// 값의 꼴 (FeatureKey의 kind)마다 칸을 만든다. 돌려주는 것은 { element, read }이고, read는 적힌 값이나 undefined다.
const FIELDS = {
  length: (value, label, { key }) => { const input = textBox(value, label, key.default || '10 mm'); return { element: input, read: () => written(input) }; },
  file: (value, label) => {
    const input = textBox(value, label, '부품.step');
    return { element: input, read: () => written(input) };
  },
  sketch_id: (value, label, { app, id }) => {
    const list = app.model.features;
    const end = list.findIndex((feature) => feature.id === id);
    const names = list.slice(0, end < 0 ? list.length : end).filter((feature) => feature.type === 'sketch').map((feature) => feature.id);
    if (value && !names.includes(value)) names.push(value);
    const input = make('select', { 'aria-label': label, className: 'grow' }, ...names.map((name) => make('option', { value: name, selected: name === value }, name)));
    const edit = button('스케치 고치기', () => input.value && app.model.editSketch(input.value));
    return { element: make('div', { className: 'row tight' }, input, edit), read: () => input.value || undefined };
  },
  sketch_ids: (value, label, { app, id }) => {
    const list = app.model.features, end = list.findIndex((feature) => feature.id === id);
    const names = list.slice(0, end < 0 ? list.length : end).filter((feature) => feature.type === 'sketch').map((feature) => feature.id);
    // 새 작업에는 마지막에 그린 두 스케치를 넣는다.
    const chosen = value ?? names.slice(-2);
    const inputs = [0, 1].map((index) => make('select', { 'aria-label': `${label} ${index + 1}`, className: 'grow' }, ...names.map((name) => make('option', { value: name, selected: name === chosen[index] }, name))));
    return { element: make('div', { className: 'row tight' }, ...inputs), read: () => inputs.map((input) => input.value) };
  },
  number: (value, label, { key }) => { const input = textBox(value, label, key.default); return { element: input, read: () => written(input) }; },
  depth: (value, label) => {
    const input = textBox(value === 'through' ? '' : value, label, '10 mm');
    const through = make('input', { type: 'checkbox', checked: value === 'through', 'aria-label': `${label} 끝까지`, onchange: () => { input.disabled = through.checked; } });
    input.disabled = through.checked;
    return { element: make('div', { className: 'row tight' }, input, make('label', { className: 'row tight' }, through, '끝까지')), read: () => (through.checked ? 'through' : written(input)) };
  },
  choice: (value, label, { key }) => {
    const input = make('select', { 'aria-label': label, className: 'grow' }, ...(key.required ? [] : [make('option', { value: '' }, autoText(key))]),
      ...key.choices.map((choice) => make('option', { value: choice, selected: choice === value }, CHOICE_TEXTS[choice] ?? choice)));
    return { element: input, read: () => input.value || undefined };
  },
  face: (value, label, { app }) => {
    const input = textBox(value, label, '면 이름');
    return { element: make('div', { className: 'row tight' }, input, button('고른 면', () => withSelected(app, 1, ([name]) => { input.value = name; input.dispatchEvent(new Event('change', { bubbles: true })); }))), read: () => written(input) };
  },
  faces: (value, label, { app }) => rows(value ?? [], (name) => name, '고른 면 더하기', (add, now) => withSelected(app, 0, (names) => names.filter((name) => !now().includes(name)).forEach(add)), label),
  face_pairs: (value, label, { app }) => rows(value ?? [], (pair) => pair.join(' · '), '고른 두 면 더하기', (add) => withSelected(app, 2, add), label),
  features: (value, label, { app, id }) => {
    const chosen = new Set(value ?? []), list = app.model.features, end = list.findIndex((feature) => feature.id === id);
    const earlier = list.slice(0, end < 0 ? list.length : end).filter((feature) => ['extrude', 'revolve', 'loft', 'hole', 'pattern'].includes(feature.type) || (feature.type === 'mirror' && feature.features));
    const boxes = earlier.map((feature) => [feature.id, make('input', { type: 'checkbox', checked: chosen.has(feature.id), 'aria-label': `${label} ${feature.id}` })]);
    return { element: make('div', { className: 'row' }, ...boxes.map(([name, box]) => make('label', { className: 'row tight' }, box, name))), read: () => boxes.filter(([, box]) => box.checked).map(([name]) => name) };
  },
  point: (value, label) => numbers(value, label, ['가로', '세로']),
  move: (value, label) => numbers(value, label, ['x', 'y', 'z']),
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
      if (place.face && !app.shape?.shapes[0]?.faces.some((face) => face.name === place.face)) {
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
    return { element: make('div', { className: 'line' }, id, to.element, through.element, ellipse.element), read: () => ({ id: written(id), to: to.read(), ...(through.read() ? { through: through.read() } : {}), ...(ellipse.read() ? { ellipse: ellipse.read() } : {}) }) };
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
    if (start.profile && isFresh) for (const key of ['plane', 'rectangle']) delete start[key];
    if (isFresh && start.face) delete start.plane;
    if (isFresh && start.face && start.operation === 'cut' && !chosen.values.distance) start.distance = 'through';
    if (isFresh && start.face && type.type === 'extrude' && !chosen.values.rectangle) { delete start.rectangle; start.circle = undefined; }
    const keys = new Map(type.keys.map((key) => [key.name, key]));
    const fields = new Map();
    const faceNow = () => fields.get('face')?.read() ?? start.face;
    const placeNow = () => (active.has('face') ? { face: fields.get('face').read() } : { plane: fields.get('plane')?.read() ?? 'xy' });
    const line = (key, isGrouped = false) => {
      const text = KEY_TEXTS[key.name] ?? key.name;
      const field = FIELDS[key.kind](start[key.name], text, { app, key, faceNow, placeNow, sketchRules, id: chosen.id, isNew: chosen.isNew });
      fields.set(key.name, field);
      return make('div', { className: 'group', title: key.text, 'data-key': key.name }, make('span', { className: 'weak' }, `${text}${isGrouped || key.required || key.default ? '' : ' (선택)'}`), field.element);
    };
    let usesDrawn = 'profile' in start;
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
        usesDrawn = type.keys.some((key) => key.name === 'profile') && (entry === PROFILE ? picked === 'profile' : usesDrawn);
        for (const [name, box] of boxes) {
          box.hidden = name !== picked;
          for (const member of choices[name]) if (name === picked) active.add(member); else active.delete(member);
        }
      };
      const change = () => { choose(select.value); hidePlace(); };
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
      fields.get('sketch').draw();
    }
  }

  app.on('feature', draw);
  app.on('model', () => { if (!model.path) draw(); });
  draw();
}
