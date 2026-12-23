// 패널 "조건": 형상에서 구조 해석 케이스를 만들고, 재질과 고정과 하중을 정한다. 값은 모두 케이스 파일에 적는다.

import { call } from '../operations.js';
import { make, refill, short } from '../dom.js';
import { AXES, commonNormal, facesOf, facesText, fixedOf, loadText, loadsOf } from '../conditions.js';

const SOLVER = 'solid3d_static';
const GRAVITY = 9.81;
const button = (text, onclick, settings = {}) => make('button', { type: 'button', textContent: text, onclick, ...settings });
const group = (title, ...children) => make('div', { className: 'group' }, make('h3', {}, title), ...children);
const weak = (text) => make('p', { className: 'weak' }, text);
const exact = (value) => Number(value.toPrecision(12)); // 단위를 바꿀 때 생기는 끝자리를 지운다.
const directions = AXES.flatMap((axis, index) => [1, -1].map((sign) => ({ text: `${sign > 0 ? '+' : '−'}${axis} 방향`, vector: AXES.map((_, other) => (other === index ? sign : 0)) })));

export function show(body, app) {
  let materials = [];
  call('material_list').then((found) => { materials = found.materials; draw(); }, (error) => app.fail(error));
  const file = app.case;
  const input = (label, value, scale, save, settings = {}) => make('input', { type: 'number', step: 'any', value: value === undefined ? '' : String(exact(value / scale)), 'aria-label': label,
    onchange: (event) => save(event.target.value === '' ? null : exact(Number(event.target.value) * scale)), ...settings });

  // ---- 케이스 만들기 ----

  function drawStart() {
    const path = app.shape.path, stem = path.split('/').at(-1).replace(/\.[^.]*$/, '');
    if (path.toLowerCase().endsWith('.toml')) return [weak('이 파일은 해석 케이스가 아닙니다. STEP이나 STL 파일을 여십시오.')];
    if (app.shape.shapes.some((shape) => new Set(shape.faces.map((face) => face.solid)).size > 1)) return [weak('입체가 여럿인 파일입니다. 화면에서는 아직 입체 하나의 해석만 만듭니다.')];
    const name = make('input', { type: 'text', value: `${stem}_해석`, maxLength: 60, className: 'grow', 'aria-label': '해석의 이름' });
    return [weak('이 부품이 힘을 받을 때의 변형과 응력을 봅니다.'), make('form', { className: 'row', onsubmit: (event) => { event.preventDefault(); create(path, name.value.trim() || stem); } },
      name, make('button', { type: 'submit', className: 'main' }, '구조 해석 만들기'))];
  }

  async function create(shapePath, name) {
    const plain = name.replace(/[\\/:*?"<>|\u0000-\u001f]+/g, '_').replace(/^\.+/, '_'), quoted = JSON.stringify;
    const key = shapePath.toLowerCase().endsWith('.stl') ? 'stl' : 'step';
    const text = `[case]\nname = ${quoted(name)}\nsolver = "${SOLVER}"\n\n[geometry]\n${key} = ${quoted(shapePath)}\n${key === 'stl' ? 'stl_scale = 1.0   # STL을 mm로 썼으면 0.001\n' : ''}`;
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

  // ---- 재질 ----

  const MATERIAL_KEYS = [['youngs_modulus', '영률', 'GPa', 1e9], ['poisson_ratio', '푸아송 비', '', 1], ['density', '밀도', 'kg/m³', 1], ['yield_strength', '항복 강도', 'MPa', 1e6]];

  function drawMaterial() {
    const now = file.data.material ?? {};
    const same = materials.find((entry) => MATERIAL_KEYS.every(([key]) => entry.case[key] === now[key]));
    const select = make('select', { 'aria-label': '재질', className: 'grow', onchange: (event) => {
      const chosen = materials.find((entry) => entry.name === event.target.value);
      if (chosen) file.edit(...Object.entries(chosen.case).map(([key, value]) => ({ set: `material.${key}`, value })));
    } }, make('option', { value: '', selected: !same, disabled: true }, file.data.material ? '직접 적은 값' : '재질을 고르십시오'),
      ...materials.map((entry) => make('option', { value: entry.name, selected: entry === same }, entry.description)));
    const save = (key) => (value) => file.edit(({ material = {} }) => {
      const edits = value === null ? (material[key] === undefined ? [] : [{ remove: `material.${key}` }]) : [{ set: `material.${key}`, value }];
      if (material.name !== undefined) edits.push({ remove: 'material.name' }); // 값을 고치면 표의 재질이 아니다.
      return edits;
    });
    const values = make('details', { open: Boolean(file.data.material) && !same }, make('summary', {}, '값 보기와 고치기'),
      ...MATERIAL_KEYS.map(([key, text, unit, scale]) => make('div', { className: 'row keep' }, make('span', { className: 'grow' }, `${text}${unit ? ` (${unit})` : ''}`), input(text, now[key], scale, save(key), { min: 0 }))),
      same ? weak(`${same.limits}. 출처: ${same.source}`) : weak('항복 강도는 풀이에는 쓰지 않고 결과를 판정할 때 씁니다.'));
    return group('재질', select, values);
  }

  // ---- 고정과 하중 ----

  const chosenFaces = () => app.selected.map((place) => app.face(place));
  // case_edit에 줄 면의 목록: 이름이나 번호.
  const chosenValue = () => app.caseFaces(app.selected[0].shape).map((text) => JSON.parse(text));

  // 고른 면에 조건을 더하고 고르기를 지운다. 그사이에 다른 면을 골랐으면 그대로 둔다.
  async function append(kind, value) {
    const chosen = app.selected;
    const isDone = await file.edit({ append: kind, value: { faces: chosenValue(), ...value } });
    if (isDone && app.selected === chosen) app.select([]);
    return isDone;
  }

  // 조건 하나를 고친다. editsFrom: 지금의 조건 -> 고치기 목록. 앞의 고치기로 그 자리에 다른 조건이 오면 아무것도 하지 않는다.
  const editEntry = (kind, entry, index, editsFrom) => file.edit((data) => {
    const current = data[kind]?.[index];
    return current && facesText(current) === facesText(entry) ? editsFrom(current) : [];
  });

  function card(kind, entry, index, ...content) {
    const place = `${kind}[${index + 1}]`, faces = facesOf(app, entry), title = facesText(entry);
    const change = () => {
      const value = chosenValue();
      return editEntry(kind, entry, index, (current) => [...['face', 'axis', 'value', 'region_min', 'region_max'].filter((key) => current[key] !== undefined).map((key) => ({ remove: `${place}.${key}` })), { set: `${place}.faces`, value }]);
    };
    return make('div', { className: `card ${kind}` }, make('strong', {}, title), ...content, faces.length ? null : make('p', { className: 'warning' }, '이 면을 형상에서 찾지 못했습니다.'),
      make('div', { className: 'row' }, button('면 보기', () => app.select(faces), { disabled: !faces.length, 'aria-label': `${title} 보기` }),
        button('고른 면으로', change, { disabled: !app.selected.length, title: '이 조건을 지금 고른 면으로 옮깁니다', 'aria-label': `${title} 대신 고른 면으로` }),
        button('지우기', () => editEntry(kind, entry, index, () => [{ remove: place }]), { 'aria-label': `${kind === 'fixed' ? '고정' : '하중'} ${index + 1} 지우기` })));
  }

  function drawFixed() {
    const cards = fixedOf(app).map((entry, index) => {
      const held = entry.components ?? AXES;
      const toggle = (axis) => editEntry('fixed', entry, index, (current) => {
        const value = AXES.filter((other) => (other === axis) !== (current.components ?? AXES).includes(other));
        return value.length ? [{ set: `fixed[${index + 1}].components`, value }] : [];
      });
      const moves = entry.displacement?.some((value) => value) ? weak(`정해진 변위: ${entry.displacement.map((value) => short(value * 1000)).join(', ')} mm`) : null;
      return card('fixed', entry, index, make('div', { className: 'row' }, make('span', { className: 'weak' }, '묶을 방향'), ...AXES.map((axis) => make('label', {},
        make('input', { type: 'checkbox', checked: held.includes(axis), disabled: held.length === 1 && held[0] === axis, 'aria-label': `고정 ${index + 1}의 ${axis} 방향`, onchange: () => toggle(axis) }), axis))), moves);
    });
    return group('고정', ...cards, app.selected.length ? button(`고른 면 ${app.selected.length}개 고정하기`, () => append('fixed', {}), { className: 'main' })
      : weak(cards.length ? '더 고정하려면 3D에서 면을 고르십시오.' : '벽이나 볼트에 붙어 움직이지 않는 면을 3D에서 고르십시오.'));
  }

  function loadValue(entry, index) {
    const place = `load[${index + 1}]`;
    for (const [key, text, unit, scale] of [['force', '힘', 'N', 1], ['traction', '면적당 힘', 'MPa', 1e6]]) {
      if (Array.isArray(entry[key])) {
        return AXES.map((axis, at) => make('div', { className: 'row keep' }, make('span', { className: 'grow' }, `${text} ${axis} (${unit})`),
          input(`하중 ${index + 1}의 ${axis} 방향 ${text}`, entry[key][at], scale, (value) => editEntry('load', entry, index, (current) => [{ set: `${place}.${key}`, value: current[key].map((old, other) => (other === at ? value ?? 0 : old)) }]))));
      }
    }
    return [make('div', { className: 'row keep' }, make('span', { className: 'grow' }, '압력 (MPa, 음수는 당김)'), input(`하중 ${index + 1}의 압력`, entry.pressure, 1e6, (value) => value !== null && editEntry('load', entry, index, () => [{ set: `${place}.pressure`, value }])))];
  }

  // 새 하중의 값은 케이스에 적기 전까지 여기에 둔다.
  const draft = { kind: 'force', size: '', way: 'in' };

  function drawNewLoad() {
    const normal = commonNormal(chosenFaces()), isForce = draft.kind === 'force';
    const ways = [...(normal ? [{ value: 'in', text: '면을 누르는 방향', vector: normal.map((value) => -value) }, { value: 'out', text: '면을 당기는 방향', vector: normal }] : []),
      ...directions.map((direction, index) => ({ value: String(index), ...direction }))];
    if (isForce && !ways.some((way) => way.value === draft.way)) draft.way = '5'; // −z 방향
    const add = async (event) => {
      event.preventDefault();
      const amount = Number(draft.size);
      if (draft.size === '' || !amount) return app.notice('하중의 크기를 적으십시오.', true);
      const vector = ways.find((way) => way.value === draft.way)?.vector;
      const value = isForce ? { force: vector.map((part) => (part ? exact(part * amount) : 0)) } : { pressure: exact(amount * 1e6) };
      draft.size = '';
      if (!await append('load', value)) draft.size = String(amount);
    };
    return make('form', { className: 'card load', onsubmit: add }, make('strong', {}, `고른 면 ${app.selected.length}개에 하중 주기`),
      make('div', { className: 'row' },
        make('select', { 'aria-label': '하중의 종류', onchange: (event) => { draft.kind = event.target.value; draw(); } }, make('option', { value: 'force', selected: isForce }, '힘 (면 전체의 합)'), make('option', { value: 'pressure', selected: !isForce }, '압력 (양수는 누름)')),
        isForce ? make('select', { 'aria-label': '힘의 방향', onchange: (event) => { draft.way = event.target.value; } }, ...ways.map((way) => make('option', { value: way.value, selected: way.value === draft.way }, way.text))) : null),
      make('div', { className: 'row keep' }, make('input', { type: 'number', step: 'any', value: draft.size, 'aria-label': '하중의 크기', className: 'grow', oninput: (event) => { draft.size = event.target.value; } }), make('span', {}, isForce ? 'N' : 'MPa'),
        make('button', { type: 'submit', className: 'main' }, '하중 더하기')));
  }

  function drawLoads() {
    const cards = loadsOf(app).map((entry, index) => card('load', entry, index, make('span', {}, loadText(entry)), ...loadValue(entry, index)));
    return group('하중', ...cards, app.selected.length ? drawNewLoad() : weak(cards.length ? '하중을 더하려면 3D에서 면을 고르십시오.' : '힘이나 압력을 받는 면을 3D에서 고르십시오.'), drawGravity());
  }

  function drawGravity() {
    const gravity = file.data.body?.gravity ?? [0, 0, 0], isOn = gravity.some((value) => value);
    const way = directions.findIndex(({ vector }) => vector.every((part, axis) => Math.sign(gravity[axis]) === part));
    const save = (vector) => file.edit({ set: 'body.gravity', value: vector.map((part) => part * GRAVITY) });
    return make('div', { className: 'group' }, make('div', { className: 'row' }, make('label', {}, make('input', { type: 'checkbox', checked: isOn, 'aria-label': '부품의 무게', onchange: (event) => (event.target.checked ? save([0, 0, -1]) : file.edit({ remove: 'body.gravity' })) }), '부품의 무게도 넣기'),
      isOn ? make('select', { 'aria-label': '중력의 방향', onchange: (event) => save(directions[Number(event.target.value)].vector) }, way < 0 ? make('option', { selected: true, disabled: true }, gravity.map((value) => short(value)).join(', ')) : null,
        ...directions.map((direction, index) => make('option', { value: String(index), selected: index === way }, direction.text))) : null),
      isOn && file.data.material && !file.data.material.density ? make('p', { className: 'warning' }, '무게를 넣으려면 재질의 밀도가 필요합니다.') : null);
  }

  // ---- 남은 일 ----

  function drawState() {
    const { data, check } = file, todo = [];
    if (!data.material) todo.push('재질을 고르십시오.');
    if (!fixedOf(app).length) todo.push('고정할 면을 정하십시오.');
    if (!loadsOf(app).length && !data.body?.gravity?.some((value) => value) && !fixedOf(app).some((entry) => entry.displacement)) todo.push('하중을 정하십시오.');
    const problems = check.errors.filter((problem) => !(problem.where === 'material' && !data.material));
    const undo = make('div', { className: 'row' }, button('되돌리기', () => file.undo(), { title: '이 케이스의 마지막 고치기를 되돌립니다' }));
    if (!todo.length && !problems.length) return group('상태', make('p', {}, '빠진 조건이 없습니다.'), undo);
    return group('남은 일', make('ul', { className: 'todo' }, ...todo.map((text) => make('li', {}, text)),
      ...problems.map((problem) => make('li', { className: 'warning' }, `${problem.where}: ${problem.message}. ${problem.hint}`))), undo);
  }

  function draw() {
    if (!app.shape) return refill(body, weak('먼저 부품을 여십시오.'));
    if (!file.data) return refill(body, ...drawStart());
    if (file.solver !== SOLVER) return refill(body, weak(`이 케이스의 해석 (${file.solver})은 아직 화면에서 고치지 못합니다. 파일을 직접 고치거나 에이전트에게 맡기면 화면이 따라 바뀝니다.`));
    refill(body, drawState(), drawMaterial(), drawFixed(), drawLoads());
  }

  app.on('shape', draw);
  app.on('case', draw);
  app.on('selection', draw);
  draw();
}
