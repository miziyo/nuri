// 패널 "조건": 형상에서 해석 케이스를 만들고, 재질과 조건을 정한다. 값은 모두 케이스 파일에 적는다.
// 해석마다 다른 조건은 structure_conditions.js, heat_conditions.js, flow_conditions.js에 있다.

import { call } from '../operations.js';
import { make, refill } from '../dom.js';
import { button, group, numberInput, numberRow, weak } from '../condition_cards.js';
import { canRemoveFeatures, featureSettings } from '../small_features.js';
import { ANALYSES, analysisOf, missingOf, SUBSTANCES, substanceTable } from '../analyses.js';

export function show(body, app) {
  const substances = { material: [], fluid: [] };
  call('material_list').then((found) => { substances.material = found.materials; draw(); }, (error) => app.fail(error));
  call('fluid_list').then((found) => { substances.fluid = found.fluids; draw(); }, (error) => app.fail(error));
  const file = app.case;
  const drawSections = Object.fromEntries(Object.entries(ANALYSES).map(([solver, analysis]) => [solver, analysis.sections(app, () => draw())]));

  // ---- 케이스 만들기 ----

  function drawStart() {
    const path = app.shape.path, stem = path.split('/').at(-1).replace(/\.[^.]*$/, '');
    if (path.toLowerCase().endsWith('.toml')) return [weak('이 파일은 해석 케이스가 아닙니다. STEP이나 STL 파일을 여십시오.')];
    if (app.shape.shapes.some((shape) => new Set(shape.faces.map((face) => face.solid)).size > 1)) return [weak('입체가 여럿인 파일입니다. 화면에서는 아직 입체 하나의 해석만 만듭니다.')];
    const name = make('input', { type: 'text', value: `${stem}_해석`, maxLength: 60, className: 'grow', 'aria-label': '해석의 이름' });
    const choices = Object.entries(ANALYSES).map(([solver, { title, about }]) => make('div', { className: 'row keep' }, make('span', { className: 'grow' }, about),
      button(`${title} 만들기`, () => create(path, name.value.trim() || stem, solver), { className: 'main' })));
    return [weak('이 부품에서 무엇을 알고 싶은지 고르십시오.'), make('label', { className: 'row keep' }, '이름', name), ...choices];
  }

  async function create(shapePath, name, solver) {
    const plain = name.replace(/[\\/:*?"<>|\u0000-\u001f]+/g, '_').replace(/^\.+/, '_'), quoted = JSON.stringify;
    const key = shapePath.toLowerCase().endsWith('.stl') ? 'stl' : 'step';
    const text = `[case]\nname = ${quoted(name)}\nsolver = "${solver}"\n\n[geometry]\n${key} = ${quoted(shapePath)}\n${key === 'stl' ? 'stl_scale = 1.0   # STL을 mm로 썼으면 0.001\n' : ''}`;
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

  // ---- 재질이나 유체 ----

  function drawMaterial(analysis) {
    const { materialCase, materialSource, materialKeys, materialNote, materialLimits } = analysis;
    const table = substanceTable(analysis), title = SUBSTANCES[table], materials = substances[table];
    const now = file.data[table] ?? {};
    const matching = materials.filter((entry) => materialKeys.every(([key]) => entry[materialCase][key] === now[key]));
    const same = matching.find((entry) => entry.name === now.name) ?? matching[0]; // 값이 같은 재질이 여럿이면 이름으로 가린다.
    const choose = (event) => {
      const chosen = materials.find((entry) => entry.name === event.target.value);
      if (chosen) file.edit(...Object.entries(chosen[materialCase]).map(([key, value]) => ({ set: `${table}.${key}`, value })));
    };
    const select = make('select', { 'aria-label': title, className: 'grow', onchange: choose },
      make('option', { value: '', selected: !same, disabled: true }, file.data[table] ? '직접 적은 값' : '목록에서 고르십시오'),
      ...materials.map((entry) => make('option', { value: entry.name, selected: entry === same }, entry.description)));
    const save = (key) => (value) => file.edit(({ [table]: material = {} }) => {
      const edits = value === null ? (material[key] === undefined ? [] : [{ remove: `${table}.${key}` }]) : [{ set: `${table}.${key}`, value }];
      if (material.name !== undefined) edits.push({ remove: `${table}.name` }); // 값을 고치면 표의 재질이 아니다.
      return edits;
    });
    const values = make('details', { open: Boolean(file.data[table]) && !same }, make('summary', {}, '값 보기와 고치기'),
      ...materialKeys.map(([key, text, unit, scale]) => numberRow(`${text}${unit ? ` (${unit})` : ''}`, numberInput(text, now[key], { scale, min: 0 }, save(key)))),
      same ? weak(`${materialLimits(same)}. 출처: ${same[materialSource]}`) : weak(materialNote));
    return group(title, select, values);
  }

  // ---- 남은 일 ----

  function drawState(analysis) {
    const { data, check } = file;
    const todo = missingOf(app), cautions = analysis.cautions?.(app) ?? [];
    const problems = check.errors.filter((problem) => !(problem.where === substanceTable(analysis) && !data[problem.where]));
    const undo = make('div', { className: 'row' }, button('되돌리기', () => file.undo(), { title: '이 케이스의 마지막 고치기를 되돌립니다' }));
    const cautionLines = cautions.map((text) => make('p', { className: 'warning' }, text));
    if (!todo.length && !problems.length) return group('상태', make('p', {}, '빠진 조건이 없습니다.'), ...cautionLines, undo);
    return group('남은 일', make('ul', { className: 'todo' }, ...todo.map((text) => make('li', {}, text)),
      ...problems.map((problem) => make('li', { className: 'warning' }, `${problem.where}: ${problem.message}. ${problem.hint}`))), ...cautionLines, undo);
  }

  function draw() {
    if (!app.shape) return refill(body, weak('먼저 부품을 여십시오.'));
    if (!file.data) return refill(body, ...drawStart());
    const analysis = analysisOf(app);
    if (!analysis) return refill(body, weak(`이 케이스의 해석 (${file.solver})은 아직 화면에서 고치지 못합니다. 파일을 직접 고치거나 에이전트에게 맡기면 화면이 따라 바뀝니다.`));
    refill(body, drawState(analysis), drawMaterial(analysis), ...drawSections[file.solver](), canRemoveFeatures(app) ? featureSettings(app) : null);
  }

  app.on('shape', draw);
  app.on('case', draw);
  app.on('selection', draw);
  draw();
}
