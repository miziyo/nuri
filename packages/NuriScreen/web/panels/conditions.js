// 패널 "조건": 재질과 조건을 정한다. 값은 모두 케이스 파일에 적는다. 형상만 열었으면 new_analysis.js로 해석을 만든다.
// 해석마다 다른 조건은 structure_conditions.js, heat_conditions.js, flow_conditions.js에 있다.

import { call } from '../operations.js';
import { make, refill } from '../dom.js';
import { button, group, numberInput, numberRow, oldShapeNote, weak } from '../condition_cards.js';
import { isSameMaterial } from '../part_materials.js';
import { canRemoveFeatures, featureSettings } from '../small_features.js';
import { analysisStart } from '../new_analysis.js';
import { isYielding, withYielding } from '../yielding.js';
import { analysisOf, missingOf, SUBSTANCES, substanceTable } from '../analyses.js';

// 재질마다 있거나 없는 강도
const STRENGTH_KEYS = ['yield_strength', 'tensile_strength', 'fatigue_group', 'fatigue_strength'];

export function show(body, app) {
  const substances = { material: [], fluid: [] };
  call('material_list').then((found) => { substances.material = found.materials; draw(); }, (error) => app.fail(error));
  call('fluid_list').then((found) => { substances.fluid = found.fluids; draw(); }, (error) => app.fail(error));
  const file = app.case, start = analysisStart(app);
  const drawers = new Map(); // 해석마다 처음 그릴 때 만든다.
  const drawSections = (analysis) => {
    if (!drawers.has(analysis)) drawers.set(analysis, analysis.sections(app, () => draw()));
    return drawers.get(analysis)();
  };

  // ---- 재질이나 유체 ----

  let isValuesOpen = null; // 사용자가 값의 칸을 펴거나 접었으면 다시 그려도 그대로 둔다.

  function drawMaterial(analysis) {
    const { materialCase, materialSource, materialKeys, materialNote, materialLimits, materialRows } = analysis;
    const table = substanceTable(analysis), title = SUBSTANCES[table], materials = substances[table];
    const now = file.data[table] ?? {};
    const matching = materials.filter((entry) => isSameMaterial(entry[materialCase], now, materialKeys));
    const same = matching.find((entry) => entry.name === now.name) ?? matching[0]; // 값이 같은 재질이 여럿이면 이름으로 가린다.
    const choose = (event) => {
      const chosen = materials.find((entry) => entry.name === event.target.value);
      if (!chosen) return;
      const values = chosen[materialCase];
      // 앞 재질의 강도가 남으면 새 재질을 그 값으로 판정한다. 표면은 재질이 아니라 부품의 것이라 남긴다.
      file.edit(({ [table]: before = {} }) => withYielding(before, [...STRENGTH_KEYS.filter((key) => before[key] !== undefined && values[key] === undefined).map((key) => ({ remove: `${table}.${key}` })),
        ...Object.entries(values).map(([key, value]) => ({ set: `${table}.${key}`, value }))]));
    };
    const select = make('select', { 'aria-label': title, className: 'grow', onchange: choose },
      make('option', { value: '', selected: !same, disabled: true }, file.data[table] ? '직접 적은 값' : '목록에서 고르십시오'),
      ...materials.map((entry) => make('option', { value: entry.name, selected: entry === same }, entry.description)));
    const save = (key) => (value) => file.edit(({ [table]: material = {} }) => {
      const edits = value === null ? (material[key] === undefined ? [] : [{ remove: `${table}.${key}` }]) : [{ set: `${table}.${key}`, value }];
      if (material.name !== undefined) edits.push({ remove: `${table}.name` }); // 값을 고치면 표의 재질이 아니다.
      return withYielding(material, edits);
    });
    const values = make('details', { open: isValuesOpen ?? (Boolean(file.data[table]) && !same) }, make('summary', { onclick: ({ target }) => { isValuesOpen = !target.parentElement.open; } }, '값 보기와 고치기'),
      ...materialKeys.map(([key, text, unit, scale]) => numberRow(`${text}${unit ? ` (${unit})` : ''}`, numberInput(text, now[key], { scale, min: 0 }, save(key)))),
      ...(materialRows?.values(now, save) ?? []),
      same ? weak(`${materialLimits(same)}. 출처: ${same[materialSource]}`) : weak(materialNote));
    return group(title, select, materialRows?.shown(now, file) ?? null, values);
  }

  // ---- 남은 일 ----

  function drawState(analysis) {
    const { data, check } = file;
    const todo = missingOf(app), cautions = analysis.cautions?.(app) ?? [];
    const problems = check.errors.filter((problem) => !(problem.where === substanceTable(analysis) && !data[problem.where]) && !(todo.length && analysis.asked?.includes(problem.where)));
    const undo = make('div', { className: 'row' }, button('되돌리기', () => file.undo(), { title: '이 케이스의 마지막 고치기를 되돌립니다' }));
    const cautionLines = cautions.map((text) => make('p', { className: 'warning' }, text));
    if (file.oldShapes.length) cautionLines.unshift(oldShapeNote(file));
    if (!todo.length && !problems.length) return group('상태', make('p', {}, '빠진 조건이 없습니다.'), ...cautionLines, undo);
    return group('남은 일', make('ul', { className: 'todo' }, ...todo.map((text) => make('li', {}, text)),
      ...problems.map((problem) => make('li', { className: 'warning' }, `${problem.where}: ${problem.message}. ${problem.hint}`))), ...cautionLines, undo);
  }

  function draw() {
    if (!app.shape) return refill(body, weak('먼저 부품을 여십시오.'));
    if (!file.data) {
      if (app.shape.path.toLowerCase().endsWith('.toml')) return refill(body, weak('이 파일은 해석 케이스가 아닙니다. STEP이나 STL 파일을 여십시오.'));
      start.show(app.shape.path);
      return refill(body, start.element);
    }
    const analysis = analysisOf(app);
    if (!analysis) return refill(body, weak(`이 케이스의 해석 (${file.solver})은 아직 화면에서 고치지 못합니다. 파일을 직접 고치거나 에이전트에게 맡기면 화면이 따라 바뀝니다.`));
    refill(body, drawState(analysis), drawMaterial(analysis), ...drawSections(analysis), canRemoveFeatures(app) && !(isYielding(app) && !file.data.defeaturing) ? featureSettings(app) : null);
  }

  app.on('shape', draw);
  app.on('case', draw);
  app.on('selection', draw);
  draw();
}
