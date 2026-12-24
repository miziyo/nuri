// 구조 해석의 온도 변화 (열팽창): 고르게 오른 온도나, 같은 형상의 열전도 해석이 푼 온도. 케이스의 [temperature]에 적는다.

import { call } from './operations.js';
import { make } from './dom.js';
import { KELVIN } from './conditions.js';
import { group, numberInput, numberRow, weak } from './condition_cards.js';

const ROOM_K = 20 + KELVIN;
const HEAT_SOLVERS = ['heat3d_steady', 'heat3d_transient'];
const shapeFile = (data) => data.geometry?.step ?? data.geometry?.stl;
const kindOf = (table) => (!table || !Object.keys(table).length ? 'none' : table.heat_case !== undefined ? 'case' : 'even');

// 온도 때문에 부품이 늘어나거나 줄어드는지.
export const hasTemperature = (app) => {
  const table = app.case.data.temperature ?? {};
  return Boolean(table.heat_case || table.rise || table.radial_gradient || table.gradient?.some((value) => value));
};

// 전체의 재질과 부품마다의 재질: [{ place, name (부품), table (그 자리에 적은 재질), used (풀 때 쓰는 재질: 부품에 없는 값은 전체의 값이다) }]
const materialTables = (data) => [...(data.material ? [{ place: 'material', table: data.material, used: data.material }] : []),
  ...(data.part ?? []).flatMap((part, index) => (part.material ? [{ place: `part[${index + 1}].material`, name: part.name ?? part.solid, table: part.material.youngs_modulus === undefined ? { ...data.material, ...part.material } : part.material, used: { ...data.material, ...part.material } }] : []))];

export function missingTemperature(app) {
  const { data } = app.case, kind = kindOf(data.temperature);
  if (kind === 'none') return [];
  const missing = materialTables(data).filter(({ used }) => used.thermal_expansion === undefined);
  return [...(kind === 'case' && data.temperature.reference === undefined ? ['응력이 없던 온도를 적으십시오.'] : []),
    ...missing.map(({ name }) => `${name ? `${name}의 재질` : '재질'}에 선팽창 계수가 없습니다. 재질을 다시 고르거나 값을 적으십시오.`)];
}

export function temperatureSection(app, redraw) {
  const file = app.case;
  let materials = [], cases = null, readFor = null, wantsCase = false;
  call('material_list').then((found) => { materials = found.materials; }, (error) => app.fail(error));

  // 같은 형상으로 만든 열전도 해석
  async function readCases() {
    const path = readFor = shapeFile(file.data);
    try {
      const { files } = await call('file_list', { kind: 'case' });
      if (path !== readFor) return;
      cases = files.filter((entry) => entry.shape_file === path && HEAT_SOLVERS.includes(entry.solver));
      redraw();
    } catch (error) {
      app.fail(error);
    }
  }
  app.on('files', () => { readFor = null; });

  // 선팽창 계수가 없는 재질이 표의 재질이면 그 값을 함께 적는다.
  const expansions = (data) => materialTables(data).filter(({ table }) => table.thermal_expansion === undefined).flatMap(({ place, table }) => {
    const known = materials.find((entry) => entry.name === table.name && entry.case.youngs_modulus === table.youngs_modulus);
    return known ? [{ set: `${place}.thermal_expansion`, value: known.case.thermal_expansion }] : [];
  });
  const write = (values) => file.edit((data) => [...Object.keys(data.temperature ?? {}).filter((key) => !(key in values)).map((key) => ({ remove: `temperature.${key}` })),
    ...Object.entries(values).map(([key, value]) => ({ set: `temperature.${key}`, value })), ...expansions(data)]);

  function choose(kind) {
    wantsCase = kind === 'case';
    if (kind === 'none') return file.data.temperature ? file.edit((data) => (data.temperature ? [{ remove: 'temperature' }] : [])) : redraw();
    if (kind === 'even') return write({ rise: 0 });
    if (cases?.length) return write({ heat_case: cases[0].path, reference: file.data.temperature?.reference ?? ROOM_K });
    return redraw();
  }

  function drawEven(table) {
    const isUneven = table.radial_gradient || table.gradient?.some((value) => value);
    const save = (value) => file.edit({ set: 'temperature.rise', value: value ?? 0 });
    return [numberRow('오른 온도 (°C)', numberInput('오른 온도', table.rise ?? 0, {}, save)), weak('응력이 없던 때보다 오른 온도입니다. 식었으면 음수로 적으십시오.'),
      isUneven ? weak('케이스 파일에 자리마다 다른 온도도 적혀 있습니다.') : null];
  }

  function drawCase(table) {
    const list = cases ?? [], isListed = list.some((entry) => entry.path === table.heat_case), solver = list.find((entry) => entry.path === table.heat_case)?.solver;
    if (!list.length && !table.heat_case) return [make('p', { className: 'warning' }, cases ? '이 형상으로 만든 열전도 해석이 없습니다. 파일 목록에서 이 형상을 열어 열전도 해석을 먼저 만드십시오.' : '열전도 해석을 찾는 중입니다…')];
    const select = make('select', { 'aria-label': '온도를 가져올 해석', className: 'grow', onchange: (event) => write({ heat_case: event.target.value, reference: table.reference ?? ROOM_K }) },
      isListed ? null : make('option', { value: '', selected: true, disabled: true }, table.heat_case ?? '고르십시오'), ...list.map((entry) => make('option', { value: entry.path, selected: entry.path === table.heat_case }, entry.path)));
    const saveReference = (value) => (value === null ? app.notice('응력이 없던 온도를 적으십시오.', true) : file.edit({ set: 'temperature.reference', value }));
    const saveTime = (value) => file.edit((data) => (value === null ? (data.temperature?.time === undefined ? [] : [{ remove: 'temperature.time' }]) : [{ set: 'temperature.time', value }]));
    return [make('div', { className: 'row' }, select), numberRow('응력이 없던 온도 (°C)', numberInput('응력이 없던 온도', table.reference, { offset: KELVIN }, saveReference)),
      solver === 'heat3d_transient' ? numberRow('몇 초일 때 (비우면 마지막)', numberInput('온도를 가져올 시각', table.time, { min: 0 }, saveTime)) : null,
      weak('풀 때 열전도를 먼저 풀고 그 온도로 늘어난 양을 구합니다. 조립한 때의 온도가 대개 응력이 없던 온도입니다.')];
  }

  return () => {
    if (shapeFile(file.data) !== readFor) readCases();
    const table = file.data.temperature ?? {}, written = kindOf(table), kind = written === 'none' && wantsCase ? 'case' : written;
    const options = [['none', '온도가 변하지 않음'], ['even', '부품 전체가 고르게 더워지거나 식음'], ['case', '열전도 해석이 푼 온도']];
    const select = make('select', { 'aria-label': '온도의 변화', className: 'grow', onchange: (event) => choose(event.target.value) }, ...options.map(([value, text]) => make('option', { value, selected: value === kind }, text)));
    return group('온도', make('div', { className: 'row' }, select), ...(kind === 'even' ? drawEven(table) : kind === 'case' ? drawCase(table) : []));
  };
}

export const expansionKey = ['thermal_expansion', '선팽창 계수', '10⁻⁶/K', 1e-6];
