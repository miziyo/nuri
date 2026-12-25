// 금속의 영구 변형 (소성): 항복한 뒤에 얼마나 더 버티는지와, 하중을 준 뒤 없앨지. 케이스의 [material] plastic_stress, plastic_strain과 [analysis] load_factors에 적는다.

import { make, short } from './dom.js';
import { button, exact, group, numberInput, numberRow, weak } from './condition_cards.js';
import { rowsFromText } from './time_profile.js';

// 항복한 뒤의 기울기와 그 끝의 영구 변형률. EN 1993-1-5 C.6의 두 모형이다. 끝 뒤에서는 응력이 일정하다.
const MODELS = { flat: { slope: 1 / 10000, end: 0.1 }, hardening: { slope: 1 / 100, end: 0.05 } };
const DEFAULT_SAFETY_FACTOR = 1.5; // 조작 result_read의 판정과 같다.
const same = (first, second) => JSON.stringify(first) === JSON.stringify(second);
const strainsOf = (material) => material.plastic_strain ?? [0];

function curveOf(kind, { yield_strength: strength, youngs_modulus: modulus }) {
  const { slope, end } = MODELS[kind];
  return strength && modulus ? { plastic_stress: [strength, exact(strength + slope * modulus * end)], plastic_strain: [0, end] } : null;
}
const kindOf = (material = {}) => {
  if (!material.plastic_stress) return 'none';
  const table = { plastic_stress: material.plastic_stress, plastic_strain: strainsOf(material) };
  return Object.keys(MODELS).find((kind) => same(curveOf(kind, material), table)) ?? 'points';
};
const curveEdits = (curve) => Object.entries(curve).map(([key, value]) => ({ set: `material.${key}`, value }));

export const isYielding = (app) => ['solid3d_static', 'solid3d_contact'].includes(app.case.solver) && kindOf(app.case.data.material) !== 'none';

// 조립품에서 재질을 따로 정한 부품은 모든 부품의 항복 곡선을 물려받지 않는다. 그래서 그 재질의 항복 강도로 만든 곡선을 함께 적는다. 직접 적은 곡선은 재질 하나의 시험 값이므로 물려주지 않고 식을 쓴다.
export function partMaterialWithCurve(shared, material) {
  const kind = kindOf(shared);
  return kind === 'none' ? material : { ...material, ...curveOf(kind in MODELS ? kind : 'hardening', material) };
}
const hasOwnMaterial = ({ material }) => material && ['name', 'youngs_modulus'].some((key) => key in material);

// 모든 부품의 재질이 `shared`로 바뀔 때, 재질을 따로 정한 부품의 곡선을 고친다.
const partEdits = ({ part: parts = [] }, shared) => parts.flatMap(({ material, ...entry }, at) => {
  if (!hasOwnMaterial({ ...entry, material })) return [];
  const { plastic_stress: stresses, plastic_strain: strains, ...rest } = material, value = partMaterialWithCurve(shared, rest);
  return same(value, material) ? [] : [{ set: `part[${at + 1}].material`, value }];
});

// 재질을 고치는 `edits`에, 항복 곡선을 새 항복 강도와 영률에 맞추는 고치기를 더한다. 직접 적은 곡선은 그대로 둔다.
export function withYielding(before = {}, edits) {
  const kind = kindOf(before);
  if (!(kind in MODELS)) return edits;
  const after = { ...before };
  for (const { set, remove, value } of edits) {
    const key = (set ?? remove).replace(/^material\./, '');
    if (set) after[key] = value; else delete after[key];
  }
  const curve = curveOf(kind, after);
  return curve ? [...edits, ...curveEdits(curve)] : edits;
}

export function missingYielding(app) {
  if (!isYielding(app)) return [];
  const { material, defeaturing } = app.case.data, strains = strainsOf(material), stresses = material.plastic_stress;
  const isRising = strains[0] === 0 && strains.every((value, at) => at === 0 || value > strains[at - 1]);
  return [...(strains.length === stresses.length && isRising ? [] : ['항복 곡선의 영구 변형률은 0에서 시작해 점점 커져야 합니다.']),
    ...(defeaturing ? ['영구 변형을 풀 때는 작은 특징을 지울 수 없습니다. 아래의 "작은 특징"에서 끄십시오.'] : [])];
}

export function yieldingSection(app) {
  const file = app.case, isAssembly = file.solver === 'solid3d_contact';
  let isWriting = false; // 직접 적는 중에는 곡선이 두 모형 가운데 하나와 같아져도 표를 그대로 보인다.
  const requiredFactor = () => file.data.criteria?.safety_factor ?? DEFAULT_SAFETY_FACTOR;

  function choose(kind) {
    isWriting = kind === 'points';
    if (kind === 'none') {
      return file.edit(({ material = {}, analysis = {}, ...data }) => [...partEdits(data, {}), ...['plastic_stress', 'plastic_strain'].filter((key) => key in material).map((key) => ({ remove: `material.${key}` })),
        ...['load_factors', 'load_steps'].filter((key) => key in analysis).map((key) => ({ remove: `analysis.${key}` }))]);
    }
    const { material = {} } = file.data;
    if (!curveOf('flat', material)) return app.notice('재질의 항복 강도를 먼저 적으십시오.', true);
    // 직접 적기는 지금의 곡선에서 점 하나를 더해 시작한다.
    return file.edit(({ material: now, ...data }) => {
      const withParts = (curve) => [...curveEdits(curve), ...partEdits(data, { ...now, ...curve })];
      if (kind in MODELS) return withParts(curveOf(kind, now));
      const { plastic_stress: stresses, plastic_strain: strains } = curveOf('hardening', now);
      return withParts({ plastic_stress: [...stresses, stresses.at(-1)], plastic_strain: [...strains, 0.1] });
    });
  }

  function drawPoints({ plastic_stress: stresses, ...material }) {
    const strains = strainsOf({ ...material, plastic_stress: stresses });
    const save = (change) => file.edit(({ material: now }) => { const rows = now.plastic_stress.map((stress, at) => [stress, strainsOf(now)[at] ?? 0]); change(rows); return curveEdits({ plastic_stress: rows.map(([stress]) => stress), plastic_strain: rows.map(([, strain]) => strain) }); });
    const set = (at, part) => (value) => (value === null ? app.notice('값을 적으십시오.', true) : save((rows) => { rows[at][part] = value; }));
    const paste = (event) => {
      const pasted = rowsFromText(event.clipboardData.getData('text')); // 두 칸을 time과 value로 읽는다.
      if (!pasted) return;
      event.preventDefault();
      save((rows) => { rows.splice(0, rows.length, ...pasted.map(({ time, value }) => [exact(value * 1e6), exact(time / 100)])); });
    };
    return [make('div', { className: 'time-table', onpaste: paste }, make('div', { className: 'row keep weak' }, make('span', {}, '영구 변형률 (%)'), make('span', {}, '응력 (MPa)')),
      ...stresses.map((stress, at) => make('div', { className: 'row keep' }, numberInput(`점 ${at + 1}의 영구 변형률`, strains[at], { scale: 0.01, min: 0, disabled: at === 0 }, set(at, 1)), numberInput(`점 ${at + 1}의 응력`, stress, { scale: 1e6, min: 0 }, set(at, 0)),
        button('×', () => save((rows) => { rows.splice(at, 1); }), { disabled: at === 0, title: '이 점 지우기', 'aria-label': `곡선의 점 ${at + 1} 지우기` })))),
    button('점 더하기', () => save((rows) => { const [stress, strain] = rows.at(-1); rows.push([stress, exact(strain + 0.05)]); }), { 'aria-label': '곡선의 점 더하기' }),
    weak('응력은 진응력입니다. 점 사이는 직선이고, 마지막 점 뒤에서는 응력이 일정합니다. 엑셀에서 두 칸을 복사해 붙여 넣을 수도 있습니다.')];
  }

  function drawCourse(factors = [1]) {
    const kind = same(factors, [1]) ? 'once' : same(factors, [1, 0]) ? 'released' : factors.length === 1 ? 'raised' : 'other';
    const pick = (event) => {
      const value = { once: [1], released: [1, 0], raised: [requiredFactor()] }[event.target.value];
      return file.edit(({ analysis }) => (same(value, [1]) ? (analysis?.load_factors ? [{ remove: 'analysis.load_factors' }] : []) : [{ set: 'analysis.load_factors', value }]));
    };
    const options = [['once', '정한 하중을 줌'], ['released', '하중을 준 뒤 없앰 (남는 변형 보기)'], ['raised', '하중을 키워서 줌 (안전한지 보기)'], ...(kind === 'other' ? [['other', `배율 ${factors.map((value) => short(value)).join(' → ')}`]] : [])];
    const save = (value) => (value > 0 ? file.edit({ set: 'analysis.load_factors', value: [value] }) : app.notice('배수는 0보다 커야 합니다.', true));
    return [make('div', { className: 'row' }, make('select', { 'aria-label': '하중을 주는 차례', className: 'grow', onchange: pick }, ...options.map(([value, text]) => make('option', { value, selected: value === kind, disabled: value === 'other' }, text)))),
      kind === 'raised' ? numberRow('하중의 배수', numberInput('하중의 배수', factors[0], { min: 0 }, save)) : null,
      weak(kind === 'raised' ? `이 배수에서도 버티면 여유가 있는 것입니다. 안전 기준은 ${short(requiredFactor())}배입니다. 결과의 변위와 응력은 키운 하중의 값입니다.`
        : `안전한지 판정하려면 "하중을 키워서 줌"을 고르십시오.${kind === 'released' ? ' 결과는 하중을 없앤 뒤에 남는 변위와 응력입니다.' : ''}${file.data.bolt?.length ? ' 볼트를 조이는 힘에는 배수를 곱하지 않습니다.' : ''}`)];
  }

  // 볼트를 조이거나 억지로 끼우기만 하는 조립품에는 배수를 곱할 하중이 없다.
  const hasCourse = () => !isAssembly || file.data.analysis?.load_factors || ['load', 'body', 'temperature'].some((key) => Object.keys(file.data[key] ?? {}).length)
    || file.data.fixed?.some(({ displacement }) => displacement?.some((value) => value !== 0));

  // 조립품: 부품마다의 재질로 따로 만든 곡선을 알린다.
  function drawParts(material) {
    const own = (file.data.part ?? []).filter(hasOwnMaterial), name = ({ name: given, solid }) => given ?? app.contacts.names[solid - 1] ?? solid;
    const elastic = own.filter((entry) => !entry.material.plastic_stress).map(name);
    return [...(own.length > elastic.length ? [weak(`재질을 따로 정한 부품은 그 재질의 항복 강도를 씁니다.${kindOf(material) === 'points' ? ' 시험 값 대신 "항복한 뒤 조금씩 단단해짐"의 식을 씁니다.' : ''}`)] : []),
      ...(elastic.length ? [make('p', { className: 'warning' }, `항복 강도가 없어서 영구 변형을 풀지 않는 부품: ${elastic.join(', ')}`)] : [])];
  }

  return () => {
    const material = file.data.material ?? {}, found = kindOf(material), kind = isWriting && found !== 'none' ? 'points' : found;
    const options = [['none', '영구 변형을 풀지 않음'], ['flat', '항복하면 더 버티지 못함 (안전한 쪽)'], ['hardening', '항복한 뒤 조금씩 단단해짐'], ['points', '직접 적은 시험 값']];
    return group('영구 변형', make('div', { className: 'row' }, make('select', { 'aria-label': '항복한 뒤의 재질', className: 'grow', onchange: (event) => choose(event.target.value) }, ...options.map(([value, text]) => make('option', { value, selected: value === kind }, text)))),
      ...(kind === 'none' ? [weak('응력이 항복 강도를 넘으면 금속은 영구히 휘거나 늘어납니다. 그 뒤의 변형을 보려면 고르십시오. 풀이가 몇 분 걸립니다.')]
        : [...(kind === 'points' ? drawPoints(material) : [weak(kind === 'flat' ? '강구조 기준 EN 1993-1-5 C.6의 식입니다. 실제 금속은 이보다 더 버팁니다.' : '강구조 기준 EN 1993-1-5 C.6의 식입니다. 기울기는 영률의 1/100입니다.')]), ...(isAssembly ? drawParts(material) : []), ...(hasCourse() ? drawCourse(file.data.analysis?.load_factors) : [])]));
  };
}
