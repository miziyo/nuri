// 구조 해석, 진동 해석, 흔들기 해석의 조건: 고정, 하중, 부품의 무게, 구할 진동수의 개수, 흔드는 진동수와 바닥의 흔들림.

import { make, short } from './dom.js';
import { AXES, commonNormal, fixedOf, loadText, loadsOf } from './conditions.js';
import { button, conditionCards, exact, group, numberInput, numberRow, weak } from './condition_cards.js';
import { expansionKey, hasTemperature, missingTemperature, temperatureSection } from './temperature_change.js';
import { missingSpectrum, spectrumSection } from './random_shaking.js';
import { missingYielding, yieldingSection } from './yielding.js';

const GRAVITY = 9.81;
const DEFAULT_MODES = 6; // 조작 solver_describe의 analysis.mode_count와 같다.
const directions = AXES.flatMap((axis, index) => [1, -1].map((sign) => ({ text: `${sign > 0 ? '+' : '−'}${axis} 방향`, vector: AXES.map((_, other) => (other === index ? sign : 0)) })));

export const structure = {
  title: '구조 해석',
  about: '힘을 받을 때의 변형과 응력',
  materialCase: 'case',       // 조작 material_list의 답에서 [material]에 적을 칸
  materialSource: 'source',
  materialKeys: [['youngs_modulus', '영률', 'GPa', 1e9], ['poisson_ratio', '푸아송 비', '', 1], ['density', '밀도', 'kg/m³', 1], ['yield_strength', '항복 강도', 'MPa', 1e6], expansionKey],
  materialNote: '항복 강도는 풀이에는 쓰지 않고 결과를 판정할 때 씁니다.',
  materialLimits: (entry) => entry.limits,
  missing,
  sections,
};

// 고유 진동. 고정은 구조 해석과 같다. 하중은 없어도 풀 수 있다.
export const vibration = {
  title: '진동 해석',
  about: '크게 떨리는 진동수 (고유 진동수)',
  materialCase: 'case',
  materialSource: 'source',
  materialKeys: [['youngs_modulus', '영률', 'GPa', 1e9], ['poisson_ratio', '푸아송 비', '', 1], ['density', '밀도', 'kg/m³', 1], expansionKey],
  materialNote: '단단하고 가벼울수록 진동수가 높습니다.',
  materialLimits: () => '20 °C의 값',
  missing: missingTemperature,
  cautions: (app) => (fixedOf(app).length ? [] : ['고정한 면이 없습니다. 이대로 풀면 공중에 뜬 부품의 진동수가 나옵니다. 어딘가에 붙어 있는 부품이면 그 면을 고정하십시오.']),
  sections: (app, redraw) => sections(app, redraw, { isVibration: true }),
  // 조립품: 일정한 하중이 이음을 누르고 진동수를 바꾸므로 화면에서 정한다.
  assemblySections: (app, redraw) => sections(app, redraw, { isVibration: true, hasLoads: true }),
};

// 흔드는 진동수마다의 변위와 응력. 고정한 면을 흔들거나, 면에 흔들리는 힘을 준다.
export const shaking = {
  title: '흔들기 해석',
  about: '흔들 때 얼마나 떨리고 힘을 받는지',
  materialCase: 'case',
  materialSource: 'source',
  materialKeys: structure.materialKeys.filter((entry) => entry !== expansionKey),
  materialNote: structure.materialNote,
  materialLimits: structure.materialLimits,
  materialRows: { shown: surfaceRow, values: fatigueRows },
  asked: ['analysis', 'analysis.frequency_range'], // missing이 글로 알리는 자리
  missing: missingShaking,
  sections: (app, redraw) => sections(app, redraw, { isShaking: true }),
};

// 차량이나 운송처럼 불규칙한 흔들림. 하중은 모두 일정한 하중이다.
export const randomShaking = {
  ...shaking,
  title: '불규칙한 진동 해석',
  about: '차량이나 운송 중의 흔들림을 견디는지',
  asked: ['base', 'base.direction', 'base.acceleration_spectrum'],
  missing: (app) => [...missingSpectrum(app), ...(fixedOf(app).length ? [] : ['고정할 면을 정하십시오.'])],
  sections: (app, redraw) => sections(app, redraw, { isRandom: true }),
};

// ---- 피로: 오래 흔들릴 때 견디는 응력을 정하는 값 ----

const SURFACES = [[200e-6, '압연하거나 단조한 그대로 (Rz 200 µm)'], [100e-6, '기계로 깎음 (Rz 100 µm)'], [12.5e-6, '갈아서 다듬음 (Rz 12.5 µm)']];
const FATIGUE_GROUPS = [['steel', '압연한 강'], ['stainless_steel', '스테인리스강'], ['aluminium', '알루미늄']];

// 표면은 재질 표에 없다. 부품마다 다르므로 늘 보인다.
function surfaceRow(now, file) {
  if (now.fatigue_strength !== undefined) return null; // 시험한 값에는 표면의 영향이 들어 있다.
  const rough = now.surface_roughness ?? SURFACES[0][0], isListed = SURFACES.some(([value]) => value === rough);
  return make('div', { className: 'row' }, make('span', {}, '표면'), make('select', { 'aria-label': '부품의 표면', className: 'grow', title: '거칠수록 오래 흔들릴 때 약합니다. 다시 풀지 않고 판정만 바뀝니다.',
    onchange: (event) => file.edit({ set: 'material.surface_roughness', value: Number(event.target.value) }) },
  ...(isListed ? SURFACES : [...SURFACES, [rough, `Rz ${short(rough * 1e6)} µm`]]).map(([value, text]) => make('option', { value: String(value), selected: value === rough }, text))));
}

function fatigueRows(now, save) {
  const groups = make('select', { 'aria-label': '피로 강도의 재질 묶음', onchange: (event) => save('fatigue_group')(event.target.value || null) },
    make('option', { value: '', selected: !now.fatigue_group }, '모름'), ...FATIGUE_GROUPS.map(([value, text]) => make('option', { value, selected: value === now.fatigue_group }, text)));
  return [numberRow('인장 강도 (MPa)', numberInput('인장 강도', now.tensile_strength, { scale: 1e6, min: 0 }, save('tensile_strength'))),
    numberRow('피로 강도의 재질 묶음', groups),
    numberRow('시험한 피로 강도 (MPa)', numberInput('시험한 피로 강도', now.fatigue_strength, { scale: 1e6, min: 0, placeholder: '없으면 비움' }, save('fatigue_strength')))];
}

const isShaken = (app) => Boolean(app.case.data.base?.acceleration?.some((value) => value));
// 일정한 하중 (steady)만 있으면 흔들리지 않는다. 화면 밖에서 적은 케이스는 부품 전체를 흔드는 힘 (body.gravity)을 쓰기도 한다.
const hasShakingLoad = (app) => {
  const { body } = app.case.data;
  return loadsOf(app).some((entry) => !entry.steady) || Boolean(!body?.steady && body?.gravity?.some((value) => value));
};

function missingShaking(app) {
  return [...(app.case.data.analysis?.frequency_range ? [] : ['흔드는 진동수의 범위를 적으십시오.']), ...(fixedOf(app).length ? [] : ['고정할 면을 정하십시오.']),
    ...(isShaken(app) || hasShakingLoad(app) ? [] : ['고정한 면을 흔들지, 면에 흔드는 힘을 줄지 정하십시오.'])];
}

// 풀기 전에 꼭 정할 것
function missing(app) {
  const { data } = app.case, found = [];
  const isMoved = data.body?.gravity?.some((value) => value) || fixedOf(app).some((entry) => entry.displacement);
  if (!fixedOf(app).length) found.push('고정할 면을 정하십시오.');
  if (!loadsOf(app).length && !isMoved && !hasTemperature(app)) found.push('하중을 정하십시오.');
  return [...found, ...missingTemperature(app), ...missingYielding(app)];
}

// 패널을 한 번 열 때 부른다. 돌려준 함수가 그릴 때마다 요소의 목록을 만든다.
function sections(app, redraw, { isVibration = false, isShaking = false, isRandom = false, hasLoads = false } = {}) {
  const file = app.case, { chosenFaces, append, editEntry, card } = conditionCards(app), drawTemperature = isShaking || isRandom ? null : temperatureSection(app, redraw);

  function drawFixed() {
    const cards = fixedOf(app).map((entry, index) => {
      const held = entry.components ?? AXES;
      const toggle = (axis) => editEntry('fixed', entry, index, (current) => {
        const value = AXES.filter((other) => (other === axis) !== (current.components ?? AXES).includes(other));
        return value.length ? [{ set: `fixed[${index + 1}].components`, value }] : [];
      });
      const moves = entry.displacement?.some((value) => value) ? weak(`정해진 변위: ${entry.displacement.map((value) => short(value * 1000)).join(', ')} mm`) : null;
      return card({ kind: 'fixed', entry, index, name: '고정' }, make('div', { className: 'row' }, make('span', { className: 'weak' }, '묶을 방향'), ...AXES.map((axis) => make('label', {},
        make('input', { type: 'checkbox', checked: held.includes(axis), disabled: held.length === 1 && held[0] === axis, 'aria-label': `고정 ${index + 1}의 ${axis} 방향`, onchange: () => toggle(axis) }), axis))), moves);
    });
    return group('고정', ...cards, app.selected.length ? button(`고른 면 ${app.selected.length}개 고정하기`, () => append('fixed', {}), { className: 'main' })
      : weak(cards.length ? '더 고정하려면 3D에서 면을 고르십시오.' : '벽이나 볼트에 붙어 움직이지 않는 면을 3D에서 고르십시오.'));
  }

  function loadValue(entry, index) {
    const place = `load[${index + 1}]`;
    for (const [key, text, unit, scale] of [['force', '힘', 'N', 1], ['traction', '면적당 힘', 'MPa', 1e6]]) {
      if (Array.isArray(entry[key])) {
        return AXES.map((axis, at) => numberRow(`${text} ${axis} (${unit})`,
          numberInput(`하중 ${index + 1}의 ${axis} 방향 ${text}`, entry[key][at], { scale }, (value) => editEntry('load', entry, index, (current) => [{ set: `${place}.${key}`, value: current[key].map((old, other) => (other === at ? value ?? 0 : old)) }]))));
      }
    }
    return [numberRow('압력 (MPa, 음수는 당김)', numberInput(`하중 ${index + 1}의 압력`, entry.pressure, { scale: 1e6 }, (value) => value !== null && editEntry('load', entry, index, () => [{ set: `${place}.pressure`, value }])))];
  }

  // 새 하중의 값은 케이스에 적기 전까지 여기에 둔다.
  const draft = { kind: 'force', size: '', way: 'in', steady: false };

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
      if (isShaking && draft.steady) value.steady = true;
      draft.size = '';
      if (!await append('load', value)) draft.size = String(amount);
    };
    return make('form', { className: 'card load', onsubmit: add }, make('strong', {}, `고른 면 ${app.selected.length}개에 하중 주기`),
      make('div', { className: 'row' },
        make('select', { 'aria-label': '하중의 종류', onchange: (event) => { draft.kind = event.target.value; redraw(); } }, make('option', { value: 'force', selected: isForce }, '힘 (면 전체의 합)'), make('option', { value: 'pressure', selected: !isForce }, '압력 (양수는 누름)')),
        isForce ? make('select', { 'aria-label': '힘의 방향', onchange: (event) => { draft.way = event.target.value; } }, ...ways.map((way) => make('option', { value: way.value, selected: way.value === draft.way }, way.text))) : null),
      isShaking ? make('select', { 'aria-label': '흔들리는지', onchange: (event) => { draft.steady = event.target.value === 'steady'; } }, make('option', { value: 'shaking', selected: !draft.steady }, '이 크기로 흔들림'), make('option', { value: 'steady', selected: draft.steady }, '흔들리지 않는 일정한 하중')) : null,
      make('div', { className: 'row keep' }, make('input', { type: 'number', step: 'any', value: draft.size, 'aria-label': '하중의 크기', className: 'grow', oninput: (event) => { draft.size = event.target.value; } }), make('span', {}, isForce ? 'N' : 'MPa'),
        make('button', { type: 'submit', className: 'main' }, '하중 더하기')));
  }

  function drawLoads() {
    const steady = (entry, index) => make('label', { className: 'row' }, make('input', { type: 'checkbox', checked: Boolean(entry.steady), 'aria-label': `하중 ${index + 1}은 일정함`,
      onchange: (event) => { const place = `load[${index + 1}].steady`, isSteady = event.target.checked; editEntry('load', entry, index, () => [isSteady ? { set: place, value: true } : { remove: place }]); } }), '흔들리지 않는 일정한 하중');
    const cards = loadsOf(app).map((entry, index) => card({ kind: 'load', entry, index, name: '하중' }, make('span', {}, loadText(entry)), ...loadValue(entry, index), isShaking ? steady(entry, index) : null));
    if (isShaking) {
      return group('하중', ...cards, app.selected.length ? drawNewLoad() : weak('밀거나 당기는 면이 있으면 3D에서 고르십시오. 흔들리는 하중의 크기는 가장 셀 때의 값입니다. 늘 걸려 있는 하중도 넣어야 피로를 바르게 판정합니다.'), drawGravity());
    }
    if (isRandom) {
      return group('일정한 하중', ...cards, app.selected.length ? drawNewLoad() : weak('늘 걸려 있는 하중이 있으면 3D에서 면을 고르십시오. 이 하중도 넣어야 피로를 바르게 판정합니다.'), drawGravity());
    }
    if (isVibration) {
      return group('일정한 하중', ...cards, app.selected.length ? drawNewLoad() : weak('늘 걸려 있는 하중이 있으면 3D에서 면을 고르십시오. 당기면 진동수가 오르고, 누르면 내립니다.'), drawGravity());
    }
    return group('하중', ...cards, app.selected.length ? drawNewLoad() : weak(cards.length ? '하중을 더하려면 3D에서 면을 고르십시오.' : '힘이나 압력을 받는 면을 3D에서 고르십시오.'), drawGravity());
  }

  // 흔들기 해석에서 무게는 일정한 하중 (body.steady)이다.
  function drawGravity() {
    const { body } = file.data, gravity = body?.gravity ?? [0, 0, 0], isOn = gravity.some((value) => value);
    if (isShaking && isOn && !body.steady) {
      return make('div', { className: 'group' }, weak('케이스 파일에 부품 전체를 흔드는 힘 (body.gravity)이 있습니다.'), button('일정한 무게로 바꾸기', () => file.edit({ set: 'body.steady', value: true })));
    }
    const way = directions.findIndex(({ vector }) => vector.every((part, axis) => Math.sign(gravity[axis]) === part));
    const save = (vector) => file.edit(() => [{ set: 'body.gravity', value: vector.map((part) => part * GRAVITY) }, ...(isShaking ? [{ set: 'body.steady', value: true }] : [])]);
    return make('div', { className: 'group' }, make('div', { className: 'row' }, make('label', {}, make('input', { type: 'checkbox', checked: isOn, 'aria-label': '부품의 무게', onchange: (event) => (event.target.checked ? save([0, 0, -1]) : file.edit({ remove: isShaking ? 'body' : 'body.gravity' })) }), '부품의 무게도 넣기'),
      isOn ? make('select', { 'aria-label': '중력의 방향', onchange: (event) => save(directions[Number(event.target.value)].vector) }, way < 0 ? make('option', { selected: true, disabled: true }, gravity.map((value) => short(value)).join(', ')) : null,
        ...directions.map((direction, index) => make('option', { value: String(index), selected: index === way }, direction.text))) : null),
      isOn && file.data.material && !file.data.material.density ? make('p', { className: 'warning' }, '무게를 넣으려면 재질의 밀도가 필요합니다.') : null);
  }

  function drawModeCount() {
    const count = file.data.analysis?.mode_count ?? DEFAULT_MODES;
    const save = (value) => (Number.isInteger(value) && value > 0 ? file.edit({ set: 'analysis.mode_count', value }) : app.notice('개수는 1 이상의 정수로 적으십시오.', true));
    return group('구할 진동수', numberRow('낮은 것부터 몇 개', numberInput('구할 진동수의 개수', count, { step: 1, min: 1 }, save)));
  }

  const range = [null, null]; // 처음과 끝을 모두 적을 때까지 여기에 둔다.

  function drawRange() {
    const stored = file.data.analysis?.frequency_range;
    const save = (at) => (value) => {
      const next = [...(stored ?? range)];
      next[at] = value;
      if (!stored) range[at] = value;
      if (next.some((part) => part === null)) return stored ? app.notice('처음과 끝을 모두 적으십시오.', true) : null;
      if (next[0] < 0 || next[1] <= next[0]) return app.notice('끝 진동수는 처음 진동수보다 커야 합니다.', true);
      return file.edit((data) => [{ set: 'analysis.frequency_range', value: (data.analysis?.frequency_range ?? next).map((part, other) => (other === at ? value : part)) }]);
    };
    const now = stored ?? range;
    return group('흔드는 진동수', ...['처음', '끝'].map((name, at) => numberRow(`${name} (Hz)`, numberInput(`${name} 진동수`, now[at] ?? undefined, { min: 0 }, save(at)))),
      weak('이 사이의 모든 진동수에서 얼마나 떨리는지 구합니다. 도는 기계는 분당 회전수 ÷ 60이 진동수입니다.'));
  }

  // 고정한 면을 함께 흔들기. 크기는 중력 가속도의 배수로 적는다.
  function drawBase() {
    const acceleration = file.data.base?.acceleration ?? [0, 0, 0], isOn = acceleration.some((value) => value), amount = Math.hypot(...acceleration);
    const way = acceleration.filter((value) => value).length === 1 ? acceleration.findIndex((value) => value) : -1;
    // vectorFrom: 지금의 가속도와 그 크기 -> 새 가속도. 앞의 고치기가 끝난 뒤의 값에서 만든다.
    const save = (vectorFrom) => file.edit((data) => {
      const now = data.base?.acceleration ?? [0, 0, 0];
      return [{ set: 'base.acceleration', value: vectorFrom(now, Math.hypot(...now) || GRAVITY).map(exact) }];
    });
    const saveSize = (value) => (value > 0 ? save((now, size) => now.map((part) => part / size * value)) : app.notice('흔드는 크기는 0보다 커야 합니다.', true));
    return group('바닥 흔들기', make('label', { className: 'row' }, make('input', { type: 'checkbox', checked: isOn, 'aria-label': '고정한 면을 흔들기', onchange: (event) => (event.target.checked ? save(() => [0, 0, GRAVITY]) : file.edit({ remove: 'base' })) }), '고정한 면을 흔들기'),
      isOn ? make('div', { className: 'row' }, make('span', { className: 'grow' }, '방향'), make('select', { 'aria-label': '흔드는 방향', onchange: (event) => { const chosen = event.target.value; save((now, size) => AXES.map((axis) => (axis === chosen ? size : 0))); } },
        way < 0 ? make('option', { selected: true, disabled: true }, '비스듬함') : null, ...AXES.map((axis, at) => make('option', { value: axis, selected: at === way }, `${axis} 방향`)))) : null,
      isOn ? numberRow('크기 (g)', numberInput('흔드는 크기', amount, { scale: GRAVITY, min: 0 }, saveSize)) : null,
      weak(isOn ? '1 g는 중력 가속도 9.81 m/s²입니다. 모든 진동수에서 이 크기로 흔듭니다.' : '떨리는 기계나 차에 붙은 부품이면 켜십시오.'));
  }

  if (isRandom) {
    const drawSpectrum = spectrumSection(app);
    return () => [drawFixed(), drawSpectrum(), drawLoads()];
  }
  if (isShaking) return () => [drawRange(), drawFixed(), drawBase(), drawLoads()];
  // 하중은 진동수를 조금 바꾼다 (당기면 오르고 누르면 내린다). 부품이 하나면 화면에서는 정하지 않고, 파일에 있으면 보인다.
  if (isVibration) return () => [drawFixed(), ...(hasLoads || loadsOf(app).length ? [drawLoads()] : []), ...(hasLoads || hasTemperature(app) ? [drawTemperature()] : []), drawModeCount()];
  const drawYielding = file.solver === 'solid3d_static' ? yieldingSection(app) : null; // 부품이 여럿인 접촉 해석에서는 아직 풀지 못한다.
  return () => [drawFixed(), drawLoads(), drawTemperature(), ...(drawYielding ? [drawYielding()] : [])];
}
