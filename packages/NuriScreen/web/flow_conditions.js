// 관 속 흐름 (내부 유동)의 조건: 유체가 들어오는 곳과 나가는 곳. 형상은 유체가 채우는 공간이다.

import { make, short } from './dom.js';
import { commonNormal, facesOf, flowText, LITER_PER_MINUTE, portsOf } from './conditions.js';
import { conditionCards, exact, group, numberInput, numberRow, weak } from './condition_cards.js';

const KINDS = { inflow: '들어오는 곳', pressure: '나가는 곳 (압력을 정함)' };
const NAMES = { inflow: '들어오는 곳', pressure: '나가는 곳' };
const TURBULENT_REYNOLDS = 2300; // 둥근 관에서 난류가 생기기 시작하는 레이놀즈 수

export const flow = {
  title: '관 속 흐름 해석',
  about: '관이나 통로를 흐를 때의 압력 강하와 속도',
  table: 'fluid',
  materialCase: 'case',
  materialSource: 'source',
  materialKeys: [['density', '밀도', 'kg/m³', 1], ['viscosity', '동점성 계수', 'mm²/s', 1e-6]],
  materialNote: '점성은 온도에 따라 크게 바뀝니다. 쓰는 온도의 값을 적으십시오.',
  materialLimits: (fluid) => `${fluid.limits}의 값`,
  missing,
  cautions,
  sections,
};

const areaOf = (app, entry) => facesOf(app, entry).reduce((sum, place) => sum + app.face(place).area_m2, 0);

function missing(app) {
  const ports = portsOf(app), inlets = ports.filter((entry) => entry.type === 'inflow'), others = ports.filter((entry) => entry.type !== 'inflow');
  const pressures = new Set(others.map((entry) => entry.pressure ?? 0));
  if (!ports.length) return app.case.data.wall?.length ? [] : ['유체가 들어오는 면과 나가는 면을 정하십시오.'];
  if (!others.length) return ['유체가 나가는 면을 정하십시오.'];
  return inlets.length || pressures.size > 1 || app.case.data.wall?.length ? [] : ['유체가 들어오는 면을 정하거나, 나가는 면 두 곳의 압력을 다르게 하십시오.'];
}

// 지름은 면의 넓이와 같은 원의 지름으로 어림한다. 정확한 값은 풀이가 구한다.
function reynoldsOf(app, entry) {
  const area = areaOf(app, entry), viscosity = app.case.data.fluid?.viscosity;
  const speed = entry.velocity ?? entry.flow_rate / area;
  return entry.type === 'inflow' && area > 0 && viscosity > 0 ? speed * Math.sqrt(4 * area / Math.PI) / viscosity : 0;
}

function cautions(app) {
  const found = [], seen = new Set(), repeated = new Set();
  const largest = Math.max(0, ...portsOf(app).map((entry) => reynoldsOf(app, entry)).filter(Number.isFinite));
  if (largest > TURBULENT_REYNOLDS) {
    found.push(`난류일 수 있습니다 (레이놀즈 수 약 ${short(largest, 2)}, ${TURBULENT_REYNOLDS}보다 큼). 난류 모형을 쓰는지는 자동 설정의 turbulence.model에서 보십시오. 유량이 맞는지 확인하십시오.`);
  }
  for (const place of portsOf(app).flatMap((entry) => facesOf(app, entry))) (seen.has(place.number) ? repeated : seen).add(place.number);
  if (repeated.size) found.push(`면 ${[...repeated].join(', ')}이 두 곳에 들어 있습니다. 한 곳만 남기십시오.`);
  return found;
}

function sections(app, redraw) {
  const { chosenFaces, append, editEntry, card } = conditionCards(app);

  function drawEntry(entry, index) {
    const label = entry.name ?? `포트 ${index + 1}`, area = areaOf(app, entry);
    const edit = (key) => (value) => value !== null && editEntry('port', entry, index, () => [{ set: `port[${index + 1}].${key}`, value }]);
    const reynolds = reynoldsOf(app, entry);
    const rows = entry.type !== 'inflow' ? [numberRow('압력 (Pa)', numberInput(`${label}의 압력`, entry.pressure ?? 0, {}, edit('pressure')))]
      : [entry.velocity === undefined ? numberRow('유량 (L/min)', numberInput(`${label}의 유량`, entry.flow_rate, { scale: LITER_PER_MINUTE, min: 0 }, edit('flow_rate')))
        : numberRow('평균 속도 (m/s)', numberInput(`${label}의 속도`, entry.velocity, { min: 0 }, edit('velocity'))),
      area ? weak(`${entry.velocity === undefined ? `평균 속도 ${short(entry.flow_rate / area, 3)} m/s` : `유량 ${short(entry.velocity * area / LITER_PER_MINUTE, 3)} L/min`}${reynolds ? `, 레이놀즈 수 약 ${short(reynolds, 2)}` : ''}`) : null];
    return card({ kind: 'port', entry, index, name: '포트', look: entry.type }, make('span', {}, `${label}: ${flowText(entry)}`), ...rows);
  }

  // 새 조건의 값은 케이스에 적기 전까지 여기에 둔다. 종류를 고르지 않았으면 (null) 처음은 들어오는 곳이고 그다음은 나가는 곳이다.
  const draft = { type: null, measure: 'flow_rate', flow_rate: '', velocity: '', pressure: '0' };

  const newType = () => draft.type ?? (portsOf(app).length ? 'pressure' : 'inflow');

  function valueOfDraft() {
    const type = newType();
    if (!commonNormal(chosenFaces())) return '유체가 드나드는 곳은 한 평면의 면이어야 합니다. 관의 끝 면을 고르십시오.';
    const ports = portsOf(app), names = new Set(ports.map((entry, index) => entry.name ?? `port${index + 1}`));
    let number = 1;
    while (names.has(`${NAMES[type]} ${number}`)) number += 1;
    const port = { name: `${NAMES[type]} ${number}`, type };
    if (type === 'pressure') return draft.pressure === '' || !Number.isFinite(Number(draft.pressure)) ? '압력을 적으십시오.' : { ...port, pressure: Number(draft.pressure) };
    const amount = Number(draft[draft.measure]);
    if (!(amount > 0)) return draft.measure === 'flow_rate' ? '유량을 0보다 크게 적으십시오.' : '속도를 0보다 크게 적으십시오.';
    return { ...port, [draft.measure]: exact(draft.measure === 'flow_rate' ? amount * LITER_PER_MINUTE : amount) };
  }

  function drawNew() {
    const type = newType();
    const field = (key, label) => make('input', { type: 'number', step: 'any', value: draft[key], 'aria-label': label, oninput: (event) => { draft[key] = event.target.value; } });
    const choice = (key, label, options, now) => make('select', { 'aria-label': label, className: 'grow', onchange: (event) => { draft[key] = event.target.value; redraw(); } },
      ...options.map(([value, text]) => make('option', { value, selected: now === value }, text)));
    const rows = type === 'pressure' ? [numberRow('압력 (Pa)', field('pressure', '새 압력')), weak('압력 강하만 알고 싶으면 0으로 둡니다.')]
      : [choice('measure', '흐름을 정하는 값', [['flow_rate', '유량 (L/min)'], ['velocity', '평균 속도 (m/s)']], draft.measure),
        draft.measure === 'flow_rate' ? numberRow('유량 (L/min)', field('flow_rate', '새 유량')) : numberRow('평균 속도 (m/s)', field('velocity', '새 속도'))];
    const add = async (event) => {
      event.preventDefault();
      const value = valueOfDraft();
      if (typeof value === 'string') return app.notice(value, true);
      if (await append('port', value)) Object.assign(draft, { type: null, flow_rate: '', velocity: '' });
      redraw();
    };
    return make('form', { className: `card ${type}`, onsubmit: add }, make('strong', {}, `고른 면 ${app.selected.length}개로 유체가 드나듦`),
      choice('type', '드나드는 곳의 종류', Object.entries(KINDS), type), ...rows, make('button', { type: 'submit', className: 'main' }, '더하기'));
  }

  return () => {
    const cards = portsOf(app).map(drawEntry);
    return [group('들어오고 나가는 곳', ...cards, app.selected.length ? drawNew() : weak(cards.length ? '더하려면 3D에서 면을 고르십시오.' : '유체가 들어오는 끝 면을 3D에서 고르십시오.'),
      weak('형상은 유체가 채우는 공간이어야 합니다. 관의 쇠 형상이면 그 파일을 열고 "속 공간 뽑기"를 먼저 누르십시오. 정하지 않은 면은 멈춘 벽입니다.'))];
  };
}
