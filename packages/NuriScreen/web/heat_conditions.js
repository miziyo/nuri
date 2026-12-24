// 열전도 해석의 조건: 정해진 온도, 들어오는 열, 공기나 물로 식음. 화면은 °C로 보이고 케이스에는 K로 적는다.

import { make, short } from './dom.js';
import { boundariesOf, facesOf, facesText, heatText, KELVIN, timeUnitOf, TIME_UNITS } from './conditions.js';
import { button, conditionCards, exact, group, numberInput, numberRow, weak } from './condition_cards.js';
import { profileOf, rowsOf } from './time_profile.js';
import { timeTable } from './time_table.js';

const KINDS = { temperature: '정해진 온도', heat_flux: '들어오는 열', convection: '공기나 물로 식음' };
// 열전달 계수의 어림값 (W/m²K). 교과서의 범위 안에서 고른 값이다: 가만있는 기체 2~25, 부는 기체 25~250, 흐르는 액체 100~20000 (Incropera, 표 1.1).
const COOLINGS = [['10', '가만있는 공기'], ['50', '선풍기 바람'], ['1000', '흐르는 물']];

export const heat = {
  title: '열전도 해석',
  about: '열을 받을 때의 온도',
  materialCase: 'heat_case',
  materialSource: 'heat_source',
  materialKeys: [['conductivity', '열전도율', 'W/m·K', 1]],
  materialNote: '열전도율이 클수록 열이 잘 퍼집니다.',
  materialLimits: () => '20 °C의 값',
  missing,
  cautions,
  sections,
};

// 시간에 따라 변하는 열전도. 열이 쌓이는 빠르기를 알아야 하므로 밀도와 비열도 쓴다.
export const transientHeat = {
  ...heat,
  title: '시간에 따른 온도 해석',
  about: '데우거나 식힐 때 시간마다의 온도',
  materialKeys: [...heat.materialKeys, ['density', '밀도', 'kg/m³', 1], ['specific_heat', '비열', 'J/kg·K', 1]],
  materialNote: '열전도율이 클수록 열이 잘 퍼지고, 밀도와 비열이 클수록 온도가 천천히 바뀝니다.',
  firstLines: `\n[time]\ninitial_temperature = ${20 + KELVIN}\n`,
  asked: ['time', 'time.end_time'], // missing이 글로 알리는 자리
  missing: missingInTime,
  sections: (app, redraw) => {
    const drawConditions = sections(app, redraw, { isTimed: true }), drawTime = timeSection(app, redraw);
    return () => [drawTime(), ...drawConditions()];
  },
};

function missingInTime(app) {
  const { time, source } = app.case.data, isDriven = boundariesOf(app).length || source?.volumetric;
  return [...(time?.end_time ? [] : ['푸는 시간을 적으십시오.']), ...(isDriven ? [] : ['면을 골라 온도, 들어오는 열, 식는 곳을 정하십시오.'])];
}

function timeSection(app, redraw) {
  let chosen = null; // 사용자가 고른 단위의 이름
  return () => {
    const file = app.case, time = file.data.time ?? {};
    const unit = TIME_UNITS.find(([name]) => name === chosen) ?? timeUnitOf(time.end_time ?? 0);
    const units = make('select', { 'aria-label': '시간의 단위', onchange: (event) => { chosen = event.target.value; redraw(); } }, ...TIME_UNITS.map(([name]) => make('option', { value: name, selected: name === unit[0] }, name)));
    const saveEnd = (value) => (value > 0 ? file.edit({ set: 'time.end_time', value }) : app.notice('푸는 시간은 0보다 커야 합니다.', true));
    const saveFirst = (value) => (value === null ? app.notice('처음 온도를 적으십시오.', true) : file.edit({ set: 'time.initial_temperature', value }));
    const length = numberRow('푸는 시간', numberInput('푸는 시간', time.end_time, { scale: unit[1], min: 0 }, saveEnd));
    length.append(units);
    return group('시간', numberRow('처음 온도 (°C)', numberInput('처음 온도', time.initial_temperature ?? 0, { offset: KELVIN }, saveFirst)), length,
      weak('처음에는 부품 전체가 처음 온도입니다. 풀고 나서 온도가 아직 바뀌고 있으면 푸는 시간을 늘리십시오.'));
  };
}

// 풀기 전에 꼭 정할 것. 들어오는 열만 있으면 온도의 높이가 정해지지 않는다.
function missing(app) {
  const entries = boundariesOf(app);
  if (entries.some((entry) => entry.kind !== 'heat_flux')) return [];
  return [entries.length ? '열이 나갈 곳이 없습니다. 온도를 정한 면이나 공기나 물로 식는 면을 하나 이상 정하십시오.' : '면을 골라 온도, 들어오는 열, 식는 곳을 정하십시오.'];
}

function cautions(app) {
  const seen = new Set(), repeated = new Set();
  for (const place of boundariesOf(app).flatMap((entry) => facesOf(app, entry))) (seen.has(place.number) ? repeated : seen).add(place.number);
  return repeated.size ? [`면 ${[...repeated].join(', ')}에 조건이 둘 이상입니다. 앞에 있는 조건만 씁니다.`] : [];
}

function sections(app, redraw, { isTimed = false } = {}) {
  const file = app.case, { chosenFaces, append, editEntry, card } = conditionCards(app);
  const areaOf = (faces) => faces.reduce((sum, face) => sum + face.area_m2, 0);

  // 시간에 따라 변하는 값의 표와, 표와 숫자 하나를 오가는 단추. 온도는 표에 값 자체를, 열은 가장 큰 값과 그 값에 곱하는 수를 적는다.
  // edit(지금의 조건 -> 고치기 목록). key: 값의 키. shown: 화면의 단위.
  function changing({ entry, place, key, label, shown, edit }) {
    const isHeat = key === 'flux' || key === 'volumetric', end = file.data.time?.end_time;
    const baseOf = (current) => (isHeat ? current[key] ?? 0 : 1);
    const editsFor = (current, rows, repeat) => {
      if (!isHeat) return [...(current[key] === undefined ? [] : [{ remove: `${place}.${key}` }]), { set: `${place}.time_profile`, value: profileOf(rows, repeat, 'values') }];
      const largest = rows.reduce((found, { value }) => (Math.abs(value) > Math.abs(found) ? value : found), 0) || 1;
      return [{ set: `${place}.${key}`, value: exact(largest) }, { set: `${place}.time_profile`, value: profileOf(rows.map(({ time, value }) => ({ time, value: value / largest })), repeat, 'factors') }];
    };
    const profile = entry.time_profile;
    if (!profile) {
      if (!isTimed || typeof entry[key] !== 'number') return [];
      const begin = () => (end ? edit((current) => editsFor(current, [{ time: 0, value: current[key] }, { time: end, value: current[key] }], false)) : app.notice('푸는 시간을 먼저 적으십시오.', true));
      return [button('시간에 따라 바꾸기', begin, { 'aria-label': `${label}: 시간에 따라 바꾸기` })];
    }
    const change = (next, repeat) => edit((current) => (current.time_profile?.times ? editsFor(current, next(rowsOf(current.time_profile, baseOf(current))), repeat ?? Boolean(current.time_profile.repeat)) : []));
    const settle = () => edit((current) => [{ remove: `${place}.time_profile` }, ...(isHeat ? [] : [{ set: `${place}.${key}`, value: current.time_profile.values?.[0] ?? current.time_profile.mean }])]);
    return [...timeTable({ label, profile, base: baseOf(entry), end, ...shown, change, notice: (text) => app.notice(text, true) }),
      button('시간에 따라 바꾸지 않기', settle, { 'aria-label': `${label}: 시간에 따라 바꾸지 않기` })];
  }

  function drawEntry(entry, index) {
    const label = `열 조건 ${index + 1}`;
    const edit = (key) => (value) => value !== null && editEntry('boundary', entry, index, () => [{ set: `boundary[${index + 1}].${key}`, value }]);
    const area = areaOf(facesOf(app, entry).map((place) => app.face(place)));
    const isChanging = Boolean(entry.time_profile), degrees = { unit: '°C', offset: KELVIN };
    const inTime = (key, name, shown) => changing({ entry, place: `boundary[${index + 1}]`, key, label: `${label}의 ${name}`, shown, edit: (editsFrom) => editEntry('boundary', entry, index, editsFrom) });
    const heatRow = () => (area ? [numberRow('열 (W, 면 전체의 합)', numberInput(`${label}의 열`, entry.flux, { scale: 1 / area }, edit('flux'))), weak(`면적당 ${short(entry.flux)} W/m²`)]
      : [numberRow('면적당 열 (W/m²)', numberInput(`${label}의 열`, entry.flux, {}, edit('flux')))]);
    const rows = {
      temperature: () => [isChanging ? null : numberRow('온도 (°C)', numberInput(`${label}의 온도`, entry.temperature, { offset: KELVIN }, edit('temperature'))), ...inTime('temperature', '온도', degrees)],
      heat_flux: () => [...(isChanging ? [area ? weak('열은 면 전체의 합입니다.') : null] : heatRow()), ...inTime('flux', '열', area ? { unit: 'W', scale: 1 / area } : { unit: 'W/m²' })],
      convection: () => [isChanging ? null : numberRow('주위 온도 (°C)', numberInput(`${label}의 주위 온도`, entry.ambient, { offset: KELVIN }, edit('ambient'))), ...inTime('ambient', '주위 온도', degrees),
        numberRow('열전달 계수 (W/m²K)', numberInput(`${label}의 열전달 계수`, entry.h, { min: 0 }, edit('h')))],
    }[entry.kind];
    return card({ kind: 'boundary', entry, index, name: '열 조건', look: entry.kind }, make('span', {}, `${KINDS[entry.kind] ?? entry.kind}: ${heatText(entry)}`), ...(rows?.() ?? []));
  }

  // 새 조건의 값은 케이스에 적기 전까지 여기에 둔다.
  const draft = { kind: 'temperature', temperature: '', power: '', ambient: '25', cooling: COOLINGS[0][0], h: '' };

  // 적은 값에서 케이스의 조건을 만든다. 빠진 값이 있으면 그 이유를 글로 준다.
  function valueOfDraft() {
    const isMissing = (text) => text === '' || !Number.isFinite(Number(text));
    if (draft.kind === 'temperature') {
      return isMissing(draft.temperature) ? '온도를 적으십시오.' : { kind: 'temperature', temperature: exact(Number(draft.temperature) + KELVIN) };
    }
    if (draft.kind === 'heat_flux') {
      return isMissing(draft.power) ? '열의 크기를 적으십시오.' : { kind: 'heat_flux', flux: exact(Number(draft.power) / areaOf(chosenFaces())) };
    }
    const h = draft.cooling || draft.h;
    if (isMissing(draft.ambient)) return '주위 온도를 적으십시오.';
    return isMissing(h) || Number(h) <= 0 ? '열전달 계수를 0보다 크게 적으십시오.' : { kind: 'convection', h: Number(h), ambient: exact(Number(draft.ambient) + KELVIN) };
  }

  function drawNew() {
    const field = (key, label) => make('input', { type: 'number', step: 'any', value: draft[key], 'aria-label': label, oninput: (event) => { draft[key] = event.target.value; } });
    const choice = (key, label, options) => make('select', { 'aria-label': label, className: 'grow', onchange: (event) => { draft[key] = event.target.value; redraw(); } },
      ...options.map(([value, text]) => make('option', { value, selected: draft[key] === value }, text)));
    const rows = {
      temperature: () => [numberRow('온도 (°C)', field('temperature', '새 온도'))],
      heat_flux: () => [numberRow('열 (W, 면 전체의 합)', field('power', '새 열')), weak('음수는 빠져나가는 열입니다.')],
      convection: () => [numberRow('주위 온도 (°C)', field('ambient', '새 주위 온도')),
        choice('cooling', '식히는 것', [...COOLINGS.map(([h, text]) => [h, `${text} (약 ${short(Number(h))} W/m²K)`]), ['', '값을 직접 적기']]),
        draft.cooling ? weak('어림값입니다. 실제 값은 모양과 속도에 따라 몇 배까지 다릅니다.') : numberRow('열전달 계수 (W/m²K)', field('h', '새 열전달 계수'))],
    }[draft.kind];
    const add = async (event) => {
      event.preventDefault();
      const value = valueOfDraft();
      if (typeof value === 'string') return app.notice(value, true);
      if (await append('boundary', value)) Object.assign(draft, { temperature: '', power: '' });
    };
    return make('form', { className: `card ${draft.kind}`, onsubmit: add }, make('strong', {}, `고른 면 ${app.selected.length}개의 열 조건`),
      choice('kind', '열 조건의 종류', Object.entries(KINDS)), ...rows(), make('button', { type: 'submit', className: 'main' }, '열 조건 더하기'));
  }

  function drawSource() {
    const source = file.data.source ?? {};
    const save = (value) => file.edit(value ? { set: 'source.volumetric', value } : { remove: 'source.volumetric' });
    const now = source.volumetric;
    return make('details', { open: Boolean(now) }, make('summary', {}, '부품 안에서 나는 열'),
      source.time_profile ? null : numberRow('부피당 열 (W/m³)', numberInput('부피당 열', now, {}, (value) => (value || now !== undefined) && save(value))),
      ...changing({ entry: source, place: 'source', key: 'volumetric', label: '부피당 열', shown: { unit: 'W/m³' }, edit: (editsFrom) => file.edit((data) => (data.source ? editsFrom(data.source) : [])) }));
  }

  return () => {
    const cards = boundariesOf(app).map(drawEntry);
    return [group('열 조건', ...cards, app.selected.length ? drawNew() : weak(cards.length ? '조건을 더하려면 3D에서 면을 고르십시오.' : '뜨거운 면, 열을 받는 면, 식는 면을 3D에서 고르십시오.'),
      weak('조건을 정하지 않은 면으로는 열이 드나들지 않습니다.'), drawSource())];
  };
}
