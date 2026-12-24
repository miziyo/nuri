// 불규칙한 진동의 세기 (가속도의 파워 스펙트럼 밀도)를 진동수와 세기의 표로 고치고, 그래프로 보인다. 케이스의 [base] direction과 acceleration_spectrum에 적는다.
// 화면의 세기는 g²/Hz이고, 케이스의 세기는 (m/s²)²/Hz이다.

import { make, short } from './dom.js';
import { AXES } from './conditions.js';
import { button, exact, group, numberInput, weak } from './condition_cards.js';
import { TimeCurves } from './time_curves.js';
import { rowsFromText } from './time_profile.js';

export const STANDARD_GRAVITY = 9.80665; // m/s²
const DENSITY_UNIT = STANDARD_GRAVITY ** 2;
const rowsIn = (table) => table.map(([hertz, density]) => [hertz, exact(density * DENSITY_UNIT)]);
// MIL-STD-810의 고속도로 트럭 짐칸, 세로 방향. 한 시간이 약 1600 km를 달린 것과 같다.
const TRUCK = rowsIn([[10, 0.015], [40, 0.015], [500, 0.00015]]);
const FLAT = rowsIn([[20, 0.01], [2000, 0.01]]);
const same = (first, second) => JSON.stringify(first) === JSON.stringify(second);

const spectrumOf = (app) => app.case.data.base?.acceleration_spectrum;

function problemOf(rows) {
  if (rows.length < 2) return '진동수를 둘 이상 적으십시오.';
  if (rows.some(([hertz, density]) => !(hertz > 0) || !(density > 0))) return '진동수와 세기는 0보다 커야 합니다.';
  return rows.some(([hertz], at) => at > 0 && hertz <= rows[at - 1][0]) ? '진동수는 점점 커져야 합니다.' : null;
}

export function missingSpectrum(app) {
  const rows = spectrumOf(app), direction = app.case.data.base?.direction;
  if (!rows) return ['바닥을 흔드는 세기를 정하십시오.'];
  const problem = problemOf(rows);
  return [...(problem ? [problem] : []), ...(direction?.some((value) => value) ? [] : ['흔드는 방향을 정하십시오.'])];
}

// 1σ 가속도 (m/s²). 두 축이 모두 로그인 그래프에서 점 사이가 직선이다.
export function rmsOf(rows) {
  const total = rows.slice(1).reduce((sum, [last, high], at) => {
    const [first, low] = rows[at], slope = Math.log(high / low) / Math.log(last / first), ratio = last / first;
    return sum + low * first * (Math.abs(slope + 1) < 1e-9 ? Math.log(ratio) : (ratio ** (slope + 1) - 1) / (slope + 1));
  }, 0);
  return Math.sqrt(total);
}

export function spectrumSection(app) {
  const file = app.case, plot = new TimeCurves({ name: '진동수', unit: 'Hz', isLog: true });
  plot.element.classList.add('small');
  const put = (rows) => file.edit(({ base }) => [{ set: 'base.acceleration_spectrum', value: rows }, ...(base?.direction ? [] : [{ set: 'base.direction', value: [0, 0, 1] }])]);
  // 앞의 고치기가 끝난 뒤의 표에서 새 표를 만든다. 쓸 수 없는 표면 알리고 그대로 둔다.
  const save = (change) => file.edit(({ base }) => {
    const rows = change(base.acceleration_spectrum), problem = problemOf(rows);
    if (problem) app.notice(problem, true);
    return problem ? [] : [{ set: 'base.acceleration_spectrum', value: rows }];
  });

  function drawTable(rows) {
    const cell = (at, part, label, scale) => numberInput(`${label} ${at + 1}`, rows[at][part], { scale, min: 0 }, (value) => (value === null ? app.notice('값을 적으십시오.', true)
      : save((now) => now.map((row, other) => (other === at ? row.map((old, place) => (place === part ? value : old)) : row)))));
    const lines = rows.map((_, at) => make('div', { className: 'row keep' }, cell(at, 0, '흔드는 세기의 진동수', 1), cell(at, 1, '흔드는 세기', DENSITY_UNIT),
      button('×', () => save((now) => now.filter((_, other) => other !== at)), { disabled: rows.length < 3, title: '이 줄 지우기', 'aria-label': `흔드는 세기의 줄 ${at + 1} 지우기` })));
    const paste = (event) => {
      const pasted = rowsFromText(event.clipboardData.getData('text')); // 두 칸을 time과 value로 읽는다.
      if (!pasted) return;
      event.preventDefault();
      save(() => pasted.map(({ time, value }) => [time, exact(value * DENSITY_UNIT)]));
    };
    const add = () => save((now) => { const [hertz, density] = now.at(-1); return [...now, [exact(2 * hertz), density]]; });
    plot.show([{ name: '세기', unit: 'g²/Hz', times: rows.map(([hertz]) => hertz), values: rows.map(([, density]) => density / DENSITY_UNIT) }]);
    return [make('div', { className: 'time-table', onpaste: paste }, make('div', { className: 'row keep weak' }, make('span', {}, '진동수 (Hz)'), make('span', {}, '세기 (g²/Hz)')), ...lines),
      make('div', { className: 'row' }, button('줄 더하기', add, { 'aria-label': '흔드는 세기의 줄 더하기' }), same(rows, TRUCK) ? null : button('트럭 운송 표로 바꾸기', () => put(TRUCK))),
      problemOf(rows) ? null : plot.element,
      problemOf(rows) ? null : make('p', {}, `흔들리는 가속도의 1σ: ${short(rmsOf(rows) / STANDARD_GRAVITY, 3)} g`),
      same(rows, TRUCK) ? weak('MIL-STD-810의 고속도로 트럭 짐칸, 세로 방향의 표입니다. 한 시간을 흔들면 약 1600 km를 달린 것과 같습니다. 계약이나 인증에 쓰려면 규격의 표와 값을 견주십시오.') : null,
      weak('시험 규격이나 잰 자료에 있는 표를 적으십시오. 엑셀에서 두 칸을 복사해 붙여 넣을 수도 있습니다. 표에 없는 진동수에서는 흔들리지 않는다고 봅니다.')];
  }

  function drawDirection() {
    const direction = file.data.base?.direction ?? [0, 0, 0], way = direction.filter((value) => value).length === 1 ? direction.findIndex((value) => value) : -1;
    return make('div', { className: 'row' }, make('span', { className: 'grow' }, '흔드는 방향'), make('select', { 'aria-label': '흔드는 방향', onchange: (event) => file.edit({ set: 'base.direction', value: AXES.map((axis) => (axis === event.target.value ? 1 : 0)) }) },
      way < 0 ? make('option', { selected: true, disabled: true }, direction.some((value) => value) ? direction.map((value) => short(value, 3)).join(', ') : '고르십시오') : null,
      ...AXES.map((axis, at) => make('option', { value: axis, selected: at === way }, `${axis} 방향`))));
  }

  return () => {
    const rows = spectrumOf(app);
    if (!rows) {
      return group('바닥 흔들기', weak('고정한 면을 불규칙하게 흔듭니다. 진동수마다 얼마나 센지 표로 적습니다.'),
        make('div', { className: 'row' }, button('트럭 운송 표 넣기', () => put(TRUCK), { className: 'main' }), button('표 직접 적기', () => put(FLAT))));
    }
    return group('바닥 흔들기', drawDirection(), ...drawTable(rows));
  };
}
