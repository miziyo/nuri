// 시간에 따라 변하는 조건의 값을 시각과 값의 표로 고치고, 그래프로 보인다.

import { exact, make } from './dom.js';
import { button, numberInput, weak } from './condition_cards.js';
import { timeUnitOf } from './conditions.js';
import { TimeCurves } from './time_curves.js';
import { curveOf, problemOf, rowsFromText, rowsOf } from './time_profile.js';

// 표 하나를 고치는 자리. settings:
// label (칸의 이름 앞에 붙는 글), profile, base (factors에 곱하는 값), end (푸는 시간, s), unit, scale, offset (화면의 값 = (케이스의 값 − offset) / scale),
// canJump (같은 시각을 두 번 적어 값을 갑자기 바꿀 수 있는지), change(지금 줄의 목록 -> 새 줄의 목록, 되풀이할지 (비우면 그대로)), notice(글)
export function timeTable({ label, profile, base = 1, end, unit, scale = 1, offset = 0, canJump = true, change, notice }) {
  const [timeUnit, timeSize] = timeUnitOf(end ?? 0), last = end ?? profile.times?.at(-1) ?? 1 / profile.frequency_hz;
  const plot = new TimeCurves({ name: '시각', unit: timeUnit });
  const { times, values } = curveOf(profile, base, last);
  plot.show([{ name: label, unit, times: Float64Array.from(times, (time) => time / timeSize), values: Float64Array.from(values, (value) => (value - offset) / scale) }]);
  plot.element.classList.add('small');
  if (profile.type === 'sine') return [weak(`사인으로 흔들립니다. 한 주기는 ${exact(1 / profile.frequency_hz / timeSize)}${timeUnit}입니다.`), plot.element];

  const rows = rowsOf(profile, base), isRepeated = Boolean(profile.repeat);
  const save = (next, repeat) => {
    const problem = problemOf(next(rows), canJump, repeat ?? isRepeated);
    if (!problem) return change(next, repeat);
    if (repeat !== undefined) repeatBox.checked = isRepeated;
    return notice(problem);
  };
  // 갑자기 바뀔 수 없는 값을 되풀이하면 첫 값과 마지막 값이 같아야 한다. 하나를 고치면 다른 하나도 고친다.
  const isTied = (index, other, count) => !canJump && isRepeated && (index === 0 || index === count - 1) && (other === 0 || other === count - 1);
  const cell = (name, index, field, shown) => numberInput(`${label}의 ${name} ${index + 1}`, rows[index][field], shown, (value) => value !== null
    && save((now) => now.map((row, other) => (other === index || (field === 'value' && isTied(index, other, now.length)) ? { ...row, [field]: value } : row))));
  const lines = rows.map((row, index) => make('div', { className: 'row keep' }, cell('시각', index, 'time', { scale: timeSize, min: 0 }), cell('값', index, 'value', { scale, offset }),
    button('×', () => save((now) => now.filter((_, other) => other !== index)), { disabled: rows.length < 3, title: '이 줄 지우기', 'aria-label': `${label}의 줄 ${index + 1} 지우기` })));
  // 새 줄은 마지막 줄 뒤에, 앞 두 줄의 간격만큼 떨어뜨려 놓는다.
  const add = () => save((now) => [...now, { time: now.at(-1).time + (now.at(-1).time - now.at(-2).time || timeSize), value: now.at(-1).value }]);
  const paste = (event) => {
    const pasted = rowsFromText(event.clipboardData.getData('text'));
    if (!pasted) return;
    event.preventDefault();
    save(() => pasted.map(({ time, value }) => ({ time: time * timeSize, value: value * scale + offset })));
  };
  const repeatBox = make('input', { type: 'checkbox', checked: isRepeated, 'aria-label': `${label} 되풀이하기`, onchange: (event) => save((now) => now, event.target.checked) });
  const repeat = make('label', {}, repeatBox, '마지막 시각 뒤에 처음부터 되풀이하기');
  return [make('div', { className: 'time-table', onpaste: paste }, make('div', { className: 'row keep weak' }, make('span', {}, `시각 (${timeUnit})`), make('span', {}, `값 (${unit})`)), ...lines),
    button('줄 더하기', add, { 'aria-label': `${label}의 줄 더하기` }), repeat, plot.element,
    weak(`사이의 값은 직선으로 잇습니다. ${canJump ? '같은 시각을 두 줄에 적으면 그때 갑자기 바뀝니다. ' : ''}엑셀에서 두 칸 (시각, 값)을 복사해 붙여 넣을 수도 있습니다.`)];
}
