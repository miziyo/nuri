// 숫자 하나인 조건의 값을 시간에 따라 변하는 표로 바꾸고, 다시 숫자 하나로 돌린다. 열 조건과 유체의 포트가 함께 쓴다.

import { exact } from './dom.js';
import { button } from './condition_cards.js';
import { profileOf, rowsOf } from './time_profile.js';
import { timeTable } from './time_table.js';

// 카드에 넣을 표와 단추. settings:
// app, entry (조건), place (케이스에서 조건의 자리), key (값의 키), label (칸의 이름 앞에 붙는 글), shown (화면의 단위: { unit, scale, offset }),
// isScaled (표에 곱하는 수를 적는지. 아니면 값 자체를 적는다), isPositive (케이스의 값이 0보다 커야 하는지), canStart (표로 바꾸는 단추를 보일지),
// canJump (갑자기 바뀌는 표를 쓸 수 있는지), end (푸는 시간, s. 풀이가 정하면 비운다), firstEnd (새 표의 마지막 시각, s), edit (지금의 조건에서 고치기 목록을 만드는 함수를 받는다)
export function changingValue({ app, entry, place, key, label, shown, isScaled, isPositive = false, canStart, canJump = true, end, firstEnd = end, edit }) {
  const numberOf = (current) => current[key] ?? entry[key]; // 케이스에 없으면 카드가 정한 기본값
  const baseOf = (current) => (isScaled ? numberOf(current) ?? 0 : 1);
  const editsFor = (current, rows, repeat) => {
    if (!isScaled) return [...(current[key] === undefined ? [] : [{ remove: `${place}.${key}` }]), { set: `${place}.time_profile`, value: profileOf(rows, repeat, 'values') }];
    const most = rows.reduce((found, { value }) => (Math.abs(value) > Math.abs(found) ? value : found), 0) || numberOf(current) || 1, largest = isPositive ? Math.abs(most) : most;
    return [{ set: `${place}.${key}`, value: exact(largest) }, { set: `${place}.time_profile`, value: profileOf(rows.map(({ time, value }) => ({ time, value: value / largest })), repeat, 'factors') }];
  };
  const profile = entry.time_profile;
  if (!profile) {
    if (!canStart || typeof entry[key] !== 'number') return [];
    const begin = () => (firstEnd ? edit((current) => editsFor(current, [{ time: 0, value: numberOf(current) }, { time: firstEnd, value: numberOf(current) }], false)) : app.notice('푸는 시간을 먼저 적으십시오.', true));
    return [button('시간에 따라 바꾸기', begin, { 'aria-label': `${label}: 시간에 따라 바꾸기` })];
  }
  const change = (next, repeat) => edit((current) => (current.time_profile?.times ? editsFor(current, next(rowsOf(current.time_profile, baseOf(current))), repeat ?? Boolean(current.time_profile.repeat)) : []));
  const settle = () => edit((current) => [{ remove: `${place}.time_profile` }, ...(isScaled ? [] : [{ set: `${place}.${key}`, value: current.time_profile.values?.[0] ?? current.time_profile.mean }])]);
  return [...timeTable({ label, profile, base: baseOf(entry), end, canJump, ...shown, change, notice: (text) => app.notice(text, true) }),
    button('시간에 따라 바꾸지 않기', settle, { 'aria-label': `${label}: 시간에 따라 바꾸지 않기` })];
}
