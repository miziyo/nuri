// 케이스의 time_profile (시간에 따라 변하는 값)을 읽고 만든다. 화면의 줄은 { time (s), value }이고, value는 케이스의 단위 (K나 W/m²)다.
// 같은 시각이 두 줄이면 그때 값이 갑자기 바뀐다.

import { exact } from './dom.js';

const LARGEST_DRAWN_CYCLES = 200;
const SINE_POINTS = 24; // 그래프에서 사인의 한 주기에 찍는 점

// 케이스의 표에서 화면의 줄을 만든다. base: factors에 곱하는 값 (온도의 values에는 쓰지 않는다).
// 되풀이하는 표의 끝에 있는, 처음 값으로 돌아가는 줄은 화면이 스스로 적은 것이라 뺀다.
export function rowsOf(profile, base = 1) {
  const values = profile.values ?? profile.factors.map((factor) => factor * base);
  const rows = profile.times.map((time, index) => ({ time, value: values[index] }));
  return profile.repeat && rows.length > 2 && rows.at(-1).time === rows.at(-2).time ? rows.slice(0, -1) : rows;
}

// 화면의 줄에서 케이스의 표를 만든다. 되풀이하는 표는 시각 0에서 시작하고 처음 값으로 끝나야 한다.
export function profileOf(rows, repeat, key) {
  const sorted = [...rows].sort((one, other) => one.time - other.time); // 시각이 같으면 적은 차례를 지킨다.
  if (repeat && sorted[0].time > 0) sorted.unshift({ time: 0, value: sorted[0].value });
  // 끝 시각에 갑자기 바뀐 값은 곧바로 처음 값으로 돌아가므로 쓰이지 않는다. 남기면 같은 시각이 세 번이 된다.
  if (repeat && sorted.at(-1).time === sorted.at(-2).time) sorted.pop();
  if (repeat && sorted.at(-1).value !== sorted[0].value) sorted.push({ time: sorted.at(-1).time, value: sorted[0].value });
  return { type: 'table', times: sorted.map(({ time }) => exact(time)), [key]: sorted.map(({ value }) => exact(value)), ...(repeat ? { repeat: true } : {}) };
}

// 표로 쓸 수 없는 까닭. 쓸 수 있으면 null이다. canJump가 false이면 값이 갑자기 바뀌는 표를 쓸 수 없다.
export function problemOf(rows, canJump = true, repeat = false) {
  const times = rows.map(({ time }) => time).sort((one, other) => one - other);
  if (rows.some(({ time, value }) => !Number.isFinite(time) || !Number.isFinite(value))) return '시각과 값을 숫자로 적으십시오.';
  if (times[0] < 0) return '시각은 0이나 0보다 커야 합니다.';
  if (times.length < 2 || times[0] === times.at(-1)) return '서로 다른 시각이 둘 이상 있어야 합니다.';
  if (!canJump && times.some((time, index) => time === times[index + 1])) return '유량과 압력은 갑자기 바뀔 수 없습니다. 바뀌는 데 걸리는 시간을 두고 두 시각을 적으십시오.';
  const sorted = [...rows].sort((one, other) => one.time - other.time);
  if (!canJump && repeat && sorted[0].value !== sorted.at(-1).value) return '되풀이하려면 첫 값과 마지막 값이 같아야 합니다.';
  return times.some((time, index) => time === times[index + 2]) ? '같은 시각은 두 번까지만 적을 수 있습니다.' : null;
}

// 표 계산 프로그램에서 복사한 두 칸 (시각, 값)의 글을 줄로 읽는다. 두 줄보다 적으면 null이다.
export function rowsFromText(text) {
  const rows = text.split(/\r?\n/).map((line) => line.trim().split(line.includes('\t') ? '\t' : /[;,\s]+/).map((part) => part.trim())).filter((parts) => parts.length >= 2 && parts[0] !== '' && parts[1] !== '')
    .map(([time, value]) => ({ time: Number(time), value: Number(value) }));
  if (rows.length && !Number.isFinite(rows[0].time)) rows.shift(); // 첫 줄이 제목이면 뺀다.
  return rows.length >= 2 ? rows : null;
}

// 값의 가장 작은 값과 큰 값. 케이스의 단위다.
export function profileRange(profile, base = 1) {
  if (profile.type === 'sine') {
    const [mean, wide] = [(profile.mean ?? 1) * base, Math.abs(profile.amplitude * base)];
    return [mean - wide, mean + wide];
  }
  const values = rowsOf(profile, base).map(({ value }) => value);
  return [Math.min(...values), Math.max(...values)];
}

// 그래프에 그릴 점. 되풀이하면 끝 시각까지 이어 그린다.
export function curveOf(profile, base, end) {
  const times = [], values = [];
  const put = (time, value) => { times.push(time); values.push(value); };
  if (profile.type === 'sine') {
    const count = Math.min(Math.ceil(end * profile.frequency_hz * SINE_POINTS), SINE_POINTS * LARGEST_DRAWN_CYCLES);
    for (let index = 0; index <= count; index++) put((end * index) / count, base * ((profile.mean ?? 1) + profile.amplitude * Math.sin((2 * Math.PI * profile.frequency_hz * end * index) / count)));
    return { times, values };
  }
  const list = profile.values ?? profile.factors.map((factor) => factor * base), period = profile.times.at(-1);
  const cycles = profile.repeat ? Math.min(Math.ceil(end / period), LARGEST_DRAWN_CYCLES) : 1;
  for (let cycle = 0; cycle < cycles; cycle++) profile.times.forEach((time, index) => put(cycle * period + time, list[index]));
  if (profile.times[0] > 0) { times.unshift(0); values.unshift(list[0]); }
  if (!profile.repeat && end > period) put(end, list.at(-1));
  return { times, values };
}
