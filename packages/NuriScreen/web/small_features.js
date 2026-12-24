// 작은 특징 (구멍과 돌기)을 지우고 풀기: 켜고 끄기, 관심 값 정하기, 결과의 목록, 하나씩 되살리기.
// 지울지는 솔버가 관심 값에 주는 영향으로 정한다. 되살린 특징은 케이스의 [[protect]]에 그 자리를 적은 것이다.

import { make, short } from './dom.js';
import { boundariesOf, facesOf, facesText, isAssemblyShape, loadsOf } from './conditions.js';
import { button, exact, group, numberInput, numberRow, weak } from './condition_cards.js';

const GOAL_NAME = '화면에서 고른 자리'; // 화면이 적은 관심 값. 다른 이름은 사용자가 파일에 적은 것이다.
const RESTORED = '되살린 특징';
const DEPTH_SHARE = 0.025; // 관심 값을 재는 상자는 고른 면을 부품의 가장 긴 변의 이 비율만큼 사방으로 넓힌 것이다.
const DEFAULT_TOLERANCE = 0.01;
const SMALLEST_M = 1e-6;
const MODES = { off: '지우지 않음', suggest: '지워도 되는 것을 알려만 줌', auto: '영향이 작으면 지우고 풀기' };
const KINDS = { cavity: '구멍이나 홈', protrusion: '돌기' };

const protectedOf = (app) => (Array.isArray(app.case.data?.protect) ? app.case.data.protect : []);
const centerOf = (feature) => feature.lower_m.map((value, axis) => value + feature.size_m[axis] / 2);
// 이 특징을 되살린 [[protect]]의 자리. 없으면 -1이다.
function restoredAt(entries, feature) {
  const center = centerOf(feature), near = 1e-3 * Math.hypot(...feature.size_m) + SMALLEST_M;
  return entries.findIndex((entry) => entry.name?.startsWith(RESTORED) && Array.isArray(entry.center) && Math.hypot(...entry.center.map((value, axis) => value - center[axis])) < near);
}

const percentText = (share) => `${short(100 * share, 2)}%`;
// 크기는 표본 격자로 재서 정확하지 않다.
const sizeText = (feature) => `약 ${feature.size_m.map((value) => short(1000 * value, 2)).join(' × ')} mm`;
export const canRemoveFeatures = (app) => ['solid3d_static', 'heat3d_steady'].includes(app.case.solver) && !(isAssemblyShape(app.shape) && app.case.solver === 'heat3d_steady');

// 관심 값: 면 둘레의 평균 변위나 평균 온도. 만들 수 없으면 이유를 글로 준다.
function goalAt(app, faces) {
  const boxes = faces.map((place) => app.view.faceBox(place)), pad = DEPTH_SHARE * Math.max(...app.shape.shapes[0].size_m);
  const lower = [0, 1, 2].map((axis) => Math.min(...boxes.map((box) => box[0][axis])) - pad), upper = [0, 1, 2].map((axis) => Math.max(...boxes.map((box) => box[1][axis])) + pad);
  const region = { type: 'box', center: lower.map((value, axis) => exact((value + upper[axis]) / 2)), size: lower.map((value, axis) => exact(upper[axis] - value)) };
  if (app.case.solver === 'heat3d_steady') return { name: GOAL_NAME, region };
  const direction = loadDirection(app);
  return direction ? { name: GOAL_NAME, type: 'displacement', direction, region } : '하중을 먼저 정하십시오. 하중 방향의 변위가 바뀌지 않는지 보고 지웁니다.';
}

// 첫 하중의 방향 (길이 1). 압력은 면을 누르는 방향이다.
function loadDirection(app) {
  for (const entry of loadsOf(app)) {
    const vector = entry.force ?? entry.traction ?? app.face(facesOf(app, entry)[0] ?? {})?.normal, size = Math.hypot(...(vector ?? [0]));
    if (size) return vector.map((value) => exact(value / size));
  }
  const gravity = app.case.data.body?.gravity, size = Math.hypot(...(gravity ?? [0]));
  return size ? gravity.map((value) => value / size) : null;
}

// 처음에 볼 자리: 하중을 준 면, 열을 받는 면.
function firstPlace(app) {
  const entries = app.case.solver === 'heat3d_steady' ? boundariesOf(app).filter((entry) => entry.kind === 'heat_flux') : loadsOf(app);
  return entries.map((entry) => facesOf(app, entry)).find((faces) => faces.length) ?? [];
}

// 조건 패널의 "작은 특징".
export function featureSettings(app) {
  const file = app.case, { data } = file, isHeat = file.solver === 'heat3d_steady';
  const mode = data.defeaturing ? data.defeaturing.mode ?? 'suggest' : 'off';
  const watched = isHeat ? '평균 온도' : '하중 방향의 평균 변위';

  function choose(next) {
    if (next === 'off') return file.edit(...(data.defeaturing ? [{ remove: 'defeaturing' }] : []), ...(data.goal?.name === GOAL_NAME ? [{ remove: 'goal' }] : []));
    const edits = [{ set: 'defeaturing.mode', value: next }];
    if (!data.goal) {
      const faces = app.selected.length ? app.selected : firstPlace(app);
      const goal = faces.length ? goalAt(app, faces) : `${isHeat ? '온도를' : '변위를'} 볼 면을 먼저 고르십시오. 그 값이 바뀌지 않는지 보고 지웁니다.`;
      if (typeof goal === 'string') { app.notice(goal, true); return app.tell('case'); }
      edits.push({ set: 'goal', value: goal });
    }
    return file.edit(...edits);
  }

  const move = () => {
    const goal = goalAt(app, app.selected);
    return typeof goal === 'string' ? app.notice(goal, true) : file.edit({ set: 'goal', value: goal });
  };
  const restored = protectedOf(app).map((entry, index) => make('div', { className: 'row keep' }, make('span', { className: 'grow' }, entry.name ?? `지우지 않을 자리 ${index + 1}`),
    button('빼기', () => file.edit((now) => (now.protect?.[index]?.name === entry.name ? [{ remove: `protect[${index + 1}]` }] : [])), { 'aria-label': `${entry.name ?? `자리 ${index + 1}`} 빼기`, title: '이 자리의 특징을 다시 지울 수 있게 합니다' })));
  const saveTolerance = (value) => (value === null ? file.edit({ remove: 'defeaturing.tolerance' }) : value > 0 ? file.edit({ set: 'defeaturing.tolerance', value }) : app.notice('바뀌어도 되는 비율은 0보다 커야 합니다.', true));
  return group('작은 특징',
    make('select', { 'aria-label': '작은 특징 지우기', onchange: (event) => choose(event.target.value) }, ...Object.entries(MODES).map(([value, text]) => make('option', { value, selected: value === mode }, text))),
    ...(mode === 'off' ? [weak('작은 구멍과 돌기를 지우고 풀 수 있습니다. 지운 것은 결과에 목록으로 나오고, 하나씩 되살릴 수 있습니다.')] : [
      weak(data.goal ? `바뀌지 않아야 하는 값: ${data.goal.name ?? '관심 값'}의 ${data.goal.type === 'stress_pnorm' ? '응력' : watched}` : '바뀌지 않아야 하는 값이 없습니다. 면을 고르고 아래를 누르십시오.'),
      button('고른 면의 값으로 바꾸기', move, { disabled: !app.selected.length }),
      numberRow('바뀌어도 되는 비율 (%)', numberInput('바뀌어도 되는 비율', data.defeaturing.tolerance ?? DEFAULT_TOLERANCE, { scale: 0.01, min: 0 }, saveTolerance)),
      weak(`고정${isHeat ? '이나 열 조건을' : '이나 하중을'} 준 면에 붙은 것은 지우지 않습니다.`)]),
    ...(restored.length ? [make('strong', {}, '지우지 않을 자리'), ...restored] : []));
}

// 결과 패널의 "작은 특징": 무엇을 지웠고, 왜, 결과가 얼마나 바뀌는지. picked: 3D에 이름표를 보일 특징의 번호 (Set).
export function featureList(app, result, picked, redraw) {
  const { features = [] } = result, entries = protectedOf(app);
  if (!features.length) return null;
  const protectEdit = (feature, number) => ({ append: 'protect', value: { name: `${RESTORED} ${number}`, type: 'box', center: centerOf(feature).map(exact), size: feature.size_m.map((value) => exact(Math.max(value, SMALLEST_M))) } });
  const nextNumber = (list) => 1 + Math.max(0, ...list.map((entry) => Number(entry.name?.match(/^되살린 특징 (\d+)$/)?.[1] ?? 0)));
  // 고치는 때의 케이스에서 이미 되살린 것은 뺀다.
  const restore = (chosen) => file.edit((data) => {
    const now = data.protect ?? [], first = nextNumber(now);
    return chosen.filter((feature) => restoredAt(now, feature) < 0).map((feature, order) => protectEdit(feature, first + order));
  });
  const file = app.case;
  const undo = (feature) => file.edit((data) => { const at = restoredAt(data.protect ?? [], feature); return at < 0 ? [] : [{ remove: `protect[${at + 1}]` }]; });

  const waiting = features.filter((feature) => feature.state === 'removed' && restoredAt(entries, feature) < 0);
  const rows = features.map((feature) => {
    const isRestored = restoredAt(entries, feature) >= 0, name = `${KINDS[feature.kind]} ${feature.number}`;
    const change = feature.change === null ? '' : `결과가 바뀌는 크기: 많아야 ${percentText(feature.change)}`;
    const state = feature.state === 'removed' ? (isRestored ? '되살림. 다시 풀면 들어갑니다' : '지우고 풀었음') : isRestored ? '되살려서 풀었음' : feature.state === 'candidate' ? '지워도 됨 (지우지 않았음)' : '남김';
    // 되살린 까닭은 사용자가 안다. 지운 까닭은 바뀌는 크기다.
    const reason = feature.state === 'kept' && !isRestored ? feature.reason.replace(/^남김: /, '') : '';
    const look = () => { if (!picked.delete(feature.number)) picked.add(feature.number); redraw(); };
    return make('div', { className: `card feature ${feature.state}` }, make('div', { className: 'row keep' }, make('strong', { className: 'grow' }, name), make('span', {}, state)),
      weak([sizeText(feature), change, reason].filter(Boolean).join('. ')),
      make('div', { className: 'row' }, button('3D에 표시', look, { 'aria-pressed': String(picked.has(feature.number)), 'aria-label': `${name} 3D에 표시` }),
        isRestored ? button('되살리기 취소', () => undo(feature), { 'aria-label': `${name} 되살리기 취소` }) : feature.state === 'removed' ? button('되살리기', () => restore([feature]), { 'aria-label': `${name} 되살리기` }) : null));
  });
  return group(`작은 특징 ${features.length}개`, waiting.length > 1 ? button(`지운 ${waiting.length}개 모두 되살리기`, () => restore(waiting)) : null, ...rows);
}

// 3D의 이름표.
export const featureLabels = (features = [], picked) => features.filter((feature) => picked.has(feature.number))
  .map((feature) => ({ point: feature.center_m, text: `${feature.state === 'removed' ? '지운 ' : ''}${KINDS[feature.kind]} ${feature.number}` }));
