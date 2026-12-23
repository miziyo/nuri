// 면에 거는 조건의 카드와 칸. 구조의 고정과 하중, 열전도의 열 조건이 함께 쓴다. 값은 모두 케이스 파일에 적는다.

import { make } from './dom.js';
import { facesOf, facesText } from './conditions.js';

export const button = (text, onclick, settings = {}) => make('button', { type: 'button', textContent: text, onclick, ...settings });
export const group = (title, ...children) => make('div', { className: 'group' }, make('h3', {}, title), ...children);
export const weak = (text) => make('p', { className: 'weak' }, text);
export const exact = (value) => Number(value.toPrecision(12)); // 단위를 바꿀 때 생기는 끝자리를 지운다.

// 숫자 칸. 케이스의 값은 화면의 값 × scale + offset이다. 비우면 save(null)을 부른다.
export function numberInput(label, value, { scale = 1, offset = 0, ...settings }, save) {
  const shown = value === undefined ? '' : String(exact((value - offset) / scale));
  const onchange = (event) => save(event.target.value === '' ? null : exact(Number(event.target.value) * scale + offset));
  return make('input', { type: 'number', step: 'any', value: shown, 'aria-label': label, onchange, ...settings });
}

export const numberRow = (text, input) => make('div', { className: 'row keep' }, make('span', { className: 'grow' }, text), input);

export function conditionCards(app) {
  const file = app.case;
  const chosenFaces = () => app.selected.map((place) => app.face(place));
  // case_edit에 줄 면의 목록: 이름이나 번호.
  const chosenValue = () => app.caseFaces(app.selected[0].shape).map((text) => JSON.parse(text));

  // 자기 형상 파일이 있는 부품 ([[part]]의 geometry)은 면 번호가 따로다. 그래서 부품의 이름도 적는다.
  const ownPart = (shape) => { const name = app.shape.shapes[shape].name?.match(/^part (.+)$/)?.[1]; return name ? { part: name } : {}; };

  // 고른 면에 조건을 더하고 고르기를 지운다. 그사이에 다른 면을 골랐으면 그대로 둔다.
  async function append(kind, value) {
    const chosen = app.selected;
    const isDone = await file.edit({ append: kind, value: { ...ownPart(chosen[0].shape), faces: chosenValue(), ...value } });
    if (isDone && app.selected === chosen) app.select([]);
    return isDone;
  }

  // 조건 하나를 고친다. editsFrom: 지금의 조건 -> 고치기 목록. 앞의 고치기로 그 자리에 다른 조건이 오면 아무것도 하지 않는다.
  const editEntry = (kind, entry, index, editsFrom) => file.edit((data) => {
    const current = data[kind]?.[index];
    return current && facesText(current) === facesText(entry) ? editsFrom(current) : [];
  });

  // name: 조건의 이름 (예: 고정). look: 카드의 모양 (style.css의 .card.<look>).
  function card({ kind, entry, index, name, look = kind }, ...content) {
    const place = `${kind}[${index + 1}]`, faces = facesOf(app, entry), title = facesText(entry);
    const change = () => {
      const value = chosenValue();
      return editEntry(kind, entry, index, (current) => [...['face', 'axis', 'value', 'region', 'region_min', 'region_max'].filter((key) => current[key] !== undefined).map((key) => ({ remove: `${place}.${key}` })), { set: `${place}.faces`, value }]);
    };
    return make('div', { className: `card ${look}` }, make('strong', {}, title), ...content, faces.length || entry.region ? null : make('p', { className: 'warning' }, '이 면을 형상에서 찾지 못했습니다.'),
      make('div', { className: 'row' }, button('면 보기', () => app.select(faces), { disabled: !faces.length, 'aria-label': `${title} 보기` }),
        button('고른 면으로', change, { disabled: !app.selected.length, title: '이 조건을 지금 고른 면으로 옮깁니다', 'aria-label': `${title} 대신 고른 면으로` }),
        button('지우기', () => editEntry(kind, entry, index, () => [{ remove: place }]), { 'aria-label': `${name} ${index + 1} 지우기` })));
  }

  return { chosenFaces, append, editEntry, card };
}

// 형상이 CAD 모델보다 오래되었다는 알림과, 다시 만드는 단추. 조건 패널과 결과 패널이 함께 쓴다.
export function oldShapeNote(file) {
  const names = file.oldShapes.map(({ path }) => path).join(', ');
  return make('div', { className: 'old-shape' }, make('p', { className: 'warning' }, `이 형상은 CAD 모델을 고치기 전의 것입니다 (${names}). 지금 풀면 옛 형상을 풉니다.`),
    button(file.isRebuilding ? '형상을 만드는 중입니다…' : '형상 다시 만들기', () => file.rebuildShapes(), { disabled: Boolean(file.isRebuilding) }));
}
