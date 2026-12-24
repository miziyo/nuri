// 조립품에서 부품마다의 재질을 고르는 칸. 구조의 조립품 해석과 열전도 해석이 함께 쓴다. 값은 케이스 파일의 [[part]]에 적는다.

import { call } from './operations.js';
import { make } from './dom.js';
import { group } from './condition_cards.js';

// 표의 값 `values`와 케이스의 값 `now`가 같은 재질인지. 선팽창 계수는 온도를 정할 때만 쓰므로 케이스에 없어도 된다.
export const isSameMaterial = (values, now, keys) => keys.every(([key]) => values[key] === now[key] || (key === 'thermal_expansion' && now[key] === undefined));

// 돌려준 함수가 그릴 때마다 묶음 하나를 만든다. 부품의 이름을 아직 모르면 null이다.
export function partMaterials(app, redraw, { materialCase, materialKeys }) {
  const { contacts } = app;
  let materials = [];
  call('material_list').then((found) => { materials = found.materials; redraw(); }, (error) => app.fail(error));

  return () => {
    if (!contacts.names.length) return null;
    const rows = contacts.names.map((name) => {
      const now = contacts.materialOf(name), matching = now ? materials.filter((entry) => isSameMaterial(entry[materialCase], now, materialKeys)) : [];
      const same = matching.find((entry) => entry.name === now.name) ?? matching[0]; // 값이 같은 재질이 여럿이면 이름으로 가린다.
      const choose = (event) => contacts.setMaterial(name, materials.find((entry) => entry.name === event.target.value)?.[materialCase] ?? null);
      return make('div', { className: 'row keep' }, make('span', { className: 'grow' }, name), make('select', { 'aria-label': `${name}의 재질`, onchange: choose },
        make('option', { value: '', selected: !now }, '위의 재질'), now && !same ? make('option', { value: '-', selected: true, disabled: true }, '직접 적은 값') : null,
        ...materials.map((entry) => make('option', { value: entry.name, selected: entry === same }, entry.description))));
    });
    return group('부품마다의 재질', ...rows);
  };
}
