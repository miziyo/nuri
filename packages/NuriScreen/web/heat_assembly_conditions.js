// 재질이 다른 부품을 이은 열전도 해석의 조건: 부품마다의 재질, 맞닿은 면으로 열이 넘어가는 정도. 온도, 들어오는 열, 식는 곳은 부품이 하나인 해석과 같다.

import { make } from './dom.js';
import { boundariesOf, facesOf } from './conditions.js';
import { button, group, numberInput, numberRow, weak } from './condition_cards.js';
import { placeText } from './contact_conditions.js';
import { heat, transientHeat } from './heat_conditions.js';
import { partMaterials } from './part_materials.js';

// 새로 정한 접촉의 열전달 계수 (W/m²K). 측정한 값은 대개 2000~200000이다 (Çengel, Heat and Mass Transfer, 접촉 열저항).
const FIRST_CONDUCTANCE = 5000;
const isTouching = (pair) => ['touching', 'overlapping'].includes(pair.place?.state);

const assembly = (base) => ({
  ...base,
  materialNote: `부품마다 다른 재질은 아래의 "부품마다의 재질"에서 정합니다. ${base.materialNote}`,
  cautions: (app) => [...base.cautions(app), ...overlaps(app)],
  sections: (app, redraw) => sections(app, redraw, base),
});

export const assemblyHeat = { ...assembly(heat), about: '맞닿은 부품들이 열을 받을 때의 온도', missing: (app) => [...heat.missing(app), ...floating(app)] };
export const transientAssemblyHeat = { ...assembly(transientHeat), about: '맞닿은 부품들을 데우거나 식힐 때 시간마다의 온도' };

const overlaps = (app) => app.contacts.list.filter((pair) => pair.place?.state === 'overlapping').map(({ parts }) => `${parts.join('와(과) ')}이(가) 겹쳐 있습니다. 깊게 겹친 부품의 열전도는 풀 수 없습니다. 부품의 자리를 확인하십시오.`);

// 열이 이어진 부품의 묶음마다 온도의 높이를 정하는 조건이 있어야 정상 상태의 답이 하나다.
function floating(app) {
  const { contacts } = app, entries = boundariesOf(app).filter((entry) => entry.kind !== 'heat_flux');
  if (!contacts.found || contacts.problem || !entries.length) return [];
  const groups = new Map(contacts.names.map((name) => [name, new Set([name])]));
  for (const { parts: [one, other] } of contacts.list.filter((pair) => isTouching(pair) && pair.entry?.conductance !== 0)) {
    const joined = new Set([...groups.get(one), ...groups.get(other)]);
    for (const name of joined) groups.set(name, joined);
  }
  // 조립품의 입체는 부품의 이름과 같은 차례다.
  const solids = [...new Set((app.shape?.shapes[0]?.faces ?? []).map((face) => face.solid))];
  const ownCount = (app.case.data.part ?? []).filter((part) => part.geometry).length;
  if (solids.length + ownCount !== contacts.names.length) return []; // 이름이 같은 입체가 있으면 가릴 수 없다. 풀 때 알린다.
  const held = new Set(entries.flatMap((entry) => (entry.part ? [entry.part] : facesOf(app, entry).map((place) => contacts.names[solids.indexOf(app.face(place).solid)]))));
  return [...new Set(groups.values())].filter((names) => ![...names].some((name) => held.has(name)))
    .map((names) => `${[...names].join(', ')}의 온도가 정해지지 않습니다. 이 부품에 온도를 정한 면이나 식는 면을 정하거나, 열이 넘어가게 이으십시오.`);
}

function sections(app, redraw, base) {
  const { contacts } = app, drawBase = base.sections(app, redraw), drawMaterials = partMaterials(app, redraw, base);
  app.on('contacts', redraw);

  function jointCard(pair) {
    const { parts, entry, place } = pair, title = parts.join(' ↔ '), conductance = entry?.conductance;
    const kind = conductance === undefined ? 'joined' : conductance === 0 ? 'blocked' : 'resisting';
    const choose = (event) => contacts.setConductance(parts, { joined: null, blocked: 0, resisting: FIRST_CONDUCTANCE }[event.target.value]);
    const options = [['joined', '빈틈없이 붙음 (열이 그대로 넘어감)'], ['resisting', '누르거나 바름 (열이 덜 넘어감)'], ['blocked', '열이 넘어가지 않음']];
    const save = (value) => (value > 0 ? contacts.setConductance(parts, value) : app.notice('열전달 계수는 0보다 커야 합니다.', true));
    const faces = (place?.faces ?? []).flatMap((numbers, side) => facesOf(app, { part: parts[side], faces: numbers }));
    return make('div', { className: 'card contact' }, make('strong', {}, title), make('p', { className: place ? 'weak' : 'warning' }, placeText(place)),
      isTouching(pair) || entry ? make('div', { className: 'row' }, make('select', { 'aria-label': `${title} 열이 넘어가는 정도`, className: 'grow', onchange: choose }, ...options.map(([value, text]) => make('option', { value, selected: value === kind }, text))))
        : weak('떨어져 있어서 열이 넘어가지 않습니다.'),
      kind === 'resisting' ? numberRow('열전달 계수 (W/m²K)', numberInput(`${title} 열전달 계수`, conductance, { min: 0 }, save)) : null,
      kind === 'resisting' ? weak('금속끼리 누른 면은 대개 2000~200000입니다. 매끈하고 세게 누를수록 큽니다. 접착제나 열 전달판은 열전도율 ÷ 두께입니다.') : null,
      make('div', { className: 'row' }, button('면 보기', () => app.select(faces), { disabled: !faces.length, 'aria-label': `${title} 맞닿은 면 보기` })));
  }

  function drawJoints() {
    if (contacts.problem) return group('맞닿은 부품', make('p', { className: 'warning' }, [contacts.problem.message, contacts.problem.hint].filter(Boolean).join(' ')));
    if (!contacts.found) return group('맞닿은 부품', make('p', { role: 'status' }, '맞닿은 면을 찾는 중입니다…'));
    const { list } = contacts;
    return group('맞닿은 부품', ...list.map(jointCard), list.length ? null : make('p', { className: 'warning' }, '맞닿은 부품이 없습니다. 조립품에서 부품을 맞추십시오.'));
  }

  return () => [drawMaterials(), drawJoints(), ...drawBase()].filter(Boolean);
}
