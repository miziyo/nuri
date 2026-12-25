// 연 접촉 해석이나 조립품의 진동, 흔들기, 열전도 해석의 부품과, 맞닿거나 겹치거나 가까운 부품의 쌍. 찾기는 조작 contact_find가 한다. 접촉의 종류는 케이스 파일의 [[contact]]에 있다.

import { isAssemblyShape } from './conditions.js';
import { call } from './operations.js';
import { partMaterialWithCurve } from './yielding.js';

const samePair = (one, other) => one.length === 2 && [one, [one[1], one[0]]].some(([a, b]) => a === other[0] && b === other[1]);

export class ContactParts {
  constructor(app) {
    this.app = app;
    this.clear();
    app.on('case', () => this.read());
  }

  // names: 부품의 이름. found: 찾은 쌍. 아직 찾는 중이면 null이다.
  clear() { Object.assign(this, { key: '', names: [], found: null, problem: null }); }

  get isOpen() {
    const { solver } = this.app.case;
    return solver === 'solid3d_contact' || (['solid3d_harmonic', 'solid3d_random', 'solid3d_modal', 'heat3d_steady', 'heat3d_transient'].includes(solver) && isAssemblyShape(this.app.shape));
  }

  // 형상이나 요소 크기가 바뀌었을 때만 다시 찾는다. 요소 크기가 찾는 거리를 정한다.
  async read() {
    if (!this.isOpen) return this.clear();
    const { data, path } = this.app.case, parts = (data.part ?? []).map(({ name, solid, geometry, mesh }) => ({ name, solid, geometry, mesh }));
    const key = JSON.stringify([path, data.geometry, data.mesh, parts, this.app.shape?.shapes.map((shape) => shape.revision)]);
    if (key === this.key) return;
    this.clear();
    this.key = key;
    try {
      const { parts: names, contacts } = await call('contact_find', { path });
      if (key !== this.key) return;
      Object.assign(this, { names, found: contacts });
    } catch (error) {
      if (key !== this.key) return;
      Object.assign(this, { found: [], problem: error });
    }
    this.app.tell('contacts');
  }

  // 찾은 쌍과, 파일에는 있지만 찾지 못한 쌍: [{ parts, entry (파일에 적은 접촉), place (찾은 자리) }]
  get list() {
    const listed = this.app.case.data?.contact ?? [], found = this.found ?? [];
    return [...found.map((place) => ({ parts: place.parts, place, entry: listed.find((entry) => samePair(entry.parts ?? [], place.parts)) })),
      ...(this.found ? listed.filter((entry) => !found.some((place) => samePair(entry.parts ?? [], place.parts))).map((entry) => ({ parts: entry.parts ?? [], entry, place: null })) : [])];
  }

  // 툴이 실제로 쓸 종류.
  typeOf({ entry, place }) { return entry?.type ?? place?.automatic ?? 'none'; }

  // 겹친 부품이 서로 미는 접촉 (억지 끼움)이 있는지. 있으면 하중이 없어도 응력이 생긴다.
  get hasPressFit() { return this.list.some((pair) => pair.place?.state === 'overlapping' && ['friction', 'frictionless'].includes(this.typeOf(pair))); }

  // 접촉의 종류를 파일에 적는다. type이 null이면 지워서 자동으로 되돌린다.
  setType(parts, type, coefficient) {
    return this.app.case.edit((data) => {
      const index = (data.contact ?? []).findIndex((entry) => samePair(entry.parts ?? [], parts)), place = `contact[${index + 1}]`;
      if (type === null) return index < 0 ? [] : [{ remove: place }];
      const friction = type === 'friction' ? { friction_coefficient: coefficient } : {};
      if (index < 0) return [{ append: 'contact', value: { parts, type, ...friction } }];
      const isLeft = type !== 'friction' && data.contact[index].friction_coefficient !== undefined;
      return [{ set: `${place}.type`, value: type }, ...(type === 'friction' ? [{ set: `${place}.friction_coefficient`, value: coefficient }] : isLeft ? [{ remove: `${place}.friction_coefficient` }] : [])];
    });
  }

  // 열전도: 맞닿은 면의 열전달 계수 (W/m²K)를 적는다. null이면 지워서 빈틈없이 붙은 것으로 되돌린다.
  setConductance(parts, conductance) {
    return this.app.case.edit((data) => {
      const index = (data.contact ?? []).findIndex((entry) => samePair(entry.parts ?? [], parts)), place = `contact[${index + 1}]`;
      if (conductance === null) return index < 0 ? [] : [{ remove: place }];
      return [index < 0 ? { append: 'contact', value: { parts, conductance } } : { set: `${place}.conductance`, value: conductance }];
    });
  }

  // 부품에 따로 적은 재질. 없으면 undefined다.
  materialOf(name) { return this.partEntry(this.app.case.data, name)?.material; }

  // solid는 입체의 이름이나 번호 (1부터)다. names에는 조립품의 입체가 앞에 온다.
  partEntry(data, name) { return (data?.part ?? []).find(({ name: given, solid }) => (given ?? (Number.isInteger(solid) ? this.names[solid - 1] : solid)) === name); }

  // material이 null이면 모든 부품의 재질을 쓴다.
  setMaterial(name, chosen) {
    return this.app.case.edit((data) => {
      const material = chosen && partMaterialWithCurve(data.material, chosen);
      const entry = this.partEntry(data, name), place = `part[${(data.part ?? []).indexOf(entry) + 1}]`;
      if (!entry) return material ? [{ append: 'part', value: { solid: name, material } }] : [];
      if (material) return [{ set: `${place}.material`, value: material }];
      const isBare = Object.keys(entry).every((key) => ['solid', 'material'].includes(key));
      return entry.material ? [{ remove: isBare ? place : `${place}.material` }] : [];
    });
  }
}
