// 연 조립품 파일. 부품을 더하고, 면을 맞추고, STEP을 다시 만든다. 모두 에이전트가 부르는 조작과 같다.
// 알림: 'assembly' (내용이나 만들기의 상태가 바뀜), 'assembly-choice' (고른 부품이나 맞춤이 바뀜).

import { call } from './operations.js';
import { BuiltFile, errorTexts } from './built_file.js';

const FIRST_ASSEMBLY = (name) => `[assembly]
name = "${name}"
`;

// 두 면의 종류에 맞는 맞춤. 새 각도 맞춤은 직각에서 시작한다.
export const MATE_TEXTS = { contact: '맞대기', flush: '나란히', angle: '각도', coaxial: '축 맞추기' };
export const FLAT_MATES = ['contact', 'flush', 'angle'];
const FIRST_ANGLE = 90;

export const partOf = (name) => name.split('/')[0];
// 면이 있는 부품. 부품이 조립품이면 입체의 이름은 "부품/그 안의 부품"이다.
const partAt = (face) => (face ? partOf(face.solid ?? '') : undefined);
export const isFlat = (face) => Boolean(face.normal);
export const isRound = (face) => ['cylinder', 'cone'].includes(face.kind) && Boolean(face.axis);

const millimetres = (value_m) => `${Number((value_m * 1000).toFixed(3))} mm`;

export class AssemblyFile extends BuiltFile {
  constructor(app) {
    super(app, { event: 'assembly', panels: ['assembly'], read: 'assembly_read', build: 'assembly_build' });
  }

  close() {
    super.close();
    this.chosen = null;        // 고른 부품이나 맞춤의 id
    this.hidden = new Set();   // 3D에서 숨긴 부품
  }

  get parts() { return this.read?.data.part ?? []; }
  get mates() { return this.read?.data.mate ?? []; }

  // 고정한 부품이 없으면 첫 부품이 고정이다.
  isFixed(part) { return part.fixed === true || (part === this.parts[0] && !this.parts.some((other) => other.fixed === true)); }

  // 아직 움직일 수 있는 방향의 수. 자리를 풀지 못했으면 undefined다.
  freedom(id) { return (this.read?.placement?.parts ?? this.built?.parts)?.find((part) => part.id === id)?.freedom; }

  afterRead() {
    const ids = [...this.parts, ...this.mates].map((entry) => entry.id);
    if (!ids.includes(this.chosen)) this.chosen = null;
    for (const id of this.hidden) if (!ids.includes(id)) this.hidden.delete(id);
  }

  // 새로 읽으면 숨긴 부품이 달라질 수 있다.
  tell() {
    this.app.view.hideFaces((face) => this.hidden.has(partAt(this.app.face(face))));
    super.tell();
  }

  refused(error) {
    // 엔진의 글 끝에 함께 맞지 않는 맞춤의 이름이 있다.
    const against = error.code === 'mate_conflict' && error.message.match(/ fit together with ([\w-]+(?:, [\w-]+)*)$/)?.[1];
    this.app.notice(against ? `이 맞춤은 ${against}와(과) 함께 맞출 수 없습니다. 둘 가운데 하나를 바꾸거나 끄십시오.` : errorTexts(error).text, true);
  }

  async create(name) {
    const path = `${name.trim()}.toml`;
    try {
      await call('assembly_create', { path, text: FIRST_ASSEMBLY(name.trim()), author: 'gui' });
    } catch (error) {
      this.app.fail(error);
      return false;
    }
    await this.app.open(path);
    return true;
  }

  // ---- 부품 ----

  // 부품과 맞춤은 이름을 함께 쓴다.
  newId(base) {
    const used = new Set([...this.parts, ...this.mates].map((entry) => entry.id));
    let id = base;
    for (let number = 2; used.has(id); number += 1) id = `${base}${number}`;
    return id;
  }

  // 새 부품은 지금 형상의 오른쪽에 둔다. 겹쳐 있으면 맞출 면을 누를 수 없다.
  // isGroup이면 파일이 조립품이다. 한 덩어리로 넣는다.
  async addPart(file, isGroup = false) {
    const path = this.path;
    let shape;
    try {
      if (file.toLowerCase().endsWith('.toml')) {
        const kind = isGroup ? 'assembly' : 'model';
        if ((await call(`${kind}_read`, { path: file })).step.state !== 'current') await call(`${kind}_build`, { path: file });
      }
      [shape] = (await call('shape_mesh', { path: file })).shapes;
    } catch (error) {
      this.refused(error);
      return false;
    }
    if (path !== this.path) return false;
    if (!shape || (!isGroup && new Set(shape.faces.map((face) => face.solid)).size > 1)) {
      this.app.notice(shape ? errorTexts({ code: 'not_one_solid' }).text : '아직 입체가 없는 모델입니다. 그 모델을 먼저 만드십시오.', true);
      return false;
    }
    const plain = file.split('/').at(-1).replace(/\.[^.]*$/, '').replace(/[^A-Za-z0-9_-]/g, '_');
    const part = { id: this.newId(/^[A-Za-z]/.test(plain) ? plain : `part_${plain}`), file };
    const [now] = this.app.shape?.shapes ?? [];
    if (now) {
      const gap = 0.15 * Math.max(...now.size_m, ...shape.size_m);
      part.at = [millimetres(now.upper_m[0] + gap - shape.lower_m[0]), millimetres(now.lower_m[1] - shape.lower_m[1]), millimetres(now.lower_m[2] - shape.lower_m[2])];
    }
    if (!await this.change('part_set', { part })) return false;
    this.app.view.fit();
    return true;
  }

  // values의 undefined는 그 키를 지운다.
  changePart(part, values) { return this.change('part_set', { part: { ...part, ...values } }); }

  async remove(id) {
    const count = this.read.parts.find((part) => part.id === id)?.used_by.length ?? 0;
    if (await this.change('assembly_remove', { id }) && count) this.app.notice(`${id}와(과) 그 맞춤 ${count}개를 지웠습니다. "되돌리기"를 누르면 돌아옵니다.`);
  }

  // 덮인 면을 고를 수 있게 부품을 3D에서만 숨긴다. 파일은 바뀌지 않는다.
  show(id, isShown) {
    if (isShown) this.hidden.delete(id); else this.hidden.add(id);
    this.tell();
  }

  // ---- 맞춤 ----

  // 고른 면 두 개로 할 수 있는 일. { types } 또는 다음에 할 일을 적은 { text }
  choice() {
    const faces = this.app.selected.map((place) => this.app.face(place)).filter(Boolean);
    const names = [...new Set(faces.map((face) => face.name))];
    if (this.parts.length < 2) return { text: '부품을 둘 이상 더하면 면을 맞출 수 있습니다.' };
    if (!names.length) return { text: '3D에서 맞출 두 면을 차례로 누르십시오. 덮인 면은 앞의 부품을 숨기고 누릅니다.' };
    if (names.length === 1) return { names, text: '이제 다른 부품의 면을 누르십시오.' };
    if (names.length > 2 || partOf(names[0]) === partOf(names[1])) return { names, text: '서로 다른 부품의 면을 하나씩 고르십시오.' };
    const same = this.mates.find((mate) => names.every((name) => mate.faces.includes(name)));
    if (same) return { names, text: `이미 맞춘 두 면입니다 (${same.id}). 조립품 목록에서 고치십시오.` };
    if (faces.every(isFlat)) return { names, types: FLAT_MATES };
    if (faces.every(isRound)) return { names, types: ['coaxial'] };
    return { names, text: '평면은 평면과, 둥근 면은 둥근 면과 맞춥니다.' };
  }

  // 면 하나를 고른 뒤 다른 부품의 면을 누르면, Shift를 누르지 않아도 함께 고른다.
  isSecond(face) {
    const [first] = this.app.selected;
    return Boolean(this.path) && this.app.selected.length === 1 && partAt(this.app.face(first)) !== partAt(this.app.face(face));
  }

  async addMate(type, faces) {
    const mate = { id: this.newId(type), type, faces, ...(type === 'angle' ? { angle: FIRST_ANGLE } : {}) };
    // 만드는 동안 다음 면을 고를 수 있으므로 고르기를 먼저 지운다. 받지 않은 맞춤이면 다시 고른다.
    const chosen = this.app.selected;
    this.app.select([]);
    this.chosen = mate.id;
    if (await this.change('mate_set', { mate })) return true;
    if (!this.app.selected.length) this.app.select(chosen);
    return false;
  }

  // values의 undefined는 그 키를 지운다.
  changeMate(mate, values) { return this.change('mate_set', { mate: { ...mate, ...values } }); }

  changeType(mate, type) {
    const sizes = type === 'angle' ? { distance: undefined, angle: FIRST_ANGLE } : { angle: undefined };
    return this.changeMate(mate, { type, ...sizes });
  }

  // 목록에서 고르면 그 부품의 면 전체나, 맞춘 두 면을 3D에서 보인다.
  choose(id, highlights = false) {
    this.chosen = id;
    if (highlights) {
      const mate = this.mates.find((entry) => entry.id === id);
      this.selectFaces((face) => (mate ? mate.faces.includes(face.name) : partAt(face) === id));
    }
    this.app.tell('assembly-choice');
  }

  selectFaces(isWanted) {
    const faces = this.app.shape?.shapes[0]?.faces ?? [];
    this.app.select(faces.filter(isWanted).map((face) => ({ shape: 0, number: face.number })));
  }
}
