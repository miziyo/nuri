// 연 CAD 모델 파일. 읽고, 고치고, STEP을 다시 만든다. 모두 에이전트가 부르는 조작과 같다.
// 알림: 'model' (내용이나 만들기의 상태가 바뀜), 'feature' (고치려고 고른 작업이 바뀜).

import { call } from './operations.js';
import { BuiltFile } from './built_file.js';

const FIRST_MODEL = (name) => `[model]
name = "${name}"
`;

const IMPORTED_MODEL = (name, step) => `[model]
name = "${name}"

[[feature]]
id = "part"
type = "import"
step = ${JSON.stringify(step)}
`;

// 가져온 관의 속 공간만 남기는 모델. openings가 비어 있으면 통로를 스스로 찾는다.
const FLUID_MODEL = (name, step, openings) => `${IMPORTED_MODEL(name, step)}
[[feature]]
id = "space"
type = "inner_space"
${openings.length ? `openings = ${JSON.stringify(openings)}\n` : ''}`;

export class ModelFile extends BuiltFile {
  constructor(app) {
    super(app, { event: 'model', panels: ['model', 'feature'], read: 'model_read', build: 'model_build' });
  }

  close() {
    super.close();
    this.feature = null;    // 고치는 작업 { id, values, isNew }
  }

  get parameters() { return this.read?.data.parameters ?? {}; }
  get features() { return this.read?.data.feature ?? []; }

  afterRead() {
    if (this.read) this.followFeature();
    else this.app.tell('feature'); // 새 파일을 열었다.
  }

  // 고르고 있는 작업이 파일에서 바뀌면 (되돌리기, 에이전트) 칸도 새 값으로 바꾼다. 옛 값을 다시 적용하지 않게 한다.
  followFeature() {
    if (!this.feature || this.feature.isNew) return;
    const saved = this.features.find((feature) => feature.id === this.feature.id);
    if (!saved) this.choose(null);
    else if (JSON.stringify(saved) !== JSON.stringify(this.feature.values)) this.choose({ id: saved.id, values: saved, isNew: false });
  }

  setParameter(name, value) { return this.change('parameter_set', { name, value }); }
  removeParameter(name) { return this.change('case_edit', { edits: [{ remove: `parameters.${name}` }] }); }
  removeFeature(id, withUsers = false) { return this.change('feature_remove', { id, with_users: withUsers }); }
  switchFeature(id, off, withUsers = false) { return this.change('feature_switch', { id, off, with_users: withUsers }); }
  moveFeature(id, after) { return this.change('feature_move', { id, after }); }
  rewind(id) { return this.change('model_rewind', { id }); }

  async saveFeature(values) {
    const chosen = this.feature;
    if (!await this.change('feature_set', { feature: values })) return false;
    // 더한 작업은 이제 고치는 작업이 된다. 만들다가 실패해도 칸을 그대로 두어 고칠 수 있게 한다.
    if (chosen?.isNew && this.feature === chosen) this.chooseSaved(values.id);
    return true;
  }

  choose(feature) {
    this.feature = feature;
    this.app.tell('feature');
  }

  chooseSaved(id) {
    const values = this.features.find((feature) => feature.id === id);
    this.choose(values ? { id, values, isNew: false } : null);
  }

  // 작업을 고르면 그 작업이 만든 면을 3D에서 보인다.
  chooseFeature(id) {
    this.chooseSaved(id);
    const faces = this.app.shape?.shapes[0]?.faces ?? [];
    this.app.select(faces.filter((face) => face.name.startsWith(`${id}.`)).map((face) => ({ shape: 0, number: face.number })));
  }

  // 스케치를 3D로 만드는 작업을 시작한다.
  useSketch(type, profile) {
    // 회전축은 스케치 평면 안에 있어야 한다. 바닥 평면이면 y축, 기울인 평면이면 스케치의 세로, 다른 평면이면 z축에서 시작한다.
    const { plane, face } = this.features.find((feature) => feature.id === profile) ?? {};
    const isTilted = this.features.some((feature) => feature.id === face && feature.type === 'plane');
    this.startFeature(type, type === 'revolve' ? { profile, axis: isTilted ? 'up' : plane === 'xy' ? 'y' : 'z' } : { profile });
  }

  // 저장한 스케치를 다시 열어 그린다.
  editSketch(id) {
    const values = this.features.find((feature) => feature.id === id);
    this.choose({ id, values, isNew: false, drawsNow: true });
  }

  // settings: { drawsNow: 칸을 보이자마자 스케치 그리기를 연다 }
  startFeature(type, values = {}, settings = {}) {
    let number = 1;
    while (this.features.some((feature) => feature.id === `${type}${number}`)) number += 1;
    this.choose({ id: `${type}${number}`, values: { id: `${type}${number}`, type, ...values }, isNew: true, ...settings });
  }

  // 3D에서 고른 면의 이름 (겹치지 않게)
  selectedNames() {
    return [...new Set(this.app.selected.map((place) => this.app.face(place)?.name).filter(Boolean))];
  }

  async create(name) {
    const path = `${name.trim()}.toml`;
    try {
      await call('model_create', { path, text: FIRST_MODEL(name.trim()), author: 'gui' });
    } catch (error) {
      this.app.fail(error);
      return false;
    }
    await this.app.open(path);
    return true;
  }

  // STEP을 가져와 고치는 모델을 그 옆에 만든다. 원본 STEP은 바꾸지 않는다.
  createFrom(step) { return this.createBeside(step, 'edit', IMPORTED_MODEL); }

  // 관의 속 공간을 만드는 모델을 STEP 옆에 만든다. 고른 면이 있으면 그 면들을 통로의 끝으로 삼는다.
  createInnerSpace(step) {
    const openings = this.app.selected.map(({ number }) => `part.${number}`); // 가져온 면의 이름은 면 번호다.
    return this.createBeside(step, 'fluid', (name) => FLUID_MODEL(name, step, openings));
  }

  async createBeside(step, ending, textOf) {
    const base = step.replace(/\.[^./]+$/, '');
    const plain = base.split('/').at(-1).replace(/[^A-Za-z0-9_-]/g, '_');
    const name = /^[A-Za-z]/.test(plain) ? plain : `part_${plain}`;
    for (let number = 1; ; number += 1) {
      const path = `${base}-${ending}${number > 1 ? number : ''}.toml`;
      try {
        await call('model_create', { path, text: textOf(name, step), author: 'gui' });
      } catch (error) {
        if (error.code === 'already_exists') continue;
        return this.app.fail(error);
      }
      this.app.tell('files');
      return this.app.open(path);
    }
  }
}
