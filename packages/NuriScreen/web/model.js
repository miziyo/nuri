// 연 CAD 모델 파일. 읽고, 고치고, STEP을 다시 만든다. 모두 에이전트가 부르는 조작과 같다.
// 알림: 'model' (내용이나 만들기의 상태가 바뀜), 'feature' (고치려고 고른 작업이 바뀜).

import { call } from './operations.js';

const PANELS = ['model', 'feature'];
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

// 형상 엔진과 검사의 오류를 사람이 읽는 글로 바꾼다. 없는 종류는 영어 글을 그대로 보인다.
const ERROR_TEXTS = {
  bad_arc: '이 점들로는 원호나 타원의 호를 하나로 정할 수 없습니다.', bad_expression: '식을 읽지 못했습니다.', bad_name: '이 이름은 쓸 수 없습니다.', bad_profile: '윤곽이 스스로 겹치거나 닫히지 않았습니다.',
  rule_conflict: '이 조건은 앞의 조건과 함께 맞출 수 없습니다. 이 조건이나 같은 자리의 다른 조건을 바꾸십시오.', many_outlines: '바깥 윤곽이 하나가 아닙니다. 구멍은 바깥 윤곽 안에 그리고, 다른 덩어리는 다른 작업으로 만드십시오.', no_point: '스케치에 없는 점이나 변의 이름을 썼습니다.',
  bad_source: '이 작업은 되풀이하거나 비출 수 없습니다.', bad_value: '값이 맞지 않습니다.', boolean_failed: '형상을 더하거나 파내지 못했습니다.', chamfer_failed: '이 크기로는 모따기를 할 수 없습니다.',
  crosses_axis: '윤곽이 회전축을 넘습니다.', duplicate_id: '같은 이름의 작업이나 선이 이미 있습니다.', empty_shape: '형상이 남지 않습니다.', engine_error: '형상 엔진이 실패했습니다.',
  fillet_failed: '이 반지름으로는 둥글게 할 수 없습니다.', first_feature: '첫 작업은 평면에서 살을 더하는 돌출이나 회전, 또는 STEP 가져오기여야 합니다.', invalid_shape: '올바른 형상이 되지 않습니다. 크기나 자리를 조금 바꾸십시오.',
  missing_key: '빠진 값이 있습니다.', missing_unit: '길이에 단위가 없습니다. "80 mm"처럼 쓰십시오.', no_edge: '고른 두 면이 맞닿은 모서리가 없습니다.', no_effect: '이 작업이 형상을 바꾸지 않습니다. 자리와 방향을 보십시오.',
  no_engine: 'CAD 엔진 (OpenCASCADE)을 찾지 못했습니다. docs/cad.md의 설치를 먼저 하십시오.', no_face: '이 단계에는 그 이름의 면이 없습니다.', no_feature: '필요한 앞 작업이 없거나 꺼져 있습니다.', no_shape: '아직 입체가 없습니다. 스케치를 돌출하거나 회전하십시오.', not_flat: '평평한 면이 아닙니다.',
  not_positive: '0보다 큰 값이 필요합니다.', open_profile: '윤곽이 이어지지 않습니다.', pattern_kind: '곧은 반복과 둥근 반복 가운데 하나를 고르십시오.', profile: '윤곽을 하나 정하십시오.',
  shell_failed: '이 두께로는 껍질을 만들 수 없습니다.', short_line: '길이가 없는 선이 있습니다.', sketch_plane: '평면과 면 가운데 하나를 고르십시오.',
  import_first: 'STEP 가져오기는 첫 작업으로만 쓸 수 있습니다.',
  import_differs: '형상 엔진이 이 STEP을 다르게 읽어서 고칠 수 없습니다. CAD 프로그램에서 STEP을 다시 내보내십시오.',
  loose_faces: '이 STEP의 면이 닫힌 입체 하나를 이루지 않습니다. CAD 프로그램에서 입체로 내보내십시오.',
  loft_profile: '두 스케치는 구멍이 없고 변의 수가 같아야 합니다.', loft_failed: '두 스케치를 잇지 못했습니다. 서로 다른 평면에 같은 차례로 그리십시오.',
  step_check: '만든 형상을 다시 읽어 보니 맞지 않아서 쓰지 않았습니다. 마지막 작업부터 하나씩 꺼서 어느 작업 때문인지 찾으십시오.',
  step_read: 'STEP 파일을 읽지 못했습니다.',
  no_file: '가져올 STEP 파일이 없습니다.',
  outside_project: '프로젝트 폴더 밖의 파일입니다. 파일을 이 폴더 안에 두십시오.',
  overwrites_input: '결과가 가져온 STEP을 덮어쓰게 됩니다. 모델 파일의 이름을 바꾸십시오.',
  no_opening: '평평한 면에 막을 구멍이 없습니다. 통로의 입구를 둘러싼 평평한 끝 면을 고르십시오.',
  space_open: '막은 끝이 하나의 속 공간을 이루지 않습니다. 통로의 끝 면을 빠짐없이 고르십시오.',
  remove_failed: '면을 지운 자리를 메우지 못했습니다. 구멍이나 둥글기의 면을 모두 고르십시오.',
  unknown_parameter: '없는 치수 이름을 썼습니다.', parameter_loop: '치수가 서로를 부릅니다.',
};

// { text: 사람이 읽는 글, detail: 엔진이 준 영어 글 }
export function errorTexts(error) {
  const known = ERROR_TEXTS[error.code], detail = [error.message, error.hint].filter(Boolean).join(' ');
  const place = error.where?.replace(/^feature\./, '작업 ').replace(/^parameters\./, '치수 ');
  return { text: [place && `${place}:`, known ?? detail].filter(Boolean).join(' '), detail: known ? detail : '' };
}

export class ModelFile {
  constructor(app) {
    this.app = app;
    this.buildsItself = true; // 고치면 바로 STEP을 다시 만든다.
    this.close();
  }

  close() {
    this.path = null;
    this.read = null;       // model_read의 답
    this.building = null;   // 지금 만드는 일 { again: 끝난 뒤 한 번 더 만든다 }
    this.built = null;      // model_build의 답
    this.problem = null;    // 만들지 못한 이유
    this.feature = null;    // 고치는 작업 { id, values, isNew }
  }

  get parameters() { return this.read?.data.parameters ?? {}; }
  get features() { return this.read?.data.feature ?? []; }

  showPanels() { for (const name of PANELS) this.app.layout.setAbsent(name, !this.path); }

  // 연 파일을 따라간다. 같은 파일이면 바뀐 내용만 읽는다.
  async follow(path) {
    if (path === null) {
      if (!this.path) return;
      this.close();
      this.showPanels();
      return this.tell();
    }
    const isNew = path !== this.path;
    if (isNew) {
      this.close();
      this.path = path;
      this.showPanels();
      this.app.tell('feature');
    }
    await this.refresh();
    if (!isNew || this.path !== path || !this.read?.check.ok) return;
    const { state, imports } = this.read.step;
    // 가져온 STEP이 그사이 바뀌었으면 새 형상으로 다시 만든다.
    if (state === 'missing' || (state === 'old' && imports?.length && this.buildsItself)) await this.build();
  }

  tell() { this.app.tell('model'); this.app.showTools(); }

  async refresh() {
    const path = this.path;
    const before = this.read?.revision;
    const importsBefore = JSON.stringify(this.read?.step.imports);
    let read;
    try {
      read = await call('model_read', { path, data: true });
    } catch (error) {
      if (path === this.path) this.app.fail(error);
      return;
    }
    if (path !== this.path) return;
    this.read = read;
    if (read.revision === before) {
      // 모델은 그대로인데 가져온 STEP이 바뀌었다.
      if (JSON.stringify(read.step.imports) !== importsBefore) {
        this.problem = read.check.ok ? null : read.check.errors[0];
        this.tell();
        if (this.buildsItself && read.check.ok) await this.build();
      }
      return;
    }
    this.problem = read.check.ok ? null : read.check.errors[0];
    this.followFeature();
    this.tell();
    if (before && this.buildsItself && read.check.ok) await this.build();
  }

  // 고르고 있는 작업이 파일에서 바뀌면 (되돌리기, 에이전트) 칸도 새 값으로 바꾼다. 옛 값을 다시 적용하지 않게 한다.
  followFeature() {
    if (!this.feature || this.feature.isNew) return;
    const saved = this.features.find((feature) => feature.id === this.feature.id);
    if (!saved) this.choose(null);
    else if (JSON.stringify(saved) !== JSON.stringify(this.feature.values)) this.choose({ id: saved.id, values: saved, isNew: false });
  }

  // 입체가 없는 모델 (비었거나 스케치만 있음)은 만들 것이 없다. 앞의 형상이 보이면 지운다.
  async clearShape() {
    this.building = null; // 만들던 것이 있으면 그 결과를 버린다.
    this.built = null;
    this.tell();
    if (this.app.shape?.shapes.length && this.app.target === this.path) await this.app.open(this.path, true);
  }

  // 만드는 동안 또 바뀌면, 끝난 뒤에 한 번 더 만든다. 그 사이에 다른 모델을 열었으면 이 일의 결과를 버린다.
  async build() {
    if (this.read && !this.read.has_shape && this.read.check.ok) return this.clearShape();
    if (this.building) { this.building.again = true; return; }
    const path = this.path, job = this.building = { again: false };
    this.tell();
    let built, problem;
    do {
      job.again = false;
      [built, problem] = [null, null];
      try {
        built = await call('model_build', { path });
      } catch (error) {
        problem = error;
      }
      if (this.building !== job) return;
      [this.built, this.problem] = [built, problem];
    } while (job.again);
    this.building = null;
    this.read = { ...this.read, step: { ...this.read.step, state: problem ? 'old' : 'current' } };
    this.tell();
    if (!problem && this.app.target === path) await this.app.open(path, true); // 다른 파일을 여는 중이면 그대로 둔다.
  }

  // 고치는 조작 하나를 부르고 다시 읽는다. 성공하면 true.
  async change(name, input) {
    const path = this.path;
    try {
      await call(name, { path, author: 'gui', revision: this.read.revision, ...input });
    } catch (error) {
      if (error.code === 'conflict') await this.refresh();
      this.app.fail(error);
      return false;
    }
    if (path === this.path) await this.refresh();
    return true;
  }

  setParameter(name, value) { return this.change('parameter_set', { name, value }); }
  removeParameter(name) { return this.change('case_edit', { edits: [{ remove: `parameters.${name}` }] }); }
  removeFeature(id, withUsers = false) { return this.change('feature_remove', { id, with_users: withUsers }); }
  switchFeature(id, off, withUsers = false) { return this.change('feature_switch', { id, off, with_users: withUsers }); }
  moveFeature(id, after) { return this.change('feature_move', { id, after }); }
  rewind(id) { return this.change('model_rewind', { id }); }

  undo() { return this.step('case_undo'); }
  redo() { return this.step('case_redo'); }

  async step(name) {
    try {
      await call(name, { path: this.path, revision: this.read.revision });
      await this.refresh();
    } catch (error) {
      if (['nothing_to_undo', 'nothing_to_redo'].includes(error.code)) this.app.notice(error.message);
      else this.app.fail(error);
    }
  }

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
    // 회전축은 스케치 평면 안에 있어야 한다. 바닥 평면이면 y축, 다른 평면이면 z축에서 시작한다.
    const plane = this.features.find((feature) => feature.id === profile)?.plane;
    this.startFeature(type, type === 'revolve' ? { profile, axis: plane === 'xy' ? 'y' : 'z' } : { profile });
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
