// 읽고, 고치고, STEP을 다시 만드는 파일. CAD 모델 (model.js)과 조립품 (assembly.js)이 함께 쓴다.
// 모두 에이전트가 부르는 조작과 같다.

import { call } from './operations.js';

// 형상 엔진과 검사의 오류를 사람이 읽는 글로 바꾼다. 없는 종류는 영어 글을 그대로 보인다.
const ERROR_TEXTS = {
  assembly_loop: '조립품이 자기 자신을 담고 있습니다. 안에 든 조립품에서 이 조립품을 빼십시오.', bad_curve: '이 식으로는 매끈한 곡선을 만들 수 없습니다. 꺾이는 자리가 있으면 "꺾이는 t"에 적으십시오.',
  bad_arc: '이 점들로는 원호나 타원의 호를 하나로 정할 수 없습니다.', bad_expression: '식을 읽지 못했습니다.', bad_name: '이 이름은 쓸 수 없습니다.', bad_profile: '윤곽이 스스로 겹치거나 닫히지 않았습니다. 띄운 거리가 크면 줄이십시오.',
  rule_conflict: '이 조건은 앞의 조건과 함께 맞출 수 없습니다. 이 조건이나 같은 자리의 다른 조건을 바꾸십시오.', many_outlines: '바깥 윤곽이 하나가 아닙니다. 구멍은 바깥 윤곽 안에 그리고, 다른 덩어리는 다른 작업으로 만드십시오.', no_point: '스케치에 없는 점이나 변의 이름을 썼습니다.',
  bad_source: '이 작업은 되풀이하거나 비출 수 없습니다. 둥글기와 모따기는 그 모서리를 만든 작업과 함께 고르십시오.', bad_value: '값이 맞지 않습니다.', boolean_failed: '형상을 더하거나 파내지 못했습니다.', chamfer_failed: '이 크기로는 모따기를 할 수 없습니다.',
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
  no_corner: '이 면의 테두리에는 모퉁이가 없습니다. 구멍의 중심을 직접 적으십시오.', no_outline: '기준 평면에는 테두리가 없습니다. 부품의 평평한 면을 고르십시오.',
  no_opening: '평평한 면에 막을 구멍이 없습니다. 통로의 입구를 둘러싼 평평한 끝 면을 고르십시오.',
  space_open: '막은 끝이 하나의 속 공간을 이루지 않습니다. 통로의 끝 면을 빠짐없이 고르십시오.',
  remove_failed: '면을 지운 자리를 메우지 못했습니다. 구멍이나 둥글기의 면을 모두 고르십시오.',
  mate_conflict: '이 맞춤은 앞의 맞춤과 함께 맞출 수 없습니다. 이 맞춤이나 앞의 맞춤을 바꾸거나 끄십시오.',
  not_one_solid: '부품 하나는 입체 하나여야 합니다. 부품마다 파일을 나누거나, 조립품 파일을 고르십시오.',
  not_one_face: '이름이 같은 면 조각들이 한 평면이나 한 축 위에 있지 않습니다. 다른 면을 고르십시오.',
  not_round: '둥근 면이 아닙니다.', same_part: '두 면이 같은 부품에 있습니다. 서로 다른 부품의 면을 고르십시오.', no_part: '그 이름의 부품이 없습니다.',
  unknown_parameter: '없는 치수 이름을 썼습니다.', parameter_loop: '치수가 서로를 부릅니다.',
};

const PLACE_TEXTS = { feature: '작업', parameters: '치수', part: '부품', mate: '맞춤' };

// { text: 사람이 읽는 글, detail: 엔진이 준 영어 글 }
export function errorTexts(error) {
  const known = ERROR_TEXTS[error.code], detail = [error.message, error.hint].filter(Boolean).join(' ');
  const place = error.where?.replace(/^([a-z]+)\./, (whole, name) => (PLACE_TEXTS[name] ? `${PLACE_TEXTS[name]} ` : whole));
  return { text: [place && `${place}:`, known ?? detail].filter(Boolean).join(' '), detail: known ? detail : '' };
}

export class BuiltFile {
  // names: { event: 내용이나 만들기의 상태가 바뀔 때의 알림, panels: 이 파일을 열 때만 보이는 패널, read, build: 조작의 이름 }
  constructor(app, names) {
    this.app = app;
    this.names = names;
    this.buildsItself = true; // 고치면 바로 STEP을 다시 만든다.
    this.close();
  }

  close() {
    this.path = null;
    this.read = null;       // 읽는 조작의 답
    this.building = null;   // 지금 만드는 일 { again: 끝난 뒤 한 번 더 만든다 }
    this.built = null;      // 만드는 조작의 답
    this.problem = null;    // 만들지 못한 이유
  }

  get hasShape() { return Boolean(this.read?.has_shape); }

  // 파일이 바뀐 뒤, 알리기 전에 할 일
  afterRead() {}

  showPanels() { for (const name of this.names.panels) this.app.layout.setAbsent(name, !this.path); }

  tell() { this.app.tell(this.names.event); this.app.showTools(); }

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
      this.afterRead();
    }
    await this.refresh();
    if (!isNew || this.path !== path || !this.read?.check.ok) return;
    const { state, imports } = this.read.step;
    // 가져온 STEP이나 부품이 그사이 바뀌었으면 새 형상으로 다시 만든다.
    if (state === 'missing' || (state === 'old' && imports?.length && this.buildsItself)) await this.build();
  }

  async refresh() {
    const path = this.path;
    const before = this.read?.revision;
    const importsBefore = JSON.stringify(this.read?.step.imports);
    let read;
    try {
      read = await call(this.names.read, { path, data: true });
    } catch (error) {
      if (path === this.path) this.app.fail(error);
      return;
    }
    if (path !== this.path) return;
    this.read = read;
    if (read.revision === before) {
      // 파일은 그대로인데 가져온 STEP이나 부품이 바뀌었다.
      if (JSON.stringify(read.step.imports) !== importsBefore) {
        this.problem = read.check.ok ? null : read.check.errors[0];
        this.tell();
        if (this.buildsItself && read.check.ok) await this.build();
      }
      return;
    }
    this.problem = read.check.ok ? null : read.check.errors[0];
    this.afterRead();
    this.tell();
    if (before && this.buildsItself && read.check.ok) await this.build();
  }

  // 입체가 없는 파일 (비었거나 스케치만 있음)은 만들 것이 없다. 앞의 형상이 보이면 지운다.
  async clearShape() {
    this.building = null; // 만들던 것이 있으면 그 결과를 버린다.
    this.built = null;
    this.tell();
    if (this.app.shape?.shapes.length && this.app.target === this.path) await this.app.open(this.path, true);
  }

  // 만드는 동안 또 바뀌면, 끝난 뒤에 한 번 더 만든다. 그 사이에 다른 파일을 열었으면 이 일의 결과를 버린다.
  async build() {
    if (this.read && !this.hasShape && this.read.check.ok) return this.clearShape();
    if (this.building) { this.building.again = true; return; }
    const path = this.path, job = this.building = { again: false };
    this.tell();
    let built, problem;
    do {
      job.again = false;
      [built, problem] = [null, null];
      try {
        built = await call(this.names.build, { path });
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
      this.refused(error);
      return false;
    }
    if (path === this.path) await this.refresh();
    return true;
  }

  // 고치기를 받지 않은 이유를 보인다.
  refused(error) { this.app.fail(error); }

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
}
