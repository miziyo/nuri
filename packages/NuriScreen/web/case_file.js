// 연 케이스 파일. 파일이 원본이고, 화면은 조작 case_edit으로만 고친다. 그래서 에이전트와 함께 고쳐도 서로 덮어쓰지 않는다.

import { call } from './operations.js';
import { make } from './dom.js';

export class CaseFile {
  constructor(app) {
    this.app = app;
    this.clear();
  }

  clear() { Object.assign(this, { path: '', revision: '', data: null, check: null }); }

  get solver() { return this.data?.case?.solver ?? ''; }

  async read(path, checksAgain = true) {
    const known = this.path === path ? this.revision : null;
    if (!path.toLowerCase().endsWith('.toml')) return this.clear();
    const { revision, data } = await call('case_read', { path });
    if (this.app.target !== path) return; // 읽는 사이에 다른 파일을 열었다.
    if (!data?.case) return this.clear(); // CAD 모델처럼 케이스가 아닌 TOML
    if (known === revision && !checksAgain) return;
    const check = await call('case_check', { path }); // 케이스가 그대로여도 형상을 만든 모델이 바뀌었을 수 있다.
    if (this.app.target === path) Object.assign(this, { path, revision, data, check });
  }

  // 다시 만들 CAD 모델. 비어 있으면 형상이 새것이다.
  get oldShapes() { return this.check?.old_shapes ?? []; }

  // 형상을 만든 CAD 모델을 앞의 것부터 다시 만든다. 성공하면 true.
  async rebuildShapes() {
    const { path } = this;
    this.isRebuilding = true;
    this.app.caseChanged();
    let problem = null;
    try {
      for (const { path: model, operation } of this.oldShapes) await call(operation, { path: model });
    } catch (error) {
      problem = error;
    }
    this.isRebuilding = false;
    if (this.app.target === path) await this.app.open(path, true);
    if (problem) this.app.fail(problem);
    return !problem;
  }

  // 형상을 정하는 부분. 이것이 바뀌면 3D를 다시 그린다.
  shapeText() { return JSON.stringify([this.data.geometry, (this.data.part ?? []).map((part) => [part.name, part.geometry])]); }

  // isModelChanged: 케이스 말고 형상을 만든 CAD 모델이 바뀌었는지.
  // 파일이 바뀌었을 때: 다시 읽고, 다른 사람이 고쳤으면 누가 무엇을 고쳤는지 알린다.
  async follow(isModelChanged = false) {
    await this.waiting; // 화면이 고치는 중이면 그 결과를 먼저 받는다.
    const { path, revision } = this;
    try {
      await this.read(path, isModelChanged);
      if (this.path !== path) return;
      if (this.revision === revision) return isModelChanged ? this.app.caseChanged() : undefined;
      this.app.caseChanged();
      const { changes } = await call('case_history', { path, limit: 1 });
      const last = changes[0]?.revision === this.revision ? changes[0] : null;
      if (last?.author === 'gui') return;
      this.app.notice(`${last ? last.author || '다른 프로그램' : '다른 프로그램'}이(가) 케이스를 고쳤습니다${last?.added?.length ? `: ${last.added.slice(0, 3).join(' / ')}` : '.'}`, false,
        last && make('button', { type: 'button', textContent: '되돌리기', onclick: () => this.undo() }));
    } catch (error) {
      this.app.fail(error);
    }
  }

  // edits: case_edit의 고치기 목록. 지금 값에서 새 값을 만드는 고치기는 함수로 준다 (케이스의 내용 -> 고치기 목록).
  // 함수는 앞의 고치기가 끝난 뒤에 부르므로, 이어서 고친 값이 서로를 지우지 않는다. 성공하면 true.
  edit(...edits) { return this.change('case_edit', (data) => ({ edits: edits.flatMap((edit) => (typeof edit === 'function' ? edit(data) : edit)), author: 'gui' })); }
  undo() { return this.change('case_undo', () => ({})); }

  // 앞의 고치기가 끝난 뒤에 다음 것을 보낸다. 빨리 이어서 눌러도 revision이 어긋나지 않는다.
  change(operation, inputFrom) {
    const path = this.path, isOpen = () => this.path === path && this.app.target === path;
    const work = async () => {
      if (this.path !== path) return false;
      try {
        const input = inputFrom(this.data);
        if (input.edits?.length === 0) {
          this.app.caseChanged();
          return false;
        }
        const { revision, check } = await call(operation, { path, revision: this.revision, ...input });
        const { data } = await call('case_read', { path });
        if (!isOpen()) return true; // 고치는 사이에 다른 파일을 열었다. 파일은 고쳤고 화면은 새 파일의 것이다.
        const shape = this.shapeText();
        Object.assign(this, { revision, check, data });
        this.app.notice('');
        if (this.shapeText() !== shape) await this.app.open(path, true);
        else this.app.caseChanged();
        return true;
      } catch (error) {
        if (error.code === 'conflict') {
          await this.read(path).catch(() => {});
          if (!isOpen()) return false;
          this.app.caseChanged();
          this.app.notice('방금 다른 프로그램이 이 파일을 고쳤습니다. 새 내용을 읽었으니 다시 해 보십시오.', true);
        } else {
          this.app.fail(error);
          if (isOpen()) this.app.caseChanged(); // 틀린 값을 적은 칸을 파일의 값으로 되돌린다.
        }
        return false;
      }
    };
    this.waiting = (this.waiting ?? Promise.resolve()).then(work);
    return this.waiting;
  }
}
