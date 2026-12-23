// 연 1D 케이스 (solver = "system"). 파일이 원본이고, 화면은 조작 diagram_edit으로만 고친다.
// 단자는 { block, side: 'port' | 'input' | 'output', index } 꼴이다.

import { call } from './operations.js';

export class DiagramFile {
  constructor(app) {
    this.app = app;
    this.waiting = Promise.resolve();
    this.clear();
  }

  clear() { Object.assign(this, { path: '', data: null, selected: new Set() }); }

  block(id) { return this.data?.blocks.find((block) => block.id === id) ?? null; }

  // 블록의 목록. 처음 부를 때 한 번 읽는다.
  catalog() {
    this.catalogReply ??= call('block_catalog').then((reply) => {
      this.entries = new Map(reply.groups.flatMap((group) => group.blocks.map((entry) => [`${entry.kind}/${entry.type}/${entry.model}`, entry])));
      return reply;
    }, (error) => { this.catalogReply = null; throw error; });
    return this.catalogReply;
  }

  // 블록의 목록 항목. 같은 이름의 신호 블록과 부품 (switch)이 있어 kind도 본다.
  entry(block) { return this.entries?.get(`${block.kind}/${block.type}/${block.model}`) ?? null; }

  async read(path) {
    const data = await call('diagram_read', { path });
    if (this.app.target !== path) return;
    this.show(path, data);
  }

  show(path, data) {
    if (this.path !== path) {
      this.selected = new Set();
      this.signatures = new Map();
    }
    Object.assign(this, { path, data });
    // 자리를 뺀 내용. 블록을 옮기기만 했으면 앞의 결과가 아직 맞다.
    this.signatures.set(data.revision, JSON.stringify([data.blocks.map(({ id, type, model, values }) => [id, type, model, values]), data.wires, data.grounds, data.simulation]));
    this.selected = new Set([...this.selected].filter((id) => this.block(id)));
    this.app.tell('diagram');
    this.app.tell('diagram-selection');
  }

  // 결과를 낸 내용이 지금과 같은지.
  isCurrent(result) {
    const now = this.data.revision;
    return result.revision === now || (this.signatures.has(result.revision) && this.signatures.get(result.revision) === this.signatures.get(now));
  }

  select(ids) {
    this.selected = new Set(ids);
    this.app.tell('diagram-selection');
  }

  // changes: diagram_edit의 바꾸기 목록. 앞의 고치기가 끝난 뒤에 차례대로 보낸다. 실패하면 null을 돌려준다.
  // 지금 값에서 새 값을 만드는 고치기 (돌리기, 한 칸 옮기기)는 목록을 주는 함수로 준다. 빨리 여러 번 눌러도 앞의 고치기가 끝난 값에서 만든다.
  edit(...changes) {
    return this.change((path, revision) => {
      const list = changes.flatMap((one) => (typeof one === 'function' ? one() : one));
      return list.length ? call('diagram_edit', { path, revision, changes: list, author: 'gui' }) : this.data;
    });
  }

  undo() {
    return this.change(async (path, revision) => {
      await call('case_undo', { path, revision });
      return call('diagram_read', { path });
    });
  }

  change(work) {
    const path = this.path;
    const isOpen = () => this.path === path && this.app.target === path;
    const run = async () => {
      if (!isOpen()) return null;
      const late = setTimeout(() => this.view?.showBusy(true), 400); // 켠 뒤의 첫 고치기는 몇 초 걸린다.
      try {
        const data = await work(path, this.data.revision);
        if (!isOpen()) return null;
        this.app.notice('');
        this.show(path, data);
        return data;
      } catch (error) {
        if (isOpen()) await this.read(path).catch(() => {}); // 화면을 파일의 내용으로 되돌린다.
        if (error.code === 'conflict') this.app.notice('방금 다른 프로그램이 이 파일을 고쳤습니다. 새 내용을 읽었으니 다시 해 보십시오.', true);
        else this.app.fail(error);
        return null;
      } finally {
        clearTimeout(late);
        this.view?.showBusy(false);
      }
    };
    this.waiting = this.waiting.then(run);
    return this.waiting;
  }

  // 목록의 항목을 그림에 놓고 고른다.
  async addBlock(entry, place) {
    const reply = await this.edit({ add: entry.type, model: entry.model, kind: entry.kind, place });
    if (reply?.added) this.select(reply.added);
    return reply;
  }

  // 다른 프로그램이 파일을 고쳤을 때.
  async follow() {
    await this.waiting;
    const { path, data } = this;
    if (!data) return;
    const fresh = await call('diagram_read', { path });
    if (this.path !== path || this.app.target !== path || this.data.revision === fresh.revision) return;
    this.show(path, fresh);
  }
}
