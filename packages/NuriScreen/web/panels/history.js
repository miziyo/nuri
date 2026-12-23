// 패널 "고친 기록": 연 케이스를 누가 언제 어떻게 고쳤는지 보이고, 마지막 고치기를 되돌린다.

import { call } from '../operations.js';
import { make } from '../dom.js';

const AUTHORS = { gui: '화면', '': '이름 없음' };

export function show(body, app) {
  const file = app.case;
  let turn = 0;

  async function read() {
    const now = ++turn;
    if (!file.data) return body.replaceChildren(make('p', { className: 'weak' }, '해석 케이스를 열면 고친 기록이 나옵니다.'));
    if (app.look?.layout.panels.history.hidden) return;
    try {
      const { changes, can_undo: canUndo } = await call('case_history', { path: file.path, limit: 50 });
      if (now !== turn) return;
      body.replaceChildren(make('div', { className: 'row' }, make('button', { type: 'button', textContent: '마지막 고치기 되돌리기', disabled: !canUndo, onclick: () => file.undo() })),
        ...(changes.length ? changes.map((change) => make('div', { className: 'card' },
          make('div', { className: 'row keep' }, make('strong', { className: 'grow' }, AUTHORS[change.author] ?? change.author), make('span', { className: 'weak' }, new Date(change.time).toLocaleString('ko-KR'))),
          ...(change.removed ?? []).map((line) => make('p', { className: 'changed removed' }, line)), ...(change.added ?? [change.change]).map((line) => make('p', { className: 'changed' }, line))))
          : [make('p', { className: 'weak' }, '아직 고친 적이 없습니다.')]));
    } catch (error) {
      if (now === turn) app.fail(error);
    }
  }

  app.on('case', read);
  app.on('look', read);
  read();
}
