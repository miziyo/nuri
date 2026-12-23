// 서버의 조작을 부른다. 에이전트가 명령줄과 MCP로 부르는 것과 같은 조작이다.

export class OperationError extends Error {
  constructor({ code, message, where, hint }) {
    super(message);
    Object.assign(this, { code, where, hint });
  }
}

export async function call(name, input = {}) {
  let reply;
  try {
    reply = await fetch(`/api/${name}`, { method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify(input) });
  } catch {
    throw new OperationError({ code: 'offline', message: 'Nuri가 꺼졌습니다. 다시 켜면 이어집니다.' });
  }
  const type = reply.headers.get('Content-Type') || '';
  const value = type.startsWith('application/json') ? await reply.json() : { error: { code: 'internal', message: await reply.text() } };
  if (!reply.ok) throw new OperationError(value.error);
  return value;
}

// 파일이 바뀔 때마다 changed(바뀐 경로들)를 부른다. 돌려준 함수를 부르면 멈춘다.
export function watch(paths, changed) {
  let running = true;
  (async () => {
    let token, marks;
    while (running) {
      try {
        const seen = await call('file_watch', token ? { paths, token, wait_s: 25 } : { paths });
        if (!running) return;
        const now = new Map(seen.files.map((file) => [file.path, file.mark]));
        const different = marks ? paths.filter((path) => marks.get(path) !== now.get(path)) : [];
        token = seen.token;
        marks = now;
        if (different.length) await changed(different);
      } catch {
        await new Promise((done) => setTimeout(done, 2000));
      }
    }
  })();
  return () => { running = false; };
}
