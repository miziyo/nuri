// 스케치를 실제 브라우저에서 마우스로 그려 부품을 만든다. OpenCASCADE (NURI_CAD_PYTHON)와 Playwright가 있는 곳에서 손으로 돌린다.
// 사용: node packages/NuriScreen/test/browser/sketch_check.js [화면 사진을 둘 폴더]

const { spawn } = require('node:child_process');
const fs = require('node:fs');
const os = require('node:os');
const path = require('node:path');
const assert = require('node:assert/strict');
const { chromium, devices } = require('playwright');

const root = path.resolve(__dirname, '../../../..');
const pictures = process.argv[2];
const project = fs.mkdtempSync(path.join(os.tmpdir(), 'nuri-sketch-'));

// 가로 60, 세로 40, 높이 20인 상자
const BLOCK = `
[parameters]
length = "60 mm"
width = "40 mm"
height = "20 mm"

[[feature]]
id = "body"
type = "extrude"
plane = "xy"
rectangle = { corner = [0, 0], size = ["length", "width"] }
distance = "height"
`;

async function start() {
  const server = spawn('julia', ['--startup-file=no', `--project=${root}`, path.join(root, 'bin/nuri.jl'), 'gui', project, '--port', '8762', '--no-browser'], { stdio: ['ignore', 'pipe', 'inherit'] });
  const address = await new Promise((found, failed) => {
    let text = '';
    server.stdout.on('data', (part) => { text += part; const line = text.match(/http:\S+/); if (line) found(line[0]); });
    server.on('exit', () => failed(new Error('서버가 켜지지 않았습니다')));
  });
  return { server, address };
}

async function main() {
  if (!process.env.NURI_CAD_PYTHON) throw new Error('NURI_CAD_PYTHON이 없습니다 (docs/cad.md)');
  fs.copyFileSync(path.join(root, 'examples/cad/rocker.toml'), path.join(project, 'rocker.toml'));
  const { server, address } = await start();
  const browser = await chromium.launch();
  const problems = [];
  const open = async (settings, query = '') => {
    const page = await browser.newPage(settings);
    page.on('console', (message) => message.type() === 'error' && problems.push(message.text()));
    page.on('pageerror', (error) => problems.push(error.stack));
    await page.goto(address + query);
    await page.waitForFunction(() => window.nuri?.look);
    return page;
  };
  const picture = async (page, name) => pictures && page.screenshot({ path: path.join(pictures, `${name}.png`) });
  const step = async (name, work) => { await work(); console.log('통과:', name); };
  try {
    const page = await open({ viewport: { width: 1440, height: 900 }, deviceScaleFactor: 2 });
    const panel = (name) => page.locator(`#panel-${name}`), sketch = page.locator('.sketch');
    const volume = (expected) => page.waitForFunction((value) => {
      const { model, shape } = window.nuri;
      return !model.building && model.built && Math.abs(model.built.volume_mm3 / value - 1) < 1e-6 && shape.shapes[0]?.faces.length === model.built.face_count;
    }, expected, { timeout: 60000 }).catch(async () => { throw new Error(`부피 ${expected}가 되지 않았습니다: ${await page.evaluate(() => JSON.stringify([window.nuri.model.built?.volume_mm3, window.nuri.model.problem]))}`); });
    // 고침이 모두 끝날 때까지 기다린다.
    const settled = async (where = page) => { await where.evaluate(async () => { let work; do { work = window.nuri.sketch.work; await work; } while (work !== window.nuri.sketch.work); window.nuri.view.draw(); }); };
    const state = async () => { await settled(); return page.evaluate(() => { const { table, seen, answer, warning } = window.nuri.sketch; return { table, points: seen.points, radii: seen.radii, freedom: answer.freedom, outline: answer.outline, warning }; }); };
    // 스케치의 자리 (mm)가 브라우저 창의 어디인지
    const spot = (point, where = page) => where.evaluate((place) => { const { sketch: editor, view } = window.nuri; view.draw(); const box = view.container.getBoundingClientRect(), [x, y] = editor.pixel(place); return { x: box.left + x, y: box.top + y }; }, point);
    const click = async (...points) => { for (const point of points) { const { x, y } = await spot(point); await page.mouse.click(x, y); await settled(); } };
    const drag = async (from, to) => { const [a, b] = [await spot(from), await spot(to)]; await page.mouse.move(a.x, a.y); await page.mouse.down(); await page.mouse.move((a.x + b.x) / 2, (a.y + b.y) / 2, { steps: 4 }); await page.mouse.move(b.x, b.y, { steps: 4 }); await page.waitForTimeout(150); await page.mouse.up(); await settled(); };
    const tool = (name) => sketch.getByRole('button', { name, exact: true }).click();
    const rule = async (name) => { await sketch.locator('.rule').getByText(name, { exact: true }).click(); await settled(); };
    const size = async (name, value) => { await rule(name); const input = sketch.getByLabel(`${name} 값`); await input.fill(value); await input.press('Enter'); await settled(); };
    const finish = async (scope = sketch) => { await scope.getByRole('button', { name: '그리기 끝' }).click(); await page.waitForFunction(() => !window.nuri.sketch.isOpen); };
    const near = (value, expected, room = 1e-5) => value.forEach((entry, axis) => assert.ok(Math.abs(entry - expected[axis]) < room, `${value}가 ${expected}가 아닙니다`));
    const pickFace = (name) => page.evaluate((wanted) => window.nuri.select(window.nuri.shape.shapes[0].faces.filter((face) => face.name === wanted).map((face) => ({ shape: 0, number: face.number }))), name);

    await step('새 모델의 첫 작업을 스케치로 바꾸고, 선을 이어 그린다', async () => {
      await panel('files').getByLabel('새 파일의 이름').fill('plate');
      await panel('files').getByRole('button', { name: '새 CAD 모델' }).click();
      await panel('model').getByText('빈 모델입니다.').waitFor();
      fs.appendFileSync(path.join(project, 'plate.toml'), BLOCK);
      await volume(60 * 40 * 20);
      await panel('model').locator('[data-feature="body"]').click();
      await panel('feature').getByLabel('윤곽', { exact: true }).selectOption('sketch');
      await panel('feature').getByRole('button', { name: '스케치 그리기' }).click();
      await page.waitForFunction(() => window.nuri.sketch.isOpen);
      await settled();
      await click([0, 0], [50, 0], [50, 30], [10, 40], [0, 0]);
      const { table, freedom, outline } = await state();
      assert.equal(table.edges.length, 4);
      assert.deepEqual(table.rules, [{ rule: 'fixed', of: ['p1'] }, { rule: 'horizontal', of: ['line1'] }, { rule: 'vertical', of: ['line2'] }]);
      assert.equal(freedom, 4);
      assert.equal(outline.ok, true);
    });
    await step('조건과 치수를 붙이면 자리가 따라 바뀐다', async () => {
      await tool('고르기');
      await click([30, 35]);
      await rule('수평');
      await click([5, 20]);
      await rule('수직');
      const place = async (name) => (await state()).points[name];
      const [, top] = await place('p3');
      await click([25, 0]);
      await size('길이', 'length');
      await click([0, top / 2]);
      await size('길이', '35');
      const { freedom, points, table } = await state();
      assert.equal(freedom, 0);
      near(points.p3, [60, 35]);
      assert.equal(table.rules.at(-1).value, '35 mm');
      assert.match(await sketch.getByRole('status').innerText(), /모두 정해졌습니다 · 닫힌 윤곽/);
      await picture(page, 'rules');
    });
    await step('맞지 않는 치수는 넣지 않고 알린다', async () => {
      await click([60, 17]);
      await rule('길이');
      const input = sketch.getByLabel('길이 값');
      await input.fill('20');
      await input.press('Enter');
      const { table, warning, points } = await state();
      assert.match(warning, /길이 20은\(는\) 넣을 수 없습니다/);
      near(points.p3, [60, 35]);
      assert.equal(table.rules.length, 8);
      assert.match(await sketch.getByRole('status').innerText(), /없어도 되는 조건: 길이 \(line2\)/);
      await sketch.getByRole('button', { name: '스케치 되돌리기' }).click();
      assert.equal((await state()).table.rules.length, 7);
    });
    await step('원을 그리고 끌어 옮기고, 지름과 자리를 적는다', async () => {
      await tool('원');
      await click([20, 15], [25, 15]);
      await tool('고르기');
      await drag([20, 15], [30, 20]);
      let now = await state();
      near(now.points.p5, [30, 20], 1e-3);
      near(now.points.p3, [60, 35]);
      assert.equal(now.outline.hole_count, 1);
      await drag([30, 20 + now.radii.circle1], [30, 28]);
      now = await state();
      assert.ok(now.radii.circle1 > 7 && now.radii.circle1 < 9, `반지름 ${now.radii.circle1}`);
      await click([30, 20 + now.radii.circle1]);
      await size('지름', '10 mm');
      await click([30, 20]);
      await size('가로 자리', 'length / 2');
      await click([30, 20]);
      await size('세로 자리', '15');
      now = await state();
      assert.equal(now.freedom, 0);
      near(now.points.p5, [30, 15]);
      await picture(page, 'sketch');
    });
    await step('"그리기 끝"을 누르면 적용되고 형상이 만들어진다', async () => {
      await finish();
      await volume((60 * 35 - Math.PI * 25) * 20);
      assert.match(fs.readFileSync(path.join(project, 'plate.toml'), 'utf8'), /value = "length \/ 2"/);
      await panel('model').getByLabel('치수 length', { exact: true }).fill('80 mm');
      await page.keyboard.press('Enter');
      await volume((80 * 35 - Math.PI * 25) * 20);
      await picture(page, 'plate');
    });
    await step('다시 열어 고치지 않고 끝내도 형상과 적은 식이 그대로다', async () => {
      const before = await page.evaluate(() => JSON.stringify(window.nuri.model.features[0].sketch.rules));
      await panel('feature').getByRole('button', { name: '스케치 그리기' }).click();
      await page.waitForFunction(() => window.nuri.sketch.isOpen && Object.keys(window.nuri.sketch.seen.points).length);
      await finish();
      await volume((80 * 35 - Math.PI * 25) * 20);
      assert.equal(await page.evaluate(() => JSON.stringify(window.nuri.model.features[0].sketch.rules)), before);
    });
    await step('옆면 위에 원호가 있는 스케치를 그려 파낸다', async () => {
      await pickFace('body.side.line1'); // y = 0, 앞에서 본다.
      await panel('model').getByRole('button', { name: '파내기' }).click();
      await panel('feature').getByLabel('윤곽', { exact: true }).selectOption('sketch');
      await panel('feature').getByRole('button', { name: '스케치 그리기' }).click();
      await page.waitForFunction(() => window.nuri.sketch.isOpen);
      await settled();
      assert.equal(await page.evaluate(() => window.nuri.sketch.frame.look.back[1]) < -0.999, true);
      await click([60, 5], [70, 5]);
      await tool('원호');
      await click([60, 5], [65, 9]);
      const { table, outline } = await state();
      assert.deepEqual(table.edges.map((edge) => [edge.id, edge.from, edge.to]), [['line1', 'p1', 'p2'], ['arc1', 'p2', 'p1']]);
      assert.equal(outline.ok, true);
      await tool('고르기');
      await click([65, 9]);
      await size('반지름', '10 mm');
      const { points } = await state();
      await click([(points.p1[0] + points.p2[0]) / 2, (points.p1[1] + points.p2[1]) / 2]);
      await size('길이', '20 mm');
      await picture(page, 'arc');
      await finish();
      await volume((80 * 35 - Math.PI * 25) * 20 - Math.PI * 50 * 35);
    });
    await step('사각형을 그리고, 선을 지우고, 점을 합쳐 다시 닫는다', async () => {
      await pickFace('body.end');
      await panel('model').getByRole('button', { name: '살 더하기' }).click();
      await panel('feature').getByLabel('윤곽', { exact: true }).selectOption('sketch');
      await panel('feature').locator('[data-key="distance"] input').first().fill('5 mm');
      await panel('feature').getByRole('button', { name: '스케치 그리기' }).click();
      await page.waitForFunction(() => window.nuri.sketch.isOpen);
      await settled();
      await tool('사각형');
      await click([5, 5], [25, 25]);
      assert.equal((await state()).freedom, 4);
      await tool('고르기');
      await click([25, 15]);
      await page.keyboard.press('Delete');
      let now = await state();
      assert.deepEqual([now.table.edges.length, now.outline.ok, Object.keys(now.points).length], [3, false, 4]);
      await tool('선');
      await click([25, 5], [30, 15]);
      await page.keyboard.press('Escape');
      await page.keyboard.press('Escape');
      await drag([30, 15], [25, 25]);
      now = await state();
      assert.deepEqual([now.table.edges.length, now.outline.ok, Object.keys(now.points).length], [4, true, 4]);
      await page.keyboard.press('Control+z');
      assert.equal((await state()).outline.ok, false);
    });
    await step('그리는 동안 다른 작업을 고르면 닫히고, 그린 것을 되살릴 수 있다', async () => {
      await panel('model').locator('[data-feature="body"]').click();
      assert.equal(await page.evaluate(() => window.nuri.sketch.isOpen), false);
      await page.getByRole('button', { name: '그린 것 되살리기' }).click();
      await panel('feature').getByText('변 4개').waitFor();
      await panel('feature').getByRole('button', { name: '스케치 그리기' }).click();
      await page.waitForFunction(() => window.nuri.sketch.isOpen && Object.keys(window.nuri.sketch.seen.points).length === 5);
      await sketch.getByRole('button', { name: '그리기 취소' }).click();
      assert.equal(await page.evaluate(() => window.nuri.sketch.isOpen), false);
      await panel('feature').getByText('변 4개').waitFor();
    });
    await step('그리는 동안 윤곽의 종류를 바꾸면 닫히고, 돌아오면 그린 것이 남아 있다', async () => {
      await panel('feature').getByRole('button', { name: '스케치 그리기' }).click();
      await page.waitForFunction(() => window.nuri.sketch.isOpen && Object.keys(window.nuri.sketch.seen.points).length === 5);
      await tool('원');
      await click([14, 14], [18, 14]);
      await panel('feature').getByLabel('윤곽', { exact: true }).selectOption('rectangle');
      assert.equal(await page.evaluate(() => window.nuri.sketch.isOpen), false);
      await panel('feature').getByLabel('윤곽', { exact: true }).selectOption('sketch');
      await panel('feature').getByText('변 5개').waitFor();
    });
    await step('되돌리기의 답이 늦게 오면 다른 스케치를 바꾸지 않는다', async () => {
      await panel('feature').getByRole('button', { name: '스케치 그리기' }).click();
      await page.waitForFunction(() => window.nuri.sketch.isOpen && Object.keys(window.nuri.sketch.seen.points).length === 6);
      await tool('원');
      await click([50, 20], [56, 20]);
      let release;
      const held = new Promise((go) => { release = go; });
      const asked = page.waitForRequest('**/api/sketch_solve');
      let count = 0; // 되돌리기의 첫 물음만 붙잡는다.
      await page.route('**/api/sketch_solve', async (route) => {
        count += 1;
        if (count === 1) await held;
        await route.continue();
      });
      await tool('선');
      await sketch.getByRole('button', { name: '스케치 되돌리기' }).click({ force: true });
      await asked;
      await panel('model').locator('[data-feature="body"]').click();
      await page.waitForFunction(() => document.querySelector('#panel-feature [aria-label="작업의 이름"]')?.value === 'body');
      await panel('feature').getByRole('button', { name: '스케치 그리기' }).click();
      await page.waitForFunction(() => window.nuri.sketch.isOpen && window.nuri.sketch.table.circles.length === 1);
      release();
      await page.waitForTimeout(500);
      assert.deepEqual(Object.keys((await state()).table.points).length, 5);
      await page.unroute('**/api/sketch_solve');
      await sketch.getByRole('button', { name: '그리기 취소' }).click();
    });
    await step('조건이 많은 스케치의 점을 끌어도 치수가 지켜진다', async () => {
      await panel('files').getByRole('button', { name: '새로 읽기' }).click();
      await panel('files').locator('[data-path="rocker.toml"]').click();
      await page.waitForFunction(() => window.nuri.model.path === 'rocker.toml' && window.nuri.model.built && !window.nuri.model.building);
      await panel('model').locator('[data-feature="arm"]').click();
      await panel('feature').getByRole('button', { name: '스케치 그리기' }).click();
      await page.waitForFunction(() => window.nuri.sketch.isOpen && Object.keys(window.nuri.sketch.seen.points).length);
      await settled();
      await picture(page, 'rocker');
      const before = await state();
      await drag(before.points.right, [40, 20]);
      assert.deepEqual((await state()).points, before.points);
      assert.match((await state()).warning, /다 정해져 있습니다/);
      // 거리와 수평을 지우면 끌 수 있고, 두 원은 접한 채로 따라온다.
      await page.evaluate(() => window.nuri.sketch.change((table) => { table.rules = table.rules.filter((entry) => !['distance', 'horizontal'].includes(entry.rule)); }));
      await drag([60, 0], [40, 30]);
      const { points, freedom, outline } = await state();
      near(points.right, [40, 30], 1e-3);
      assert.deepEqual([freedom, outline.hole_count], [2, 2]);
      await picture(page, 'dragged');
      await sketch.getByRole('button', { name: '그리기 취소' }).click();
    });
    await step('떨어진 윤곽 셋을 한 스케치에 그려 함께 민다', async () => {
      await panel('files').getByLabel('새 파일의 이름').fill('spots');
      await panel('files').getByRole('button', { name: '새 CAD 모델' }).click();
      await panel('model').getByText('빈 모델입니다.').waitFor();
      fs.appendFileSync(path.join(project, 'spots.toml'), BLOCK);
      await volume(60 * 40 * 20);
      await panel('model').locator('[data-feature="body"]').click();
      await panel('feature').getByLabel('윤곽', { exact: true }).selectOption('sketch');
      await panel('feature').getByRole('button', { name: '스케치 그리기' }).click();
      await page.waitForFunction(() => window.nuri.sketch.isOpen);
      await settled();
      await tool('원');
      await click([10, 10], [18, 10], [10, 10], [13, 10], [40, 10], [45, 10], [25, 30], [29, 30]);
      const { radii, outline } = await state();
      assert.deepEqual([outline.ok, outline.outline_count, outline.hole_count], [true, 3, 1]);
      assert.match(await sketch.getByRole('status').innerText(), /닫힌 윤곽 3개, 구멍 1개/);
      await picture(page, 'spots');
      await finish();
      const [ring, bore, ...posts] = Object.values(radii).sort((a, b) => b - a).map((radius) => Math.PI * radius ** 2 * 20);
      assert.equal(posts.length, 2);
      // 넓은 것부터: 8, 5, 4, 3 mm. 구멍은 가장 작은 원이다.
      await volume(ring + bore + posts[0] - posts[1]);
      await picture(page, 'spots-built');
    });
    await step('휴대폰에서 손가락으로 그린다', async () => {
      const phone = await open(devices['iPhone 13'], '?file=plate.toml');
      await phone.waitForFunction(() => window.nuri.model.features.length && window.nuri.shape?.shapes.length);
      await phone.locator('#panel-model [data-feature="body"]').tap();
      await phone.locator('#panel-feature').getByRole('button', { name: '스케치 그리기' }).tap();
      await phone.waitForFunction(() => window.nuri.sketch.isOpen && Object.keys(window.nuri.sketch.seen.points).length);
      const count = await phone.evaluate(() => window.nuri.sketch.table.circles.length);
      await phone.locator('.sketch').getByRole('button', { name: '원', exact: true }).tap();
      for (const point of [[65, 20], [75, 20]]) { const { x, y } = await spot(point, phone); await phone.touchscreen.tap(x, y); await settled(phone); }
      assert.equal(await phone.evaluate(() => window.nuri.sketch.table.circles.length), count + 1);
      assert.equal(await phone.evaluate(() => document.documentElement.scrollWidth <= innerWidth), true);
      await picture(phone, 'phone');
    });
    // 넣을 수 없는 치수와 풀 수 없는 자리에서만 서버가 400을 답한다.
    assert.deepEqual(problems.filter((text) => !text.includes('400 (Bad Request)')), []);
  } catch (error) {
    if (problems.length) console.error(problems);
    if (pictures) for (const [index, page] of browser.contexts().flatMap((context) => context.pages()).entries()) await page.screenshot({ path: path.join(pictures, `failure${index}.png`) });
    throw error;
  } finally {
    await browser.close();
    server.removeAllListeners('exit');
    server.kill('SIGKILL');
    fs.rmSync(project, { recursive: true, force: true });
  }
}

main().then(() => console.log('스케치 화면 시험을 모두 통과했습니다.'), (error) => { console.error(error); process.exitCode = 1; });
