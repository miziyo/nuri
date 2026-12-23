// 다른 CAD의 튜토리얼 부품 (Too Tall Toby의 C Clamp Base, 정답 96.13 g)을 화면에서 마우스로 만들어 질량을 비교한다.
// 두 스케치를 잇는 작업도 화면에서 해 본다.
// OpenCASCADE (NURI_CAD_PYTHON)와 Playwright가 있는 곳에서 손으로 돌린다.
// 사용: node packages/NuriScreen/test/browser/tutorial_check.js [화면 사진을 둘 폴더]

const { spawn } = require('node:child_process');
const fs = require('node:fs');
const os = require('node:os');
const path = require('node:path');
const assert = require('node:assert/strict');
const { chromium } = require('playwright');

const root = path.resolve(__dirname, '../../../..');
const pictures = process.argv[2];
const project = fs.mkdtempSync(path.join(os.tmpdir(), 'nuri-tutorial-'));

async function start() {
  const server = spawn('julia', ['--startup-file=no', `--project=${root}`, path.join(root, 'bin/nuri.jl'), 'gui', project, '--port', process.env.NURI_TEST_PORT ?? '8768', '--no-browser'], { stdio: ['ignore', 'pipe', 'inherit'] });
  const address = await new Promise((found, failed) => {
    let text = '';
    server.stdout.on('data', (part) => {
      text += part;
      const line = text.match(/http:\S+/);
      if (line) found(line[0]);
    });
    server.on('exit', () => failed(new Error('서버가 켜지지 않았습니다')));
  });
  return { server, address };
}

async function main() {
  if (!process.env.NURI_CAD_PYTHON) throw new Error('NURI_CAD_PYTHON이 없습니다 (docs/cad.md)');
  const { server, address } = await start();
  const browser = await chromium.launch();
  const problems = [];
  try {
    const page = await browser.newPage({ viewport: { width: 1440, height: 900 }, deviceScaleFactor: 2 });
    page.on('console', (message) => message.type() === 'error' && problems.push(message.text()));
    page.on('pageerror', (error) => problems.push(error.stack));
    page.setDefaultTimeout(30000);
    await page.goto(address);
    await page.waitForFunction(() => window.nuri?.look);

    const panel = (name) => page.locator(`#panel-${name}`);
    const sketch = page.locator('.sketch');
    const guide = page.locator('.guide-bar');
    const model = panel('model');
    const history = model.locator('.list');
    const picture = async (name) => pictures && page.screenshot({ path: path.join(pictures, `${name}.png`) });
    const step = async (name, work) => {
      await work();
      console.log('통과:', name);
    };
    const volume = (expected) => page.waitForFunction((value) => {
      const { model: now, shape } = window.nuri;
      return !now.building && !now.problem && now.built && Math.abs(now.built.volume_mm3 / value - 1) < 1e-6 && shape.shapes[0]?.faces.length === now.built.face_count;
    }, expected, { timeout: 60000 }).catch(async () => {
      throw new Error(`부피 ${expected}가 되지 않았습니다: ${await page.evaluate(() => JSON.stringify([window.nuri.model.built?.volume_mm3, window.nuri.model.problem]))}`);
    });
    const settled = () => page.evaluate(async () => {
      let work;
      do {
        work = window.nuri.sketch.work;
        await work;
      } while (work !== window.nuri.sketch.work);
      window.nuri.view.draw();
    });
    // 스케치의 자리 (mm)를 누른다.
    const click = async (...points) => {
      for (const point of points) {
        const at = await page.evaluate((place) => {
          const { sketch: editor, view } = window.nuri;
          view.draw();
          const box = view.container.getBoundingClientRect();
          const [x, y] = editor.pixel(place);
          return { x: box.left + x, y: box.top + y };
        }, point);
        await page.mouse.click(at.x, at.y);
        await settled();
      }
    };
    const drawing = () => page.waitForFunction(() => window.nuri.sketch.isOpen).then(settled);
    const finish = async () => {
      await sketch.getByRole('button', { name: '그리기 끝' }).click();
      await page.waitForFunction(() => !window.nuri.sketch.isOpen && window.nuri.model.feature && !window.nuri.model.feature.isNew);
    };
    const size = async (value) => {
      await sketch.locator('.rule').getByText('길이', { exact: true }).click();
      const input = sketch.getByLabel('길이 값');
      await input.fill(value);
      await input.press('Enter');
      await settled();
    };
    const field = (key) => panel('feature').locator(`[data-key="${key}"]`);
    const ids = () => page.evaluate(() => window.nuri.model.features.map((feature) => feature.id));
    const press = (name) => model.getByRole('button', { name, exact: true }).click();
    // 선의 가운데를 눌러 고르고 길이를 적는다. 선의 자리는 앞의 치수에 따라 바뀌므로 지금의 자리를 읽는다.
    const middle = (line) => page.evaluate((id) => {
      const { table, seen } = window.nuri.sketch;
      const edge = table.edges.find((entry) => entry.id === id);
      const [from, to] = [seen.points[edge.from], seen.points[edge.to]];
      return [(from[0] + to[0]) / 2, (from[1] + to[1]) / 2];
    }, line);
    const sizeOf = async (line, value) => {
      await page.evaluate(() => window.nuri.sketch.fit());
      await click(await middle(line));
      await size(value);
    };
    const tool = (name) => sketch.getByRole('button', { name, exact: true }).click();
    const newModel = async (name) => {
      await panel('files').getByLabel('새 파일의 이름').fill(name);
      await panel('files').getByRole('button', { name: '새 CAD 모델' }).click();
      await guide.getByText('먼저 스케치를 그릴 평면을 누르십시오.').waitFor();
    };
    const pick = (...names) => page.evaluate((wanted) => {
      const faces = window.nuri.shape.shapes[0].faces.filter((face) => wanted.includes(face.name));
      window.nuri.select(faces.map((face) => ({ shape: 0, number: face.number })));
    }, names);
    const saveFeature = async () => {
      const before = (await ids()).length;
      await page.evaluate(() => { window.shapeBefore = window.nuri.shape; });
      await panel('feature').getByRole('button', { name: '작업 더하기' }).click();
      await page.waitForFunction((count) => window.nuri.model.features.length === count + 1, before);
      await page.waitForFunction(() => !window.nuri.model.building && (window.nuri.model.built || window.nuri.model.problem));
      const problem = await page.evaluate(() => window.nuri.model.problem);
      assert.ok(!problem, JSON.stringify(problem));
      // 만들기가 끝난 뒤에 형상을 따로 읽는다. 앞의 형상에서 면을 고르지 않게 새 형상을 기다린다.
      await page.waitForFunction(() => {
        const { model: now, shape } = window.nuri;
        return shape !== window.shapeBefore && shape.shapes[0]?.faces.length === now.built.face_count;
      });
    };

    await step('C 클램프: 앞 평면에 ㄷ자 윤곽을 대충 그리고 치수 여섯 개를 적는다', async () => {
      await newModel('clamp');
      await guide.getByRole('button', { name: '앞 평면 (xz)' }).click();
      await drawing();
      await tool('선');
      await click([0, 0], [60, 0], [60, 30], [45, 30], [45, 15], [15, 15], [15, 30], [0, 30], [0, 0]);
      await tool('고르기');
      const lengths = { line1: '95', line2: '34', line8: '34', line3: '18', line7: '14', line4: '18' };
      for (const [line, value] of Object.entries(lengths)) await sizeOf(line, value);
      const answer = await page.evaluate(() => window.nuri.sketch.answer);
      assert.equal(answer.freedom, 0);
      await page.evaluate(() => window.nuri.sketch.fit());
      await picture('clamp-1-sketch');
      await finish();
    });
    await step('양쪽으로 16 mm 돌출하고 네 모서리를 둥글린다', async () => {
      await guide.getByRole('button', { name: /돌출/ }).click();
      await field('distance').locator('input').first().fill('16 mm');
      await field('direction').locator('select').selectOption('both');
      await saveFeature();
      await volume((95 * 34 - 63 * 18) * 16);
      for (const [radius, pairs] of [['18 mm', [['line1', 'line8'], ['line1', 'line2']]], ['7 mm', [['line5', 'line6'], ['line4', 'line5']]]]) {
        await pick(...pairs[0].map((line) => `extrude1.side.${line}`));
        await model.getByRole('button', { name: '사이 모서리 둥글기' }).click();
        await pick(...pairs[1].map((line) => `extrude1.side.${line}`));
        await field('between').getByRole('button', { name: '고른 두 면 더하기' }).click();
        await field('radius').locator('input').fill(radius);
        await saveFeature();
      }
      await picture('clamp-2-rounded');
    });
    await step('팔의 안쪽 면과 끝 면에 원을 그려 두 축을 만든다', async () => {
      for (const [face, distance] of [['extrude1.side.line6', '23 mm'], ['extrude1.side.line2', '18 mm']]) {
        await pick(face);
        await model.getByRole('button', { name: '이 면에 스케치' }).click();
        await drawing();
        await tool('원');
        await click([0, 34], [8, 34]);
        const { center, radius } = await page.evaluate(() => {
          const { table, seen } = window.nuri.sketch;
          const [circle] = table.circles;
          return { center: seen.points[circle.center], radius: seen.radii[circle.id] };
        });
        assert.deepEqual([...center, radius].map((value) => Math.round(value * 1e6) / 1e6), [0, 34, 8]);
        await finish();
        await guide.getByRole('button', { name: /돌출/ }).click();
        await field('distance').locator('input').first().fill(distance);
        await field('direction').locator('select').selectOption('inward');
        await saveFeature();
      }
      await picture('clamp-3-round-ends');
    });
    await step('접시머리 구멍 하나로 두 팔을 뚫으면 질량이 정답과 같다', async () => {
      await pick('extrude2.end');
      await model.getByRole('button', { name: '구멍', exact: true }).click();
      const center = await field('at').locator('input').evaluateAll((inputs) => inputs.map((input) => Number.parseFloat(input.value)));
      assert.deepEqual(center, [0, 34]);
      await field('diameter').locator('input').fill('5.5 mm');
      await field('countersink').locator('input').fill('11.2 mm');
      await saveFeature();
      const mass = await page.evaluate(() => window.nuri.model.built.volume_mm3 * 2.7e-3);
      console.log(`  질량 ${mass.toFixed(3)} g (정답 96.13 g)`);
      assert.ok(Math.abs(mass - 96.13) < 0.01);
      await picture('clamp-4-done');
    });
    await step('두 평면에 그린 사각형을 이어 각뿔대를 만든다', async () => {
      await newModel('funnel');
      await guide.getByRole('button', { name: '바닥 평면 (xy)' }).click();
      await drawing();
      await tool('사각형');
      await click([0, 0], [40, 30]);
      await finish();
      await press('스케치');
      await guide.getByRole('button', { name: '바닥 평면 (xy)' }).click();
      await drawing();
      await tool('사각형');
      await click([10, 10], [30, 20]);
      await finish();
      await field('offset').locator('input').fill('20 mm');
      await panel('feature').getByRole('button', { name: '적용' }).click();
      await page.waitForFunction(() => window.nuri.model.features[1].offset === '20 mm');
      await model.getByLabel('더할 작업').selectOption('loft');
      await model.getByRole('button', { name: '작업 더하기' }).click();
      const chosen = await field('profiles').locator('select').evaluateAll((lists) => lists.map((list) => list.value));
      assert.deepEqual(chosen, ['sketch1', 'sketch2']);
      await saveFeature();
      // 각기둥꼴 공식: V = h (A1 + 4 Am + A2) / 6
      await volume(20 * (40 * 30 + 4 * 30 * 20 + 20 * 10) / 6);
      await picture('funnel');
    });
    assert.deepEqual(problems, []);
  } catch (error) {
    if (problems.length) console.error(problems);
    if (pictures) await browser.contexts()[0]?.pages()[0]?.screenshot({ path: path.join(pictures, 'failed.png') });
    throw error;
  } finally {
    await browser.close();
    server.removeAllListeners('exit');
    server.kill('SIGKILL');
    fs.rmSync(project, { recursive: true, force: true });
  }
}

main().then(() => console.log('튜토리얼 시험을 모두 통과했습니다.'), (error) => {
  console.error(error);
  process.exitCode = 1;
});
