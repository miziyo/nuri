// CAD 화면을 실제 브라우저로 열어 부품을 만들고 고쳐 본다. OpenCASCADE (NURI_CAD_PYTHON)와 Playwright가 있는 곳에서 손으로 돌린다.
// 사용: node packages/NuriScreen/test/browser/model_check.js [화면 사진을 둘 폴더]

const { spawn } = require('node:child_process');
const fs = require('node:fs');
const os = require('node:os');
const path = require('node:path');
const assert = require('node:assert/strict');
const { chromium, devices } = require('playwright');

const root = path.resolve(__dirname, '../../../..');
const pictures = process.argv[2];
const project = fs.mkdtempSync(path.join(os.tmpdir(), 'nuri-model-'));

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
  const server = spawn('julia', ['--startup-file=no', `--project=${root}`, path.join(root, 'bin/nuri.jl'), 'gui', project, '--port', '8760', '--no-browser'], { stdio: ['ignore', 'pipe', 'inherit'] });
  const address = await new Promise((found, failed) => {
    let text = '';
    server.stdout.on('data', (part) => { text += part; const line = text.match(/http:\S+/); if (line) found(line[0]); });
    server.on('exit', () => failed(new Error('서버가 켜지지 않았습니다')));
  });
  return { server, address };
}

async function main() {
  if (!process.env.NURI_CAD_PYTHON) throw new Error('NURI_CAD_PYTHON이 없습니다 (docs/cad.md)');
  for (const name of ['bracket', 'pulley', 'housing']) fs.copyFileSync(path.join(root, 'examples/cad', `${name}.toml`), path.join(project, `${name}.toml`));
  const { server, address } = await start();
  const browser = await chromium.launch();
  const problems = [];
  let failures = 0;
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
    const panel = (name) => page.locator(`#panel-${name}`);
    // 부피가 이 값 (mm³)이 되고 3D도 새 형상을 보일 때까지 기다린다.
    const volume = (expected) => page.waitForFunction((value) => {
      const { model, shape } = window.nuri;
      return !model.building && model.built && Math.abs(model.built.volume_mm3 / value - 1) < 1e-9 && shape.shapes[0]?.faces.length === model.built.face_count;
    }, expected, { timeout: 60000 }).catch(async () => { throw new Error(`부피 ${expected}가 되지 않았습니다: ${await page.evaluate(() => JSON.stringify([window.nuri.model.built?.volume_mm3, window.nuri.model.problem]))}`); });
    const pickFaces = (...names) => page.evaluate((wanted) => window.nuri.select(window.nuri.shape.shapes[0].faces.filter((face) => wanted.includes(face.name)).map((face) => ({ shape: 0, number: face.number }))), names);
    const field = (key) => panel('feature').locator(`[data-key="${key}"]`);
    const saved = () => page.waitForFunction(() => window.nuri.model.feature && !window.nuri.model.feature.isNew && !window.nuri.model.building);

    await step('모델을 열지 않으면 CAD 패널이 보이지 않는다', async () => {
      assert.equal(await panel('model').isVisible(), false);
      assert.equal(await panel('feature').isVisible(), false);
    });
    await step('새 CAD 모델은 비어 있고, 작업이 생기면 형상이 보인다', async () => {
      await panel('files').getByLabel('새 파일의 이름').fill('block');
      await panel('files').getByRole('button', { name: '새 CAD 모델' }).click();
      await panel('model').getByText('빈 모델입니다.').waitFor();
      assert.equal(await page.evaluate(() => window.nuri.shape.shapes.length), 0);
      fs.appendFileSync(path.join(project, 'block.toml'), BLOCK);
      await volume(60 * 40 * 20);
      assert.equal(await panel('model').isVisible(), true);
      // 부품이 화면에 알맞은 크기로 보인다.
      const [shown, fitted] = await page.evaluate(() => { const { view } = window.nuri, place = () => { view.draw(); return view.project([0.06, 0.04, 0.02]); }, before = place(); view.fit(); return [before, place()]; });
      assert.ok(Math.hypot(shown[0] - fitted[0], shown[1] - fitted[1]) < 1, `보인 자리 ${shown}, 맞춘 자리 ${fitted}`);
    });
    await step('치수를 바꾸면 형상이 다시 그려진다', async () => {
      await panel('model').getByLabel('치수 height', { exact: true }).fill('30 mm');
      await page.keyboard.press('Enter');
      await volume(60 * 40 * 30);
    });
    await step('3D에서 면을 눌러 구멍을 뚫는다', async () => {
      const spot = await page.evaluate(() => {
        const { view, shape } = window.nuri, face = shape.shapes[0].faces.find((entry) => entry.name === 'body.end');
        view.draw();
        const box = view.container.getBoundingClientRect(), [x, y] = view.project(face.center_m);
        return { x: box.left + x, y: box.top + y };
      });
      await page.mouse.click(spot.x, spot.y);
      await panel('model').getByRole('button', { name: '구멍', exact: true }).click();
      assert.equal(await field('face').locator('input').inputValue(), 'body.end');
      assert.equal(await field('at').locator('input').first().inputValue(), '30 mm');
      await field('diameter').locator('input').fill('10 mm');
      await field('depth').getByLabel('깊이 끝까지').check();
      await picture(page, 'hole');
      await panel('feature').getByRole('button', { name: '작업 더하기' }).click();
      await volume(60 * 40 * 30 - Math.PI * 25 * 30);
      assert.match(fs.readFileSync(path.join(project, 'block.toml'), 'utf8'), /id = "hole1"/);
    });
    await step('두 면 사이의 모서리를 둥글게 한다', async () => {
      await pickFaces('body.side.left', 'body.side.top');
      await panel('model').getByRole('button', { name: '사이 모서리 둥글기' }).click();
      await field('radius').locator('input').fill('4 mm');
      await panel('feature').getByRole('button', { name: '작업 더하기' }).click();
      await volume(60 * 40 * 30 - Math.PI * 25 * 30 - (1 - Math.PI / 4) * 16 * 30);
    });
    await step('면 위에 원기둥을 더한다', async () => {
      await pickFaces('body.side.right');
      await panel('model').getByRole('button', { name: '살 더하기' }).click();
      await field('circle').getByLabel('원 지름').fill('12 mm');
      await field('distance').locator('input').first().fill('15 mm');
      await panel('feature').getByRole('button', { name: '작업 더하기' }).click();
      await volume(60 * 40 * 30 - Math.PI * 25 * 30 - (1 - Math.PI / 4) * 16 * 30 + Math.PI * 36 * 15);
      await saved();
      await picture(page, 'block');
    });
    await step('만들 수 없는 값은 이유와 문제의 작업을 보이고, 되돌릴 수 있다', async () => {
      await panel('model').locator('[data-feature="fillet1"]').click();
      await field('radius').locator('input').fill('200 mm');
      await panel('feature').getByRole('button', { name: '적용' }).click();
      await panel('model').getByText('이 반지름으로는 둥글게 할 수 없습니다.').waitFor();
      await panel('model').getByText('fillet1 (문제)').waitFor();
      await picture(page, 'problem');
      await page.waitForFunction(() => !window.nuri.model.building);
      await panel('model').getByRole('button', { name: '되돌리기', exact: true }).click();
      await volume(60 * 40 * 30 - Math.PI * 25 * 30 - (1 - Math.PI / 4) * 16 * 30 + Math.PI * 36 * 15);
      // 고르고 있던 작업의 칸도 되돌린 값이 된다.
      assert.equal(await field('radius').locator('input').inputValue(), '4 mm');
    });
    await step('단위를 빠뜨리면 만들기 전에 알린다', async () => {
      await panel('model').getByLabel('치수 width', { exact: true }).fill('40');
      await page.keyboard.press('Enter');
      await panel('model').getByText('길이에 단위가 없습니다.').waitFor();
      await panel('model').getByRole('button', { name: '되돌리기', exact: true }).click();
      await page.waitForFunction(() => !window.nuri.model.problem && !window.nuri.model.building);
    });
    await step('작업을 지운다', async () => {
      await panel('model').getByLabel('작업 extrude1 지우기').click();
      await volume(60 * 40 * 30 - Math.PI * 25 * 30 - (1 - Math.PI / 4) * 16 * 30);
    });
    await step('에이전트가 파일을 고치면 화면이 따라 바뀐다', async () => {
      const file = path.join(project, 'block.toml');
      // 조작처럼 다 쓴 뒤에 한 번에 바꾼다. 바로 덮어쓰면 화면이 비어 있는 순간의 파일을 읽을 수 있다.
      fs.writeFileSync(`${file}.new`, fs.readFileSync(file, 'utf8').replace('"60 mm"', '"80 mm"'));
      fs.renameSync(`${file}.new`, file);
      await volume(80 * 40 * 30 - Math.PI * 25 * 30 - (1 - Math.PI / 4) * 16 * 30);
      assert.equal(await panel('model').getByLabel('치수 length', { exact: true }).inputValue(), '80 mm');
    });
    await step('만드는 동안 다른 모델을 열면 앞의 결과를 버리고, 새 모델은 한 번만 만든다', async () => {
      fs.copyFileSync(path.join(project, 'bracket.toml'), path.join(project, 'other.toml'));
      const asked = [], held = {};
      await page.route('**/api/model_build', async (route) => {
        const name = route.request().postDataJSON().path;
        asked.push(name);
        await new Promise((go) => { held[name] = go; });
        await route.continue();
      });
      const until = async (ready) => { for (let tries = 0; !ready(); tries += 1) { assert.ok(tries < 200, '기다리던 만들기가 없습니다'); await page.waitForTimeout(50); } };
      await panel('model').getByLabel('치수 length', { exact: true }).fill('70 mm');
      await page.keyboard.press('Enter');
      await until(() => held['block.toml']);
      await page.evaluate(() => { window.nuri.open('other.toml'); });
      await until(() => held['other.toml']);
      const finished = page.waitForResponse((response) => response.url().endsWith('/api/model_build'));
      held['block.toml']();
      await finished;
      await page.waitForTimeout(300);
      assert.equal(await page.evaluate(() => Boolean(window.nuri.model.building) && !window.nuri.model.built), true);
      held['other.toml']();
      await page.waitForFunction(() => window.nuri.model.path === 'other.toml' && !window.nuri.model.building && window.nuri.model.built);
      assert.deepEqual(asked, ['block.toml', 'other.toml']);
      await page.unroute('**/api/model_build');
    });
    await step('되풀이, 회전, 선 윤곽이 있는 부품의 칸은 고치지 않고 적용해도 형상이 같다', async () => {
      for (const [name, expected] of [['pulley', Math.PI * 1500 * 20 - 96 * Math.PI * (40 - 8 / 3) - 6 * Math.PI * 16 * 20], ['housing', 80 * 60 * 30 - 74 * 54 * 27 + 4 * (Math.PI * 320 - Math.PI * 2.25 * 15)]]) {
        await panel('files').locator(`[data-path="${name}.toml"]`).click();
        await volume(expected);
        for (const id of await page.evaluate(() => window.nuri.model.features.map((feature) => feature.id))) {
          await panel('model').locator(`[data-feature="${id}"]`).click();
          await page.waitForFunction((wanted) => document.querySelector('#panel-feature [aria-label="작업의 이름"]')?.value === wanted, id);
          const before = await page.evaluate(() => window.nuri.model.read.revision);
          await panel('feature').getByRole('button', { name: '적용' }).click();
          await page.waitForFunction((old) => window.nuri.model.read.revision !== old, before);
          await volume(expected);
        }
        await picture(page, name);
      }
    });
    await step('STEP을 열어 구멍을 지우고 새 구멍을 뚫는다. 원본은 그대로다', async () => {
      const source = path.join(project, 'plate_hole.step');
      fs.copyFileSync(path.join(root, 'examples/step/plate_hole.step'), source);
      const original = fs.readFileSync(source);
      await panel('files').getByRole('button', { name: '새로 읽기' }).click();
      await panel('files').locator('[data-path="plate_hole.step"]').click();
      await panel('files').getByRole('button', { name: '이 부품 고치기' }).click();
      const plate = 100 * 60 * 10;
      await volume(plate - Math.PI * 64 * 10);
      assert.equal(await page.evaluate(() => window.nuri.model.path), 'plate_hole-edit.toml');
      await pickFaces('part.7');
      await panel('model').getByRole('button', { name: '면 지우기' }).click();
      await panel('feature').getByRole('button', { name: '작업 더하기' }).click();
      await volume(plate);
      // 지운 구멍은 이력에 남는다. 끄면 구멍이 돌아오고, 켜면 다시 메워진다.
      const removed = await page.evaluate(() => window.nuri.model.features.at(-1).id);
      const box = panel('model').getByLabel(`작업 ${removed} 켜기`);
      await box.click();
      await volume(plate - Math.PI * 64 * 10);
      await box.click();
      await volume(plate);
      await pickFaces('part.3');
      await panel('model').getByRole('button', { name: '구멍', exact: true }).click();
      await field('diameter').locator('input').fill('20 mm');
      await panel('feature').getByRole('button', { name: '작업 더하기' }).click();
      await volume(plate - Math.PI * 100 * 10);
      await picture(page, 'imported');
      assert.deepEqual(fs.readFileSync(source), original);
    });
    await step('가져온 STEP이 바뀌면 형상을 다시 만든다', async () => {
      fs.writeFileSync(path.join(project, 'plate_hole.step'), fs.readFileSync(path.join(root, 'examples/step/plate_hole.step'), 'utf8') + '\n');
      await page.waitForFunction(() => window.nuri.model.building, null, { timeout: 30000 });
      await volume(100 * 60 * 10 - Math.PI * 100 * 10);
    });
    await step('가져온 STEP이 깨지거나 없어졌다가 돌아오면 다시 만든다', async () => {
      const source = path.join(project, 'plate_hole.step');
      const text = fs.readFileSync(source, 'utf8');
      const problem = (code) => page.waitForFunction((wanted) => !window.nuri.model.building && window.nuri.model.problem?.code === wanted, code, { timeout: 30000 });
      fs.writeFileSync(source, text.slice(0, 2000));
      await problem('step_read');
      failures += 1;
      fs.writeFileSync(source, text);
      await volume(100 * 60 * 10 - Math.PI * 100 * 10);
      fs.rmSync(source);
      await problem('no_file');
      fs.writeFileSync(source, text);
      await volume(100 * 60 * 10 - Math.PI * 100 * 10);
    });
    await step('다른 형상을 열면 CAD 패널이 사라진다', async () => {
      await panel('files').getByRole('button', { name: '새로 읽기' }).click();
      await panel('files').locator('[data-path="block.step"]').click();
      await page.waitForFunction(() => window.nuri.shape?.path === 'block.step' && !window.nuri.model.path);
      assert.equal(await panel('model').isVisible(), false);
    });
    await step('휴대폰에서 모델을 연다', async () => {
      const phone = await open(devices['iPhone 13'], '?file=block.toml');
      await phone.waitForFunction(() => window.nuri.shape?.shapes.length && window.nuri.model.read);
      assert.equal(await phone.evaluate(() => document.documentElement.scrollWidth <= innerWidth), true);
      await phone.locator('#panel-model').scrollIntoViewIfNeeded();
      await picture(phone, 'phone');
    });
    // 만들 수 없는 반지름을 넣은 한 번과 STEP을 깨뜨린 한 번만 서버가 400을 답한다.
    assert.deepEqual(problems.filter((text) => !text.includes('400 (Bad Request)')), []);
    assert.equal(problems.length, 1 + failures);
  } catch (error) {
    if (problems.length) console.error(problems);
    throw error;
  } finally {
    await browser.close();
    server.removeAllListeners('exit');
    server.kill('SIGKILL');
    fs.rmSync(project, { recursive: true, force: true });
  }
}

main().then(() => console.log('CAD 화면 시험을 모두 통과했습니다.'), (error) => { console.error(error); process.exitCode = 1; });
