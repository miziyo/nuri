// 관의 쇠 형상에서 속 공간을 뽑고, 그 공간의 흐름을 풀고, 관을 고치면 속 공간이 따라 바뀌는지 본다. OpenCASCADE (NURI_CAD_PYTHON)와 Playwright가 필요하다.
// 사용: node packages/NuriScreen/test/browser/inner_space_check.js [화면 사진을 둘 폴더]. 약 1분 걸린다.

const { spawn } = require('node:child_process');
const fs = require('node:fs');
const os = require('node:os');
const path = require('node:path');
const assert = require('node:assert/strict');
const { chromium } = require('playwright');

const root = path.resolve(__dirname, '../../../..');
const pictures = process.argv[2];
const project = fs.mkdtempSync(path.join(os.tmpdir(), 'nuri-inner-space-'));
const casePath = 'cases/관 흐름.toml';

// 길이 60, 바깥지름 16, 안지름 bore인 관. 한쪽 끝에 볼트 구멍 네 개가 있는 원판이 붙어 있다.
const PIPE = `[model]
name = "pipe"

[parameters]
bore = "10 mm"

[[feature]]
id = "tube"
type = "extrude"
plane = "xy"
circle = { center = [0, 0], diameter = "16 mm" }
distance = "60 mm"

[[feature]]
id = "plate"
type = "extrude"
plane = "xy"
circle = { center = [0, 0], diameter = "40 mm" }
distance = "5 mm"

[[feature]]
id = "bore"
type = "hole"
face = "tube.end"
at = [[0, 0]]
diameter = "bore"

[[feature]]
id = "bolt"
type = "extrude"
operation = "cut"
plane = "xy"
circle = { center = ["14 mm", 0], diameter = "5 mm" }
distance = "through"

[[feature]]
id = "bolts"
type = "pattern"
features = ["bolt"]
count = 4
axis = "z"
`;
const SPEED = 0.01, DENSITY = 998; // 들어오는 평균 속도 (m/s), 물의 밀도 (kg/m³)

async function main() {
  if (!process.env.NURI_CAD_PYTHON) throw new Error('NURI_CAD_PYTHON이 없습니다 (docs/cad.md)');
  fs.writeFileSync(path.join(project, 'pipe.toml'), PIPE);
  const server = spawn('julia', ['--startup-file=no', `--project=${root}`, path.join(root, 'bin/nuri.jl'), 'gui', project, '--port', '8759', '--no-browser'], { stdio: ['ignore', 'pipe', 'inherit'] });
  const address = await new Promise((found, failed) => {
    let text = '';
    server.stdout.on('data', (part) => { text += part; const line = text.match(/http:\S+/); if (line) found(line[0]); });
    server.on('exit', () => failed(new Error('서버가 켜지지 않았습니다')));
  });
  const browser = await chromium.launch();
  const problems = [];
  const listen = (page) => {
    page.on('console', (message) => message.type() === 'error' && problems.push(message.text()));
    page.on('pageerror', (error) => problems.push(error.stack));
  };
  const step = async (name, work) => { await work(); console.log('통과:', name); };
  try {
    const page = await browser.newPage({ viewport: { width: 1440, height: 900 } });
    listen(page);
    await page.goto(address);
    await page.waitForFunction(() => window.nuri?.look);
    const conditions = page.locator('#panel-conditions'), results = page.locator('#panel-results');
    const operation = (name, input) => page.evaluate(async ([name, input]) => { const reply = await fetch(`/api/${name}`, { method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify(input) }); return reply.json(); }, [name, input]);
    const read = async () => (await operation('case_read', { path: casePath })).data;
    const written = async (test) => { for (let turn = 0; turn < 100; turn++) { if (test(await read())) return; await page.waitForTimeout(50); } assert.fail(`${test}: ${JSON.stringify(await read())}`); };
    const select = (test) => page.evaluate((source) => window.nuri.select(window.nuri.shape.shapes[0].faces.filter(new Function('face', `return ${source}`)).map((face) => ({ shape: 0, number: face.number }))), test);
    const picture = (name, from = page) => pictures && from.screenshot({ path: path.join(pictures, `${name}.png`) });

    const run = async () => {
      const { runs: before } = await operation('run_list', { path: casePath });
      await results.getByRole('button', { name: /풀기$/ }).first().click();
      for (let turn = 0; turn < 600; turn++) {
        const { runs } = await operation('run_list', { path: casePath });
        if (runs.length > before.length && ['done', 'failed', 'stopped'].includes(runs[0].state)) {
          assert.equal(runs[0].state, 'done');
          return operation('result_read', { run_id: runs[0].run_id });
        }
        await page.waitForTimeout(400);
      }
      assert.fail('풀이가 끝나지 않았습니다');
    };
    const model = page.locator('#panel-model'), files = page.locator('#panel-files');
    // 만든 속 공간의 부피 (mm³)를 이론과 비교한다.
    const volume = (bore) => page.waitForFunction((expected) => {
      const { model: now, shape } = window.nuri;
      return now.path === 'pipe-fluid.toml' && !now.building && !now.problem && Math.abs(now.built?.volume_mm3 / expected - 1) < 1e-9 && shape.shapes[0]?.faces.length === 3;
    }, Math.PI * bore ** 2 / 4 * 60, { timeout: 60000 });
    const openPipe = async () => {
      await page.click('[data-path="pipe.toml"]');
      await page.waitForFunction(() => window.nuri.model.path === 'pipe.toml' && window.nuri.model.read && window.nuri.shape?.path === 'pipe.toml' && window.nuri.shape.shapes.length);
    };

    await step('관의 쇠 형상에서 속 공간을 뽑는다', async () => {
      await openPipe();
      await model.getByRole('button', { name: '속 공간 뽑기', exact: true }).click();
      await volume(10);
      assert.deepEqual(await page.evaluate(() => window.nuri.shape.shapes[0].faces.map((face) => face.name).filter((name) => name.startsWith('space.')).sort()), ['space.open.1', 'space.open.2']);
      await model.getByRole('button', { name: '관 속 흐름 해석 만들기' }).scrollIntoViewIfNeeded();
      assert.equal(await model.getByRole('button', { name: '구조 해석 만들기' }).count(), 0); // 유체의 형상이므로 흐름만 푼다.
      await picture('inner-space');
    });
    await step('속 공간을 뽑기 전으로 돌아가면 쇠 형상의 해석을 만든다', async () => {
      await page.evaluate(() => window.nuri.model.rewind('part'));
      await model.getByRole('button', { name: '구조 해석 만들기' }).waitFor();
      await model.getByRole('button', { name: '속 공간 뽑기', exact: true }).waitFor();
      await page.evaluate(() => window.nuri.model.rewind(''));
      await volume(10);
      await model.getByRole('button', { name: '구조 해석 만들기' }).waitFor({ state: 'detached' });
    });
    await step('속 공간의 흐름을 푼다', async () => {
      await model.getByLabel('해석의 이름').fill('관 흐름');
      await model.getByRole('button', { name: '관 속 흐름 해석 만들기' }).click();
      await conditions.getByLabel('유체', { exact: true }).selectOption('water-20C');
      await written((data) => data.fluid?.name === 'water-20C');
      const add = conditions.getByRole('button', { name: '더하기', exact: true });
      await select('face.name === "space.open.1"');
      await conditions.getByLabel('흐름을 정하는 값').selectOption('velocity');
      await conditions.getByLabel('새 속도').fill(String(SPEED));
      await add.click();
      await written((data) => data.port?.length === 1);
      await select('face.name === "space.open.2"');
      await conditions.locator('form.pressure').waitFor();
      await add.click();
      await written((data) => data.port?.length === 2 && data.port[1].faces[0] === 'space.open.2');
      const result = await run(), drop = result.quantities.find((entry) => entry.name === 'max_pressure_drop').value;
      const { viscosity } = (await read()).fluid, expected = 32 * DENSITY * viscosity * 0.06 * SPEED / 0.01 ** 2; // 하겐-푸아죄유
      console.log(`  압력 강하 ${drop.toFixed(5)} Pa, 이론 ${expected.toFixed(5)} Pa`);
      assert.ok(Math.abs(drop / expected - 1) < 0.05);
      await page.locator('.legend').waitFor();
      await picture('inner-space-flow');
    });
    await step('관의 안지름을 고치면 속 공간도 따라 바뀐다', async () => {
      await openPipe();
      const input = model.getByLabel('치수 bore', { exact: true });
      await input.fill('12 mm');
      await input.press('Enter');
      await page.waitForFunction(() => window.nuri.model.parameters.bore === '12 mm' && window.nuri.model.read.step.state === 'current' && !window.nuri.model.building);
      await page.click('[data-path="pipe-fluid.toml"]');
      await volume(12);
    });
    await step('관을 고치고 속 공간을 다시 만들지 않으면 해석이 알린다', async () => {
      const spot = () => page.evaluate(() => window.nuri.shape?.shapes[0]?.faces.reduce((sum, face) => sum + face.area_m2, 0));
      await page.click(`[data-path="${casePath}"]`);
      await page.waitForFunction((path) => window.nuri.case.path === path && window.nuri.shape?.path === path, casePath);
      const warning = conditions.getByText('CAD 모델을 고치기 전의 것입니다');
      assert.equal(await warning.count(), 0);
      const before = await spot();
      // 케이스를 연 채로 다른 프로그램이 관만 고친다.
      const { revision } = await operation('model_read', { path: 'pipe.toml' });
      await operation('parameter_set', { path: 'pipe.toml', revision, name: 'bore', value: '14 mm', author: 'codex' });
      await warning.waitFor();
      await results.getByText('CAD 모델을 고치기 전의 것입니다').waitFor();
      assert.deepEqual((await operation('case_check', { path: casePath })).old_shapes.map((build) => build.path), ['pipe.toml', 'pipe-fluid.toml']);
      await picture('old-shape');
      await results.getByRole('button', { name: '형상 다시 만들기' }).click();
      await warning.waitFor({ state: 'detached', timeout: 60000 });
      // 옆면과 끝 면 둘의 넓이: 지름 12 mm에서 14 mm로
      const area = (bore) => Math.PI * bore * 60e-3 + Math.PI * bore ** 2 / 2;
      assert.ok(Math.abs(before / area(0.012) - 1) < 1e-3 && Math.abs(await spot() / area(0.014) - 1) < 1e-3, `${before} ${await spot()}`);
      assert.equal((await operation('case_check', { path: casePath })).old_shapes.length, 0);
    });
    await step('끝 면이 아닌 면을 고르면 까닭을 알린다', async () => {
      await openPipe();
      await select('face.name === "bore.1.wall"');
      await model.getByRole('button', { name: '속 공간 뽑기', exact: true }).click();
      await page.waitForFunction(() => window.nuri.model.path === 'pipe-fluid2.toml' && window.nuri.model.problem?.code === 'no_opening');
      await model.getByText('평평한 면에 막을 구멍이 없습니다').first().waitFor();
    });
    assert.deepEqual(problems.filter((text) => !text.includes('400 (Bad Request)')), []); // 만들 수 없는 모델 한 번
    console.log('속 공간 뽑기 시험을 모두 통과했습니다.');
  } catch (error) {
    if (problems.length) console.error(problems);
    if (pictures) await browser.contexts()[0]?.pages()[0]?.screenshot({ path: path.join(pictures, 'inner-space-failed.png') });
    throw error;
  } finally {
    await browser.close();
    server.kill();
    fs.rmSync(project, { recursive: true, force: true });
  }
}

main().catch((error) => { console.error(error); process.exit(1); });
