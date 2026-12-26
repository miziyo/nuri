// 화면에서 CAD 모델을 열고, 바로 해석을 만들어 풀고, 치수를 고친 뒤 같은 해석을 다시 푼다. OpenCASCADE (NURI_CAD_PYTHON)와 Playwright가 필요하다.
// 사용: node packages/NuriScreen/test/browser/model_analysis_check.js [화면 사진을 둘 폴더]. 풀이가 두 번이라 약 1분 걸린다.

const { spawn } = require('node:child_process');
const fs = require('node:fs');
const os = require('node:os');
const path = require('node:path');
const assert = require('node:assert/strict');
const { chromium } = require('playwright');

const root = path.resolve(__dirname, '../../../..');
const pictures = process.argv[2];
const project = fs.mkdtempSync(path.join(os.tmpdir(), 'nuri-model-analysis-'));
const casePath = 'cases/막대 당기기.toml';

// 가로 60, 세로 20, 높이 20인 막대
const BAR = `[model]
name = "bar"

[parameters]
length = "60 mm"

[[feature]]
id = "body"
type = "extrude"
plane = "xy"
rectangle = { corner = [0, 0], size = ["length", "20 mm"] }
distance = "20 mm"
`;
const PULL_PA = 100e6, YOUNG_PA = 210e9;

async function main() {
  if (!process.env.NURI_CAD_PYTHON) throw new Error('NURI_CAD_PYTHON이 없습니다 (docs/cad.md)');
  fs.writeFileSync(path.join(project, 'bar.toml'), BAR);
  const server = spawn('julia', ['--startup-file=no', `--project=${root}`, path.join(root, 'bin/nuri.jl'), 'gui', project, '--port', '8757', '--no-browser'], { stdio: ['ignore', 'pipe', 'inherit'] });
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
    const conditions = page.locator('#panel-conditions'), results = page.locator('#panel-results'), notice = page.locator('#notice');
    const operation = (name, input) => page.evaluate(async ([name, input]) => { const reply = await fetch(`/api/${name}`, { method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify(input) }); return reply.json(); }, [name, input]);
    const read = async () => (await operation('case_read', { path: casePath })).data;
    const written = async (test) => { for (let turn = 0; turn < 100; turn++) { if (test(await read())) return; await page.waitForTimeout(50); } assert.fail(`${test}: ${JSON.stringify(await read())}`); };
    const select = (test) => page.evaluate((source) => window.nuri.select(window.nuri.shape.shapes[0].faces.filter(new Function('face', `return ${source}`)).map((face) => ({ shape: 0, number: face.number }))), test);
    const picture = (name, from = page) => pictures && from.screenshot({ path: path.join(pictures, `${name}.png`) });
    const add = conditions.getByRole('button', { name: '열 조건 더하기' });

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
    const displacement = (result) => result.quantities.find((entry) => entry.name === 'max_displacement').value;
    const model = page.locator('#panel-model'), files = page.locator('#panel-files');
    // 고정한 면과 하중을 준 면의 가운데 x (mm)
    const places = () => page.evaluate(() => {
      const { shape, case: { data } } = window.nuri, faces = shape.shapes[0].faces;
      const middle = ([chosen]) => 1000 * faces.find((face) => (typeof chosen === 'string' ? face.name === chosen : face.number === chosen)).center_m[0];
      return [middle(data.fixed[0].faces), middle(data.load[0].faces)].map((value) => Math.round(1e6 * value) / 1e6);
    });
    // 한쪽을 붙잡고 당긴 막대가 늘어난 길이. 붙잡은 끝에서 옆으로 줄지 못해서 이론 (p L / E)보다 조금 작다.
    const checkStretch = (result, length_m) => {
      const ratio = displacement(result) / (PULL_PA * length_m / YOUNG_PA);
      console.log(`  길이 ${1000 * length_m} mm: 늘어난 길이 / 이론 = ${ratio.toFixed(4)}`);
      assert.ok(Math.abs(ratio - 1) < 0.05, String(ratio));
    };

    await step('CAD 모델을 열면 해석을 바로 만들 수 있다', async () => {
      await page.click('[data-path="bar.toml"]');
      await model.getByRole('button', { name: '구조 해석 만들기' }).waitFor({ timeout: 60000 });
      await model.getByLabel('해석의 이름').fill('막대 당기기');
      await model.getByRole('button', { name: '해석하기' }).click();
      await picture('model-analysis-start');
      await model.getByRole('button', { name: '구조 해석 만들기' }).click();
      await conditions.getByLabel('재질', { exact: true }).selectOption('S355');
      await written((data) => data.material?.name === 'S355' && data.geometry.step === 'bar.step');
      assert.equal(await model.isVisible(), false);
    });
    await step('조건은 CAD의 면 이름으로 적힌다', async () => {
      await select('face.normal && face.normal[0] < -0.9');
      await conditions.getByRole('button', { name: /고정하기/ }).click();
      await written((data) => data.fixed?.length === 1);
      await select('face.normal && face.normal[0] > 0.9');
      await conditions.getByLabel('하중의 종류').selectOption('pressure');
      await conditions.getByLabel('하중의 크기').fill('-100');
      await conditions.getByRole('button', { name: '하중 더하기' }).click();
      await written((data) => data.load?.length === 1);
      const data = await read();
      assert.ok([data.fixed[0].faces[0], data.load[0].faces[0]].every((name) => name.startsWith('body.')), JSON.stringify(data));
      assert.deepEqual(await places(), [0, 60]);
    });
    await step('푼다', async () => { checkStretch(await run(), 0.06); });
    await step('CAD 모델로 돌아가 길이를 고친다', async () => {
      await files.getByRole('button', { name: 'CAD 모델 고치기' }).click();
      const length = model.getByLabel('치수 length', { exact: true });
      await length.click();
      await page.evaluate(() => window.nuri.tell('model')); // 고른 칸은 화면이 다시 그려져도 그대로 있다.
      assert.equal(await length.evaluate((element) => element === document.activeElement), true);
      await length.fill('120 mm');
      await length.press('Enter');
      await page.waitForFunction(() => Math.abs(window.nuri.shape.shapes[0]?.size_m[0] - 0.12) < 1e-9, null, { timeout: 60000 });
      await model.getByText('이 형상으로 만든 해석').waitFor();
      await model.getByRole('button', { name: '막대 당기기' }).scrollIntoViewIfNeeded();
      await picture('model-analysis-back');
    });
    await step('해석을 다시 열면 조건이 옮겨 간 면에 그대로 있다', async () => {
      await model.getByRole('button', { name: '막대 당기기' }).click();
      await page.waitForFunction(() => window.nuri.case.data?.load);
      await results.getByText('조건을 고치기 전의 결과입니다').waitFor();
      assert.deepEqual(await places(), [0, 120]);
      checkStretch(await run(), 0.12);
      await picture('model-analysis-result');
    });
    await step('형상에서 없어진 면의 조건을 알리고 풀지 않는다', async () => {
      const { revision } = await operation('case_read', { path: casePath });
      await operation('case_edit', { path: casePath, revision, author: 'test', edits: [{ append: 'fixed', value: { faces: ['rib1.end'] } }] });
      await conditions.getByText('이 형상에 없는 면에 조건이 있습니다: rib1.end').waitFor();
      assert.equal(await results.getByRole('button', { name: /풀기$/ }).isDisabled(), true);
    });
    await step('이름만 같은 .stp는 모델이 만든 파일로 보지 않는다', async () => {
      fs.copyFileSync(path.join(project, 'bar.step'), path.join(project, 'bar.stp'));
      await page.evaluate(() => window.nuri.open('bar.stp'));
      await files.getByRole('button', { name: '이 부품 고치기' }).waitFor();
      assert.equal(await files.getByRole('button', { name: 'CAD 모델 고치기' }).count(), 0);
    });
    const create = model.getByRole('button', { name: '구조 해석 만들기' });
    const analysisName = model.getByLabel('해석의 이름');
    const retryName = '다시 만든 막대', retryPath = `cases/${retryName}.toml`;
    const createURL = '**/api/case_create';
    await step('해석 생성 응답이 끊기면 이름을 보존하고 다시 입력할 수 있다', async () => {
      await files.locator('[data-path="bar.toml"]').click();
      await analysisName.fill(retryName);
      // 응답 본문이 도중에 끊긴 상황. 실제 파일은 만들지 않는다.
      await page.route(createURL, (route) => route.fulfill({ contentType: 'application/json', body: '{' }), { times: 1 });
      await create.click();
      await notice.getByText('해석을 만들지 못했습니다.').waitFor();
      assert.equal(await analysisName.inputValue(), retryName);
      assert.equal(await analysisName.isEditable(), true);
      assert.equal(await create.isEnabled(), true);
      assert.equal(fs.existsSync(path.join(project, retryPath)), false);
      await notice.getByRole('button', { name: '닫기' }).click();
    });
    await step('두 번 눌러도 한 번만 만들고, 답을 기다리며 연 파일을 유지한다', async () => {
      const requested = [];
      let release;
      const waitForFileSwitch = new Promise((resolve) => { release = resolve; });
      await page.route(createURL, async (route) => {
        requested.push(route.request().postDataJSON().path);
        const response = await route.fetch();
        await waitForFileSwitch;
        await route.fulfill({ response });
      });
      try {
        const sent = page.waitForRequest(createURL);
        await create.dblclick();
        await sent;
        assert.equal(await create.isDisabled(), true);
        assert.equal(await analysisName.isDisabled(), true);
        await model.getByText('해석 파일을 만드는 중입니다…').waitFor();
        await page.evaluate(() => window.nuri.open('bar.stp'));
        await files.getByRole('button', { name: '이 부품 고치기' }).waitFor();
        release();
        await files.locator(`[data-path="${retryPath}"]`).waitFor();
        assert.deepEqual(requested, [retryPath]);
        assert.deepEqual(await page.evaluate(() => [window.nuri.target, window.nuri.shape.path]), ['bar.stp', 'bar.stp']);
        assert.equal(fs.existsSync(path.join(project, retryPath)), true);
        assert.equal(fs.existsSync(path.join(project, `cases/${retryName}-2.toml`)), false);
        await files.locator('[data-path="bar.toml"]').click();
        await model.getByRole('button', { name: retryName }).waitFor();
        assert.equal(await create.isEnabled(), true);
      } finally {
        release();
        await page.unroute(createURL);
      }
    });
    assert.deepEqual(problems, []);
    console.log('CAD에서 해석으로 가는 시험을 모두 통과했습니다.');
  } catch (error) {
    if (problems.length) console.error(problems);
    if (pictures) await browser.contexts()[0]?.pages()[0]?.screenshot({ path: path.join(pictures, 'model-analysis-failed.png') });
    throw error;
  } finally {
    await browser.close();
    server.kill();
    fs.rmSync(project, { recursive: true, force: true });
  }
}

main().catch((error) => { console.error(error); process.exit(1); });
