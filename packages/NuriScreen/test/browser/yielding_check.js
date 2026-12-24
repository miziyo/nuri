// 금속의 영구 변형을 화면에서만 푼다: 항복한 뒤의 재질과 하중을 주는 차례를 고르고, 풀고, 판정과 남은 변형을 읽고, 3D에서 영구 변형률을 본다.
// 사용: node packages/NuriScreen/test/browser/yielding_check.js [화면 사진을 둘 폴더]. 풀이 때문에 5분쯤 걸린다.

const { spawn } = require('node:child_process');
const fs = require('node:fs');
const os = require('node:os');
const path = require('node:path');
const assert = require('node:assert/strict');
const { chromium } = require('playwright');

const root = path.resolve(__dirname, '../../../..');
const pictures = process.argv[2];
const project = fs.mkdtempSync(path.join(os.tmpdir(), 'nuri-yielding-'));
const casePath = 'cases/판 당기기.toml', barPath = 'cases/막대.toml';
// 하중을 1.5배 (225 MPa)로 키운 계단 판을 자유도 141510의 격자로 푼 값 (docs/reports/225). 화면은 자유도 38100에서 멈춘다.
const FINEST = { strain: 0.002717, displacement_m: 1.24748e-4 };
// 고르게 당기는 상자 (0.1 × 0.06 × 0.04 m): 세 면은 수직으로만 잡으므로 응력이 어디나 같다.
const BAR = `[case]
name = "막대"
solver = "solid3d_static"
[geometry]
step = "box.step"
[material]
youngs_modulus = 210e9
poisson_ratio = 0.3
yield_strength = 240e6
[mesh]
element_size = 0.02
[analysis]
buckling_check = "off"
geometric_nonlinearity = "off"
[[load]]
face = "x_max"
pressure = -255e6
${['x', 'y', 'z'].map((axis) => `[[fixed]]\nface = "${axis}_min"\ncomponents = ["${axis}"]\n`).join('')}`;

async function main() {
  fs.copyFileSync(path.join(root, 'examples/step/stepped_plate.step'), path.join(project, 'plate.step'));
  fs.copyFileSync(path.join(root, 'packages/NuriGeometry/test/data/box_inch.step'), path.join(project, 'box.step'));
  fs.mkdirSync(path.join(project, 'cases'));
  fs.writeFileSync(path.join(project, barPath), BAR);
  const server = spawn('julia', ['--startup-file=no', `--project=${root}`, path.join(root, 'bin/nuri.jl'), 'gui', project, '--port', '8773', '--no-browser'], { stdio: ['ignore', 'pipe', 'inherit'] });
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

    // 결과가 이 화면에 그려질 때까지 기다리고 이름마다의 값을 돌려준다.
    const solve = async (path, name = '풀기') => {
      await results.getByRole('button', { name }).click();
      await results.getByRole('status').waitFor();
      await results.getByRole('status').waitFor({ state: 'detached', timeout: 590000 });
      const { runs } = await operation('run_list', { path });
      const stored = runs[0].state === 'done' ? await operation('result_read', { run_id: runs[0].run_id }) : {};
      return { run: runs[0], stored, amounts: Object.fromEntries((stored.quantities ?? []).map((entry) => [entry.name, entry.value])) };
    };
    const near = (value, expected, share, name) => assert.ok(Math.abs(value / expected - 1) < share, `${name} ${value}, 기대 ${expected}`);

    await step('항복한 뒤의 재질을 고르면 항복 곡선을 적는다', async () => {
      await page.click('[data-path="plate.step"]');
      await conditions.getByLabel('해석의 이름').fill('판 당기기');
      await conditions.getByRole('button', { name: '구조 해석 만들기' }).click();
      await conditions.getByLabel('재질', { exact: true }).selectOption('S355');
      await written((data) => data.material?.name === 'S355');
      await conditions.getByLabel('항복한 뒤의 재질').selectOption('hardening');
      await written((data) => data.material.plastic_stress?.[0] === 355e6 && data.material.plastic_stress[1] === 460e6 && data.material.plastic_strain[1] === 0.05);
      // 재질을 바꾸면 곡선도 새 항복 강도를 따른다.
      await conditions.getByLabel('재질', { exact: true }).selectOption('S235');
      await written((data) => data.material.plastic_stress[0] === 235e6 && data.material.plastic_stress[1] === 340e6);
      await conditions.getByLabel('항복한 뒤의 재질').selectOption('flat');
      await written((data) => data.material.plastic_stress[1] === 237.1e6 && data.material.plastic_strain[1] === 0.1);
      await conditions.getByLabel('항복한 뒤의 재질').selectOption('none');
      await written((data) => !('plastic_stress' in data.material) && !('plastic_strain' in data.material));
      await conditions.getByLabel('항복한 뒤의 재질').selectOption('hardening');
      await written((data) => data.material.plastic_stress?.[1] === 340e6);
    });
    await step('고정과 하중을 정하고, 하중을 1.5배로 키운다', async () => {
      await select('face.normal && face.normal[0] < -0.9');
      await conditions.getByRole('button', { name: /고정하기/ }).click();
      await written((data) => data.fixed?.length === 1);
      await select('face.normal && face.normal[0] > 0.9 && face.center_m[0] > 0.05');
      await conditions.getByLabel('하중의 종류').selectOption('pressure');
      await conditions.getByLabel('하중의 크기').fill('-150');
      await conditions.getByRole('button', { name: '하중 더하기' }).click();
      await written((data) => data.load?.[0].pressure === -150e6);
      await conditions.getByLabel('하중을 주는 차례').selectOption('raised');
      await written((data) => JSON.stringify(data.analysis?.load_factors) === '[1.5]');
      await page.evaluate(() => document.querySelector('[aria-label="항복한 뒤의 재질"]').scrollIntoView()); // 패널을 다시 그리는 때와 겹쳐도 된다.
      await picture('yielding-conditions');
    });
    await step('풀면 영구 변형률로 판정하고 3D에 그린다', async () => {
      const { stored, amounts } = await solve(casePath);
      await page.locator('.legend').getByText('영구 변형률').waitFor({ timeout: 60000 });
      near(amounts.max_plastic_strain, FINEST.strain, 0.03, '영구 변형률');
      near(amounts.max_displacement, FINEST.displacement_m, 0.002, '변위');
      assert.equal(stored.judgement.verdict, 'ok', JSON.stringify(stored.judgement));
      await results.getByText('기준을 만족합니다').waitFor();
      const text = `${Number((100 * amounts.max_plastic_strain).toPrecision(3))} %`;
      await results.getByText(text, { exact: true }).waitFor();
      const labels = await page.locator('.view .label:visible').allTextContents();
      assert.ok(labels.some((label) => /^최대 0\.27\d* %$/.test(label)), `${labels}`);
      await picture('yielding-results');
      await results.getByRole('button', { name: '단면의 영구 변형률' }).click();
      await page.locator('.legend').getByText('단면의 영구 변형률').waitFor();
      await picture('yielding-section');
    });
    await step('허용 영구 변형률을 줄이면 다시 풀지 않고 약하다고 판정한다', async () => {
      await results.getByLabel('허용 영구 변형률').fill('0.2');
      await page.keyboard.press('Enter');
      await results.getByText('기준보다 약합니다').waitFor();
      assert.equal((await read()).criteria.plastic_strain, 0.002);
    });

    const inBar = async (test) => { for (let turn = 0; turn < 100; turn++) { if (test((await operation('case_read', { path: barPath })).data)) return; await page.waitForTimeout(50); } assert.fail(`${test}`); };
    await step('시험 값을 직접 적고, 하중을 없앤 뒤에 남는 변형을 본다', async () => {
      await page.goto(`${address}?file=${encodeURIComponent(barPath)}`);
      await page.waitForFunction(() => window.nuri?.case?.data?.load);
      await conditions.getByLabel('항복한 뒤의 재질').selectOption('points');
      await inBar((data) => data.material.plastic_stress?.length === 3);
      await conditions.getByLabel('곡선의 점 3 지우기').click();
      await inBar((data) => data.material.plastic_stress.length === 2);
      await conditions.getByLabel('점 2의 영구 변형률').fill('2.5');
      await page.keyboard.press('Enter');
      await inBar((data) => data.material.plastic_strain[1] === 0.025);
      await conditions.getByLabel('점 2의 응력').fill('270');
      await page.keyboard.press('Enter');
      await inBar((data) => data.material.plastic_stress[1] === 270e6);
      await conditions.getByLabel('하중을 주는 차례').selectOption('released');
      await inBar((data) => JSON.stringify(data.analysis.load_factors) === '[1,0]');
      const { amounts } = await solve(barPath);
      await page.locator('.legend').waitFor({ timeout: 60000 });
      // (255 − 240) / 1200 = 1.25%가 남고 응력은 없다. 길이 100 mm, 옆은 절반씩 줄어든다.
      near(amounts.max_plastic_strain, 0.0125, 1e-3, '남은 영구 변형률');
      near(amounts.max_displacement, 0.0125 * Math.hypot(0.1, 0.03, 0.02), 1e-3, '남은 변위');
      assert.ok(amounts.max_von_mises < 1e6);
      await results.getByText('1.25 %', { exact: true }).waitFor();
      await results.getByText('판정하지 못합니다').waitFor();
      await picture('yielding-released');
    });
    await step('버티지 못하는 하중이면 어디까지 버텼는지 알린다', async () => {
      await conditions.getByLabel('하중을 주는 차례').selectOption('raised');
      await inBar((data) => JSON.stringify(data.analysis.load_factors) === '[1.5]');
      const { run } = await solve(barPath, '다시 풀기');
      assert.equal(run.state, 'failed');
      const text = await results.getByText(/배까지만 버티고 무너집니다/).textContent();
      // 270 / 255 = 1.059배
      near(Number(text.match(/약 ([\d.]+)배/)[1]), 270 / 255, 0.01, '버틴 배수');
      await picture('yielding-collapse');
    });
    await step('영구 변형을 끄면 적은 것을 모두 지운다', async () => {
      await conditions.getByLabel('항복한 뒤의 재질').selectOption('none');
      await inBar((data) => !('plastic_stress' in data.material) && !('load_factors' in data.analysis));
      await conditions.getByLabel('하중을 주는 차례').waitFor({ state: 'detached' });
    });
    assert.deepEqual(problems, []);
    assert.equal(await notice.isVisible(), false);
    console.log('영구 변형 시험을 모두 통과했습니다.');
  } catch (error) {
    if (problems.length) console.error(problems);
    throw error;
  } finally {
    await browser.close();
    server.kill();
    fs.rmSync(project, { recursive: true, force: true });
  }
}

main().catch((error) => { console.error(error); process.exit(1); });
