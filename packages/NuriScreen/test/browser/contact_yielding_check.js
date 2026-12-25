// 화면에서 조립품의 영구 변형을 풀어 본다: 억지로 끼운 고리 두 개에 항복한 뒤의 재질 고르기, 부품마다의 재질과 곡선, 풀기, 부품마다의 영구 변형률, 판정, 3D 색.
// Playwright가 필요하다. 사용: node packages/NuriScreen/test/browser/contact_yielding_check.js [화면 사진을 둘 폴더]

const { spawn } = require('node:child_process');
const fs = require('node:fs');
const os = require('node:os');
const path = require('node:path');
const assert = require('node:assert/strict');
const { chromium } = require('playwright');

const root = path.resolve(__dirname, '../../../..');
const pictures = process.argv[2];
const project = fs.mkdtempSync(path.join(os.tmpdir(), 'nuri-contact-yielding-'));
const YIELD_PA = 100e6;
// 1/4 고리 두 개 (반지름 20 ~ 30 ~ 45 mm, 겹침 0.03 mm). 안쪽 고리만 항복한다.
const CASE = fs.readFileSync(path.join(root, 'examples/solid3d/press_fit.toml'), 'utf8')
  .replaceAll('examples/step/press_fit.step', 'rings.step')
  .replace('element_size = "auto"', 'element_size = 0.005')
  .replace('poisson_ratio = 0.3', `poisson_ratio = 0.3\nyield_strength = ${YIELD_PA}`)
  .concat('\n[[point]]\nname = "가운데"\npart = "inner"\nposition = [0.018, 0.018, 0.005]\n');

async function main() {
  fs.copyFileSync(path.join(root, 'examples/step/press_fit.step'), path.join(project, 'rings.step'));
  fs.writeFileSync(path.join(project, 'rings.toml'), CASE);
  const server = spawn('julia', ['--startup-file=no', `--project=${root}`, path.join(root, 'bin/nuri.jl'), 'gui', project, '--port', '8777', '--no-browser'], { stdio: ['ignore', 'pipe', 'inherit'] });
  const address = await new Promise((found, failed) => {
    let text = '';
    server.stdout.on('data', (part) => { text += part; const line = text.match(/http:\S+/); if (line) found(line[0]); });
    server.on('exit', () => failed(new Error('서버가 켜지지 않았습니다')));
  });
  const browser = await chromium.launch();
  const problems = [];
  const step = async (name, work) => { await work(); console.log('통과:', name); };
  try {
    const page = await browser.newPage({ viewport: { width: 1440, height: 900 }, deviceScaleFactor: 2 });
    page.on('console', (message) => message.type() === 'error' && problems.push(message.text()));
    page.on('pageerror', (error) => problems.push(error.stack));
    const picture = async (name) => pictures && page.screenshot({ path: path.join(pictures, `${name}.png`) });
    const conditions = page.locator('#panel-conditions'), results = page.locator('#panel-results');
    const curve = conditions.getByLabel('항복한 뒤의 재질'), own = conditions.getByLabel('outer의 재질');
    const operation = (name, input) => page.evaluate(async ([name, input]) => { const reply = await fetch(`/api/${name}`, { method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify(input) }); return reply.json(); }, [name, input]);
    // 케이스 파일이 `test`를 만족할 때까지 기다린다.
    const written = async (test) => {
      for (let turns = 0; turns < 100; turns += 1) {
        if (test((await operation('case_read', { path: 'rings.toml' })).data)) return;
        await page.waitForTimeout(100);
      }
      assert.fail(`케이스에 적히지 않았습니다: ${test}`);
    };
    const outer = (data) => data.part?.find((entry) => entry.name === 'outer')?.material;

    await page.goto(`${address}?file=rings.toml`);
    await page.waitForFunction(() => window.nuri?.case?.data?.contact);
    await step('항복한 뒤의 재질을 고르면 재질을 따로 정한 부품은 그 재질의 항복 강도를 쓴다', async () => {
      await curve.selectOption('flat');
      await written((data) => data.material.plastic_stress?.[0] === YIELD_PA && data.material.plastic_strain[1] === 0.1);
      assert.equal(await conditions.getByLabel('하중을 주는 차례').count(), 0); // 억지로 끼우기만 하므로 키울 하중이 없다.
      await page.evaluate(() => window.nuri.case.edit([{ set: 'body.gravity', value: [0, 0, -9.81] }]));
      await conditions.getByLabel('하중을 주는 차례').waitFor();
      await page.evaluate(() => window.nuri.case.edit([{ remove: 'body' }]));
      await conditions.getByLabel('하중을 주는 차례').waitFor({ state: 'detached' });
      await own.selectOption('S355');
      await written((data) => outer(data)?.plastic_stress?.[0] === 355e6 && outer(data).plastic_strain[1] === 0.1);
      await conditions.getByText('재질을 따로 정한 부품은 그 재질의 항복 강도를 씁니다.').waitFor();
      await curve.selectOption('hardening');
      await written((data) => data.material.plastic_stress[1] === 200e6 && outer(data).plastic_stress[1] === 460e6);
      // 직접 적은 시험 값은 다른 재질의 부품에 물려주지 않는다.
      await curve.selectOption('points');
      await written((data) => data.material.plastic_stress.length === 3 && outer(data).plastic_stress.length === 2);
      await curve.selectOption('none');
      await written((data) => !('plastic_stress' in data.material) && outer(data).name === 'S355' && !('plastic_stress' in outer(data)));
      await curve.selectOption('flat');
      await written((data) => data.material.plastic_strain?.[1] === 0.1 && outer(data).plastic_stress?.[0] === 355e6);
      await page.evaluate(() => document.querySelector('[aria-label="항복한 뒤의 재질"]').scrollIntoView());
      await picture('contact-yielding-conditions');
    });
    await step('풀면 부품마다의 영구 변형률로 판정하고 3D에 그린다', async () => {
      await results.getByRole('button', { name: '풀기' }).click();
      await results.getByRole('status').waitFor();
      await results.getByRole('status').waitFor({ state: 'detached', timeout: 590000 });
      const { runs } = await operation('run_list', { path: 'rings.toml' });
      assert.equal(runs[0].state, 'done');
      const stored = await operation('result_read', { run_id: runs[0].run_id });
      const amounts = Object.fromEntries(stored.quantities.map((entry) => [entry.name, entry.value]));
      assert.ok(amounts.inner_max_plastic_strain > 1e-5 && amounts.inner_max_plastic_strain < 0.01, `${amounts.inner_max_plastic_strain}`);
      assert.equal(amounts.outer_max_plastic_strain, 0);
      assert.ok(Math.abs(amounts.inner_max_von_mises / YIELD_PA - 1) < 0.01);
      assert.equal(stored.judgement.verdict, 'ok', JSON.stringify(stored.judgement));
      await results.getByText('기준을 만족합니다').waitFor();
      await page.locator('.legend').getByText('영구 변형률').waitFor({ timeout: 60000 });
      const text = `${Number((100 * amounts.inner_max_plastic_strain).toPrecision(3))} %`;
      // 조립품 전체의 값과 안쪽 고리의 값
      assert.ok(await results.getByText(text, { exact: true }).count() === 2, `${text}: ${await results.innerText()}`);
      // 케이스에 정한 점의 값
      await results.getByText('가운데: 응력의 성분').waitFor();
      await results.getByText(/^xx .* MPa$/).waitFor();
      await picture('contact-yielding-results');
      await results.getByRole('button', { name: '접촉 압력', exact: true }).click();
      await page.locator('.legend').getByText('접촉 압력').waitFor();
      await results.getByRole('button', { name: '단면의 영구 변형률' }).click();
      await page.locator('.legend').getByText('단면의 영구 변형률').waitFor();
      await picture('contact-yielding-section');
    });
    assert.deepEqual(problems, []);
    console.log('조립품의 영구 변형 시험을 모두 통과했습니다.');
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
