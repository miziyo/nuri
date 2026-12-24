// 억지로 끼운 고리 두 개를 화면에서만 흔든다: 해석 만들기, 접촉과 조건 정하기, 풀기, 부품마다의 판정과 합친 응력 보기. 응력은 라메 식과 견준다.
// 사용: node packages/NuriScreen/test/browser/contact_shake_check.js [화면 사진을 둘 폴더]

const { spawn } = require('node:child_process');
const fs = require('node:fs');
const os = require('node:os');
const path = require('node:path');
const assert = require('node:assert/strict');
const { chromium } = require('playwright');

const root = path.resolve(__dirname, '../../../..');
const pictures = process.argv[2];
const project = fs.mkdtempSync(path.join(os.tmpdir(), 'nuri-contact-shake-'));
// examples/step/press_fit.step: 1/4 고리 두 개. 반지름 (mm)은 20 ~ 30.03과 30 ~ 45, 겹침은 0.03, 길이는 10이다.
const [R1, R2, R3, OVERLAP] = [20, 30, 45, 0.03];
const E_MPA = 210e3; // 재질 표의 S355
const SHAKING_MPA = 10; // 바깥 면을 누르는 압력의 흔들리는 크기
const square = (value) => value ** 2;
const PRESS_MPA = OVERLAP * E_MPA / (R2 * ((square(R3) + square(R2)) / (square(R3) - square(R2)) + (square(R2) + square(R1)) / (square(R2) - square(R1))));
// 안쪽 고리의 안쪽 면에는 둘레 방향의 응력만 있다. 진동수가 고유 진동수보다 훨씬 낮아서 정적인 답과 같다.
const STEADY_MPA = 2 * PRESS_MPA * square(R2) / (square(R2) - square(R1));
const AMPLITUDE_MPA = 2 * SHAKING_MPA * square(R3) / (square(R3) - square(R1));

async function main() {
  fs.copyFileSync(path.join(root, 'examples/step/press_fit.step'), path.join(project, 'rings.step'));
  const server = spawn('julia', ['--startup-file=no', `--project=${root}`, path.join(root, 'bin/nuri.jl'), 'gui', project, '--port', '8763', '--no-browser'], { stdio: ['ignore', 'pipe', 'inherit'] });
  const address = await new Promise((found, failed) => {
    let text = '';
    server.stdout.on('data', (part) => { text += part; const line = text.match(/http:\S+/); if (line) found(line[0]); });
    server.on('exit', () => failed(new Error('서버가 켜지지 않았습니다')));
  });
  const browser = await chromium.launch();
  const problems = [];
  const step = async (name, work) => { await work(); console.log('통과:', name); };
  let page;
  try {
    page = await browser.newPage({ viewport: { width: 1440, height: 900 }, deviceScaleFactor: 2 });
    page.on('console', (message) => message.type() === 'error' && problems.push(message.text()));
    page.on('pageerror', (error) => problems.push(error.stack));
    await page.goto(address);
    await page.waitForFunction(() => window.nuri?.look);
    const conditions = page.locator('#panel-conditions'), results = page.locator('#panel-results');
    const picture = (name) => pictures && page.screenshot({ path: path.join(pictures, `${name}.png`) });
    const written = async (test) => {
      for (let turn = 0; turn < 60; turn += 1) {
        const data = await page.evaluate(() => window.nuri.case.data);
        if (data && test(data)) return;
        await page.waitForTimeout(200);
      }
      assert.fail(`케이스에 적히지 않았습니다: ${test}`);
    };
    const select = (test) => page.evaluate((source) => { const chosen = window.nuri.shape.shapes[0].faces.filter(new Function('face', `return ${source}`)); window.nuri.select(chosen.map((face) => ({ shape: 0, number: face.number }))); return chosen.length; }, test);

    await step('조립품에서 흔들기 해석을 만들고 접촉을 고른다', async () => {
      await page.click('[data-path="rings.step"]');
      await conditions.getByRole('button', { name: '접촉 해석 만들기' }).waitFor();
      assert.equal(await conditions.getByRole('button', { name: '구조 해석 만들기' }).count(), 0);
      await conditions.getByRole('button', { name: '흔들기 해석 만들기' }).click();
      await conditions.getByText('0.03 mm 겹침').waitFor({ timeout: 60000 });
      await conditions.getByText('조이는 압력이 생기지 않습니다').waitFor(); // 자동은 붙임이다.
      await conditions.getByLabel(/접촉의 종류$/).selectOption('frictionless');
      await written((data) => data.contact?.[0]?.type === 'frictionless');
      await conditions.getByLabel('재질', { exact: true }).selectOption('S355');
      await written((data) => data.material?.tensile_strength > 0);
    });
    await step('대칭면을 고정하고, 바깥 면을 누르는 압력을 흔든다', async () => {
      for (const [index, axis] of [0, 1, 2].entries()) {
        assert.equal(await select(`face.normal && face.normal[${axis}] < -0.9`), 2);
        await conditions.getByRole('button', { name: '고른 면 2개 고정하기' }).click();
        await written((data) => data.fixed?.length === index + 1);
        for (const other of ['x', 'y', 'z'].filter((_, at) => at !== axis)) {
          await conditions.getByLabel(`고정 ${index + 1}의 ${other} 방향`).uncheck();
          await written((data) => !(data.fixed[index].components ?? ['x', 'y', 'z']).includes(other));
        }
      }
      for (const [label, value] of [['처음 진동수', '100'], ['끝 진동수', '1000']]) {
        await conditions.getByLabel(label).fill(value);
        await page.keyboard.press('Enter');
      }
      await written((data) => String(data.analysis?.frequency_range) === '100,1000');
      await conditions.getByText('고정한 면을 흔들지, 면에 흔드는 힘을 줄지 정하십시오.').waitFor();
      const outer = await page.evaluate((radius) => { const { shape, select } = window.nuri, found = shape.shapes[0].faces.filter((face) => Math.abs((face.radius_m ?? face.radius ?? 0) - radius) < 1e-6); select.call(window.nuri, found.map((face) => ({ shape: 0, number: face.number }))); return found.length; }, R3 / 1000);
      assert.equal(outer, 1);
      await conditions.getByLabel('하중의 종류').selectOption('pressure');
      await conditions.getByLabel('하중의 크기').fill(String(SHAKING_MPA));
      await conditions.getByRole('button', { name: '하중 더하기' }).click();
      await written((data) => data.load?.[0]?.pressure === SHAKING_MPA * 1e6 && !data.load[0].steady);
      await conditions.getByText('빠진 조건이 없습니다.').waitFor();
      await picture('contact-shake-conditions');
    });
    await step('풀면 부품마다 판정하고, 합친 응력이 라메 식과 3% 안에서 같다', async () => {
      await results.getByRole('button', { name: '풀기', exact: true }).click();
      await page.waitForFunction(() => window.nuri.result.isShown, null, { timeout: 270000 });
      const found = await page.evaluate(() => { const { shown, name, loaded } = window.nuri.result; return { name, judgement: shown.judgement, checks: shown.checks, amounts: Object.fromEntries(shown.quantities.map((entry) => [entry.name, entry.value / 1e6])),
        largest: loaded.arrays.combined_von_mises.reduce((most, value) => Math.max(most, value), 0) / 1e6, limit: loaded.fields.find((entry) => entry.name === 'combined_von_mises').limit / 1e6 }; });
      const total = STEADY_MPA + AMPLITUDE_MPA, inner = found.judgement.parts[0].name;
      console.log(`  안쪽 고리의 합친 응력 ${found.amounts[`${inner}_combined_max_von_mises`].toFixed(2)} MPa (라메 ${total.toFixed(2)}), 흔들리는 응력 ${found.amounts[`${inner}_max_von_mises`].toFixed(2)} MPa (라메 ${AMPLITUDE_MPA.toFixed(2)})`);
      assert.equal(found.name, 'combined_von_mises');
      assert.ok(Math.abs(found.amounts[`${inner}_combined_max_von_mises`] / total - 1) < 0.03);
      assert.ok(Math.abs(found.amounts[`${inner}_max_von_mises`] / AMPLITUDE_MPA - 1) < 0.03);
      assert.ok(Math.abs(found.largest / found.limit - 1) < 0.05, `${found.largest} ${found.limit}`);
      assert.equal(found.judgement.verdict, 'ok', JSON.stringify([found.judgement, found.checks]));
      assert.equal(found.judgement.parts.length, 2);
      await results.locator('.verdict').getByText('기준을 만족합니다').waitFor();
      assert.equal(await results.getByText(/^만족, 항복 [\d.]+배, 피로 [\d.]+배$/).count(), 2);
      await picture('contact-shake-stress');
    });
    await step('안전 기준을 올리면 가장 나쁜 부품을 알리고, 단면도 본다. 다시 풀지 않는다', async () => {
      await results.getByLabel('안전 기준').fill('3');
      await page.keyboard.press('Enter');
      await results.locator('.verdict').getByText('기준보다 약합니다').waitFor();
      await results.getByText('판정에서 가장 나쁜 부품은').waitFor();
      await results.getByRole('button', { name: '흔들리는 응력', exact: true }).click();
      await page.waitForFunction(() => window.nuri.result.name === 'von_mises');
      await results.getByRole('button', { name: '단면의 합친 응력' }).click();
      await page.waitForFunction(() => window.nuri.result.name === 'combined_von_mises_inside');
      await picture('contact-shake-section');
    });
    assert.deepEqual(problems, []);
  } catch (error) {
    if (problems.length) console.error(problems);
    if (pictures) await page?.screenshot({ path: path.join(pictures, 'contact-shake-failed.png') });
    throw error;
  } finally {
    await browser.close();
    server.removeAllListeners('exit');
    server.kill('SIGKILL');
    fs.rmSync(project, { recursive: true, force: true });
  }
}

main().then(() => console.log('조립품 흔들기 화면 시험을 모두 통과했습니다.'), (error) => { console.error(error); process.exitCode = 1; });
