// 겹쳐 이은 판 두 장의 고유 진동수를 화면에서만 구한다: 해석 만들기, 접촉과 고정 정하기, 풀기, 떨리는 모양 보기, 판정. 진동수는 CalculiX와 견준다.
// 사용: node packages/NuriScreen/test/browser/contact_vibration_check.js [화면 사진을 둘 폴더]

const { spawn } = require('node:child_process');
const fs = require('node:fs');
const os = require('node:os');
const path = require('node:path');
const assert = require('node:assert/strict');
const { chromium } = require('playwright');

const root = path.resolve(__dirname, '../../../..');
const pictures = process.argv[2];
const project = fs.mkdtempSync(path.join(os.tmpdir(), 'nuri-contact-vibration-'));
// 같은 형상을 붙인 CalculiX 값 (Hz). benchmarks/calculix/solid3d_lap_joint/README.md의 하중이 없는 값.
const CALCULIX = [48.385, 353.09, 417.40, 865.22, 1156.95, 1311.81];

async function main() {
  fs.copyFileSync(path.join(root, 'examples/step/lap_joint.step'), path.join(project, 'joint.step'));
  const server = spawn('julia', ['--startup-file=no', `--project=${root}`, path.join(root, 'bin/nuri.jl'), 'gui', project, '--port', '8767', '--no-browser'], { stdio: ['ignore', 'pipe', 'inherit'] });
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
    const select = (number) => page.evaluate((chosen) => window.nuri.select([{ shape: 0, number: chosen }]), number);
    const setting = (path) => page.evaluate(async (wanted) => {
      const reply = await fetch('/api/case_settings', { method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify({ path: window.nuri.case.path }) });
      return (await reply.json()).settings.find((entry) => entry.path === wanted)?.value;
    }, path);

    await step('조립품에서 진동 해석을 만들고 재질과 고정을 정한다', async () => {
      await page.click('[data-path="joint.step"]');
      await conditions.getByRole('button', { name: '진동 해석 만들기' }).click();
      await conditions.getByText('고정한 면이 없습니다').waitFor();
      await conditions.getByLabel(/접촉의 종류$/).waitFor({ timeout: 60000 });
      await conditions.getByLabel('재질', { exact: true }).selectOption('S355');
      await written((data) => data.material?.density > 7000);
      if (!await conditions.getByLabel('영률').isVisible()) await conditions.getByText('값 보기와 고치기').click();
      for (const [label, value] of [['영률', '200'], ['밀도', '7800']]) {
        await conditions.getByLabel(label).fill(value);
        await page.keyboard.press('Enter');
      }
      await written((data) => data.material.youngs_modulus === 200e9 && data.material.density === 7800);
      await select(5); // z = 0 끝
      await conditions.getByRole('button', { name: '고정하기' }).click();
      await conditions.getByText('빠진 조건이 없습니다').waitFor();
    });
    await step('떨어질 수 있는 접촉이면 누르는 것이 없다고 알린다', async () => {
      const type = conditions.getByLabel(/접촉의 종류$/);
      await type.selectOption('friction');
      await conditions.getByText('누르는 것이 없습니다').waitFor();
      await type.selectOption('');
      await written((data) => !data.contact?.length);
      await conditions.getByText('누르는 것이 없습니다').waitFor({ state: 'detached' });
      await picture('contact-vibration-conditions');
    });
    await step('풀면 진동수가 CalculiX와 1% 안에서 같고, 두 부품이 함께 떨린다', async () => {
      await results.getByRole('button', { name: '풀기', exact: true }).click();
      await page.waitForFunction(() => window.nuri.result.name === 'mode_1' && window.nuri.result.isSwinging, null, { timeout: 270000 });
      const found = await page.evaluate(() => {
        const { shown, loaded } = window.nuri.result, { vertex_face: faces, mode_1: moves } = loaded.arrays, largest = [0, 0];
        faces.forEach((face, at) => { const part = face <= 6 ? 0 : 1; largest[part] = Math.max(largest[part], Math.hypot(...moves.slice(3 * at, 3 * at + 3))); });
        return { largest, frequencies: shown.quantities.filter((entry) => /^frequency_\d+$/.test(entry.name)).map((entry) => entry.value) };
      });
      console.log('  진동수 (Hz):', found.frequencies.map((value) => value.toFixed(1)).join(', '), '/ CalculiX:', CALCULIX.join(', '));
      assert.equal(found.frequencies.length, CALCULIX.length);
      CALCULIX.forEach((expected, at) => assert.ok(Math.abs(found.frequencies[at] / expected - 1) < 0.01));
      assert.ok(Math.abs(found.largest[1] - 1) < 1e-3 && found.largest[0] > 0.2 && found.largest[0] < 0.8, String(found.largest)); // 끝이 있는 위 판이 더 움직인다.
      await picture('contact-vibration-mode-1');
      await results.getByRole('button', { name: /^2번 / }).click();
      await page.waitForFunction(() => window.nuri.result.name === 'mode_2');
    });
    await step('흔드는 진동수를 적으면 다시 풀지 않고 판정한다', async () => {
      for (const [value, text] of [['50', '흔드는 진동수에 가깝습니다'], ['150', '떨어져 있습니다']]) {
        await results.getByLabel('흔드는 진동수', { exact: true }).fill(value);
        await page.keyboard.press('Enter');
        await results.locator('.verdict').getByText(text).waitFor();
      }
      assert.equal(await page.evaluate(() => window.nuri.result.isShown), true);
      await picture('contact-vibration-judged');
    });
    await step('일정하게 당기는 하중을 주면 자동 설정이 그 응력을 넣는다', async () => {
      assert.equal(await setting('analysis.load_stress'), 'off');
      await select(12); // z = 160 끝
      await conditions.getByLabel('힘의 방향').selectOption({ label: '면을 당기는 방향' });
      await conditions.getByLabel('하중의 크기').fill('200');
      await conditions.getByRole('button', { name: '하중 더하기' }).click();
      await written((data) => data.load?.[0]?.force?.[2] === 200);
      assert.equal(await setting('analysis.load_stress'), 'on');
      await conditions.getByText('일정한 하중', { exact: true }).waitFor();
      await picture('contact-vibration-loaded');
    });
    assert.deepEqual(problems, []);
  } catch (error) {
    if (problems.length) console.error(problems);
    if (pictures) await page?.screenshot({ path: path.join(pictures, 'contact-vibration-failed.png') });
    throw error;
  } finally {
    await browser.close();
    server.removeAllListeners('exit');
    server.kill('SIGKILL');
    fs.rmSync(project, { recursive: true, force: true });
  }
}

main().then(() => console.log('조립품 진동 화면 시험을 모두 통과했습니다.'), (error) => { console.error(error); process.exitCode = 1; });
