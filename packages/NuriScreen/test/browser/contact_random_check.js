// 겹쳐 이은 판 두 장을 화면에서만 불규칙하게 흔든다: 해석 만들기, 접촉과 재질, 세기의 표, 풀기, 부품마다의 판정과 3D 색 보기. 끝의 변위는 CalculiX와 견준다.
// 사용: node packages/NuriScreen/test/browser/contact_random_check.js [화면 사진을 둘 폴더]. 풀이 때문에 3분쯤 걸린다.

const { spawn } = require('node:child_process');
const fs = require('node:fs');
const os = require('node:os');
const path = require('node:path');
const assert = require('node:assert/strict');
const { chromium } = require('playwright');

const root = path.resolve(__dirname, '../../../..');
const pictures = process.argv[2];
const project = fs.mkdtempSync(path.join(os.tmpdir(), 'nuri-contact-random-'));
const G2 = 9.80665 ** 2;
// y 방향으로 20~2000 Hz, 세기 1 (m/s²)²/Hz로 흔들 때 끝 가운데의 y 변위 1σ (m). benchmarks/calculix/solid3d_random_joined/README.md
const CALCULIX_M = 7.7871e-4;

async function main() {
  fs.copyFileSync(path.join(root, 'examples/step/lap_joint.step'), path.join(project, 'joint.step'));
  const server = spawn('julia', ['--startup-file=no', `--project=${root}`, path.join(root, 'bin/nuri.jl'), 'gui', project, '--port', '8776', '--no-browser'], { stdio: ['ignore', 'pipe', 'inherit'] });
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
    // 3D에서 색이 뚜렷한 자리의 비율. 배경과 결과가 없는 부품은 회색에 가깝다.
    const coloredShare = () => page.evaluate(() => {
      const { view } = window.nuri;
      view.draw();
      const gl = view.gl, cells = new Uint8Array(4 * view.canvas.width * view.canvas.height);
      gl.readPixels(0, 0, view.canvas.width, view.canvas.height, gl.RGBA, gl.UNSIGNED_BYTE, cells);
      let count = 0;
      for (let at = 0; at < cells.length; at += 4) if (Math.max(cells[at], cells[at + 1], cells[at + 2]) - Math.min(cells[at], cells[at + 1], cells[at + 2]) > 60) count++;
      return (4 * count) / cells.length;
    });

    await step('조립품에서 불규칙한 진동 해석을 만들고, 한쪽 끝을 고정한다', async () => {
      await page.click('[data-path="joint.step"]');
      await conditions.getByRole('button', { name: '불규칙한 진동 해석 만들기' }).click();
      await conditions.getByText(/^맞닿음, 마주 보는 넓이/).waitFor({ timeout: 60000 });
      await conditions.getByText('바닥을 흔드는 세기를 정하십시오.').waitFor();
      await conditions.getByLabel('재질', { exact: true }).selectOption('S355');
      await written((data) => data.material?.fatigue_group === 'steel');
      const count = await page.evaluate(() => {
        const chosen = window.nuri.shape.shapes[0].faces.filter((face) => face.normal && face.normal[2] < -0.9 && face.center_m[2] < 1e-6);
        window.nuri.select(chosen.map((face) => ({ shape: 0, number: face.number })));
        return chosen.length;
      });
      assert.equal(count, 1);
      await conditions.getByRole('button', { name: '고정하기' }).click();
      await written((data) => data.fixed?.length === 1);
    });
    await step('떨어질 수 있는 접촉에 누르는 것이 없으면 알린다', async () => {
      await conditions.getByLabel(/접촉의 종류$/).selectOption('friction');
      await conditions.getByText('누르는 것이 없습니다.').waitFor();
      await conditions.getByLabel(/접촉의 종류$/).selectOption('bonded');
      await written((data) => data.contact?.[0]?.type === 'bonded');
    });
    await step('세기의 표와 방향을 정한다', async () => {
      await conditions.getByRole('button', { name: '표 직접 적기' }).click();
      await written((data) => data.base?.acceleration_spectrum?.length === 2);
      await conditions.getByLabel('흔드는 방향').selectOption('y');
      await written((data) => String(data.base.direction) === '0,1,0');
      // 화면의 시험이므로 최대 응력 근처의 요소를 나누지 않고 빨리 푼다. 재료는 CalculiX의 판과 같게 한다.
      await page.evaluate(() => window.nuri.case.edit([{ set: 'mesh.element_size', value: 0.004 }, { set: 'mesh.stress_refinement', value: false }, { set: 'material.youngs_modulus', value: 200e9 }, { set: 'material.density', value: 7800 },
        { set: 'criteria.shaking_time', value: 3600 }, { set: 'point', value: [{ name: '끝', position: [0.02, 0.0015, 0.16] }] }]));
      await written((data) => data.point?.length === 1);
      await conditions.getByText('빠진 조건이 없습니다').waitFor();
      await conditions.getByRole('heading', { name: '바닥 흔들기' }).evaluate((element) => element.scrollIntoView());
      await picture('contact-random-conditions');
    });
    await step('풀면 부품마다 판정하고, 끝의 변위가 CalculiX와 3% 안에서 같다', async () => {
      await results.getByRole('button', { name: /풀기$/ }).click();
      await page.waitForFunction(() => window.nuri.result.isShown, null, { timeout: 400000 });
      const { amounts, judgement, name } = await page.evaluate(() => { const { shown, name } = window.nuri.result; return { name, judgement: shown.judgement, amounts: Object.fromEntries(shown.quantities.map((entry) => [entry.name, entry.value])) }; });
      const expected = CALCULIX_M * Math.sqrt(0.01 * G2);
      console.log(`  끝의 변위 1σ ${(1e3 * amounts['끝_rms_displacement']).toFixed(4)} mm / CalculiX ${(1e3 * expected).toFixed(4)} mm, 판정 ${JSON.stringify(judgement.parts)}`);
      assert.ok(Math.abs(amounts['끝_rms_displacement'] / expected - 1) < 0.03);
      assert.equal(name, 'peak_von_mises');
      assert.equal(judgement.parts.length, 2);
      assert.ok(await coloredShare() > 0.03, '부품이 3D에 색으로 보인다');
      assert.equal(await results.getByText(/^(만족|약함|판정 못 함), 항복 [\d.]+배, 피로 [\d.]+배$/).count(), 2);
      assert.equal(await results.getByText(/: 흔들리는 응력의 1σ, 최대$/).count(), 2);
      await picture('contact-random-stress');
      await results.getByRole('button', { name: '변위 (1σ)', exact: true }).click();
      await page.waitForFunction(() => window.nuri.result.name === 'rms_displacement');
      await results.getByRole('button', { name: '멈추기' }).click();
      assert.ok(await coloredShare() > 0.03);
      await picture('contact-random-move');
      await results.getByRole('button', { name: '단면의 응력 (3σ)', exact: true }).click();
      await page.waitForFunction(() => window.nuri.result.name === 'peak_von_mises_inside');
      await results.getByRole('heading', { name: '진동수마다의 세기' }).evaluate((element) => element.scrollIntoView());
      await picture('contact-random-density');
    });
    assert.deepEqual(problems, []);
  } catch (error) {
    if (problems.length) console.error(problems);
    if (pictures) await page?.screenshot({ path: path.join(pictures, 'contact-random-failed.png') });
    throw error;
  } finally {
    await browser.close();
    server.removeAllListeners('exit');
    server.kill('SIGKILL');
    fs.rmSync(project, { recursive: true, force: true });
  }
}

main().then(() => console.log('조립품의 불규칙한 진동 화면 시험을 모두 통과했습니다.'), (error) => { console.error(error); process.exitCode = 1; });
