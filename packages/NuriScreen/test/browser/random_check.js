// 끝에 일정한 힘이 걸린 판을 화면에서 트럭의 짐칸처럼 불규칙하게 흔든다: 세기의 표를 적고, 풀고, 3D 색과 그래프를 보고, 흔드는 시간으로 피로를 판정한다.
// 사용: node packages/NuriScreen/test/browser/random_check.js [화면 사진을 둘 폴더]. 풀이 때문에 3분쯤 걸린다.

const { spawn } = require('node:child_process');
const fs = require('node:fs');
const os = require('node:os');
const path = require('node:path');
const assert = require('node:assert/strict');
const { chromium, devices } = require('playwright');

const root = path.resolve(__dirname, '../../../..');
const pictures = process.argv[2];
const project = fs.mkdtempSync(path.join(os.tmpdir(), 'nuri-random-'));
const casePath = 'cases/실은 판.toml';
const G2 = 9.80665 ** 2;
// z 방향 0.02 g²/Hz로 흔들 때 끝 가운데의 z 변위 1σ (m). benchmarks/calculix/solid3d_random/README.md (h = 1.2 mm)는 z 방향 성분 0.8, 세기 1 (m/s²)²/Hz의 값이라 그 비로 바꾼다.
const CALCULIX_M = (8.87e-6 / 0.8) * Math.sqrt(0.02 * G2);

async function main() {
  fs.copyFileSync(path.join(root, 'examples/step/plate_hole.step'), path.join(project, 'plate.step'));
  const server = spawn('julia', ['--startup-file=no', `--project=${root}`, path.join(root, 'bin/nuri.jl'), 'gui', project, '--port', '8774', '--no-browser'], { stdio: ['ignore', 'pipe', 'inherit'] });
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
    const page = await browser.newPage({ viewport: { width: 1440, height: 900 }, deviceScaleFactor: 2 });
    listen(page);
    await page.goto(address);
    await page.waitForFunction(() => window.nuri?.look);
    const conditions = page.locator('#panel-conditions'), results = page.locator('#panel-results'), notice = page.locator('#notice');
    const operation = (name, input) => page.evaluate(async ([name, input]) => { const reply = await fetch(`/api/${name}`, { method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify(input) }); return reply.json(); }, [name, input]);
    const read = async () => (await operation('case_read', { path: casePath })).data;
    const written = async (test) => { for (let turn = 0; turn < 100; turn++) { if (test(await read())) return; await page.waitForTimeout(50); } assert.fail(`${test}: ${JSON.stringify(await read())}`); };
    const select = (test) => page.evaluate((source) => window.nuri.select(window.nuri.shape.shapes[0].faces.filter(new Function('face', `return ${source}`)).map((face) => ({ shape: 0, number: face.number }))), test);
    const picture = (name, from = page) => pictures && from.screenshot({ path: path.join(pictures, `${name}.png`) });
    const type = async (where, label, value) => { await where.getByLabel(label, { exact: true }).fill(value); await page.keyboard.press('Enter'); };
    const spectrum = (data) => (data.base?.acceleration_spectrum ?? []).map(([hertz, density]) => [hertz, Number((density / G2).toPrecision(6))]);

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

    await step('불규칙한 진동 해석을 만들고 세기의 표를 적는다', async () => {
      await page.click('[data-path="plate.step"]');
      await conditions.getByLabel('해석의 이름').fill('실은 판');
      await conditions.getByRole('button', { name: '불규칙한 진동 해석 만들기' }).click();
      await conditions.getByText('바닥을 흔드는 세기를 정하십시오.').waitFor();
      await conditions.getByLabel('재질', { exact: true }).selectOption('S355');
      await written((data) => data.material?.fatigue_group === 'steel');
      await select('face.normal && face.normal[0] < -0.9');
      await conditions.getByRole('button', { name: '고정하기' }).click();
      await written((data) => data.fixed?.length === 1);
      await conditions.getByRole('button', { name: '트럭 운송 표 넣기' }).click();
      await written((data) => String(spectrum(data)) === '10,0.015,40,0.015,500,0.00015' && String(data.base.direction) === '0,0,1');
      await conditions.getByText('흔들리는 가속도의 1σ: 1.04 g').waitFor();
      await conditions.getByText('빠진 조건이 없습니다').waitFor();
      await conditions.getByText('바닥 흔들기').evaluate((element) => element.scrollIntoView());
      await picture('random-truck');
    });
    await step('틀린 표는 알리고 앞의 표를 둔다. 엑셀에서 복사한 표를 붙여 넣는다', async () => {
      await type(conditions, '흔드는 세기의 진동수 2', '5');
      await notice.getByText('진동수는 점점 커져야 합니다.').waitFor();
      assert.equal(String(spectrum(await read())), '10,0.015,40,0.015,500,0.00015');
      await conditions.getByRole('button', { name: '흔드는 세기의 줄 더하기' }).click();
      await written((data) => data.base.acceleration_spectrum.length === 4 && data.base.acceleration_spectrum[3][0] === 1000);
      await conditions.getByRole('button', { name: '흔드는 세기의 줄 2 지우기' }).click();
      await written((data) => data.base.acceleration_spectrum.length === 3);
      await conditions.getByLabel('흔드는 세기 1', { exact: true }).evaluate((element) => {
        const clipboardData = new DataTransfer();
        clipboardData.setData('text', '20\t0.02\n2000\t0.02');
        element.dispatchEvent(new ClipboardEvent('paste', { clipboardData, bubbles: true, cancelable: true }));
      });
      await written((data) => String(spectrum(data)) === '20,0.02,2000,0.02');
      await conditions.getByText('흔들리는 가속도의 1σ: 6.29 g').waitFor();
      await conditions.getByLabel('흔드는 방향').selectOption('y');
      await written((data) => String(data.base.direction) === '0,1,0');
      await conditions.getByLabel('흔드는 방향').selectOption('z');
      await written((data) => String(data.base.direction) === '0,0,1');
    });
    await step('늘 걸려 있는 힘을 더하고 요소를 고르게 둔다', async () => {
      await select('face.normal && face.normal[0] > 0.9');
      await conditions.getByLabel('힘의 방향').selectOption('5');
      await conditions.getByLabel('하중의 크기').fill('30');
      await conditions.getByRole('button', { name: '하중 더하기' }).click();
      await written((data) => String(data.load?.[0]?.force) === '0,0,-30');
      // 화면의 시험이므로 최대 응력 근처의 요소를 나누지 않고 빨리 푼다. 재료는 CalculiX의 판과 같게 한다.
      await page.evaluate(() => window.nuri.case.edit([{ set: 'mesh.element_size', value: 0.005 }, { set: 'mesh.stress_refinement', value: false }, { set: 'material.youngs_modulus', value: 200e9 }, { set: 'material.density', value: 7800 },
        { set: 'point', value: [{ name: '끝', position: [0.05, 0, 0] }] }]));
      await written((data) => data.point?.length === 1);
      await picture('random-conditions');
    });
    await step('풀면 1σ와 3σ, 3D 색, 진동수마다의 세기가 나온다', async () => {
      await results.getByRole('button', { name: /풀기$/ }).click();
      await page.waitForFunction(() => window.nuri.result.isShown, null, { timeout: 400000 });
      const found = await page.evaluate(() => Object.fromEntries(window.nuri.result.shown.quantities.map((entry) => [entry.name, entry.value])));
      console.log(`  끝의 변위 1σ ${(1e6 * found['끝_rms_displacement']).toFixed(3)} µm / CalculiX ${(1e6 * CALCULIX_M).toFixed(3)} µm, 응력 1σ ${(found.max_rms_von_mises / 1e6).toFixed(2)}, 3σ ${(found.max_peak_von_mises / 1e6).toFixed(2)} MPa`);
      assert.ok(Math.abs(found['끝_rms_displacement'] / CALCULIX_M - 1) < 0.03);
      const shown = () => page.evaluate(() => { const { name, loaded } = window.nuri.result; return { name, limit: loaded.fields.find((entry) => entry.name === name).limit }; });
      assert.ok(await coloredShare() > 0.1, '부품이 3D에 색으로 보인다');
      assert.deepEqual(await shown(), { name: 'peak_von_mises', limit: found.max_peak_von_mises });
      await results.getByRole('heading', { name: '진동수마다의 세기' }).waitFor();
      await results.getByText('일정한 응력 + 흔들리는 응력의 3σ, 최대', { exact: true }).waitFor();
      await picture('random-stress');
      await results.getByRole('button', { name: '흔들리는 응력 (1σ)', exact: true }).click();
      await page.waitForFunction(() => window.nuri.result.name === 'rms_von_mises');
      assert.equal((await shown()).limit, found.max_rms_von_mises);
      await results.getByRole('button', { name: '변위 (1σ)', exact: true }).click();
      await page.waitForFunction(() => window.nuri.result.name === 'rms_displacement');
      await results.getByText('가장 크게 흔들리는 모양으로 움직입니다').waitFor();
      await results.getByRole('button', { name: '멈추기' }).click();
      const [x, y] = await page.evaluate(() => { const { view, result } = window.nuri, place = [0.045, 0, 0.005]; const box = view.canvas.getBoundingClientRect(), [across, down] = view.project(place.map((part, axis) => part + result.moveAt(place)[axis] * result.swell)); return [box.left + across, box.top + down]; });
      await page.mouse.click(x, y);
      await results.getByText(/^변위 \(1σ\) [\d.e-]+ (mm|µm)/).waitFor();
      await results.getByRole('button', { name: '단면의 응력 (3σ)', exact: true }).click();
      await page.waitForFunction(() => window.nuri.result.name === 'peak_von_mises_inside');
      await results.getByRole('button', { name: '응력 (3σ)', exact: true }).click();
      await page.waitForFunction(() => window.nuri.result.name === 'peak_von_mises');
      await results.getByRole('heading', { name: '진동수마다의 세기' }).evaluate((element) => element.scrollIntoView());
      await picture('random-density');
    });
    await step('흔드는 시간을 적으면 피로로 판정한다. 다시 풀지 않는다', async () => {
      const run = await page.evaluate(() => window.nuri.result.shown.run_id), judgement = async () => (await operation('result_read', { run_id: run })).judgement;
      const verdict = results.locator('.verdict');
      await verdict.getByText('판정하지 못합니다').waitFor(); // 흔드는 시간이 없다.
      const before = await judgement();
      assert.ok(before.fatigue.life_s > 0 && !before.fatigue.safety_factor);
      await type(results, '흔드는 시간', '1');
      await written((data) => data.criteria.shaking_time === 3600);
      await results.getByText(/^피로의 여유 /).waitFor();
      const hour = (await judgement()).fatigue.safety_factor;
      await type(results, '흔드는 시간', '1000');
      await written((data) => data.criteria.shaking_time === 3600000);
      const long = (await judgement()).fatigue.safety_factor;
      console.log(`  피로의 여유: 1시간 ${hour.toFixed(2)}배, 1000시간 ${long.toFixed(2)}배`);
      assert.ok(long < hour);
      await type(results, '안전 기준', '50');
      await verdict.getByText('기준보다 약합니다').waitFor();
      await type(results, '안전 기준', '1.5');
      await type(results, '흔드는 시간', '1');
      await written((data) => data.criteria.shaking_time === 3600);
      await verdict.evaluate((element) => element.scrollIntoView());
      await page.waitForTimeout(300);
      await picture('random-judgement');
      assert.equal(await page.evaluate(() => window.nuri.result.shown.is_current), true);
    });
    await step('움직임을 줄인 휴대폰에서는 멈춘 모양을 보인다', async () => {
      const context = await browser.newContext({ ...devices['iPhone 13'], reducedMotion: 'reduce' }), phone = await context.newPage();
      listen(phone);
      await phone.goto(`${address}?file=${encodeURIComponent(casePath)}`);
      await phone.locator('#panel-results').getByRole('button', { name: '변위 (1σ)', exact: true }).click();
      await phone.locator('.legend').waitFor();
      assert.equal(await phone.evaluate(() => window.nuri.result.isSwinging), false);
      await picture('random-phone', phone);
      await context.close();
    });
    assert.deepEqual(problems, []);
    console.log('불규칙한 진동 시험을 모두 통과했습니다.');
  } catch (error) {
    if (problems.length) console.error(problems);
    if (pictures) await browser.contexts()[0]?.pages()[0]?.screenshot({ path: path.join(pictures, 'random-failed.png') });
    throw error;
  } finally {
    await browser.close();
    server.kill();
    fs.rmSync(project, { recursive: true, force: true });
  }
}

main().catch((error) => { console.error(error); process.exit(1); });
