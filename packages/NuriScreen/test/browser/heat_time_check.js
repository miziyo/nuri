// 구멍 뚫린 판을 데우며 시간마다의 온도를 화면에서만 푼다: 처음 온도와 푸는 시간을 정하고, 풀고, 시각을 옮기며 온도를 보고, 허용 온도로 판정한다.
// 사용: node packages/NuriScreen/test/browser/heat_time_check.js [화면 사진을 둘 폴더]. 풀이 때문에 1~2분 걸린다.

const { spawn } = require('node:child_process');
const fs = require('node:fs');
const os = require('node:os');
const path = require('node:path');
const assert = require('node:assert/strict');
const { chromium, devices } = require('playwright');

const root = path.resolve(__dirname, '../../../..');
const pictures = process.argv[2];
const project = fs.mkdtempSync(path.join(os.tmpdir(), 'nuri-heat-'));
const casePath = 'cases/판 데우기.toml';
// benchmarks/bench_heat3d.jl의 H7과 같은 판이다. CalculiX의 온도 (K): 시각 (s), 자리마다의 값.
const PLACES = [[0.03, 0, 0], [0, 0.02, 0], [0.04, -0.02, 0.004], [-0.02, -0.02, -0.004]];
const CALCULIX = [[10, [319.367, 357.464, 313.357, 362.393]], [20, [338.863, 368.562, 333.898, 375.739]], [30, [350.652, 374.214, 346.762, 380.102]]];

async function main() {
  fs.copyFileSync(path.join(root, 'examples/step/plate_hole.step'), path.join(project, 'plate.step'));
  const server = spawn('julia', ['--startup-file=no', `--project=${root}`, path.join(root, 'bin/nuri.jl'), 'gui', project, '--port', '8751', '--no-browser'], { stdio: ['ignore', 'pipe', 'inherit'] });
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
    const end = conditions.getByLabel('푸는 시간');

    await step('시간에 따른 온도 해석을 만든다', async () => {
      await page.click('[data-path="plate.step"]');
      await conditions.getByLabel('해석의 이름').fill('판 데우기');
      await conditions.getByRole('button', { name: '시간에 따른 온도 해석 만들기' }).click();
      await conditions.getByText('푸는 시간을 적으십시오').waitFor();
      // 같은 일을 두 번 알리지 않는다.
      assert.equal(await conditions.locator('.todo li').filter({ hasText: 'end_time' }).count(), 0);
      assert.equal(await conditions.getByLabel('처음 온도').inputValue(), '20');
      await conditions.getByLabel('재질', { exact: true }).selectOption('S355');
      await written((data) => data.material?.density > 7000 && data.material.specific_heat > 400);
      if (!await conditions.getByLabel('열전도율').isVisible()) await conditions.getByText('값 보기와 고치기').click();
      for (const [name, value, key] of [['열전도율', 200, 'conductivity'], ['밀도', 2700, 'density'], ['비열', 900, 'specific_heat']]) {
        await conditions.getByLabel(name, { exact: true }).fill(String(value));
        await page.keyboard.press('Enter');
        await written(new Function('data', `return data.material.${key} === ${value}`));
      }
    });
    await step('처음 온도와 푸는 시간을 정한다', async () => {
      await conditions.getByLabel('처음 온도').fill('26.85');
      await page.keyboard.press('Enter');
      await written((data) => data.time.initial_temperature === 300);
      await conditions.getByLabel('시간의 단위').selectOption('분');
      await end.fill('2');
      await page.keyboard.press('Enter');
      await written((data) => data.time.end_time === 120);
      await conditions.getByLabel('시간의 단위').selectOption('초');
      await end.fill('50');
      await page.keyboard.press('Enter');
      await written((data) => data.time.end_time === 50);
    });
    await step('구멍은 뜨겁고 위아래는 식는다', async () => {
      const add = conditions.getByRole('button', { name: '열 조건 더하기' });
      await select('face.kind === "cylinder"');
      await conditions.getByLabel('새 온도').fill('126.85');
      await add.click();
      await written((data) => data.boundary?.[0]?.temperature === 400);
      await select('face.normal && Math.abs(face.normal[2]) > 0.9');
      await conditions.getByLabel('열 조건의 종류').selectOption('convection');
      await conditions.getByLabel('식히는 것').selectOption('');
      await conditions.getByLabel('새 주위 온도').fill('26.85');
      await conditions.getByLabel('새 열전달 계수').fill('200');
      await add.click();
      await written((data) => data.boundary?.[1]?.h === 200);
      await conditions.getByText('빠진 조건이 없습니다').waitFor();
      await picture('heat-time-conditions');
    });
    const points = results.locator('.points > li');
    await step('풀면 시간마다의 온도가 CalculiX와 같다', async () => {
      await results.getByRole('button', { name: '풀기' }).click();
      await page.locator('.legend').getByText('온도', { exact: true }).waitFor({ timeout: 240000 });
      for (const text of ['칸의 크기를 두 배로', '시간 간격']) await results.getByText(text).first().waitFor();
      const runId = await page.evaluate(() => window.nuri.result.shown.run_id);
      const reply = await operation('result_probe', { run_id: runId, points: PLACES.map((point_m) => ({ point_m })) });
      let worst = 0;
      CALCULIX.forEach(([time, values]) => values.forEach((expected, at) => {
        const inner = reply.points[at].values.find((value) => value.name === 'temperature_inside');
        worst = Math.max(worst, Math.abs(inner.history[reply.times_s.findIndex((value) => Math.abs(value - time) < 1e-6)] - expected));
      }));
      console.log(`  CalculiX와 가장 많이 다른 값 ${worst.toFixed(2)} °C`);
      assert.ok(worst < 1, String(worst));
    });
    await step('막대로 시각을 옮기면 3D와 이름표가 따라 바뀐다', async () => {
      const at = await page.evaluate(() => { const { view } = window.nuri, box = view.canvas.getBoundingClientRect(), [x, y] = view.project([0.03, 0, 0.005]); return [box.left + x, box.top + y]; });
      await page.mouse.click(...at);
      await points.first().waitFor();
      const label = () => page.locator('.view .label.pin').first().textContent();
      const last = await label();
      await results.getByLabel('보는 시각').fill('10');
      await page.locator('.legend').getByText('10초').waitFor();
      const early = await label(), number = (text) => Number(text.match(/: ([\d.]+)/)[1]);
      assert.ok(Math.abs(number(early) - (319.367 - 273.15)) < 1.5 && number(last) > number(early) + 20, `${early} / ${last}`);
      await results.getByText('가장 뜨거운 곳').first().waitFor();
      await picture('heat-time-early');
      await results.locator('.curves').scrollIntoViewIfNeeded();
      await picture('heat-time-curves');
    });
    await step('움직이면 끝까지 가고 멈춘다', async () => {
      await results.getByRole('button', { name: '움직이기' }).click();
      // 움직이는 동안에도 목록의 값이 이름표의 값과 같다.
      await page.waitForFunction(() => window.nuri.result.moment > 5);
      const [shown, listed, isMoving] = await page.evaluate(() => [document.querySelector('.view .label.pin').textContent.split(': ')[1], document.querySelector('.points > li p').textContent, !window.nuri.result.isLastTime]);
      assert.ok(isMoving && listed.includes(shown), `${shown} / ${listed}`);
      await page.waitForFunction(() => window.nuri.result.isLastTime, null, { timeout: 20000 });
      await results.getByRole('button', { name: '움직이기' }).waitFor();
      await picture('heat-time-last');
      await results.getByRole('button', { name: '단면의 온도' }).click();
      await results.getByLabel('보는 시각').fill('5');
      await page.locator('.legend').getByText('단면의 온도').waitFor();
      await picture('heat-time-section');
      // 표면 가까이의 안쪽 점도 그래프에는 안쪽의 온도가 나온다.
      await results.getByRole('button', { name: '점 1 빼기' }).click();
      const inner = await page.evaluate(() => { const { view } = window.nuri, box = view.canvas.getBoundingClientRect(), [x, y] = view.project([0.0495, 0, 0]); return [box.left + x, box.top + y]; });
      await page.mouse.click(...inner);
      await points.first().waitFor();
      await results.locator('.curve-names').getByText('점 1').waitFor();
      assert.ok(await page.evaluate(() => { const [entry] = window.nuri.result.points.list; return entry.isInside && 'temperature' in entry.values && entry.values.temperature_inside.history.length > 1; }));
      // 이름표의 온도는 그 자리의 색과 같은 값이다: 구멍에서 먼 끝이 가장 차다.
      const coldest = await page.evaluate(() => window.nuri.result.labels.find((label) => label.text.startsWith('최소')).point);
      assert.ok(coldest[0] > 0.045, String(coldest));
      assert.ok(await results.locator('.curve-names i').first().evaluate((key) => getComputedStyle(key).backgroundColor !== 'rgba(0, 0, 0, 0)'));
    });
    await step('허용 온도로 판정한다', async () => {
      await results.getByLabel('허용 온도').fill('130');
      await page.keyboard.press('Enter');
      await results.getByText('허용 온도보다 낮습니다').waitFor();
      await results.getByLabel('허용 온도').fill('120');
      await page.keyboard.press('Enter');
      await results.getByText('허용 온도를 넘습니다').waitFor();
    });
    await step('휴대폰에서도 본다', async () => {
      const phone = await (await browser.newContext({ ...devices['iPhone 13'] })).newPage();
      listen(phone);
      await phone.goto(`${address}?file=${encodeURIComponent(casePath)}`);
      await phone.waitForFunction(() => window.nuri?.case?.data);
      assert.ok(await phone.evaluate(() => document.documentElement.scrollWidth <= innerWidth));
      await picture('heat-time-phone', phone);
    });
    assert.deepEqual(problems, []);
    console.log('시간에 따른 온도 시험을 모두 통과했습니다.');
  } catch (error) {
    if (problems.length) console.error(problems);
    if (pictures) await browser.contexts()[0]?.pages()[0]?.screenshot({ path: path.join(pictures, 'heat-time-failed.png') });
    throw error;
  } finally {
    await browser.close();
    server.kill();
    fs.rmSync(project, { recursive: true, force: true });
  }
}

main().catch((error) => { console.error(error); process.exit(1); });
