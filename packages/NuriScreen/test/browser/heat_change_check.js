// 구멍 벽의 온도와 주위 온도가 시간에 따라 변하는 판을 화면에서 푼다: 표를 적고, 고치고, 되풀이하고, 붙여 넣고, 풀어서 CalculiX와 견준다.
// 사용: node packages/NuriScreen/test/browser/heat_change_check.js [화면 사진을 둘 폴더]. 풀이 때문에 1~2분 걸린다.

const { spawn } = require('node:child_process');
const fs = require('node:fs');
const os = require('node:os');
const path = require('node:path');
const assert = require('node:assert/strict');
const { chromium, devices } = require('playwright');

const root = path.resolve(__dirname, '../../../..');
const pictures = process.argv[2];
const project = fs.mkdtempSync(path.join(os.tmpdir(), 'nuri-heat-change-'));
const casePath = 'cases/판 데웠다 식히기.toml';
// benchmarks/bench_heat3d.jl의 H8과 같은 판이다. CalculiX의 온도 (K): 시각 (s), 자리마다의 값.
const PLACES = [[0.03, 0, 0], [0, 0.02, 0], [0.04, -0.02, 0.004], [-0.02, -0.02, -0.004]];
const CALCULIX = [[10, [313.961, 352.400, 308.550, 354.909]], [20, [335.487, 347.375, 331.618, 355.431]], [30, [333.335, 327.330, 334.246, 328.407]]];
const CASE = `[case]
name = "판 데웠다 식히기"
solver = "heat3d_transient"

[geometry]
step = "plate.step"

[material]
conductivity = 200.0
density = 2700.0
specific_heat = 900.0

[time]
initial_temperature = 300.0
end_time = 30.0
`;

async function main() {
  fs.copyFileSync(path.join(root, 'examples/step/plate_hole.step'), path.join(project, 'plate.step'));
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
    const conditions = page.locator('#panel-conditions'), results = page.locator('#panel-results'), notice = page.locator('#notice');
    const operation = (name, input) => page.evaluate(async ([name, input]) => { const reply = await fetch(`/api/${name}`, { method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify(input) }); return reply.json(); }, [name, input]);
    const read = async () => (await operation('case_read', { path: casePath })).data;
    const written = async (test) => { for (let turn = 0; turn < 100; turn++) { if (test(await read())) return; await page.waitForTimeout(50); } assert.fail(`${test}: ${JSON.stringify(await read())}`); };
    const select = (test) => page.evaluate((source) => window.nuri.select(window.nuri.shape.shapes[0].faces.filter(new Function('face', `return ${source}`)).map((face) => ({ shape: 0, number: face.number }))), test);
    const picture = (name, from = page) => pictures && from.screenshot({ path: path.join(pictures, `${name}.png`) });
    const type = async (label, value) => { await conditions.getByLabel(label, { exact: true }).fill(String(value)); await page.keyboard.press('Enter'); };
    const near = (list, wanted) => list?.length === wanted.length && list.every((value, index) => Math.abs(value - wanted[index]) < 1e-6);

    await step('정해진 온도를 시간에 따라 바꾼다', async () => {
      assert.ok(!(await operation('case_create', { path: casePath, text: CASE })).error);
      await page.goto(`${address}?file=${encodeURIComponent(casePath)}`);
      await page.waitForFunction(() => window.nuri?.case?.data && window.nuri.shape);
      await select('face.kind === "cylinder"');
      await conditions.getByLabel('새 온도').fill('26.85');
      await conditions.getByRole('button', { name: '열 조건 더하기' }).click();
      await conditions.getByRole('button', { name: '열 조건 1의 온도: 시간에 따라 바꾸기' }).click();
      await written((data) => near(data.boundary?.[0].time_profile?.times, [0, 30]) && data.boundary[0].temperature === undefined);
      // 줄을 더하고 고친다. 연달아 고쳐도 앞에서 고친 값이 남는다.
      const add = conditions.getByRole('button', { name: '열 조건 1의 온도의 줄 더하기' });
      await type('열 조건 1의 온도의 시각 2', 5);
      await type('열 조건 1의 온도의 값 2', 126.85);
      await add.click();
      await written((data) => near(data.boundary[0].time_profile.times, [0, 5, 10]));
      await type('열 조건 1의 온도의 시각 3', 15);
      await written((data) => near(data.boundary[0].time_profile.times, [0, 5, 15]) && near(data.boundary[0].time_profile.values, [300, 400, 400]));
      await picture('heat-change-table');
      assert.ok(await conditions.locator('.curves canvas').first().evaluate((canvas) => canvas.width > 50));
    });
    await step('두 칸을 붙여 넣는다', async () => {
      await conditions.getByLabel('열 조건 1의 온도의 시각 1', { exact: true }).evaluate((input) => {
        const clipboardData = new DataTransfer();
        clipboardData.setData('text', '시각\t온도\r\n0\t26.85\r\n5\t126.85\r\n15\t126.85\r\n20\t46.85\r\n30\t46.85\r\n');
        input.dispatchEvent(new ClipboardEvent('paste', { clipboardData, bubbles: true, cancelable: true }));
      });
      await written((data) => near(data.boundary[0].time_profile.times, [0, 5, 15, 20, 30]) && near(data.boundary[0].time_profile.values, [300, 400, 400, 320, 320]));
    });
    await step('틀린 표는 적지 않고 까닭을 알린다', async () => {
      await type('열 조건 1의 온도의 시각 1', -1);
      await notice.getByText('시각은 0이나 0보다 커야 합니다.').waitFor();
      assert.equal((await read()).boundary[0].time_profile.times[0], 0);
      await page.evaluate(() => document.activeElement?.blur());
    });
    await step('주위 온도도 바꾼다', async () => {
      await select('face.normal && Math.abs(face.normal[2]) > 0.9');
      await conditions.getByLabel('열 조건의 종류').selectOption('convection');
      await conditions.getByLabel('식히는 것').selectOption('');
      await conditions.getByLabel('새 주위 온도').fill('26.85');
      await conditions.getByLabel('새 열전달 계수').fill('200');
      await conditions.getByRole('button', { name: '열 조건 더하기' }).click();
      await conditions.getByRole('button', { name: '열 조건 2의 주위 온도: 시간에 따라 바꾸기' }).click();
      await conditions.getByLabel('열 조건 2의 주위 온도의 값 2').waitFor();
      await type('열 조건 2의 주위 온도의 값 2', 56.85);
      await written((data) => near(data.boundary[1].time_profile?.values, [300, 330]) && data.boundary[1].h === 200);
      await conditions.getByText('빠진 조건이 없습니다').waitFor();
      await conditions.getByText('26.85~126.9 °C (시간에 따라)').first().waitFor();
      await picture('heat-change-conditions');
    });
    await step('풀면 시간마다의 온도가 CalculiX와 같다', async () => {
      await results.getByRole('button', { name: '풀기' }).click();
      await page.locator('.legend').getByText('온도', { exact: true }).waitFor({ timeout: 240000 });
      const runId = await page.evaluate(() => window.nuri.result.shown.run_id);
      const reply = await operation('result_probe', { run_id: runId, points: PLACES.map((point_m) => ({ point_m })) });
      // 남긴 시각 사이의 값은 직선으로 잇는다.
      const at = (history, time) => {
        const after = Math.max(1, reply.times_s.findIndex((value) => value >= time - 1e-6)), [from, to] = [reply.times_s[after - 1], reply.times_s[after]];
        return history[after - 1] + ((history[after] - history[after - 1]) * (time - from)) / (to - from);
      };
      let worst = 0;
      CALCULIX.forEach(([time, values]) => values.forEach((expected, number) => {
        const inner = reply.points[number].values.find((value) => value.name === 'temperature_inside');
        worst = Math.max(worst, Math.abs(at(inner.history, time) - expected));
      }));
      console.log(`  CalculiX와 가장 많이 다른 값 ${worst.toFixed(2)} °C`);
      assert.ok(worst < 1, String(worst));
      await results.locator('.curves').scrollIntoViewIfNeeded();
      await picture('heat-change-result');
    });
    await step('열을 켰다 끄기를 되풀이하고, 다시 숫자 하나로 돌린다', async () => {
      await select('face.normal && face.normal[0] > 0.9');
      await conditions.getByLabel('열 조건의 종류').selectOption('heat_flux');
      await conditions.getByLabel('새 열', { exact: true }).fill('60');
      await conditions.getByRole('button', { name: '열 조건 더하기' }).click();
      await conditions.getByRole('button', { name: '열 조건 3의 열: 시간에 따라 바꾸기' }).click();
      const label = '열 조건 3의 열의';
      await conditions.getByLabel(`${label} 시각 2`).waitFor();
      await type(`${label} 시각 2`, 5);
      await conditions.getByRole('button', { name: `${label} 줄 더하기` }).click();
      await conditions.getByLabel(`${label} 시각 3`).waitFor();
      await type(`${label} 시각 3`, 5); // 5초에 갑자기 끈다.
      await type(`${label} 값 3`, 0);
      await conditions.getByRole('button', { name: `${label} 줄 더하기` }).click();
      await conditions.getByLabel(`${label} 시각 4`).waitFor();
      await type(`${label} 시각 4`, 10);
      await conditions.getByLabel('열 조건 3의 열 되풀이하기').check();
      await written(({ boundary: [, , entry] }) => entry.time_profile?.repeat && near(entry.time_profile.times, [0, 5, 5, 10, 10]) && near(entry.time_profile.factors, [1, 1, 0, 0, 1]));
      assert.equal(await conditions.getByLabel(`${label} 시각 5`).count(), 0); // 처음으로 돌아가는 줄은 스스로 적은 것이라 보이지 않는다.
      const area = await page.evaluate(() => window.nuri.shape.shapes[0].faces.find((face) => face.normal && face.normal[0] > 0.9).area_m2);
      assert.ok(Math.abs((await read()).boundary[2].flux * area - 60) < 1e-6);
      await type(`${label} 값 1`, 80); // 처음 값을 고치면 끝의 값도 따라간다.
      await written(({ boundary: [, , entry] }) => near(entry.time_profile.factors, [1, 0.75, 0, 0, 1]));
      assert.ok(!(await operation('case_check', { path: casePath })).errors?.length);
      // 끝 시각에 갑자기 바뀌는 표를 되풀이해도 같은 시각은 두 번까지만 적는다.
      await conditions.getByLabel('열 조건 3의 열 되풀이하기').uncheck();
      await conditions.getByRole('button', { name: `${label} 줄 더하기` }).click();
      await conditions.getByLabel(`${label} 시각 5`).waitFor();
      await type(`${label} 시각 5`, 10);
      await type(`${label} 값 5`, 40);
      await written(({ boundary: [, , entry] }) => !entry.time_profile.repeat && near(entry.time_profile.factors, [1, 0.75, 0, 0, 0.5]));
      await conditions.getByLabel('열 조건 3의 열 되풀이하기').check();
      await written(({ boundary: [, , entry] }) => entry.time_profile.repeat && near(entry.time_profile.times, [0, 5, 5, 10, 10]) && near(entry.time_profile.factors, [1, 0.75, 0, 0, 1]));
      assert.ok(!(await operation('case_check', { path: casePath })).errors?.length);
      await conditions.getByLabel(`${label} 값 1`).scrollIntoViewIfNeeded();
      await picture('heat-change-repeat');
      await conditions.getByRole('button', { name: '열 조건 3의 열: 시간에 따라 바꾸지 않기' }).click();
      await written(({ boundary: [, , entry] }) => !entry.time_profile && Math.abs(entry.flux * area - 80) < 1e-6);
      await conditions.getByRole('button', { name: '열 조건 1의 온도: 시간에 따라 바꾸지 않기' }).click();
      await written(({ boundary: [entry] }) => !entry.time_profile && entry.temperature === 300);
    });
    await step('휴대폰에서도 본다', async () => {
      const phone = await (await browser.newContext({ ...devices['iPhone 13'] })).newPage();
      listen(phone);
      await phone.goto(`${address}?file=${encodeURIComponent(casePath)}`);
      await phone.waitForFunction(() => window.nuri?.case?.data);
      assert.ok(await phone.evaluate(() => document.documentElement.scrollWidth <= innerWidth));
      await picture('heat-change-phone', phone);
    });
    assert.deepEqual(problems, []);
    console.log('시간에 따라 변하는 조건의 시험을 모두 통과했습니다.');
  } catch (error) {
    if (problems.length) console.error(problems);
    if (pictures) await browser.contexts()[0]?.pages()[0]?.screenshot({ path: path.join(pictures, 'heat-change-failed.png') });
    throw error;
  } finally {
    await browser.close();
    server.kill();
    fs.rmSync(project, { recursive: true, force: true });
  }
}

main().catch((error) => { console.error(error); process.exit(1); });
