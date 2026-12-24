// 갈라진 관에 들어오는 유량을 시간에 따라 바꾸는 흐름을 화면에서 푼다: 표를 적고, 되풀이하고, 풀어서 OpenFOAM과 견주고, 시각을 옮겨 본다.
// 사용: node packages/NuriScreen/test/browser/flow_time_check.js [화면 사진을 둘 폴더]. 풀이 때문에 2~3분 걸린다.

const { spawn } = require('node:child_process');
const fs = require('node:fs');
const os = require('node:os');
const path = require('node:path');
const assert = require('node:assert/strict');
const { chromium, devices } = require('playwright');

const root = path.resolve(__dirname, '../../../..');
const pictures = process.argv[2];
const project = fs.mkdtempSync(path.join(os.tmpdir(), 'nuri-flow-time-'));
const casePath = 'cases/흔들리는 관.toml';
// 기준은 OpenFOAM icoFoam의 값이다 (benchmarks/openfoam/tee_ramp.sh): 시각 (s), 압력 강하 (Pa), 가지로 나가는 몫.
const OPENFOAM = [[0, 0.1096, 0.261], [0.25, 1.117, 0.349], [0.5, 1.140, 0.383], [1, 0.1606, 0.340], [1.75, -1.310, 0.111], [2, -1.427, -0.496], [3, 0.0726, -0.287]];
const FACTORS = [[0, 1], [0.5, 2], [1.5, 2], [2, 0.5], [3, 0.5]]; // 시각 (s), 평균 속도 0.01 m/s에 곱하는 수
const CASE = `[case]
name = "흔들리는 관"
solver = "flow3d"

[geometry]
step = "tee.step"

[fluid]
density = 1000.0
viscosity = 1e-6

[[port]]
name = "들어오는 곳 1"
type = "inflow"
faces = [2]
velocity = 0.01

[[port]]
name = "나가는 곳 1"
type = "pressure"
faces = [3]
pressure = 0.0

[[port]]
name = "나가는 곳 2"
type = "pressure"
faces = [5]
pressure = 0.0

[grid]
cell_size = 9.09e-4
`;

async function main() {
  fs.copyFileSync(path.join(root, 'examples/step/pipe_tee.step'), path.join(project, 'tee.step'));
  const server = spawn('julia', ['--startup-file=no', `--project=${root}`, path.join(root, 'bin/nuri.jl'), 'gui', project, '--port', '8772', '--no-browser'], { stdio: ['ignore', 'pipe', 'inherit'] });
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
    const picture = (name, from = page) => pictures && from.screenshot({ path: path.join(pictures, `${name}.png`) });
    const type = async (label, value) => { await conditions.getByLabel(label, { exact: true }).fill(String(value)); await page.keyboard.press('Enter'); };
    const paste = (text) => conditions.getByLabel('들어오는 곳 1의 속도의 시각 1', { exact: true }).evaluate((input, text) => {
      const clipboardData = new DataTransfer();
      clipboardData.setData('text', text);
      input.dispatchEvent(new ClipboardEvent('paste', { clipboardData, bubbles: true, cancelable: true }));
    }, text);
    const near = (list, wanted) => list?.length === wanted.length && list.every((value, index) => Math.abs(value - wanted[index]) < 1e-6);

    const label = '들어오는 곳 1의 속도';
    await step('들어오는 속도를 시간에 따라 바꾼다', async () => {
      const created = await operation('case_create', { path: casePath, text: CASE });
      assert.deepEqual(created.check?.errors, []);
      await page.goto(`${address}?file=${encodeURIComponent(casePath)}`);
      await page.waitForFunction(() => window.nuri?.case?.data && window.nuri.shape);
      await conditions.getByRole('button', { name: `${label}: 시간에 따라 바꾸기` }).click();
      await written((data) => near(data.port[0].time_profile?.times, [0, 1]) && near(data.port[0].time_profile.factors, [1, 1]));
      await type(`${label}의 값 2`, 0.02);
      await written((data) => data.port[0].velocity === 0.02 && near(data.port[0].time_profile.factors, [0.5, 1]));
      await conditions.getByText('레이놀즈 수 약 200 (가장 빠를 때)').waitFor();
      await conditions.getByText('0.01~0.02 m/s (시간에 따라)').first().waitFor();
    });
    await step('갑자기 바뀌는 표는 적지 않고 까닭을 알린다', async () => {
      await type(`${label}의 시각 1`, 1);
      await notice.getByText('갑자기 바뀔 수 없습니다').or(notice.getByText('서로 다른 시각이 둘 이상')).waitFor();
      await conditions.getByLabel(`${label} 되풀이하기`).click();
      await notice.getByText('첫 값과 마지막 값이 같아야 합니다').waitFor();
      assert.ok(!await conditions.getByLabel(`${label} 되풀이하기`).isChecked());
      assert.ok(near((await read()).port[0].time_profile.times, [0, 1]));
    });
    await step('되풀이하는 표는 첫 값과 마지막 값이 함께 바뀐다', async () => {
      await paste('0\t0.01\r\n1\t0.02\r\n2\t0.01\r\n');
      await written((data) => near(data.port[0].time_profile.times, [0, 1, 2]));
      await conditions.getByLabel(`${label} 되풀이하기`).click(); // 답이 와야 켜지므로 check()는 쓰지 않는다.
      await written((data) => data.port[0].time_profile.repeat === true);
      await type(`${label}의 값 1`, 0.015);
      await written((data) => near(data.port[0].time_profile.factors, [0.75, 1, 0.75]));
      await page.locator('#panel-settings').getByText('주기').first().waitFor();
      await picture('flow-time-repeat');
      await conditions.getByLabel(`${label} 되풀이하기`).click();
      await written((data) => !data.port[0].time_profile.repeat);
    });
    await step('나가는 곳의 압력도 바꿨다가 되돌린다', async () => {
      const place = '나가는 곳 2의 압력';
      await conditions.getByRole('button', { name: `${place}: 시간에 따라 바꾸기` }).click();
      await conditions.getByLabel(`${place}의 값 2`).waitFor();
      await type(`${place}의 값 2`, 5);
      await written((data) => data.port[2].pressure === 5 && near(data.port[2].time_profile.factors, [0, 1]) && near(data.port[2].time_profile.times, [0, 2]));
      await conditions.getByRole('button', { name: `${place}: 시간에 따라 바꾸지 않기` }).click();
      await written((data) => !data.port[2].time_profile);
      await type(place, 0);
      await written((data) => data.port[2].pressure === 0);
    });
    await step('풀면 시간마다의 압력 강하와 유량이 OpenFOAM과 같다', async () => {
      await paste(FACTORS.map(([time, factor]) => `${time}\t${0.01 * factor}`).join('\r\n'));
      await written((data) => near(data.port[0].time_profile.times, FACTORS.map(([time]) => time)) && near(data.port[0].time_profile.factors, FACTORS.map(([, factor]) => factor / 2)));
      await picture('flow-time-conditions');
      await conditions.getByText('빠진 조건이 없습니다').waitFor();
      await results.getByRole('button', { name: '풀기' }).click();
      await page.locator('.legend').getByText('단면의 속도').waitFor({ timeout: 400000 });
      const runId = await page.evaluate(() => window.nuri.result.shown.run_id);
      const { series } = await operation('result_read', { run_id: runId, series: ['pressure_drop', '들어오는 곳 1_flow_rate_m3_s', '나가는 곳 2_flow_rate_m3_s', '들어오는 곳 1_pressure_Pa'] });
      const at = (name, time) => {
        const { values, along_values: times } = series.find((entry) => entry.name === name);
        const after = Math.max(1, times.findIndex((value) => value >= time - 1e-6)), [from, to] = [times[after - 1], times[after]];
        return values[after - 1] + ((values[after] - values[after - 1]) * (time - from)) / (to - from);
      };
      const largest = Math.max(...OPENFOAM.map(([, drop]) => Math.abs(drop)));
      for (const [time, drop, share] of OPENFOAM) {
        const found = at('들어오는 곳 1_pressure_Pa', time), foundShare = -at('나가는 곳 2_flow_rate_m3_s', time) / at('들어오는 곳 1_flow_rate_m3_s', time);
        console.log(`  ${time}초: 압력 강하 ${found.toFixed(4)} Pa (OpenFOAM ${drop}), 가지로 나가는 몫 ${foundShare.toFixed(3)} (OpenFOAM ${share})`);
        assert.ok(Math.abs(found - drop) < 0.03 * largest && Math.abs(foundShare - share) < 0.03);
      }
      for (const text of ['층류입니다', '시각 0의 값으로 오래 흐르던', '칸의 크기와 시간 간격을 두 배로', '들어온 유량과 나간 유량이 같습니다']) await results.getByText(text).waitFor();
      await results.getByText('압력 강하가 가장 큰 때').waitFor();
      await results.getByText('끝날 때 들어오는 곳 1의 유량').waitFor();
      await picture('flow-time-speed');
    });
    await step('시각을 옮기면 그림과 점의 값이 바뀐다', async () => {
      const slider = results.getByLabel('보는 시각'), peak = () => page.evaluate(() => { const { result } = window.nuri; return Math.max(...result.meshOf('speed').values); });
      await slider.fill('0');
      const first = await peak();
      await page.waitForFunction(() => window.nuri.result.moment === 0);
      const middle = await page.evaluate(() => window.nuri.result.times.findIndex((time) => time >= 1.4));
      await slider.fill(String(middle));
      const later = await peak();
      console.log(`  단면에서 가장 빠른 속도 ${first.toFixed(4)} -> ${later.toFixed(4)} m/s`);
      assert.ok(first > 0.018 && first < 0.021 && later > 1.6 * first);
      const [x, y] = await page.evaluate(() => {
        const { view, result } = window.nuri, box = view.canvas.getBoundingClientRect(), place = [0.015, 0, 0];
        place[result.section.axis] = result.section.place;
        const [across, down] = view.project(place);
        return [box.left + across, box.top + down];
      });
      await page.mouse.click(x, y);
      await results.locator('.points > li').waitFor();
      const history = await page.evaluate(() => window.nuri.result.points.list[0].values.speed.history);
      assert.equal(history.length, await page.evaluate(() => window.nuri.result.times.length));
      await results.locator('.curves').getByText('점 1').waitFor();
      await results.locator('.curves').getByText('압력 강하').waitFor();
      await results.locator('.curves').scrollIntoViewIfNeeded();
      await picture('flow-time-curves');
      await results.getByRole('button', { name: '벽의 압력' }).click();
      await page.locator('.legend').getByText('벽의 압력').waitFor();
      await results.getByRole('button', { name: '움직이기' }).click();
      await page.waitForFunction((before) => window.nuri.result.moment !== before, middle);
      await results.getByRole('button', { name: '멈추기' }).click();
      await picture('flow-time-wall');
    });
    await step('허용 압력 강하로 판정한다', async () => {
      const limit = results.getByLabel('허용 압력 강하', { exact: true });
      for (const [value, text] of [['3', '허용 압력 강하보다 작습니다'], ['1', '허용 압력 강하를 넘습니다']]) {
        await limit.fill(value);
        await page.keyboard.press('Enter');
        await results.getByText(text).waitFor();
      }
    });
    await step('휴대폰에서도 본다', async () => {
      const phone = await (await browser.newContext({ ...devices['iPhone 13'] })).newPage();
      listen(phone);
      await phone.goto(`${address}?file=${encodeURIComponent(casePath)}`);
      await phone.waitForFunction(() => window.nuri?.case?.data);
      assert.ok(await phone.evaluate(() => document.documentElement.scrollWidth <= innerWidth));
      await picture('flow-time-phone', phone);
    });
    assert.deepEqual(problems, []);
    console.log('시간에 따라 변하는 흐름의 시험을 모두 통과했습니다.');
  } catch (error) {
    if (problems.length) console.error(problems);
    if (pictures) await browser.contexts()[0]?.pages()[0]?.screenshot({ path: path.join(pictures, 'flow-time-failed.png') });
    throw error;
  } finally {
    await browser.close();
    server.kill();
    fs.rmSync(project, { recursive: true, force: true });
  }
}

main().catch((error) => { console.error(error); process.exit(1); });
