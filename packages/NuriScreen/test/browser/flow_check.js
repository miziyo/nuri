// 갈라진 관의 흐름을 화면에서만 푼다: 면을 눌러 들어오는 곳과 나가는 곳을 정하고, 풀고, 단면을 옮기며 속도와 압력을 보고, 허용 압력 강하로 판정한다.
// 사용: node packages/NuriScreen/test/browser/flow_check.js [화면 사진을 둘 폴더]. 풀이 때문에 2~3분 걸린다.

const { spawn } = require('node:child_process');
const fs = require('node:fs');
const os = require('node:os');
const path = require('node:path');
const assert = require('node:assert/strict');
const { chromium, devices } = require('playwright');

const root = path.resolve(__dirname, '../../../..');
const pictures = process.argv[2];
const project = fs.mkdtempSync(path.join(os.tmpdir(), 'nuri-flow-'));
const casePath = 'cases/갈라진 관.toml';
// 기준은 OpenFOAM icoFoam의 값이다 (benchmarks/bench_flow3d_internal.jl의 I3, benchmarks/openfoam/tee.sh): 압력 강하 (Pa), 가지로 나가는 몫.
const OPENFOAM = { drop: 0.10933, share: 0.26059 };
const SPEED = 0.01; // 들어오는 평균 속도 (m/s)

async function main() {
  fs.copyFileSync(path.join(root, 'examples/step/pipe_tee.step'), path.join(project, 'tee.step'));
  const server = spawn('julia', ['--startup-file=no', `--project=${root}`, path.join(root, 'bin/nuri.jl'), 'gui', project, '--port', '8749', '--no-browser'], { stdio: ['ignore', 'pipe', 'inherit'] });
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
    const add = conditions.getByRole('button', { name: '더하기', exact: true });

    const pick = (number) => page.evaluate((number) => window.nuri.select(number ? [{ shape: 0, number }] : []), number);

    await step('관 속 흐름 해석을 만들고 유체를 고른다', async () => {
      await page.click('[data-path="tee.step"]');
      await conditions.getByLabel('해석의 이름').fill('갈라진 관');
      await conditions.getByRole('button', { name: '관 속 흐름 해석 만들기' }).click();
      await conditions.getByText('유체가 들어오는 면과 나가는 면을 정하십시오').waitFor();
      await conditions.getByText('유체를 고르십시오').waitFor();
      await conditions.getByLabel('유체', { exact: true }).selectOption('water-20C');
      await written((data) => data.fluid?.density === 998 && data.fluid.name === 'water-20C');
      // OpenFOAM과 같은 값으로 고친다.
      if (!await conditions.getByLabel('밀도').isVisible()) await conditions.getByText('값 보기와 고치기').click();
      await conditions.getByLabel('밀도').fill('1000');
      await page.keyboard.press('Enter');
      await written((data) => data.fluid.density === 1000 && data.fluid.name === undefined);
      await conditions.getByLabel('동점성 계수').fill('1');
      await page.keyboard.press('Enter');
      await written((data) => data.fluid.viscosity === 1e-6);
    });
    await step('굽은 면은 드나드는 곳이 될 수 없다', async () => {
      await select('face.kind === "cylinder"');
      await conditions.getByLabel('새 유량').fill('1');
      await add.click();
      await notice.getByText('한 평면의 면이어야 합니다').waitFor();
      assert.equal((await read()).port, undefined);
    });
    await step('면을 눌러 들어오는 곳과 나가는 곳을 정한다', async () => {
      await pick(2);
      await conditions.getByLabel('새 유량').fill('6');
      await add.click();
      await written((data) => data.port?.length === 1 && Math.abs(data.port[0].flow_rate - 1e-4) < 1e-15);
      await conditions.getByText('난류일 수 있습니다').waitFor(); // 레이놀즈 수 약 13000
      await picture('flow-turbulent');
      await conditions.getByText('유체가 나가는 면을 정하십시오').waitFor();
      await conditions.getByRole('button', { name: '포트 1 지우기' }).click();
      await written((data) => !data.port?.length);
      await page.waitForFunction(() => !window.nuri.case.data.port?.length); // 새 이름은 화면이 읽은 목록에서 정한다.
      await pick(2);
      await conditions.getByLabel('드나드는 곳의 종류').selectOption('inflow');
      await conditions.getByLabel('흐름을 정하는 값').selectOption('velocity');
      await conditions.getByLabel('새 속도').fill(String(SPEED));
      await add.click();
      await written((data) => data.port?.[0]?.velocity === SPEED);
      for (const [number, count] of [[3, 2], [5, 3]]) {
        await pick(number);
        await conditions.locator('form.pressure').waitFor(); // 들어오는 곳을 정한 뒤에는 나가는 곳이 처음 값이다.
        await add.click();
        await written(new Function('data', `return data.port.length === ${count}`));
      }
      assert.deepEqual((await read()).port.map((port) => port.name), ['들어오는 곳 1', '나가는 곳 1', '나가는 곳 2']);
      await conditions.getByText('빠진 조건이 없습니다').waitFor();
      assert.equal(await conditions.getByText('난류일 수 있습니다').count(), 0);
      await page.locator('#panel-settings').getByText('수력 지름').first().waitFor();
      await page.locator('#panel-settings').getByText(/^0\.62\d* mm$/).first().waitFor(); // 지름 10 mm에 칸 16개
      await picture('flow-conditions');
    });
    await step('풀면 압력 강하와 갈라진 유량이 OpenFOAM과 같다', async () => {
      await results.getByRole('button', { name: '풀기' }).click();
      await page.locator('.legend').getByText('단면의 속도').waitFor({ timeout: 400000 });
      for (const text of ['층류입니다', '더 바뀌지 않을 때까지', '들어온 유량과 나간 유량이 같습니다', '칸의 크기를 두 배로']) await results.getByText(text).waitFor();
      const amounts = await page.evaluate(() => Object.fromEntries(window.nuri.result.shown.quantities.map(({ name, value }) => [name, value])));
      const drop = amounts.max_pressure_drop, share = -amounts['나가는 곳 2_flow_rate_m3_s'] / amounts['들어오는 곳 1_flow_rate_m3_s'];
      console.log(`  압력 강하 ${drop.toFixed(5)} Pa (OpenFOAM ${OPENFOAM.drop}), 가지로 나가는 몫 ${share.toFixed(4)} (OpenFOAM ${OPENFOAM.share})`);
      assert.ok(Math.abs(drop / OPENFOAM.drop - 1) < 0.03 && Math.abs(share / OPENFOAM.share - 1) < 0.03);
      await results.getByText('들어오는 곳 1의 유량').waitFor();
      await picture('flow-speed');
    });
    await step('흐름에 수직으로 자른 면의 속도를 더하면 유량이다', async () => {
      await results.getByRole('button', { name: 'x에 수직으로 자르기' }).click();
      const slider = results.getByLabel('자른 면의 자리');
      const flowRate = () => page.evaluate(() => {
        const { result } = window.nuri, { arrays, values } = result.meshOf('speed'), { positions: at, triangles } = arrays;
        let sum = 0;
        for (let t = 0; t < triangles.length; t += 3) {
          const [a, b, c] = triangles.slice(t, t + 3), side = (p, q, axis) => at[3 * q + axis] - at[3 * p + axis];
          const area = Math.abs(side(a, b, 1) * side(a, c, 2) - side(a, b, 2) * side(a, c, 1)) / 2;
          sum += area * (values[a] + values[b] + values[c]) / 3;
        }
        return sum;
      });
      await slider.fill('0.15'); // 갈라지기 전의 곧은 곳
      const expected = SPEED * Math.PI * 0.01 ** 2 / 4, found = await flowRate();
      console.log(`  단면의 유량 ${found.toExponential(3)} m³/s, 들어온 유량 ${expected.toExponential(3)} m³/s`);
      assert.ok(Math.abs(found / expected - 1) < 0.04); // 포물선 분포를 직선으로 이어 그리므로 조금 작다.
      await picture('flow-across');
      assert.equal(await page.evaluate(() => window.nuri.view.faceAt(window.nuri.view.width / 2, window.nuri.view.height / 2)), null); // 자른 면은 형상의 면이 아니다.
      await results.getByRole('button', { name: 'z에 수직으로 자르기' }).click();
    });
    await step('자른 면을 누르면 그 자리의 속도와 압력이 나온다', async () => {
      await results.getByRole('button', { name: 'x에 수직으로 자르기' }).click();
      await results.getByLabel('자른 면의 자리').fill('0.15');
      await page.getByRole('button', { name: '오른쪽', exact: true }).click();
      // 들어오는 관의 축에서 누른다. 다 자란 층류의 가운데 속도는 평균의 두 배다.
      const [x, y] = await page.evaluate(() => {
        const { view, result, shape } = window.nuri, box = view.canvas.getBoundingClientRect();
        const inlet = shape.shapes[0].faces.filter((face) => face.normal && face.normal[0] < -0.9).sort((one, other) => one.center_m[0] - other.center_m[0])[0];
        const [across, down] = view.project([result.section.place, inlet.center_m[1], inlet.center_m[2]]);
        return [box.left + across, box.top + down];
      });
      await page.mouse.click(x, y);
      const point = results.locator('.points > li');
      await point.waitFor();
      for (const text of [/^단면의 속도 .* m\/s$/, /^단면의 압력 .* Pa$/]) await point.getByText(text).waitFor();
      const speed = await page.evaluate(() => window.nuri.result.points.list[0].values.speed.value);
      console.log(`  관 가운데의 속도 ${speed.toExponential(3)} m/s, 이론 ${(2 * SPEED).toExponential(3)} m/s`);
      assert.ok(Math.abs(speed / (2 * SPEED) - 1) < 0.04);
      await picture('flow-points');
      await results.getByRole('button', { name: '점 1 빼기' }).click();
      await point.waitFor({ state: 'detached' });
      await results.getByRole('button', { name: 'z에 수직으로 자르기' }).click();
      await page.getByRole('button', { name: '비스듬히' }).click();
    });
    await step('단면의 압력과 벽의 압력을 본다', async () => {
      await results.getByRole('button', { name: '단면의 압력' }).click();
      await page.locator('.legend').getByText('단면의 압력').waitFor();
      await picture('flow-pressure');
      await results.getByRole('button', { name: '벽의 압력' }).click();
      await page.locator('.legend').getByText('벽의 압력').waitFor();
      assert.equal(await results.getByLabel('자른 면의 자리').count(), 0);
      await picture('flow-wall');
    });
    await step('허용 압력 강하를 적으면 다시 풀지 않고 판정한다', async () => {
      const limit = results.getByLabel('허용 압력 강하', { exact: true });
      for (const [value, text] of [['0.2', '허용 압력 강하보다 작습니다'], ['0.1', '허용 압력 강하를 넘습니다']]) {
        await limit.fill(value);
        await page.keyboard.press('Enter');
        await results.getByText(text).waitFor();
      }
      assert.equal((await read()).criteria.max_pressure_drop, 0.1);
    });
    await step('바깥 흐름의 케이스는 화면에서 고치지 못한다고 알린다', async () => {
      const text = fs.readFileSync(path.join(root, 'examples/flow3d/dfg_3d_1z.toml'), 'utf8');
      await operation('case_create', { path: 'cases/outer.toml', text });
      const other = await browser.newPage();
      listen(other);
      await other.goto(`${address}?file=${encodeURIComponent('cases/outer.toml')}`);
      await other.locator('#panel-conditions').getByText('화면에서 고치지 못합니다').waitFor();
      await other.close();
    });
    await step('휴대폰에서도 단면을 옮긴다', async () => {
      const context = await browser.newContext(devices['iPhone 13']), phone = await context.newPage();
      listen(phone);
      await phone.goto(`${address}?file=${encodeURIComponent(casePath)}`);
      await phone.locator('#panel-results').getByRole('button', { name: '단면의 속도' }).click();
      await phone.locator('.legend').waitFor();
      await phone.locator('#panel-results').getByLabel('자른 면의 자리').fill('0.4');
      await picture('flow-phone', phone);
      await context.close();
    });
    assert.deepEqual(problems, []);
    console.log('관 속 흐름 시험을 모두 통과했습니다.');
  } catch (error) {
    if (problems.length) console.error(problems);
    if (pictures) await browser.contexts()[0]?.pages()[0]?.screenshot({ path: path.join(pictures, 'flow-failed.png') });
    throw error;
  } finally {
    await browser.close();
    server.kill();
    fs.rmSync(project, { recursive: true, force: true });
  }
}

main().catch((error) => { console.error(error); process.exit(1); });
