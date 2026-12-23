// 구멍 뚫린 판의 열전도를 화면에서만 푼다: 면을 눌러 온도와 대류를 정하고, 풀고, 3D에서 온도를 보고, 허용 온도로 판정한다.
// 사용: node packages/NuriScreen/test/browser/heat_check.js [화면 사진을 둘 폴더]. 풀이 때문에 1~2분 걸린다.

const { spawn } = require('node:child_process');
const fs = require('node:fs');
const os = require('node:os');
const path = require('node:path');
const assert = require('node:assert/strict');
const { chromium, devices } = require('playwright');

const root = path.resolve(__dirname, '../../../..');
const pictures = process.argv[2];
const project = fs.mkdtempSync(path.join(os.tmpdir(), 'nuri-heat-'));
const casePath = 'cases/판 식히기.toml';
// examples/heat3d/plate_hole_step.toml과 같은 조건이다. CalculiX의 값 (K): 자리 (m), 온도. 판이 얇아 가까운 표면의 온도와 거의 같다.
const CALCULIX = [[[0.03, 0, 0.005], 366.35], [[0, 0.02, 0.005], 381.55], [[0.04, -0.02, 0.005], 363.89], [[-0.02, -0.02, -0.005], 384.61]];

async function main() {
  fs.copyFileSync(path.join(root, 'examples/step/plate_hole.step'), path.join(project, 'plate.step'));
  const server = spawn('julia', ['--startup-file=no', `--project=${root}`, path.join(root, 'bin/nuri.jl'), 'gui', project, '--port', '8747', '--no-browser'], { stdio: ['ignore', 'pipe', 'inherit'] });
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
    const add = conditions.getByRole('button', { name: '열 조건 더하기' });

    await step('열전도 해석을 만들고 재질을 고른다', async () => {
      await page.click('[data-path="plate.step"]');
      await conditions.getByLabel('해석의 이름').fill('판 식히기');
      await conditions.getByRole('button', { name: '열전도 해석 만들기' }).click();
      await conditions.getByText('면을 골라 온도').waitFor();
      await conditions.getByLabel('재질', { exact: true }).selectOption('S355');
      await written((data) => data.material?.conductivity === 53.3 && data.material.youngs_modulus === undefined);
      // S235와 S355는 열전도율이 같다. 이름으로 가린다.
      assert.equal(await conditions.getByLabel('재질', { exact: true }).inputValue(), 'S355');
      if (!await conditions.getByLabel('열전도율').isVisible()) await conditions.getByText('값 보기와 고치기').click();
      await conditions.getByLabel('열전도율').fill('200');
      await page.keyboard.press('Enter');
      await written((data) => data.material.conductivity === 200 && data.material.name === undefined);
    });
    await step('들어오는 열을 W로 적으면 넓이로 나눈다', async () => {
      await select('face.kind === "cylinder"');
      await conditions.getByLabel('열 조건의 종류').selectOption('heat_flux');
      await add.click();
      await notice.getByText('열의 크기를 적으십시오').waitFor();
      await conditions.getByLabel('새 열').fill('100');
      await add.click();
      await written((data) => data.boundary?.length === 1);
      const area = await page.evaluate(() => window.nuri.shape.shapes[0].faces.find((face) => face.kind === 'cylinder').area_m2);
      assert.ok(Math.abs((await read()).boundary[0].flux * area - 100) < 1e-6);
      await conditions.getByText('열이 나갈 곳이 없습니다').waitFor();
      await picture('heat-flux');
      await conditions.getByRole('button', { name: '열 조건 1 지우기' }).click();
      await written((data) => !data.boundary?.length);
    });
    await step('온도와 대류를 °C로 정하면 K로 적는다', async () => {
      await select('face.kind === "cylinder"');
      await conditions.getByLabel('열 조건의 종류').selectOption('temperature');
      await conditions.getByLabel('새 온도').fill('126.85');
      await add.click();
      await written((data) => data.boundary?.[0]?.temperature === 400);
      await select('face.normal && Math.abs(face.normal[2]) > 0.9');
      await conditions.getByLabel('열 조건의 종류').selectOption('convection');
      await conditions.getByLabel('식히는 것').selectOption('1000');
      await conditions.getByLabel('새 주위 온도').fill('26.85');
      await add.click();
      await written((data) => data.boundary?.[1]?.h === 1000 && data.boundary[1].ambient === 300);
      await conditions.getByLabel('열 조건 2의 열전달 계수').fill('200');
      await page.keyboard.press('Enter');
      await written((data) => data.boundary[1].h === 200);
      await conditions.getByText('빠진 조건이 없습니다').waitFor();
      await page.locator('#panel-settings').getByText('몸 두께').first().waitFor();
      await picture('heat-conditions');
    });
    await step('면 하나에 조건이 겹치면 알린다', async () => {
      await select('face.kind === "cylinder"');
      await add.click();
      await conditions.getByText('조건이 둘 이상입니다').waitFor();
      await conditions.getByRole('button', { name: '되돌리기' }).click();
      await conditions.getByText('빠진 조건이 없습니다').waitFor();
    });
    await step('도형으로 고른 조건을 고른 면으로 옮기면 도형을 지운다', async () => {
      const { revision } = await operation('case_read', { path: casePath });
      const before = (await page.locator('#panel-conditions').boundingBox()).y;
      const region = { type: 'box', center: [0.05, 0, 0], size: [0.001, 1, 1] };
      await operation('case_edit', { path: casePath, revision, author: 'test', edits: [{ append: 'boundary', value: { kind: 'temperature', temperature: 300, region } }] });
      await conditions.getByText('도형 안의 표면').waitFor();
      // 알림이 떠도 패널이 밀리지 않는다. 밀리면 누르던 단추가 다른 단추로 바뀐다.
      await notice.getByText('케이스를 고쳤습니다').waitFor();
      assert.equal((await page.locator('#panel-conditions').boundingBox()).y, before);
      await select('face.normal && face.normal[0] > 0.9');
      await conditions.getByRole('button', { name: '도형 안의 표면 대신 고른 면으로' }).click();
      await written((data) => data.boundary[2]?.faces?.length === 1 && data.boundary[2].region === undefined);
      await conditions.getByRole('button', { name: '열 조건 3 지우기' }).click();
      await written((data) => data.boundary.length === 2);
      await page.evaluate(() => window.nuri.select([]));
    });
    await step('풀면 온도가 3D에 나오고 CalculiX와 같다', async () => {
      await results.getByRole('button', { name: '풀기' }).click();
      await page.locator('.legend').getByText('온도').waitFor({ timeout: 240000 });
      await results.getByText('들어온 열과 나간 열이 같습니다').waitFor();
      await results.getByText('열 조건 1에서 들어온 열').waitFor();
      const found = await page.evaluate((places) => {
        const { arrays: { positions, temperature }, origin_m: origin } = window.nuri.result.loaded;
        return places.map(([place]) => {
          let best = Infinity, value = 0;
          for (let at = 0; at < temperature.length; at++) {
            const far = Math.hypot(...place.map((part, axis) => positions[3 * at + axis] + origin[axis] - part));
            if (far < best) [best, value] = [far, temperature[at]];
          }
          return value;
        });
      }, CALCULIX);
      CALCULIX.forEach(([place, expected], at) => assert.ok(Math.abs(found[at] - expected) < 0.5, `${place}: ${found[at]} K, CalculiX ${expected} K`));
      console.log('  표면의 온도 (K):', found.map((value) => value.toFixed(2)).join(', '), '/ CalculiX:', CALCULIX.map(([, value]) => value).join(', '));
      assert.ok((await page.locator('.view .label:visible').allTextContents()).some((text) => text.startsWith('최대 126.9 °C') || text.startsWith('최대 127')));
      assert.equal(await results.getByLabel('변형을 키우는 배수').count(), 0);
      // 구멍 옆과 판의 먼 모서리가 서로 다른 색으로 보인다.
      const [near, far] = await page.evaluate(() => {
        const { view } = window.nuri, { gl } = view, ratio = view.canvas.width / view.width;
        view.draw();
        return [[-0.005, 0, 0.005], [0.045, -0.025, 0.005]].map((place) => {
          const cell = new Uint8Array(4), [x, y] = view.project(place);
          gl.readPixels(Math.round(x * ratio), Math.round(view.canvas.height - y * ratio), 1, 1, gl.RGBA, gl.UNSIGNED_BYTE, cell);
          return [...cell];
        });
      });
      assert.ok(near[3] === 255 && far[3] === 255 && near[0] > near[2] && far[2] > far[0], `${near} / ${far}`);
      await picture('heat-results');
    });
    await step('부품을 자른 면의 온도를 본다', async () => {
      await results.getByRole('button', { name: '단면의 온도' }).click();
      await page.locator('.legend').getByText('단면의 온도').waitFor();
      await picture('heat-section');
      const [lowest, highest, limits] = await page.evaluate(() => {
        const { result } = window.nuri, { arrays, values } = result.meshOf('temperature_inside'), shown = [...arrays.triangles].map((vertex) => values[vertex]);
        const { lowest, limit } = result.loaded.fields.find((entry) => entry.name === 'temperature');
        return [shown.reduce((one, other) => Math.min(one, other)), shown.reduce((one, other) => Math.max(one, other)), [lowest, limit]];
      });
      // 부품 안에서 나는 열이 없으면 안쪽의 온도는 표면의 온도 사이에 있다.
      const near = 0.02 * (limits[1] - limits[0]);
      assert.ok(lowest > limits[0] - near && highest < limits[1] + near, `${lowest} ${highest} ${limits}`);
      await results.getByRole('button', { name: '온도', exact: true }).click();
    });
    await step('허용 온도를 적으면 다시 풀지 않고 판정한다', async () => {
      const limit = results.getByLabel('허용 온도');
      for (const [value, text] of [['150', '허용 온도보다 낮습니다'], ['120', '허용 온도를 넘습니다']]) {
        await limit.fill(value);
        await page.keyboard.press('Enter');
        await results.getByText(text).waitFor();
      }
      assert.equal((await read()).criteria.max_temperature, 393.15);
      await limit.fill('');
      await page.keyboard.press('Enter');
      await results.getByText('허용 온도를 적으면 판정합니다').waitFor();
      assert.equal(await page.evaluate(() => window.nuri.result.isShown), true);
    });
    await step('휴대폰에서도 온도를 본다', async () => {
      const context = await browser.newContext(devices['iPhone 13']), phone = await context.newPage();
      listen(phone);
      await phone.goto(`${address}?file=${encodeURIComponent(casePath)}`);
      await phone.locator('#panel-results').getByRole('button', { name: '온도', exact: true }).click();
      await phone.locator('.legend').waitFor();
      await picture('heat-phone', phone);
      await context.close();
    });
    assert.deepEqual(problems, []);
    console.log('열전도 시험을 모두 통과했습니다.');
  } catch (error) {
    if (problems.length) console.error(problems);
    if (pictures) await browser.contexts()[0]?.pages()[0]?.screenshot({ path: path.join(pictures, 'heat-failed.png') });
    throw error;
  } finally {
    await browser.close();
    server.kill();
    fs.rmSync(project, { recursive: true, force: true });
  }
}

main().catch((error) => { console.error(error); process.exit(1); });
