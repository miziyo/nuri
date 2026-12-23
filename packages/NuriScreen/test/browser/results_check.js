// 계단 판을 화면에서만 푼다: 조건을 정하고, 풀고, 멈추고, 판정과 숫자를 읽고, 3D에서 응력과 변형을 본다.
// 사용: node packages/NuriScreen/test/browser/results_check.js [화면 사진을 둘 폴더]. 풀이 때문에 1~2분 걸린다.

const { spawn } = require('node:child_process');
const fs = require('node:fs');
const os = require('node:os');
const path = require('node:path');
const assert = require('node:assert/strict');
const { chromium, devices } = require('playwright');

const root = path.resolve(__dirname, '../../../..');
const pictures = process.argv[2];
const project = fs.mkdtempSync(path.join(os.tmpdir(), 'nuri-results-'));
const casePath = 'cases/판 당기기.toml';
// 같은 조건의 예제 examples/solid3d/stepped_plate_pull.toml을 명령줄로 푼 값. 예제의 영률은 200 GPa, S355는 210 GPa다.
const EXPECTED = { stress_pa: 212.71e6, displacement_m: 5.4851e-5 * 200 / 210 };

async function main() {
  fs.copyFileSync(path.join(root, 'examples/step/stepped_plate.step'), path.join(project, 'plate.step'));
  const server = spawn('julia', ['--startup-file=no', `--project=${root}`, path.join(root, 'bin/nuri.jl'), 'gui', project, '--port', '8746', '--no-browser'], { stdio: ['ignore', 'pipe', 'inherit'] });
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
    // 3D에 보이는 색의 종류를 센다. 결과를 그리면 색이 많아진다.
    const colorCount = () => page.evaluate(async () => {
      const { view } = window.nuri;
      view.draw();
      const gl = view.gl, cells = new Uint8Array(4 * view.canvas.width * view.canvas.height), seen = new Set();
      gl.readPixels(0, 0, view.canvas.width, view.canvas.height, gl.RGBA, gl.UNSIGNED_BYTE, cells);
      for (let at = 0; at < cells.length; at += 4) if (cells[at + 3] === 255) seen.add((cells[at] >> 4) * 256 + (cells[at + 1] >> 4) * 16 + (cells[at + 2] >> 4));
      return seen.size;
    });

    await step('조건이 모자라면 풀지 않는다', async () => {
      await page.click('[data-path="plate.step"]');
      await conditions.getByLabel('해석의 이름').fill('판 당기기');
      await conditions.getByRole('button', { name: '구조 해석 만들기' }).click();
      await results.getByText('남은 일을 먼저').waitFor();
      assert.equal(await results.getByRole('button', { name: '풀기' }).isDisabled(), true);
    });
    await step('재질, 고정, 하중을 정한다', async () => {
      await conditions.getByLabel('재질', { exact: true }).selectOption('S355');
      await written((data) => data.material?.name === 'S355');
      await select('face.normal && face.normal[0] < -0.9');
      await conditions.getByRole('button', { name: /고정하기/ }).click();
      await written((data) => data.fixed?.length === 1);
      // 하중이 남아 있으면 아직 풀 수 없다.
      await conditions.getByText('하중을 정하십시오').waitFor();
      assert.equal(await results.getByRole('button', { name: '풀기' }).isDisabled(), true);
      await select('face.normal && face.normal[0] > 0.9 && face.center_m[0] > window.nuri.shape.shapes[0].upper_m[0] - 1e-6');
      await conditions.getByLabel('하중의 종류').selectOption('pressure');
      await conditions.getByLabel('하중의 크기').fill('-100');
      await conditions.getByRole('button', { name: '하중 더하기' }).click();
      await written((data) => data.load?.length === 1);
    });
    await step('푸는 중에 멈춘다', async () => {
      await results.getByRole('button', { name: '풀기' }).click();
      await results.getByRole('status').waitFor();
      await results.getByRole('button', { name: '멈추기' }).click();
      await results.getByText('풀이를 멈췄습니다').waitFor({ timeout: 30000 });
    });
    await step('풀면 판정과 숫자가 나오고 3D에 응력이 보인다', async () => {
      const plain = await colorCount();
      await results.getByRole('button', { name: '풀기' }).click();
      await results.getByLabel('풀이 기록').waitFor({ timeout: 30000 });
      await picture('running');
      await page.locator('.legend').waitFor({ timeout: 240000 });
      await results.getByText('기준을 만족합니다').waitFor();
      const { runs } = await operation('run_list', { path: casePath });
      assert.deepEqual(runs.map((run) => [run.state, run.is_current]), [['done', true], ['stopped', true]]);
      const stored = await operation('result_read', { run_id: runs[0].run_id });
      const amount = (name) => stored.quantities.find((entry) => entry.name === name).value;
      assert.ok(Math.abs(amount('max_von_mises') / EXPECTED.stress_pa - 1) < 1e-3, `최대 응력 ${amount('max_von_mises')}`);
      assert.ok(Math.abs(amount('max_displacement') / EXPECTED.displacement_m - 1) < 1e-3, `최대 변위 ${amount('max_displacement')}`);
      await results.getByText(`${(amount('max_von_mises') / 1e6).toPrecision(4)} MPa`, { exact: true }).waitFor();
      assert.ok(await colorCount() > 3 * plain);
      // 표면에 그린 값의 가장 큰 자리도 같은 값이다 (뺀 자리 밖).
      assert.ok((await page.locator('.view .label:visible').allTextContents()).some((text) => text === `최대 ${(amount('max_von_mises') / 1e6).toPrecision(4)} MPa`));
      await picture('results');
    });
    await step('잰 값이 없는 자리는 면의 색으로 보인다', async () => {
      const [shown, face] = await page.evaluate(() => {
        const { view, result } = window.nuri, { arrays, origin_m } = result.loaded;
        view.setResult({ arrays, origin_m, values: new Float32Array(arrays.vertex_face.length).fill(-1), limit: 1, swell: 0 });
        view.draw();
        const gl = view.gl, cell = new Uint8Array(4), [x, y] = view.project([0.05, 0, 0.005]), ratio = view.canvas.width / view.width;
        gl.readPixels(Math.round(x * ratio), Math.round(view.canvas.height - y * ratio), 1, 1, gl.RGBA, gl.UNSIGNED_BYTE, cell);
        const seen = [[...cell], view.themeColor('--face')];
        result.draw();
        return seen;
      });
      // 빛 때문에 조금 어두울 수 있지만 색의 비율은 같다.
      const share = shown[1] / face[1];
      assert.ok(share > 0.6 && [0, 1, 2].every((part) => Math.abs(shown[part] - share * face[part]) < 4), `${shown} ${face}`);
    });
    // 형상의 점 (m)이 지금 보이는 자리를 누른다. 키워 그린 변형도 따라간다.
    const press = async (point) => {
      const [x, y] = await page.evaluate((point) => {
        const { view, result } = window.nuri, box = view.canvas.getBoundingClientRect(), move = result.isSection ? [0, 0, 0] : result.moveAt(point);
        const [across, down] = view.project(point.map((value, axis) => value + move[axis] * view.result.swell));
        return [box.left + across, box.top + down];
      }, point);
      await page.mouse.click(x, y);
    };
    const points = results.locator('.points > li'), top = await page.evaluate(() => window.nuri.shape.shapes[0].upper_m);
    const valuesAt = (at) => page.evaluate((at) => { const { point, values } = window.nuri.result.points.list[at]; return { point, stress: values.von_mises.value, move: values.displacement.vector }; }, at);
    await step('누른 점의 응력과 변위가 숫자로 나온다', async () => {
      await page.getByRole('button', { name: '위', exact: true }).click();
      const places = [[0.045, 0.004, top[2]], [0.035, 0.004, top[2]]];
      for (const [at, place] of places.entries()) { await press(place); await points.nth(at).waitFor(); }
      const [far, near] = [await valuesAt(0), await valuesAt(1)];
      // 화면의 한 점은 약 0.1 mm다.
      for (const [axis, value] of far.point.entries()) assert.ok(Math.abs(value - places[0][axis]) < 3e-4, `${far.point}`);
      // 고르게 당긴 곳: 응력은 100 MPa, 두 점 사이가 늘어난 비율은 σ / E다.
      for (const { stress } of [far, near]) assert.ok(Math.abs(stress / 100e6 - 1) < 0.03, `응력 ${stress}`);
      const strain = (far.move[0] - near.move[0]) / (far.point[0] - near.point[0]);
      assert.ok(Math.abs(strain / (100e6 / 210e9) - 1) < 0.05, `변형률 ${strain}`);
      const text = `점 1: ${Number((far.stress / 1e6).toPrecision(4))} MPa`;
      assert.ok((await page.locator('.view .label.pin').allTextContents()).includes(text), text);
      await results.getByText(/^변위 .* mm \(x .*, y .*, z .*\)$/).first().waitFor();
      await picture('points');
    });
    await step('점을 빼고, 빈 곳을 누르면 점이 생기지 않는다', async () => {
      await results.getByRole('button', { name: '점 1 빼기' }).click();
      await page.mouse.click(...await page.evaluate(() => { const box = window.nuri.view.canvas.getBoundingClientRect(); return [box.right - 8, box.top + 8]; }));
      await page.waitForTimeout(300);
      assert.equal(await points.count(), 1);
      assert.equal(await page.locator('.view .label.pin').count(), 1);
      await page.getByRole('button', { name: '비스듬히' }).click();
    });
    await step('변위로 바꾸고 변형의 크기를 고친다', async () => {
      await results.getByRole('button', { name: '변위', exact: true }).click();
      await page.locator('.legend').getByText('변위').waitFor();
      await picture('displacement');
      await results.getByRole('button', { name: '실제 크기' }).click();
      assert.equal(await page.evaluate(() => window.nuri.view.result.swell), 1);
      await results.getByLabel('변형을 키우는 배수').fill('0');
      assert.equal(await page.evaluate(() => window.nuri.view.result.swell), 0);
    });
    await step('부품을 자른 면의 응력을 보고, 안쪽의 점을 누른다', async () => {
      await results.getByRole('button', { name: '단면의 응력' }).click();
      await page.locator('.legend').getByText('단면의 응력').waitFor();
      await picture('section');
      // 단면에 수직인 힘: 응력이 고른 곳을 x에 수직으로 자르면 어디나 100 MPa다.
      await results.getByRole('button', { name: 'x에 수직으로 자르기' }).click();
      await results.getByLabel('자른 면의 자리').fill('0.875');
      const cut = await page.evaluate(() => {
        const { result } = window.nuri, { arrays, values } = result.meshOf('von_mises_inside'), { positions: at, triangles } = arrays;
        let area = 0, force = 0;
        for (let t = 0; t < triangles.length; t += 3) {
          const [a, b, c] = triangles.slice(t, t + 3), side = (p, q, axis) => at[3 * q + axis] - at[3 * p + axis];
          const part = Math.abs(side(a, b, 1) * side(a, c, 2) - side(a, b, 2) * side(a, c, 1)) / 2;
          area += part;
          force += part * (values[a] + values[b] + values[c]) / 3;
        }
        return { area, force };
      });
      console.log(`  자른 넓이 ${(cut.area * 1e6).toFixed(1)} mm² (치수 300), 평균 응력 ${(cut.force / cut.area / 1e6).toFixed(2)} MPa (이론 100)`);
      assert.ok(Math.abs(cut.area / 300e-6 - 1) < 0.02 && Math.abs(cut.force / cut.area / 100e6 - 1) < 0.02);
      await page.getByRole('button', { name: '오른쪽', exact: true }).click();
      const place = await page.evaluate(() => window.nuri.result.section.place);
      await press([place, 0.004, 0.001]);
      await points.nth(1).waitFor();
      const inner = await page.evaluate(() => window.nuri.result.points.list[1]);
      assert.ok(inner.isInside && Math.abs(inner.values.von_mises_inside.value / 100e6 - 1) < 0.02, JSON.stringify(inner));
      await points.nth(1).getByText(/^단면의 응력 .* MPa$/).waitFor();
      await picture('section-across');
      await results.getByRole('button', { name: '점 2 빼기' }).click();
      await results.getByRole('button', { name: '변위', exact: true }).click();
      await page.getByRole('button', { name: '비스듬히' }).click();
    });
    await step('안전 기준을 바꾸면 다시 풀지 않고 판정이 바뀐다', async () => {
      await results.getByLabel('안전 기준').fill('2');
      await page.keyboard.press('Enter');
      await results.getByText('기준보다 약합니다').waitFor();
      assert.equal(await page.evaluate(() => window.nuri.result.isShown), true);
      assert.equal((await read()).criteria.safety_factor, 2);
    });
    await step('조건을 고치면 앞의 결과라고 알리고 3D는 조건으로 돌아간다', async () => {
      await conditions.getByLabel('하중 1의 압력').fill('-120');
      await page.keyboard.press('Enter');
      await results.getByText('조건을 고치기 전의 결과').waitFor();
      await page.locator('.legend').waitFor({ state: 'hidden' });
      await conditions.getByRole('button', { name: '되돌리기' }).click();
      await results.getByText('조건을 고치기 전의 결과').waitFor({ state: 'detached' });
    });
    await step('하중을 고치고 다시 풀면 점의 값도 새 값이다', async () => {
      await results.getByRole('button', { name: '응력', exact: true }).click();
      const before = (await valuesAt(0)).stress;
      // result_probe가 한 번에 받는 200개보다 많아도 모두 새 값으로 바뀐다.
      await page.evaluate(() => { const { points } = window.nuri.result; points.list = Array.from({ length: 205 }, () => ({ ...points.list[0] })); });
      const { revision } = await operation('case_read', { path: casePath });
      const changed = await operation('case_edit', { path: casePath, revision, edits: [{ set: 'load[1].pressure', value: -50e6 }, { set: 'mesh.element_size', value: 0.006 }, { set: 'analysis.buckling_check', value: 'off' }] });
      assert.ok(!changed.error, JSON.stringify(changed.error));
      await results.getByText('조건을 고치기 전의 결과').waitFor();
      await results.getByRole('button', { name: '다시 풀기' }).click();
      await page.locator('.legend').waitFor({ timeout: 240000 });
      await points.first().waitFor();
      assert.equal(await points.count(), 205);
      const after = (await valuesAt(204)).stress;
      assert.ok(Math.abs(after / before - 0.5) < 0.01, `응력 ${before} → ${after}`);
    });
    await step('다시 열어도 결과가 남아 있다. 휴대폰에서도 본다', async () => {
      const context = await browser.newContext(devices['iPhone 13']), phone = await context.newPage();
      listen(phone);
      await phone.goto(`${address}?file=${encodeURIComponent(casePath)}`);
      await phone.locator('#panel-results').getByRole('button', { name: '응력', exact: true }).click();
      await phone.locator('.legend').waitFor();
      await picture('phone-results', phone);
      await context.close();
    });
    assert.deepEqual(problems, []);
    assert.equal(await notice.isVisible(), false);
    console.log('결과 시험을 모두 통과했습니다.');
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
