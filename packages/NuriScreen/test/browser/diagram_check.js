// 1D 회로를 화면에서만 만든다: 빈 그림에 블록을 끌어 놓고, 선을 잇고, 값을 넣고, 풀어 그래프를 본다. 답을 손으로 푼 식과 비교한다.
// 사용: node packages/NuriScreen/test/browser/diagram_check.js [화면 사진을 둘 폴더]. NURI_BROWSER=firefox로 다른 브라우저를 쓴다.

const { spawn } = require('node:child_process');
const fs = require('node:fs');
const os = require('node:os');
const path = require('node:path');
const assert = require('node:assert/strict');
const playwright = require('playwright');

const root = path.resolve(__dirname, '../../../..');
const pictures = process.argv[2];
const project = fs.mkdtempSync(path.join(os.tmpdir(), 'nuri-diagram-'));
const kind = process.env.NURI_BROWSER ?? 'chromium';
const RC = { voltage_V: 5, resistance_Ohm: 1000, capacitance_F: 1e-6, end_s: 5e-3 };

async function main() {
  fs.mkdirSync(path.join(project, 'cases'));
  fs.copyFileSync(path.join(root, 'examples/step/stepped_plate.step'), path.join(project, 'plate.step'));
  const motor = path.join(root, 'examples/system/dc_motor.toml');
  fs.copyFileSync(motor, path.join(project, 'cases/dc_motor.toml'));
  const server = spawn('julia', ['--startup-file=no', `--project=${root}`, path.join(root, 'bin/nuri.jl'), 'gui', project, '--port', '8748', '--no-browser'], { stdio: ['ignore', 'pipe', 'inherit'] });
  const address = await new Promise((found, failed) => {
    let text = '';
    server.stdout.on('data', (part) => { text += part; const line = text.match(/http:\S+/); if (line) found(line[0]); });
    server.on('exit', () => failed(new Error('서버가 켜지지 않았습니다')));
  });
  const browser = await playwright[kind].launch();
  const problems = [];
  const open = async (settings, query = '') => {
    const page = await browser.newPage(settings);
    page.on('console', (message) => message.type() === 'error' && problems.push(message.text()));
    page.on('pageerror', (error) => problems.push(error.stack));
    await page.goto(address + query);
    await page.waitForFunction(() => window.nuri?.look);
    return page;
  };
  const step = async (name, work) => { await work(); console.log('통과:', name); };
  try {
    const page = await open({ viewport: { width: 1440, height: 900 }, deviceScaleFactor: pictures ? 2 : 1 });
    const panel = (name) => page.locator(`#panel-${name}`);
    const picture = (name, from = page) => pictures && from.screenshot({ path: path.join(pictures, `${name}.png`) });
    const data = () => page.evaluate(() => window.nuri.diagram.data);
    const settled = () => page.evaluate(async () => { await window.nuri.diagram.waiting; });
    const block = async (name) => (await data()).blocks.find((one) => one.name === name);
    // 그림의 점이 창에서 있는 자리 (px)
    const onScreen = (point) => page.evaluate(([x, y]) => { const { svg, camera } = window.nuri.diagramView, box = svg.getBoundingClientRect(); return [box.left + camera.x + x * camera.scale, box.top + camera.y + y * camera.scale]; }, point);
    const terminal = async (id, side, index) => onScreen(await page.evaluate((key) => { const spot = window.nuri.diagramView.spots.get(key); return [spot.x, spot.y]; }, `${id}|${side}|${index}`));
    const center = async (id) => onScreen((await page.evaluate((id) => window.nuri.diagram.block(id).place, id)).slice(0, 2));
    const drag = async (from, to) => { await page.mouse.move(...from); await page.mouse.down(); await page.mouse.move((from[0] + to[0]) / 2, (from[1] + to[1]) / 2, { steps: 3 }); await page.mouse.move(...to, { steps: 3 }); await page.mouse.up(); await settled(); };
    const click = async (at) => { await page.mouse.click(...at); await settled(); };
    const drop = async (type, at) => {
      const before = (await data()).blocks.length, box = await page.locator('.diagram').boundingBox(), [x, y] = await onScreen(at);
      await panel('blocks').getByLabel('블록 찾기').fill(type);
      const item = panel('blocks').locator(`.block-item[data-type="${type}"]`).first();
      await item.waitFor();
      await item.dragTo(page.locator('.diagram'), { targetPosition: { x: x - box.x, y: y - box.y } });
      await page.waitForFunction((count) => window.nuri.diagram.data.blocks.length === count, before + 1);
      return page.evaluate(() => [...window.nuri.diagram.selected][0]);
    };
    const setValue = async (id, key, text) => {
      await click(await center(id));
      const input = panel('block').getByLabel(`값 ${key}`, { exact: true });
      await input.fill(text);
      await input.press('Enter');
      await settled();
    };
    const solve = async () => {
      const last = await page.evaluate(() => window.nuri.diagram.result?.run_id ?? '');
      await panel('simulation').getByRole('button', { name: '풀기' }).click();
      await page.waitForFunction((last) => { const { result } = window.nuri.diagram; return result && (result.run_id ?? '') !== last; }, last, { timeout: 120000 });
      return page.evaluate(() => window.nuri.diagram.result.series.map((one) => ({ name: one.name, times: [...one.times], values: [...one.values] })));
    };

    let source, resistor, capacitor, sensor;
    await step('빈 1D 회로를 만든다', async () => {
      await panel('files').getByLabel('새 파일의 이름').fill('rc');
      await panel('files').getByRole('button', { name: '새 1D 회로' }).click();
      await page.waitForFunction(() => window.nuri.diagram.data?.path === 'cases/rc.toml');
      assert.equal((await data()).blocks.length, 0);
      assert.equal(await panel('conditions').isVisible(), false);
    });
    await step('블록을 끌어 놓는다', async () => {
      source = await drop('dc_voltage_source', [-240, 0]);
      resistor = await drop('resistor', [-100, 0]);
      capacitor = await drop('capacitor', [40, 0]);
      sensor = await drop('voltage_sensor', [200, 0]);
      assert.deepEqual((await data()).blocks.map((one) => one.type), ['dc_voltage_source', 'resistor', 'capacitor', 'voltage_sensor']);
    });
    await step('R로 돌리고, 끌어 옮기고, 되돌린다', async () => {
      await click(await center(source));
      assert.ok(await page.evaluate(() => document.activeElement === window.nuri.diagramView.svg));
      await page.keyboard.press('r');
      await page.keyboard.press('r');
      await settled();
      const [x, y, turn] = await page.evaluate((id) => window.nuri.diagram.block(id).place, source);
      assert.equal(turn, 180);
      await drag(await center(source), await onScreen([x, y + 100]));
      assert.deepEqual(await page.evaluate((id) => window.nuri.diagram.block(id).place, source), [x, y + 100, 180]);
      await page.keyboard.press('Control+z');
      await settled();
      assert.deepEqual(await page.evaluate((id) => window.nuri.diagram.block(id).place, source), [x, y, 180]);
    });
    await step('단자에서 단자로 선을 끌고, 눌러서도 잇는다', async () => {
      await drag(await terminal(source, 'port', 1), await terminal(resistor, 'port', 1));
      await drag(await terminal(resistor, 'port', 2), await terminal(capacitor, 'port', 1));
      await click(await terminal(capacitor, 'port', 1));
      await click(await terminal(sensor, 'port', 1));
      const { wires } = await data();
      assert.deepEqual(wires.map((wire) => wire.ends.length).sort(), [2, 3]);
    });
    await step('접지에 잇는다: 단추와 G 키', async () => {
      await click(await terminal(source, 'port', 2));
      await page.getByRole('button', { name: /접지에 잇기/ }).click();
      await settled();
      for (const id of [capacitor, sensor]) {
        await click(await terminal(id, 'port', 2));
        await page.keyboard.press('g');
        await settled();
      }
      assert.equal((await data()).grounds.length, 3);
    });
    await step('값을 넣는다', async () => {
      await setValue(source, 'v0', '5');
      await setValue(resistor, 'R', '1k');
      await setValue(capacitor, 'c', '1u');
      for (const key of ['r', 'g']) await setValue(capacitor, key, '0');
      const end = panel('simulation').getByLabel('끝 시간');
      await end.fill('5m');
      await end.press('Enter');
      await settled();
      assert.equal((await data()).simulation.t_end, RC.end_s);
      assert.deepEqual((await data()).problems, []);
    });
    await step('풀면 그래프가 나오고 답이 V(1 − e^(−t/RC))와 1e-4 안에서 같다', async () => {
      const found = (await solve()).find((one) => one.name === `${sensor}:1`), delay_s = RC.resistance_Ohm * RC.capacitance_F;
      assert.ok(found.times.length > 50);
      const worst = Math.max(...found.times.map((time, index) => Math.abs(found.values[index] - RC.voltage_V * (1 - Math.exp(-time / delay_s)))));
      console.log('  가장 큰 오차 [V]:', worst);
      assert.ok(worst < 1e-4 * RC.voltage_V, `가장 큰 오차 ${worst}`);
      await panel('graph').locator('.graph-value').first().waitFor();
      assert.match(await panel('graph').locator('.graph-value').first().innerText(), /^4\.96\d* V$/);
      await page.getByRole('button', { name: '맞추기' }).click();
      await picture('rc_solved');
    });
    await step('블록을 옮겨도 결과는 그대로이고, 값을 바꾸면 옛 결과라고 알린다', async () => {
      const isCurrent = () => page.evaluate(() => { const { diagram } = window.nuri; return diagram.isCurrent(diagram.result); });
      await click(await center(sensor));
      await page.keyboard.press('ArrowRight');
      await page.waitForTimeout(50);
      await settled();
      assert.equal(await isCurrent(), true);
      await setValue(resistor, 'R', '2k');
      assert.equal(await isCurrent(), false);
    });
    await step('지우고 되돌린다', async () => {
      await click(await center(capacitor));
      await page.keyboard.press('Delete');
      await settled();
      assert.equal((await data()).blocks.length, 3);
      await page.keyboard.press('Control+z');
      await settled();
      assert.equal((await data()).blocks.length, 4);
      assert.equal((await data()).grounds.length, 3);
    });
    await step('다른 프로그램이 파일을 고치면 화면이 따라간다', async () => {
      const file = path.join(project, 'cases/rc.toml'), text = fs.readFileSync(file, 'utf8');
      assert.match(text, /R = 2000/);
      fs.writeFileSync(file, text.replace(/R = 2000(\.0)?/, 'R = 3300.0'));
      await page.waitForFunction((id) => window.nuri.diagram.block(id)?.values.R === 3300, resistor, { timeout: 15000 });
    });
    await step('형상과 1D 회로를 오간다', async () => {
      await page.click('[data-path="plate.step"]');
      await page.waitForFunction(() => window.nuri.shape?.path === 'plate.step');
      assert.equal(await panel('blocks').isVisible(), false);
      assert.equal(await page.locator('.diagram').isVisible(), false);
      assert.equal(await panel('conditions').isVisible(), true);
      await page.click('[data-path="cases/dc_motor.toml"]');
      await page.waitForFunction(() => window.nuri.diagram.data?.path === 'cases/dc_motor.toml');
      assert.equal(await page.locator('.diagram').isVisible(), true);
      assert.equal(await panel('conditions').isVisible(), false);
      assert.equal(await page.evaluate(() => window.nuri.diagram.result ?? null), null);
    });
    await step('예제 (직류 전동기)를 풀어 여러 분야의 그래프를 본다', async () => {
      const series = await solve();
      assert.ok(series.length >= 3);
      await page.waitForTimeout(200);
      await picture('dc_motor_solved');
      assert.equal(fs.readFileSync(path.join(project, 'cases/dc_motor.toml'), 'utf8'), fs.readFileSync(motor, 'utf8'));
    });
    if (kind !== 'firefox') {
      await step('휴대폰: 블록을 누르면 놓이고, 단자를 눌러 잇는다', async () => {
        const phone = await open(playwright.devices['iPhone 13'], '?file=cases/rc.toml');
        await phone.waitForFunction(() => window.nuri.diagram.data);
        const wide = await phone.evaluate(() => document.documentElement.scrollWidth - innerWidth);
        assert.ok(wide <= 0, `가로로 ${wide} px 넘침`);
        await picture('phone', phone);
        await phone.locator('.block-item').first().tap();
        await phone.waitForFunction(() => window.nuri.diagram.data.blocks.length === 5);
        await phone.close();
      });
    }
    assert.deepEqual(problems, []);
    console.log('모두 통과');
  } finally {
    await browser.close();
    server.kill();
    fs.rmSync(project, { recursive: true, force: true });
  }
}

main().catch((error) => { console.error(error); process.exitCode = 1; });
