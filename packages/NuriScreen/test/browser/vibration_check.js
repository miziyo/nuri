// 구멍 뚫린 판의 고유 진동수를 화면에서만 구한다: 면을 눌러 고정하고, 풀고, 떨리는 모양을 3D에서 움직여 보고, 흔드는 진동수로 판정한다.
// 사용: node packages/NuriScreen/test/browser/vibration_check.js [화면 사진을 둘 폴더]. 풀이 때문에 1~2분 걸린다.

const { spawn } = require('node:child_process');
const fs = require('node:fs');
const os = require('node:os');
const path = require('node:path');
const assert = require('node:assert/strict');
const { chromium, devices } = require('playwright');

const root = path.resolve(__dirname, '../../../..');
const pictures = process.argv[2];
const project = fs.mkdtempSync(path.join(os.tmpdir(), 'nuri-vibration-'));
const casePath = 'cases/판 떨림.toml';
// 같은 판과 재료의 CalculiX 값 (Hz). benchmarks/calculix/solid3d_modal/README.md의 고정, h = 1.2 mm.
const CALCULIX = [789.42, 2719.66, 3811.71, 4949.60, 9068.66, 11768.71];

async function main() {
  fs.copyFileSync(path.join(root, 'examples/step/plate_hole.step'), path.join(project, 'plate.step'));
  const server = spawn('julia', ['--startup-file=no', `--project=${root}`, path.join(root, 'bin/nuri.jl'), 'gui', project, '--port', '8748', '--no-browser'], { stdio: ['ignore', 'pipe', 'inherit'] });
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

    await step('진동 해석을 만들고 재질과 고정을 정한다', async () => {
      await page.click('[data-path="plate.step"]');
      await conditions.getByLabel('해석의 이름').fill('판 떨림');
      await conditions.getByRole('button', { name: '진동 해석 만들기' }).click();
      await conditions.getByText('고정한 면이 없습니다').waitFor();
      assert.equal(await results.getByRole('button', { name: '풀기' }).isDisabled(), true); // 재질이 없다.
      await conditions.getByLabel('재질', { exact: true }).selectOption('S355');
      await written((data) => data.material?.density > 7000);
      if (!await conditions.getByLabel('영률').isVisible()) await conditions.getByText('값 보기와 고치기').click();
      for (const [label, value] of [['영률', '200'], ['밀도', '7800']]) {
        await conditions.getByLabel(label).fill(value);
        await page.keyboard.press('Enter');
      }
      await written((data) => data.material.youngs_modulus === 200e9 && data.material.density === 7800);
      await select('face.normal && face.normal[0] < -0.9');
      await conditions.getByRole('button', { name: '고정하기' }).click();
      await conditions.getByText('빠진 조건이 없습니다').waitFor();
      assert.equal(await conditions.getByRole('button', { name: '하중 더하기' }).count(), 0);
      await page.locator('#panel-settings').getByText('하중이 없음').waitFor();
      await picture('vibration-conditions');
    });
    await step('풀면 진동수가 CalculiX와 같고 떨리는 모양이 움직인다', async () => {
      await results.getByRole('button', { name: '풀기' }).click();
      await results.getByText('고유 진동수와 떨리는 모양').waitFor({ timeout: 270000 });
      await page.waitForFunction(() => window.nuri.result.name === 'mode_1' && window.nuri.result.isSwinging);
      const found = await page.evaluate(() => window.nuri.result.shown.quantities.filter((entry) => /^frequency_\d+$/.test(entry.name)).map((entry) => entry.value));
      assert.equal(found.length, CALCULIX.length);
      console.log('  진동수 (Hz):', found.map((value) => value.toFixed(1)).join(', '), '/ CalculiX:', CALCULIX.join(', '));
      CALCULIX.forEach((expected, at) => assert.ok(Math.abs(found[at] / expected - 1) < 2e-3, `${at + 1}: ${found[at]} Hz, CalculiX ${expected} Hz`));
      await results.getByRole('button', { name: /^1번 .*z 방향으로 흔들면 크게 떨림/ }).waitFor();
      const swells = [];
      for (let turn = 0; turn < 12; turn++) { swells.push(await page.evaluate(() => window.nuri.view.result.swell)); await page.waitForTimeout(140); }
      assert.ok(Math.min(...swells) < 0 && Math.max(...swells) > 0, `${swells}`);
      await results.getByRole('button', { name: '멈추기' }).click();
      const still = await page.evaluate(() => [window.nuri.view.result.swell, window.nuri.result.swell]);
      assert.equal(still[0], still[1]);
      // 판의 자유단은 크게 움직인 색, 고정한 끝은 움직이지 않는 색이다.
      const [free, held] = await page.evaluate(() => {
        const { view, result } = window.nuri, { gl } = view, ratio = view.canvas.width / view.width;
        view.draw();
        return [[0.045, -0.02, 0.005], [-0.047, 0, 0.005]].map((place) => {
          const cell = new Uint8Array(4), move = result.moveAt(place).map((part) => part * result.swell);
          const [x, y] = view.project(place.map((part, axis) => part + move[axis]));
          gl.readPixels(Math.round(x * ratio), Math.round(view.canvas.height - y * ratio), 1, 1, gl.RGBA, gl.UNSIGNED_BYTE, cell);
          return [...cell];
        });
      });
      assert.ok(free[0] > free[2] && held[2] > held[0], `${free} / ${held}`);
      await picture('vibration-mode-1');
      await results.getByRole('button', { name: /^2번 / }).click();
      await page.waitForFunction(() => window.nuri.result.name === 'mode_2' && !window.nuri.result.isSwinging);
      await picture('vibration-mode-2');
    });
    await step('흔드는 진동수를 적으면 다시 풀지 않고 판정한다', async () => {
      const shaker = results.getByLabel('흔드는 진동수', { exact: true });
      for (const [value, text] of [['1500', '떨어져 있습니다'], ['20000', '판정하지 못합니다']]) {
        await shaker.fill(value);
        await page.keyboard.press('Enter');
        await results.locator('.verdict').getByText(text).waitFor();
      }
      await results.getByLabel('분당 회전수').fill('45000');
      await page.keyboard.press('Enter');
      await results.locator('.verdict').getByText('흔드는 진동수에 가깝습니다').waitFor();
      await written((data) => data.criteria.avoid_frequency === 750);
      await results.getByLabel('떨어져야 하는 비율').fill('3');
      await page.keyboard.press('Enter');
      await results.locator('.verdict').getByText('떨어져 있습니다').waitFor();
      assert.equal((await read()).criteria.frequency_margin, 0.03);
      assert.equal(await page.evaluate(() => window.nuri.result.isShown), true);
      await results.getByRole('button', { name: '조건 보기' }).click();
      assert.equal(await page.evaluate(() => window.nuri.result.isShown), false);
      await picture('vibration-judged');
    });
    await step('움직임을 줄인 휴대폰에서는 멈춘 모양을 보인다', async () => {
      const context = await browser.newContext({ ...devices['iPhone 13'], reducedMotion: 'reduce' }), phone = await context.newPage();
      listen(phone);
      await phone.goto(`${address}?file=${encodeURIComponent(casePath)}`);
      await phone.locator('#panel-results').getByRole('button', { name: /^1번 / }).click();
      await phone.locator('.legend').waitFor();
      assert.equal(await phone.evaluate(() => window.nuri.result.isSwinging), false);
      await picture('vibration-phone', phone);
      await context.close();
    });
    assert.deepEqual(problems, []);
    console.log('진동 시험을 모두 통과했습니다.');
  } catch (error) {
    if (problems.length) console.error(problems);
    if (pictures) await browser.contexts()[0]?.pages()[0]?.screenshot({ path: path.join(pictures, 'vibration-failed.png') });
    throw error;
  } finally {
    await browser.close();
    server.kill();
    fs.rmSync(project, { recursive: true, force: true });
  }
}

main().catch((error) => { console.error(error); process.exit(1); });
