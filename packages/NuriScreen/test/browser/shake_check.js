// 구멍 뚫린 판을 화면에서만 흔든다: 고정한 면을 흔들거나 힘을 주고, 풀고, 떨리는 모양과 진동수마다의 그래프를 보고, 판정한다.
// 사용: node packages/NuriScreen/test/browser/shake_check.js [화면 사진을 둘 폴더]. 풀이 때문에 약 6분 걸린다.

const { spawn } = require('node:child_process');
const fs = require('node:fs');
const os = require('node:os');
const path = require('node:path');
const assert = require('node:assert/strict');
const { chromium, devices } = require('playwright');

const root = path.resolve(__dirname, '../../../..');
const pictures = process.argv[2];
const project = fs.mkdtempSync(path.join(os.tmpdir(), 'nuri-shake-'));
const casePath = 'cases/흔들리는 판.toml';
// 끝에 z 방향 100 N을 789 Hz로 줄 때 끝 가운데의 변위 (m). benchmarks/calculix/solid3d_harmonic/README.md의 h = 1.2 mm.
const CALCULIX_M = Math.hypot(2.4364e-5, 8.7597e-4);

async function main() {
  fs.copyFileSync(path.join(root, 'examples/step/plate_hole.step'), path.join(project, 'plate.step'));
  const server = spawn('julia', ['--startup-file=no', `--project=${root}`, path.join(root, 'bin/nuri.jl'), 'gui', project, '--port', '8752', '--no-browser'], { stdio: ['ignore', 'pipe', 'inherit'] });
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

    const solve = async () => {
      await results.getByRole('button', { name: /풀기$/ }).click();
      await page.waitForFunction((before) => window.nuri.result.isShown && window.nuri.result.shown.run_id !== before, await page.evaluate(() => window.nuri.result.shown?.run_id ?? ''), { timeout: 270000 });
      return page.evaluate(() => Object.fromEntries(window.nuri.result.shown.quantities.map((entry) => [entry.name, entry.value])));
    };

    await step('흔들기 해석을 만들고 조건을 정한다', async () => {
      await page.click('[data-path="plate.step"]');
      await conditions.getByLabel('해석의 이름').fill('흔들리는 판');
      await conditions.getByRole('button', { name: '흔들기 해석 만들기' }).click();
      await conditions.getByText('흔드는 진동수의 범위를 적으십시오.').waitFor();
      await conditions.getByText('고정한 면을 흔들지, 면에 흔드는 힘을 줄지 정하십시오.').waitFor();
      const isAsked = (data) => page.evaluate(async (data) => {
        const { shaking } = await import('/structure_conditions.js');
        return shaking.missing({ case: { data: { fixed: [{}], analysis: { frequency_range: [1, 2] }, ...data } } }).length > 0;
      }, data);
      assert.deepEqual([await isAsked({ body: { gravity: [0, 0, 9.8] } }), await isAsked({ body: { gravity: [0, 0, 9.8], steady: true } }), await isAsked({ load: [{ steady: true }] }), await isAsked({ load: [{}] })], [false, true, true, false]);
      // 재질을 바꾸면 앞 재질의 피로 값이 남지 않는다. 티타늄은 재질 묶음이 없다.
      const material = conditions.getByLabel('재질', { exact: true });
      await material.selectOption('S235');
      await written((data) => data.material?.fatigue_group === 'steel');
      if (!await conditions.getByLabel('시험한 피로 강도').isVisible()) await conditions.getByText('값 보기와 고치기').click();
      await conditions.getByLabel('시험한 피로 강도').fill('150');
      await page.keyboard.press('Enter');
      await written((data) => data.material.fatigue_strength === 150e6);
      await material.selectOption('Ti-6Al-4V');
      await written((data) => data.material.tensile_strength === 895e6 && data.material.fatigue_group === undefined && data.material.fatigue_strength === undefined);
      await conditions.getByLabel('재질', { exact: true }).selectOption('S355');
      await written((data) => data.material?.density > 7000);
      if (!await conditions.getByLabel('영률').isVisible()) await conditions.getByText('값 보기와 고치기').click();
      for (const [label, value] of [['영률', '200'], ['밀도', '7800']]) {
        await conditions.getByLabel(label).fill(value);
        await page.keyboard.press('Enter');
      }
      await written((data) => data.material.youngs_modulus === 200e9 && data.material.density === 7800);
      for (const [label, value] of [['처음 진동수', '100'], ['끝 진동수', '3000']]) {
        await conditions.getByLabel(label).fill(value);
        await page.keyboard.press('Enter');
      }
      await written((data) => String(data.analysis?.frequency_range) === '100,3000');
      await select('face.normal && face.normal[0] < -0.9');
      await conditions.getByRole('button', { name: '고정하기' }).click();
      await conditions.getByLabel('고정한 면을 흔들기').check();
      await conditions.getByLabel('흔드는 방향').selectOption('y');
      await written((data) => data.base?.acceleration[1] === 9.81);
      await conditions.getByLabel('흔드는 방향').selectOption('z');
      await written((data) => data.base.acceleration[2] === 9.81);
      await conditions.getByLabel('흔드는 크기').fill('10');
      await page.keyboard.press('Enter');
      await written((data) => String(data.base.acceleration) === '0,0,98.1');
      await conditions.getByText('빠진 조건이 없습니다').waitFor();
      await page.locator('#panel-settings').getByText('가정한 값').waitFor();
      await picture('shake-conditions');
    });
    await step('풀면 가장 크게 떨리는 모양이 움직이고 진동수마다의 그래프가 나온다', async () => {
      const found = await solve();
      console.log(`  변위 ${(1000 * found.max_displacement).toFixed(4)} mm, 응력 ${(found.max_von_mises / 1e6).toFixed(2)} MPa, ${found.max_displacement_frequency.toFixed(1)} Hz`);
      assert.ok(Math.abs(found.max_displacement_frequency / 789.42 - 1) < 2e-3); // CalculiX의 첫 고유 진동수
      await page.locator('.legend').getByText('Hz로 흔들 때').waitFor();
      assert.equal(await page.evaluate(() => window.nuri.result.isSwinging), true);
      const swells = [];
      for (let turn = 0; turn < 12; turn++) { swells.push(await page.evaluate(() => window.nuri.view.result.swell)); await page.waitForTimeout(140); }
      assert.ok(Math.min(...swells) < 0 && Math.max(...swells) > 0, `${swells}`);
      await results.getByRole('button', { name: '멈추기' }).click();
      await results.getByRole('heading', { name: '흔드는 진동수마다' }).waitFor();
      await results.getByText('최대 응력이 나는 자리의 응력').waitFor();
      assert.equal(await page.evaluate(() => window.nuri.result.isSwinging), false);
      await picture('shake-stress');
      await results.getByRole('button', { name: '변위', exact: true }).click();
      await page.waitForFunction(() => window.nuri.result.name === 'displacement');
      const [x, y] = await page.evaluate(() => { const { view, result } = window.nuri, place = [0.045, 0, 0.005]; const box = view.canvas.getBoundingClientRect(), [across, down] = view.project(place.map((part, axis) => part + result.moveAt(place)[axis] * result.swell)); return [box.left + across, box.top + down]; });
      await page.mouse.click(x, y);
      await results.getByText(/^변위 0\.\d+ mm/).waitFor();
      await picture('shake-displacement');
      await results.getByRole('button', { name: '단면의 응력' }).click();
      await page.waitForFunction(() => window.nuri.result.name === 'von_mises_inside');
    });
    await step('감쇠비를 가정했으면 절반일 때도 견뎌야 만족한다', async () => {
      const verdict = results.locator('.verdict'), factor = results.getByLabel('안전 기준');
      await verdict.getByText('판정하지 못합니다').waitFor();
      await results.getByText('감쇠비가 가정한 값이라 판정하지 않습니다').waitFor(); // 감쇠비가 절반이면 피로의 여유가 1.3배다.
      for (const [value, text] of [['1.2', '기준을 만족합니다'], ['8', '기준보다 약합니다']]) {
        await factor.fill(value);
        await page.keyboard.press('Enter');
        await verdict.getByText(text).waitFor();
      }
    });
    await step('오래 흔들려도 견디는지 피로로 판정한다. 다시 풀지 않는다', async () => {
      const verdict = results.locator('.verdict'), run = await page.evaluate(() => window.nuri.result.shown.run_id);
      const type = async (label, value) => { await results.getByLabel(label).fill(value); await page.keyboard.press('Enter'); };
      const margin = async () => (await operation('result_read', { run_id: run })).judgement.fatigue.safety_factor;
      await type('안전 기준', '2.6');
      await verdict.getByText('기준보다 약합니다').waitFor(); // 항복의 여유는 5.3배인데 피로의 여유가 2.54배다.
      await results.getByText('안전 기준을 지키며 흔들 수 있는 시간은').waitFor();
      const rough = await margin();
      await picture('shake-fatigue');
      await type('흔드는 시간', '0.01');
      await written((data) => data.criteria.shaking_time === 36);
      await results.getByText('36초').waitFor();
      assert.ok(await margin() > 1.5 * rough);
      await type('흔드는 시간', '');
      await written((data) => data.criteria.shaking_time === undefined);
      await conditions.getByLabel('부품의 표면').selectOption({ label: '갈아서 다듬음 (Rz 12.5 µm)' });
      await written((data) => data.material.surface_roughness === 12.5e-6);
      assert.ok(await margin() > 1.05 * rough);
      assert.equal(await page.evaluate(() => window.nuri.result.shown.is_current), true);
    });
    await step('흔드는 힘을 주면 가장 큰 변위가 CalculiX와 같다', async () => {
      await results.getByRole('button', { name: '조건', exact: true }).click();
      await conditions.getByLabel('고정한 면을 흔들기').uncheck();
      await written((data) => data.base === undefined);
      await select('face.normal && face.normal[0] > 0.9');
      await conditions.getByLabel('힘의 방향').selectOption('4');
      await conditions.getByLabel('하중의 크기').fill('100');
      await conditions.getByRole('button', { name: '하중 더하기' }).click();
      await written((data) => String(data.load?.[0]?.force) === '0,0,100');
      const found = await solve();
      console.log(`  변위 ${(1000 * found.max_displacement).toFixed(4)} mm / CalculiX ${(1000 * CALCULIX_M).toFixed(4)} mm`);
      assert.ok(Math.abs(found.max_displacement / CALCULIX_M - 1) < 5e-3);
    });
    await step('일정한 하중을 더하면 합친 응력으로 항복과 피로를 판정한다', async () => {
      await results.getByRole('button', { name: '조건', exact: true }).click();
      await select('face.normal && face.normal[0] > 0.9');
      await conditions.getByLabel('흔들리는지').selectOption('steady');
      await conditions.getByLabel('힘의 방향').selectOption('0');
      await conditions.getByLabel('하중의 크기').fill('6000');
      await conditions.getByRole('button', { name: '하중 더하기' }).click();
      await written((data) => String(data.load?.[1]?.force) === '6000,0,0' && data.load[1].steady === true && data.load[0].steady === undefined);
      // 카드에서 바꾸고 되돌린다. 무게는 일정한 하중으로 적는다.
      const first = conditions.getByLabel('하중 1은 일정함');
      await first.click();
      await written((data) => data.load[0].steady === true);
      await conditions.getByText('고정한 면을 흔들지, 면에 흔드는 힘을 줄지 정하십시오.').waitFor();
      await conditions.getByLabel('하중 1은 일정함').click();
      await written((data) => data.load[0].steady === undefined);
      await conditions.getByLabel('부품의 무게').click();
      await written((data) => data.body?.steady === true && data.body.gravity[2] === -9.81);
      await conditions.getByLabel('부품의 무게').click();
      await written((data) => data.body === undefined);
      await picture('shake-steady-conditions');
      const found = await solve();
      const judgement = (await operation('result_read', { run_id: await page.evaluate(() => window.nuri.result.shown.run_id) })).judgement;
      console.log(`  흔들림 ${(found.max_von_mises / 1e6).toFixed(1)} MPa, 합침 ${(found.combined_max_von_mises / 1e6).toFixed(1)} MPa, 피로의 여유 ${judgement.fatigue.safety_factor.toFixed(3)}배`);
      assert.ok(found.combined_max_von_mises > found.max_von_mises + 20e6); // 구멍 가장자리에서 10 MPa의 약 3배가 더해진다.
      assert.ok(judgement.fatigue.mean_Pa > 20e6 && judgement.fatigue.equivalent_amplitude_Pa > judgement.fatigue.amplitude_Pa);
      await results.getByText('일정한 하중과 흔들림을 합친 최대 응력', { exact: true }).waitFor();
      await results.getByText('흔들리는 응력의 최대 (von Mises)', { exact: true }).waitFor();
      await results.getByText('일정하게 당기면 피로에 약해지므로').waitFor();
      await picture('shake-steady-judgement');
    });
    await step('합친 응력을 3D 색으로 보고, 누른 자리의 값을 읽는다', async () => {
      const amounts = await page.evaluate(() => Object.fromEntries(window.nuri.result.shown.quantities.map(({ name, value }) => [name, value])));
      const shownField = () => page.evaluate(() => { const { name, loaded, labels } = window.nuri.result; return { name, limit: loaded.fields.find((entry) => entry.name === name).limit, labels: labels.map(({ text }) => text) }; });
      // 풀이가 끝나면 판정에 쓴 합친 응력이 먼저 보인다.
      const total = await shownField();
      assert.equal(total.name, 'combined_von_mises');
      assert.equal(total.limit, amounts.combined_max_von_mises);
      assert.ok(total.labels.some((text) => text.startsWith('최대 ')));
      assert.ok(total.labels.some((text) => /^점 1: [\d.]+ MPa$/.test(text)), '앞에서 누른 점에도 합친 응력이 나온다');
      await page.locator('.legend').getByText('일정한 하중과 합친 응력 (von Mises)').waitFor();
      await picture('shake-combined');
      await results.getByRole('button', { name: '흔들리는 응력', exact: true }).click();
      await page.waitForFunction(() => window.nuri.result.name === 'von_mises');
      assert.equal((await shownField()).limit, amounts.max_von_mises);
      await results.getByRole('button', { name: '단면의 합친 응력', exact: true }).click();
      await page.waitForFunction(() => window.nuri.result.name === 'combined_von_mises_inside');
      await picture('shake-combined-section');
    });
    await step('움직임을 줄인 휴대폰에서는 멈춘 모양을 보인다', async () => {
      const context = await browser.newContext({ ...devices['iPhone 13'], reducedMotion: 'reduce' }), phone = await context.newPage();
      listen(phone);
      await phone.goto(`${address}?file=${encodeURIComponent(casePath)}`);
      await phone.locator('#panel-results').getByRole('button', { name: '변위', exact: true }).click();
      await phone.locator('.legend').waitFor();
      assert.equal(await phone.evaluate(() => window.nuri.result.isSwinging), false);
      await picture('shake-phone', phone);
      await context.close();
    });
    assert.deepEqual(problems, []);
    console.log('흔들기 시험을 모두 통과했습니다.');
  } catch (error) {
    if (problems.length) console.error(problems);
    if (pictures) await browser.contexts()[0]?.pages()[0]?.screenshot({ path: path.join(pictures, 'shake-failed.png') });
    throw error;
  } finally {
    await browser.close();
    server.kill();
    fs.rmSync(project, { recursive: true, force: true });
  }
}

main().catch((error) => { console.error(error); process.exit(1); });
