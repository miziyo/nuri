// 강과 알루미늄을 겹친 띠의 온도와, 그 온도로 휘는 모양을 화면에서만 구한다: 부품마다의 재질, 맞닿은 면의 열저항, 열전도 풀기, 그 온도로 접촉 해석 풀기. 온도는 이론값, 처짐은 CalculiX와 견준다.
// 사용: node packages/NuriScreen/test/browser/heat_assembly_check.js [화면 사진을 둘 폴더]

const { spawn } = require('node:child_process');
const fs = require('node:fs');
const os = require('node:os');
const path = require('node:path');
const assert = require('node:assert/strict');
const { chromium } = require('playwright');

const root = path.resolve(__dirname, '../../../..');
const pictures = process.argv[2];
const project = fs.mkdtempSync(path.join(os.tmpdir(), 'nuri-heat-assembly-'));
// 끝 (100, 5, 4) mm의 변위 (mm). benchmarks/calculix/solid3d_heated_strip/README.md의 값.
const CALCULIX = [0.25476, 0, -2.4486];

async function main() {
  fs.copyFileSync(path.join(root, 'examples/step/two_layer_strip.step'), path.join(project, 'strip.step'));
  const server = spawn('julia', ['--startup-file=no', `--project=${root}`, path.join(root, 'bin/nuri.jl'), 'gui', project, '--port', '8770', '--no-browser'], { stdio: ['ignore', 'pipe', 'inherit'] });
  const address = await new Promise((found, failed) => {
    let text = '';
    server.stdout.on('data', (part) => { text += part; const line = text.match(/http:\S+/); if (line) found(line[0]); });
    server.on('exit', () => failed(new Error('서버가 켜지지 않았습니다')));
  });
  const browser = await chromium.launch();
  const problems = [];
  const step = async (name, work) => { await work(); console.log('통과:', name); };
  let page;
  try {
    page = await browser.newPage({ viewport: { width: 1440, height: 900 }, deviceScaleFactor: 2 });
    page.on('console', (message) => message.type() === 'error' && problems.push(message.text()));
    page.on('pageerror', (error) => problems.push(error.stack));
    await page.goto(address);
    await page.waitForFunction(() => window.nuri?.look);
    const conditions = page.locator('#panel-conditions'), results = page.locator('#panel-results');
    const picture = (name) => pictures && page.screenshot({ path: path.join(pictures, `${name}.png`) });
    const written = async (test) => {
      for (let turn = 0; turn < 60; turn += 1) {
        const data = await page.evaluate(() => window.nuri.case.data);
        if (data && test(data)) return;
        await page.waitForTimeout(200);
      }
      assert.fail(`케이스에 적히지 않았습니다: ${test}`);
    };
    const select = (number) => page.evaluate((chosen) => window.nuri.select([{ shape: 0, number: chosen }]), number);
    const edit = (edits) => page.evaluate((chosen) => window.nuri.case.edit(chosen), edits);

    await step('조립품에서 열전도 해석을 만들고 부품마다 재질을 고른다', async () => {
      await page.click('[data-path="strip.step"]');
      await conditions.getByLabel('해석의 이름').fill('띠 데우기');
      await conditions.getByRole('button', { name: '열전도 해석 만들기' }).click();
      await conditions.getByLabel(/열이 넘어가는 정도$/).waitFor({ timeout: 60000 });
      await conditions.getByLabel('재질', { exact: true }).selectOption('S355');
      await written((data) => data.material?.conductivity === 53.3);
      await conditions.getByLabel('solid #386의 재질').selectOption('6061-T6');
      await written((data) => data.part?.[0]?.solid === 'solid #386' && data.part[0].material.conductivity === 167);
      assert.equal(await conditions.getByLabel('solid #386의 재질').inputValue(), '6061-T6');
    });
    await step('식는 면과 뜨거운 면을 정한다', async () => {
      await select(5);
      await conditions.getByLabel('열 조건의 종류').selectOption('convection');
      await conditions.getByLabel('식히는 것').selectOption('1000');
      await conditions.getByLabel('새 주위 온도').fill('20');
      await conditions.getByRole('button', { name: '열 조건 더하기' }).click();
      await written((data) => data.boundary?.[0]?.h === 1000);
      await conditions.getByText('빠진 조건이 없습니다').waitFor();
      await select(12);
      await conditions.getByLabel('열 조건의 종류').selectOption('temperature');
      await conditions.getByLabel('새 온도').fill('120');
      await conditions.getByRole('button', { name: '열 조건 더하기' }).click();
      await written((data) => data.boundary?.[1]?.temperature === 393.15);
    });
    await step('맞닿은 면으로 열이 넘어가는 정도를 정한다. 온도가 정해지지 않는 부품이 생기면 알린다', async () => {
      const kind = conditions.getByLabel(/열이 넘어가는 정도$/);
      await kind.selectOption('blocked');
      await written((data) => data.contact?.[0]?.conductance === 0);
      await conditions.getByText('빠진 조건이 없습니다').waitFor(); // 두 부품에 모두 온도를 정하는 조건이 있다.
      await conditions.getByRole('button', { name: '열 조건 2 지우기' }).click();
      await conditions.getByText('solid #386의 온도가 정해지지 않습니다').waitFor();
      await conditions.getByRole('button', { name: '되돌리기' }).click();
      await conditions.getByText('빠진 조건이 없습니다').waitFor();
      await kind.selectOption('joined');
      await written((data) => !data.contact?.length);
      await kind.selectOption('resisting');
      await written((data) => data.contact?.[0]?.conductance === 5000);
      await page.locator('#panel-settings').getByText('부품마다 따로 정함').first().waitFor();
      await picture('heat-assembly-conditions');
    });
    await step('풀면 부품마다의 온도가 이론값과 같다', async () => {
      await results.getByRole('button', { name: '풀기', exact: true }).click();
      await page.locator('.legend').getByText('온도').waitFor({ timeout: 270000 });
      await results.getByText('들어온 열과 나간 열이 같습니다').waitFor();
      const found = await page.evaluate(() => {
        const { vertex_face: faces, temperature } = window.nuri.result.loaded.arrays;
        return [5, 6, 11, 12].map((face) => { const values = temperature.filter((_, at) => faces[at] === face); return values.reduce((sum, value) => sum + value, 0) / values.length; });
      });
      const flux = 100 / (1 / 1000 + 0.002 / 53.3 + 1 / 5000 + 0.002 / 167);
      const expected = [293.15 + flux / 1000, 293.15 + flux * (1 / 1000 + 0.002 / 53.3), 393.15 - flux * 0.002 / 167, 393.15];
      console.log('  아래 면, 맞닿은 두 면, 위 면 (K):', found.map((value) => value.toFixed(2)).join(', '), '/ 이론:', expected.map((value) => value.toFixed(2)).join(', '));
      expected.forEach((value, at) => assert.ok(Math.abs(found[at] - value) < 0.05));
      await picture('heat-assembly-temperature');
    });
    await step('그 온도로 접촉 해석을 만든다. 하중이 없어도 된다', async () => {
      await page.click('[data-path="strip.step"]');
      await conditions.getByRole('button', { name: '접촉 해석 만들기' }).click();
      await conditions.getByLabel(/접촉의 종류$/).waitFor({ timeout: 60000 });
      await conditions.getByLabel('재질', { exact: true }).selectOption('S355');
      await written((data) => data.material?.thermal_expansion === 12e-6);
      await conditions.getByLabel('solid #386의 재질').selectOption('6061-T6');
      await written((data) => data.part?.[0]?.material?.thermal_expansion === 23.6e-6);
      for (const face of [1, 7]) {
        await select(face);
        await conditions.getByRole('button', { name: '고정하기' }).click();
        await written(new Function('data', `return data.fixed?.some((entry) => entry.faces.includes(${face}))`));
      }
      await conditions.getByText('하중이나 볼트 조임을 정하십시오').waitFor();
      await conditions.getByLabel('온도의 변화').selectOption('case');
      await written((data) => data.temperature?.heat_case === 'cases/띠 데우기.toml' && data.temperature.reference === 293.15);
      await conditions.getByText('빠진 조건이 없습니다').waitFor();
      await picture('heat-stress-conditions');
    });
    await step('풀면 끝의 처짐이 CalculiX와 1% 안에서 같다', async () => {
      await results.getByRole('button', { name: '풀기', exact: true }).click();
      await page.waitForFunction(() => window.nuri.result.loaded?.arrays.displacement, null, { timeout: 270000 });
      const move = await page.evaluate(() => {
        const { arrays: { positions, displacement }, origin_m: origin } = window.nuri.result.loaded;
        let best = Infinity, found = null;
        for (let at = 0; at < positions.length; at += 3) {
          const far = Math.hypot(...[0.1, 0.005, 0.004].map((part, axis) => positions[at + axis] + origin[axis] - part));
          if (far < best) [best, found] = [far, [...displacement.slice(at, at + 3)]];
        }
        return found.map((value) => 1000 * value);
      });
      console.log('  끝의 변위 (mm):', move.map((value) => value.toFixed(4)).join(', '), '/ CalculiX:', CALCULIX.join(', '));
      assert.ok(Math.abs(move[2] / CALCULIX[2] - 1) < 0.01 && Math.abs(move[0] / CALCULIX[0] - 1) < 0.01);
      await picture('heat-stress-result');
    });
    await step('선팽창 계수가 없는 재질이면 표의 값을 함께 적고, 직접 적은 값이면 알린다', async () => {
      await conditions.getByLabel('온도의 변화').selectOption('none');
      await written((data) => !data.temperature);
      await edit([{ remove: 'material.thermal_expansion' }]);
      assert.equal(await conditions.getByLabel('재질', { exact: true }).inputValue(), 'S355');
      await conditions.getByLabel('온도의 변화').selectOption('even');
      await written((data) => data.temperature?.rise === 0 && data.material.thermal_expansion === 12e-6);
      await conditions.getByLabel('오른 온도').fill('-30');
      await page.keyboard.press('Enter');
      await written((data) => data.temperature.rise === -30);
      await conditions.getByText('빠진 조건이 없습니다').waitFor();
      // 부품의 재질에 없는 값은 전체의 재질에서 가져온다. 둘 다 없을 때만 알린다.
      await edit([{ remove: 'part[1].material.thermal_expansion' }]);
      await written((data) => data.part[0].material.thermal_expansion === undefined);
      await conditions.getByText('빠진 조건이 없습니다').waitFor();
      await edit([{ remove: 'material.thermal_expansion' }]);
      await conditions.getByText('solid #386의 재질에 선팽창 계수가 없습니다').waitFor();
    });
    assert.deepEqual(problems, []);
  } catch (error) {
    if (problems.length) console.error(problems);
    if (pictures) await page?.screenshot({ path: path.join(pictures, 'heat-assembly-failed.png') });
    throw error;
  } finally {
    await browser.close();
    server.removeAllListeners('exit');
    server.kill('SIGKILL');
    fs.rmSync(project, { recursive: true, force: true });
  }
}

main().then(() => console.log('조립품 열전도 화면 시험을 모두 통과했습니다.'), (error) => { console.error(error); process.exitCode = 1; });
