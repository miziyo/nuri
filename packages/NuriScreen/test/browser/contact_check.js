// 화면만으로 억지 끼움을 풀어 본다: 고리 두 개 조립, 접촉 해석 만들기, 접촉의 종류 고르기, 풀기, 접촉 압력과 자른 면 보기. 압력과 안쪽의 응력은 라메 식과 견준다.
// OpenCASCADE (NURI_CAD_PYTHON)와 Playwright가 필요하다. 사용: node packages/NuriScreen/test/browser/contact_check.js [화면 사진을 둘 폴더]

const { spawn } = require('node:child_process');
const fs = require('node:fs');
const os = require('node:os');
const path = require('node:path');
const assert = require('node:assert/strict');
const { chromium, devices } = require('playwright');

const root = path.resolve(__dirname, '../../../..');
const pictures = process.argv[2];
const project = fs.mkdtempSync(path.join(os.tmpdir(), 'nuri-contact-'));
// 1/4 고리 두 개. 반지름 (mm): 안쪽 고리 20 ~ 30 + δ/2, 바깥 고리 30 − δ/2 ~ 45. 겹침 δ = 0.03, 길이 10.
const [R1, R2, R3, OVERLAP, LENGTH] = [20, 30, 45, 0.03, 10];
const E_PA = 210e9; // 재질 표의 S355
const square = (value) => value ** 2;
// 라메 식의 접촉 압력. 두 고리의 재질이 같으면 푸아송 비가 지워진다.
const LAME_PA = OVERLAP * E_PA / (R2 * ((square(R3) + square(R2)) / (square(R3) - square(R2)) + (square(R2) + square(R1)) / (square(R2) - square(R1))));
const ring = (name, inner, outer) => `[model]
name = "${name}"

[[feature]]
id = "ring"
type = "revolve"
plane = "xz"
axis = "z"
angle = 90
lines = [
    { id = "low", to = ["${outer} mm", 0] },
    { id = "outer", to = ["${outer} mm", "${LENGTH} mm"] },
    { id = "high", to = ["${inner} mm", "${LENGTH} mm"] },
    { id = "inner", to = ["${inner} mm", 0] },
]
`;

async function main() {
  if (!process.env.NURI_CAD_PYTHON) throw new Error('NURI_CAD_PYTHON이 없습니다 (docs/cad.md)');
  fs.writeFileSync(path.join(project, 'shaft.toml'), ring('shaft', R1, R2 + OVERLAP / 2));
  fs.writeFileSync(path.join(project, 'hub.toml'), ring('hub', R2 - OVERLAP / 2, R3));
  const server = spawn('julia', ['--startup-file=no', `--project=${root}`, path.join(root, 'bin/nuri.jl'), 'gui', project, '--port', '8762', '--no-browser'], { stdio: ['ignore', 'pipe', 'inherit'] });
  const address = await new Promise((found, failed) => {
    let text = '';
    server.stdout.on('data', (part) => { text += part; const line = text.match(/http:\S+/); if (line) found(line[0]); });
    server.on('exit', () => failed(new Error('서버가 켜지지 않았습니다')));
  });
  const browser = await chromium.launch();
  const problems = [];
  const open = async (settings, query = '') => {
    const page = await browser.newPage(settings);
    page.on('console', (message) => message.type() === 'error' && problems.push(message.text()));
    page.on('pageerror', (error) => problems.push(error.stack));
    await page.goto(address + query);
    await page.waitForFunction(() => window.nuri?.look);
    return page;
  };
  const picture = async (page, name) => pictures && page.screenshot({ path: path.join(pictures, `${name}.png`) });
  const step = async (name, work) => { await work(); console.log('통과:', name); };
  try {
    const page = await open({ viewport: { width: 1440, height: 900 }, deviceScaleFactor: 2 });
    const assembly = page.locator('#panel-assembly'), conditions = page.locator('#panel-conditions'), results = page.locator('#panel-results'), bar = page.locator('.guide-bar');
    const settled = (parts, mates) => page.waitForFunction(([partCount, mateCount]) => {
      const { assembly: now, shape } = window.nuri;
      return now.parts.length === partCount && now.mates.length === mateCount && !now.building && !now.problem && now.read.step.state === 'current'
        && new Set(shape.shapes[0]?.faces.map((face) => face.solid)).size === partCount;
    }, [parts, mates], { timeout: 60000 }).catch(async () => { throw new Error(`부품 ${parts}개, 맞춤 ${mates}개가 되지 않았습니다: ${await page.evaluate(() => JSON.stringify([window.nuri.assembly.problem, window.nuri.assembly.read]))}`); });
    // 이름으로 면을 고른다. 마우스로 누르는 것은 assembly_check.js가 시험한다.
    const select = (...names) => page.evaluate((wanted) => window.nuri.select(wanted.map((name) => ({ shape: 0, number: window.nuri.shape.shapes[0].faces.find((face) => face.name === name).number }))), names);
    const mate = async (type, ...names) => {
      await select(...names);
      await bar.getByRole('button', { name: type, exact: true }).click();
    };
    // 화면이 읽은 케이스가 `test`를 만족할 때까지 기다린다.
    const written = async (test) => {
      for (let turns = 0; turns < 60; turns += 1) {
        const data = await page.evaluate(() => window.nuri.case.data);
        if (data && test(data)) return;
        await page.waitForTimeout(200);
      }
      assert.fail(`케이스에 적히지 않았습니다: ${test}`);
    };

    await step('고리 두 개를 억지 끼움으로 조립한다', async () => {
      await page.locator('#panel-files').getByLabel('새 파일의 이름').fill('press');
      await page.locator('#panel-files').getByRole('button', { name: '새 조립품' }).click();
      for (const [index, file] of ['shaft.toml', 'hub.toml'].entries()) {
        await assembly.getByLabel('더할 부품의 파일').selectOption(file);
        await assembly.getByRole('button', { name: '부품 더하기', exact: true }).click();
        await settled(index + 1, 0);
        if (index === 0) assert.equal(await assembly.getByText('해석하기').isVisible(), false); // 부품 하나로는 접촉이 없다.
      }
      await mate('축 맞추기', 'shaft/ring.side.outer', 'hub/ring.side.inner');
      await settled(2, 1);
      await mate('나란히', 'shaft/ring.side.low', 'hub/ring.side.low');
      await settled(2, 2);
      await mate('나란히', 'shaft/ring.start', 'hub/ring.start');
      await settled(2, 3);
      await assembly.getByText('겹칩니다').waitFor();
    });
    await step('조립품에서 접촉 해석을 만들면 겹친 자리를 찾는다', async () => {
      assert.equal(await assembly.getByRole('button', { name: '구조 해석 만들기' }).count(), 0); // 입체 하나의 해석이다.
      await assembly.getByRole('button', { name: '접촉 해석 만들기' }).click();
      await conditions.getByText('0.03 mm 겹침').waitFor({ timeout: 60000 });
      await conditions.getByText('조이는 압력이 생기지 않습니다').waitFor(); // 자동은 붙임이다.
      await conditions.getByText('하중이나 볼트 조임을 정하십시오.').waitFor();
      await conditions.getByRole('button', { name: 'shaft ↔ hub 맞닿은 면 보기' }).click();
      assert.deepEqual(await page.evaluate(() => window.nuri.selected.map((place) => window.nuri.face(place).name).sort()), ['hub/ring.side.inner', 'shaft/ring.side.outer']);
      await picture(page, 'contact-found');
    });
    await step('부품마다의 재질과 볼트를 정하고 되돌린다', async () => {
      await conditions.getByLabel('재질', { exact: true }).selectOption('S355');
      await written((data) => data.material?.name === 'S355');
      const own = conditions.getByLabel('hub의 재질');
      const other = await own.locator('option').nth(2).getAttribute('value');
      await own.selectOption(other);
      await written((data) => data.part?.[0]?.solid === 'hub' && data.part[0].material.name === other);
      await own.selectOption('');
      await written((data) => !data.part?.length);
      // 입체를 번호로 적은 케이스에서도 같은 줄을 고친다. 줄이 둘이면 풀리지 않는다.
      await page.evaluate((value) => window.nuri.case.edit([{ append: 'part', value }]), { solid: 2, material: { name: '직접', youngs_modulus: 1e11, poisson_ratio: 0.3 } });
      await written((data) => data.part?.[0]?.solid === 2);
      await own.selectOption(other);
      await written((data) => data.part.length === 1 && data.part[0].material.name === other);
      await own.selectOption('');
      await written((data) => !data.part?.length);
      await conditions.getByLabel('볼트를 조이는 힘').fill('5000');
      await conditions.getByRole('button', { name: '볼트 조이기' }).click();
      await written((data) => data.bolt?.[0]?.force === 5000);
      await conditions.getByText('다른 부품에 붙어 있습니다').waitFor();
      await conditions.getByRole('button', { name: '볼트 1 지우기' }).click();
      await written((data) => !data.bolt?.length);
    });
    await step('접촉의 종류를 고르면 억지 끼움이 된다', async () => {
      const type = conditions.getByLabel('shaft ↔ hub 접촉의 종류');
      await type.selectOption('friction');
      await written((data) => data.contact?.[0]?.type === 'friction' && data.contact[0].friction_coefficient === 0.2);
      await type.selectOption('frictionless');
      await written((data) => data.contact?.[0]?.type === 'frictionless' && data.contact[0].friction_coefficient === undefined);
      await conditions.getByText('조이는 압력이 생기지 않습니다').waitFor({ state: 'detached' });
      await conditions.getByText('하중이나 볼트 조임을 정하십시오.').waitFor({ state: 'detached' }); // 겹침이 하중이다.
    });
    await step('대칭면을 고정하고 푼다', async () => {
      // 돌리기 시작한 면은 y = 0, 끝난 면은 x = 0, 아래 면은 z = 0이다.
      for (const [index, [face, axis]] of [['start', 'y'], ['end', 'x'], ['side.low', 'z']].entries()) {
        await select(`shaft/ring.${face}`, `hub/ring.${face}`);
        await conditions.getByRole('button', { name: '고른 면 2개 고정하기' }).click();
        await written((data) => data.fixed?.length === index + 1);
        for (const other of ['x', 'y', 'z'].filter((name) => name !== axis)) {
          await conditions.getByLabel(`고정 ${index + 1}의 ${other} 방향`).uncheck();
          await written((data) => !(data.fixed[index].components ?? ['x', 'y', 'z']).includes(other));
        }
      }
      await conditions.getByText('빠진 조건이 없습니다.').waitFor();
      await results.getByRole('button', { name: '풀기', exact: true }).click();
      await page.locator('.legend').getByText('응력 (von Mises)').waitFor({ timeout: 280000 });
      await picture(page, 'contact-stress');
    });
    await step('접촉 압력이 라메 식과 1% 안에서 같다', async () => {
      await results.getByRole('button', { name: '접촉 압력', exact: true }).click();
      await page.locator('.legend').getByText('접촉 압력').waitFor();
      await page.locator('.legend').getByText('맞닿지 않은 면').waitFor();
      const found = await page.evaluate(() => {
        const { result } = window.nuri, { arrays, fields } = result.loaded;
        const amount = (name) => result.shown.quantities.find((entry) => entry.name === name).value;
        const pressed = [...arrays.contact_pressure].filter((value) => value >= 0).sort((one, other) => one - other);
        return { mean: amount('shaft-hub_mean_pressure') ?? amount('hub-shaft_mean_pressure'), middle: pressed[Math.floor(pressed.length / 2)], share: pressed.length / arrays.contact_pressure.length, field: fields.find((entry) => entry.name === 'contact_pressure').limit, judgement: result.shown.judgement };
      });
      console.log(`  접촉 압력: 평균 ${(found.mean / 1e6).toFixed(3)} MPa, 그림의 가운데 값 ${(found.middle / 1e6).toFixed(3)} MPa, 라메 ${(LAME_PA / 1e6).toFixed(3)} MPa`);
      assert.ok(Math.abs(found.mean / LAME_PA - 1) < 0.01);
      assert.ok(Math.abs(found.middle / LAME_PA - 1) < 0.02);
      assert.ok(found.share > 0.01 && found.share < 0.9);
      assert.equal(found.judgement.verdict, 'ok');
      await results.getByText('평균 접촉 압력').waitFor();
      await results.getByText('기준을 만족합니다').waitFor();
      await picture(page, 'contact-pressure');
    });
    await step('조립품을 자르면 안쪽의 응력이 라메 식과 같고, 두 고리의 경계가 보인다', async () => {
      await results.getByRole('button', { name: '단면의 응력' }).click();
      await page.locator('.legend').getByText('단면의 응력').waitFor();
      const found = await page.evaluate(() => {
        const { result } = window.nuri, { origin_m: origin } = result.loaded, { arrays, values } = result.meshOf('von_mises_inside'), { positions: at, triangles } = arrays;
        const place = (vertex) => [0, 1, 2].map((axis) => at[3 * vertex + axis] + origin[axis]), parts = [{ area: 0, seen: [] }, { area: 0, seen: [] }];
        for (let t = 0; t < triangles.length; t += 3) {
          const corners = [...triangles.slice(t, t + 3)].map(place), [a, b, c] = corners, radius = Math.hypot((a[0] + b[0] + c[0]) / 3, (a[1] + b[1] + c[1]) / 3);
          const part = parts[radius < 0.03 ? 0 : 1];
          part.area += Math.abs((b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])) / 2;
          part.seen.push([radius, (values[triangles[t]] + values[triangles[t + 1]] + values[triangles[t + 2]]) / 3]);
        }
        const mean = (list) => list.reduce((sum, value) => sum + value, 0) / list.length;
        const near = ({ seen }, wanted) => mean(seen.filter(([radius]) => Math.abs(radius - wanted) < 5e-4).map(([, value]) => value));
        return { axis: result.section.axis, areas: parts.map(({ area }) => area * 1e6), stresses: [near(parts[0], 0.025), near(parts[1], 0.036)] };
      });
      // 길이 방향의 응력은 0이다. 반지름 방향과 둘레 방향의 응력에서 von Mises 응력을 셈한다.
      const stress = (wall, share, radius) => { const [radial, hoop] = [-1, 1].map((sign) => share * LAME_PA * (1 + sign * square(wall / radius))); return Math.sqrt(square(radial) + square(hoop) - radial * hoop); };
      const theory = [stress(R1, -square(R2) / (square(R2) - square(R1)), 25), stress(R3, square(R2) / (square(R3) - square(R2)), 36)];
      const areas = [square(R2) - square(R1), square(R3) - square(R2)].map((value) => Math.PI / 4 * value);
      console.log(`  단면의 응력: 안쪽 고리 ${(found.stresses[0] / 1e6).toFixed(2)} (라메 ${(theory[0] / 1e6).toFixed(2)}), 바깥 고리 ${(found.stresses[1] / 1e6).toFixed(2)} (라메 ${(theory[1] / 1e6).toFixed(2)}) MPa. 넓이 ${found.areas.map((value) => value.toFixed(1)).join(', ')} (치수 ${areas.map((value) => value.toFixed(1)).join(', ')}) mm²`);
      assert.equal(found.axis, 2); // 얇은 방향을 자른다.
      for (const index of [0, 1]) {
        assert.ok(Math.abs(found.stresses[index] / theory[index] - 1) < 0.02);
        assert.ok(Math.abs(found.areas[index] / areas[index] - 1) < 0.02);
      }
      await picture(page, 'contact-section');
      // 바깥 고리의 안쪽을 누르면 그 자리의 값이 나온다.
      await page.getByRole('button', { name: '위', exact: true }).click();
      const [x, y] = await page.evaluate(() => { const { view, result } = window.nuri, box = view.canvas.getBoundingClientRect(), at = view.project([0.036 * Math.SQRT1_2, 0.036 * Math.SQRT1_2, result.section.place]); return [box.left + at[0], box.top + at[1]]; });
      await page.mouse.click(x, y);
      const row = results.locator('.points > li').first();
      await row.getByText(/^단면의 응력 .* MPa$/).waitFor();
      const inner = await page.evaluate(() => window.nuri.result.points.list[0]);
      assert.ok(inner.isInside && Math.abs(inner.values.von_mises_inside.value / theory[1] - 1) < 0.03, JSON.stringify(inner));
      await results.getByRole('button', { name: 'x에 수직으로 자르기' }).click();
      await results.getByRole('button', { name: '단면의 변위' }).click();
      await page.locator('.legend').getByText('단면의 변위').waitFor();
      await picture(page, 'contact-section-across');
    });
    assert.deepEqual(problems, []);
  } catch (error) {
    if (problems.length) console.error(problems);
    if (pictures) await browser.contexts()[0]?.pages()[0]?.screenshot({ path: path.join(pictures, 'contact-failed.png') });
    throw error;
  } finally {
    await browser.close();
    server.removeAllListeners('exit');
    server.kill('SIGKILL');
    fs.rmSync(project, { recursive: true, force: true });
  }
}

main().then(() => console.log('접촉 해석 화면 시험을 모두 통과했습니다.'), (error) => { console.error(error); process.exitCode = 1; });
