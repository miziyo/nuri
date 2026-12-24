// 다른 CAD의 기본 튜토리얼 (examples/cad/tutorials)을 화면에서 연다. 모든 작업의 칸이 적힌 값을 그대로 돌려주는지 보고,
// 새 작업 (기준 평면, 세 점을 지나는 평면, 길 따라 밀기, 빼기 기울기, 글자, 바깥 껍질, 면 그대로 밀기, 만나는 데까지 밀기, 윤곽 띄우기, 자르기, 모퉁이마다 뚫는 구멍, 둥글기까지 되풀이하기, 테두리의 띠, 식으로 정한 곡선)을 칸으로 만들어 부피를 정답과 비교한다.
// OpenCASCADE (NURI_CAD_PYTHON)와 Playwright가 있는 곳에서 손으로 돌린다.
// 사용: node packages/NuriScreen/test/browser/tool_tutorial_check.js [화면 사진을 둘 폴더]

const { spawn } = require('node:child_process');
const fs = require('node:fs');
const os = require('node:os');
const path = require('node:path');
const assert = require('node:assert/strict');
const { chromium } = require('playwright');

const root = path.resolve(__dirname, '../../../..');
const tutorials = path.join(root, 'examples/cad/tutorials');
const pictures = process.argv[2];
const project = fs.mkdtempSync(path.join(os.tmpdir(), 'nuri-tutorials-'));

async function start() {
  const server = spawn('julia', ['--startup-file=no', `--project=${root}`, path.join(root, 'bin/nuri.jl'), 'gui', project, '--port', '8771', '--no-browser'], { stdio: ['ignore', 'pipe', 'inherit'] });
  const address = await new Promise((found, failed) => {
    let text = '';
    server.stdout.on('data', (part) => {
      text += part;
      const line = text.match(/http:\S+/);
      if (line) found(line[0]);
    });
    server.on('exit', () => failed(new Error('서버가 켜지지 않았습니다')));
  });
  return { server, address };
}

const BLOCK = `[model]
name = "block"

[[feature]]
id = "body"
type = "extrude"
plane = "xy"
distance = "10 mm"
rectangle = { corner = [0, 0], size = ["40 mm", "30 mm"] }
`;
const ROOF = `
[[feature]]
id = "roof"
type = "extrude"
plane = "xy"
offset = "30 mm"
distance = "5 mm"
rectangle = { corner = [0, 0], size = ["40 mm", "30 mm"] }
`;
// 기준 평면 다섯: 바닥에서 띄우고 기울인 것, 그 위에서 다시 돌린 것, 부품의 옆면과 앞면에서 시작한 것, 세 점을 지나는 것. 평면마다 핀을 세운다.
const PLANES = [['tilted', 'plane = "xy"\noffset = "25 mm"\naxis = "y"\nthrough = [0, 0, "25 mm"]\nangle = 30'],
  ['twice', 'face = "tilted"\noffset = "12 mm"\naxis = "x"\nthrough = ["3 mm", "4 mm", 0]\nangle = -20'],
  ['side', 'face = "body.side.left"\noffset = "15 mm"\naxis = "z"\nangle = 25'], ['front', 'plane = "xz"\noffset = "-20 mm"\naxis = "x"\nangle = 10'],
  ['corners', 'points = [["60 mm", 0, 0], ["70 mm", "8 mm", "3 mm"], ["58 mm", "20 mm", "12 mm"]]\noffset = "2 mm"\naxis = "z"\nangle = 15']];
const PINS = PLANES.map(([id, keys]) => `
[[feature]]
id = "${id}"
type = "plane"
${keys}

[[feature]]
id = "spot_${id}"
type = "sketch"
face = "${id}"
circle = { center = ["5 mm", "8 mm"], diameter = "4 mm" }

[[feature]]
id = "pin_${id}"
type = "extrude"
profile = "spot_${id}"
distance = "3 mm"
`).join('');
const ROAD = `[model]
name = "road"

[[feature]]
id = "ring"
type = "sketch"
plane = "xy"
circle = { center = [0, 0], diameter = "8 mm" }

[[feature]]
id = "road"
type = "sketch"
plane = "xz"

[feature.sketch]
points = { a = [0, 0], b = [0, "20 mm"], m = ["30 mm", "20 mm"], c = ["30 mm", "50 mm"], d = ["40 mm", "55 mm"], e = ["50 mm", "50 mm"] }
edges = [{ id = "up", from = "a", to = "b" }, { id = "bend", from = "c", to = "b", center = "m" }]
`;

async function main() {
  if (!process.env.NURI_CAD_PYTHON) throw new Error('NURI_CAD_PYTHON이 없습니다 (docs/cad.md)');
  fs.cpSync(tutorials, project, { recursive: true });
  for (const name of ['block.toml', 'plain.toml', 'corner.toml']) fs.writeFileSync(path.join(project, name), BLOCK);
  fs.writeFileSync(path.join(project, 'roof.toml'), BLOCK + ROOF);
  fs.writeFileSync(path.join(project, 'pins.toml'), BLOCK + PINS);
  for (const name of ['slope.toml', 'copies.toml', 'band.toml']) fs.writeFileSync(path.join(project, name), BLOCK);
  fs.writeFileSync(path.join(project, 'hill.toml'), '[model]\nname = "hill"\n');
  fs.writeFileSync(path.join(project, 'road.toml'), ROAD);
  fs.writeFileSync(path.join(project, 'smooth.toml'), ROAD.replace('[{ id = "up"', '[{ id = "wave", from = "c", to = "e", via = ["d"] }, { id = "up"'));
  const { server, address } = await start();
  const browser = await chromium.launch();
  const problems = [];
  try {
    const page = await browser.newPage({ viewport: { width: 1440, height: 900 }, deviceScaleFactor: 2 });
    page.on('console', (message) => message.type() === 'error' && problems.push(message.text()));
    page.on('pageerror', (error) => problems.push(error.stack));
    await page.goto(address);
    await page.waitForFunction(() => window.nuri?.look);

    const panel = (name) => page.locator(`#panel-${name}`);
    const model = panel('model');
    const form = panel('feature');
    const field = (key) => form.locator(`[data-key="${key}"]`);
    const picture = async (name) => pictures && page.screenshot({ path: path.join(pictures, `${name}.png`) });
    const step = async (name, work) => {
      await work();
      console.log('통과:', name);
    };
    const open = async (file) => {
      await page.evaluate((name) => window.nuri.open(name), file);
      await page.waitForFunction((name) => window.nuri.model.path === name && window.nuri.model.read, file);
    };
    const volume = (expected, tolerance = 1e-6) => page.waitForFunction(([value, limit]) => {
      const { model: now } = window.nuri;
      return !now.building && !now.problem && now.built && Math.abs(now.built.volume_mm3 / value - 1) < limit;
    }, [expected, tolerance], { timeout: 60000 }).catch(async () => {
      throw new Error(`부피 ${expected}가 되지 않았습니다: ${await page.evaluate(() => JSON.stringify([window.nuri.model.built?.volume_mm3, window.nuri.model.problem]))}`);
    });
    const add = async (type) => {
      await model.getByLabel('더할 작업').selectOption(type);
      await model.getByRole('button', { name: '작업 더하기' }).click();
      await form.locator('form').waitFor();
    };
    const save = () => form.getByRole('button', { name: '작업 더하기', exact: true }).click();
    const undo = () => model.getByRole('button', { name: '되돌리기' }).click();
    const pick = (...names) => page.evaluate((wanted) => {
      const { shape, select } = window.nuri;
      window.nuri.select(shape.shapes[0].faces.filter((face) => wanted.includes(face.name)).map((face) => ({ shape: 0, number: face.number })));
    }, names);

    await step('튜토리얼 모델의 모든 작업: 칸을 열고 그대로 적용해도 파일의 값이 바뀌지 않는다', async () => {
      const files = fs.readdirSync(project, { recursive: true }).filter((name) => name.endsWith('.toml') && /^\[model\]/m.test(fs.readFileSync(path.join(project, name), 'utf8'))).map((name) => name.split(path.sep).join('/'));
      const different = await page.evaluate(async (names) => {
        const { model: now } = window.nuri;
        const { call } = await import('/operations.js');
        const found = [];
        let count = 0;
        const sorted = (value) => (Array.isArray(value) ? value.map(sorted) : value && typeof value === 'object'
          ? Object.fromEntries(Object.keys(value).sort().map((key) => [key, sorted(value[key])])) : String(value));
        // 켜진 값이 기본값과 같으면 (false) 칸은 적지 않는다.
        const text = (value) => JSON.stringify(sorted(Object.fromEntries(Object.entries(value).filter(([, part]) => part !== false))));
        for (const name of names) {
          // 형상은 만들지 않고 모델의 내용만 읽는다 (모델 하나에 약 2초를 아낀다).
          now.path = name;
          now.read = await call('model_read', { path: name, data: true });
          if (!now.read.check.ok) found.push([name, now.read.check]);
          if (now.features.some((feature) => feature.type === 'sketch') && !now.read.sketches) found.push([name, '스케치의 그림이 없다']);
          for (const feature of now.features) {
            let saved = null;
            now.saveFeature = async (values) => { saved = values; };
            now.choose({ id: feature.id, values: feature, isNew: false });
            for (let turn = 0; turn < 100 && document.querySelector('#panel-feature form input[aria-label="작업의 이름"]')?.value !== feature.id; turn += 1) await new Promise((done) => setTimeout(done, 10));
            document.querySelector('#panel-feature form').requestSubmit();
            count += 1;
            if (!saved || text(saved) !== text(feature)) found.push([name, feature, saved]);
          }
          now.choose(null);
          delete now.saveFeature;
        }
        now.path = null;
        now.read = null;
        return { found, count, files: names.length };
      }, files);
      assert.deepEqual(different.found, [], JSON.stringify(different.found.slice(0, 5), null, 1));
      assert.ok(different.count > 300);
      console.log(`  모델 ${different.files}개, 작업 ${different.count}개`);
    });

    const block = 40 * 30 * 10;
    await step('기준 평면을 더하고, 그 평면의 이름으로 비스듬한 구멍을 판다', async () => {
      await open('block.toml');
      await add('plane');
      await save();
      await page.waitForFunction(() => window.nuri.model.features.some((feature) => feature.id === 'plane1'));
      await page.evaluate(() => window.nuri.model.startFeature('extrude', { face: 'plane1', operation: 'cut', distance: 'through', direction: 'both' }));
      await form.getByLabel('윤곽').selectOption('circle');
      await field('circle').getByLabel('원 중심 가로').fill('10 mm');
      await field('circle').getByLabel('원 중심 세로').fill('15 mm');
      await field('circle').getByLabel('원 지름').fill('4 mm');
      assert.equal(await field('face').locator('datalist option').count(), 1);
      await picture('1-tilted');
      await save();
      await volume(block - Math.PI * 4 * 10 / Math.cos(Math.PI / 6));
    });

    await step('화면이 셈한 기준 평면의 자리가 형상 엔진과 같다', async () => {
      await open('pins.toml');
      await page.evaluate(() => window.nuri.model.build());
      await volume(block + PLANES.length * Math.PI * 4 * 3);
      const gaps = await page.evaluate(() => window.nuri.guide.sketches().map(({ id, curves: [curve] }) => {
        const face = window.nuri.shape.shapes[0].faces.find((entry) => entry.name === `${id.replace('spot', 'pin')}.start`);
        const middle = [0, 1, 2].map((axis) => (curve[0][axis] + curve[24][axis]) / 2); // 원의 맞은편 두 점
        return Math.hypot(...middle.map((value, axis) => value - face.center_m[axis]));
      }));
      assert.equal(gaps.length, PLANES.length);
      assert.ok(Math.max(...gaps) < 1e-8, JSON.stringify(gaps));
    });

    await step('세 점을 적어 평면을 만들고, 그 평면으로 모퉁이를 자른다', async () => {
      await open('corner.toml');
      await add('plane');
      await form.getByLabel('처음 평면').selectOption('points');
      const places = field('points').getByRole('textbox');
      for (const [index, value] of ['10 mm', '0', '10 mm', '0', '15 mm', '10 mm', '0', '0', '4 mm'].entries()) await places.nth(index).fill(value);
      await picture('1-three-points');
      await save();
      await page.waitForFunction(() => window.nuri.model.read.planes.length === 1);
      assert.deepEqual(await page.evaluate(() => Object.keys(window.nuri.model.features.at(-1)).sort()), ['id', 'points', 'type']);
      await page.evaluate(() => window.nuri.model.saveFeature({ id: 'cut', type: 'split', face: 'plane1' }));
      await volume(block - (10 * 15 * 6) / 6);
      await picture('1-corner-cut');
    });

    await step('기준 평면을 골라 마우스로 그리고, 밀고, 다시 연다', async () => {
      await open('slope.toml');
      await page.evaluate(() => window.nuri.model.build());
      await volume(block);
      await add('plane');
      await field('offset').getByRole('textbox').fill('5 mm');
      await save();
      await page.waitForFunction(() => window.nuri.model.read.planes.length === 1 && !window.nuri.model.building);
      await page.evaluate(() => window.nuri.model.choose(null));
      await model.getByRole('button', { name: '스케치', exact: true }).click();
      await picture('1-pick-plane');
      await page.getByRole('button', { name: '기준 평면 plane1' }).click();
      await page.waitForFunction(() => window.nuri.sketch.isOpen);
      const settled = () => page.evaluate(async () => { let work; do { work = window.nuri.sketch.work; await work; } while (work !== window.nuri.sketch.work); window.nuri.view.draw(); });
      const press = async (point) => {
        const at = await page.evaluate((place) => { const { sketch, view } = window.nuri, box = view.container.getBoundingClientRect(), [x, y] = sketch.pixel(place); return [box.left + x, box.top + y]; }, point);
        await page.mouse.click(...at);
        await settled();
      };
      await settled();
      await page.locator('.sketch').getByRole('button', { name: '원', exact: true }).click();
      await press([20, 16]);
      await press([24, 16]);
      const drawn = await page.evaluate(() => { const { table, seen } = window.nuri.sketch; return [Object.values(seen.points), Object.values(seen.radii), table.circles.length]; });
      assert.ok(Math.hypot(drawn[0][0][0] - 20, drawn[0][0][1] - 16) < 1e-6 && Math.abs(drawn[1][0] - 4) < 1e-6, JSON.stringify(drawn));
      await picture('1-draw-on-plane');
      await page.locator('.sketch').getByRole('button', { name: '그리기 끝' }).click();
      await page.getByRole('button', { name: '돌출 (밀어서 3D로)' }).click();
      await field('operation').getByRole('combobox').selectOption('cut');
      await field('distance').getByLabel('길이 끝까지').check();
      await field('direction').getByRole('combobox').selectOption('both');
      await save();
      await volume(block - Math.PI * 16 * 10 / Math.cos(Math.PI / 6));
      await picture('1-cut-from-plane');
      await page.evaluate(() => window.nuri.model.editSketch('sketch1'));
      await page.waitForFunction(() => window.nuri.sketch.isOpen);
      await settled();
      assert.equal(await page.evaluate(() => window.nuri.sketch.table.circles.length), 1);
      await page.locator('.sketch').getByRole('button', { name: '그리기 취소' }).click();
    });

    await step('면의 테두리를 그대로 밀고, 옆면을 기울인다', async () => {
      await open('plain.toml');
      await page.evaluate(() => window.nuri.model.build());
      await volume(block);
      await pick('body.end');
      await model.getByRole('button', { name: '면 그대로 밀기' }).click();
      assert.equal(await field('outline').getByRole('combobox').inputValue(), 'body.end');
      assert.equal(await form.locator('[data-either="place"]').isHidden(), true);
      await field('distance').getByRole('textbox').first().fill('5 mm');
      await save();
      await volume(40 * 30 * 15);
      await undo();
      await volume(block);
      await pick('body.side.left', 'body.side.right', 'body.side.top', 'body.side.bottom');
      const names = await page.evaluate(() => window.nuri.model.selectedNames());
      await page.evaluate((faces) => window.nuri.model.startFeature('draft', { faces }), names);
      await field('from').getByRole('combobox').fill('body.start');
      await field('angle').getByRole('textbox').fill('10');
      await save();
      const less = 2 * 10 * Math.tan(Math.PI / 18);
      const top = (40 - less) * (30 - less);
      const middle = (40 - less / 2) * (30 - less / 2);
      await volume(10 * (block / 10 + 4 * middle + top) / 6);
      await picture('2-draft');
      await undo();
      await volume(block);
    });

    await step('바깥에 벽을 두르고, 글자를 새긴다', async () => {
      await add('shell');
      await field('side').getByRole('combobox').selectOption('outside');
      await save();
      await volume(44 * 34 * 14 - block);
      await undo();
      await volume(block);
      await pick('body.end');
      await model.getByRole('button', { name: '글자', exact: true }).click();
      await field('text').getByRole('textbox').fill('Nuri');
      await field('operation').getByRole('combobox').selectOption('cut');
      assert.equal(await field('at').getByRole('textbox').first().inputValue(), '20 mm'); // 면의 가운데
      await save();
      await page.waitForFunction((value) => {
        const { model: now } = window.nuri;
        return !now.building && !now.problem && now.built && now.built.volume_mm3 < value - 20 && now.features.at(-1).type === 'text';
      }, block, { timeout: 60000 });
      await picture('3-text');
    });

    await step('면의 모퉁이마다 구멍을 뚫고, 둥글게 한 돌기를 되풀이한다', async () => {
      await open('copies.toml');
      await page.evaluate(() => window.nuri.model.build());
      await volume(block);
      await pick('body.end');
      await model.getByRole('button', { name: '구멍', exact: true }).click();
      await form.getByLabel('구멍의 자리').selectOption('inset');
      await field('inset').getByRole('textbox').fill('4 mm');
      await field('diameter').getByRole('textbox').fill('3 mm');
      await picture('4-inset-holes');
      await save();
      const holed = block - 4 * Math.PI * 1.5 ** 2 * 10;
      await volume(holed);
      assert.equal(await page.evaluate(() => 'at' in window.nuri.model.features.at(-1)), false);
      const post = { id: 'post', type: 'extrude', face: 'body.end', distance: '6 mm', circle: { center: ['12 mm', '15 mm'], diameter: '6 mm' } };
      await page.evaluate((feature) => window.nuri.model.saveFeature(feature), post);
      await volume(holed + 6 * Math.PI * 9);
      await page.evaluate(() => window.nuri.model.saveFeature({ id: 'rim', type: 'chamfer', around: ['post.end'], distance: '1 mm' }));
      const one = 6 * Math.PI * 9 - Math.PI * (3 - 1 / 3); // 파푸스: 깎인 삼각형이 축 둘레로 돈다
      await volume(holed + one);
      await add('pattern');
      const chosen = field('features').getByRole('checkbox');
      const names = await chosen.evaluateAll((boxes) => boxes.map((box) => box.getAttribute('aria-label') ?? box.parentElement.textContent));
      for (const [index, name] of names.entries()) await chosen.nth(index).setChecked(/post|rim/.test(name));
      await form.getByLabel('반복').selectOption('move');
      await field('move').getByRole('textbox').first().fill('16 mm');
      await field('count').getByRole('textbox').fill('2');
      await picture('4-copy-chamfer');
      await save();
      await volume(holed + 2 * one);
    });

    await step('면의 테두리를 따라 띠를 판다', async () => {
      await open('band.toml');
      await page.evaluate(() => window.nuri.model.build());
      await volume(block);
      await pick('body.end');
      await model.getByRole('button', { name: '면 그대로 밀기' }).click();
      await field('operation').getByRole('combobox').selectOption('cut');
      await field('band').getByRole('textbox').fill('4 mm');
      await field('distance').getByRole('textbox').first().fill('5 mm');
      await picture('4-band');
      await save();
      await volume(block - 5 * (40 * 30 - 32 * 22));
      await picture('4-band-cut');
    });

    await step('식으로 정한 곡선을 칸에 적어 민다', async () => {
      await open('hill.toml');
      await page.evaluate(() => window.nuri.model.startFeature('extrude', { plane: 'xy', distance: '5 mm' }));
      await form.getByLabel('윤곽', { exact: true }).selectOption('lines');
      const lines = field('lines');
      while (await lines.getByLabel(/ 종류$/).count() < 2) await lines.getByRole('button', { name: '선 더하기' }).click();
      while (await lines.getByLabel(/ 종류$/).count() > 2) await lines.getByRole('button', { name: /빼기|×/ }).last().click();
      await lines.getByLabel(/ 종류$/).first().selectOption('formula');
      await lines.getByLabel(/1 식 가로/).fill('20 mm * t');
      await lines.getByLabel(/1 식 세로/).fill('10 mm * (1 - t * t)');
      await lines.getByLabel(/1 t의 범위 처음/).fill('1');
      await lines.getByLabel(/1 t의 범위 마지막/).fill('-1');
      await lines.getByLabel(/2 끝점 가로/).fill('20 mm');
      await lines.getByLabel(/2 끝점 세로/).fill('0');
      await picture('4-formula');
      await save();
      await volume(2 / 3 * 40 * 10 * 5, 2e-5);
    });

    await step('윤곽을 띄워서 다음 면까지, 고른 면까지 밀고, 평면으로 자른다', async () => {
      await open('roof.toml');
      const roof = block + 40 * 30 * 5;
      const post = async () => {
        await page.evaluate(() => window.nuri.model.startFeature('extrude', { face: 'body.end' }));
        await form.getByLabel('윤곽', { exact: true }).selectOption('rectangle');
        const box = field('rectangle').getByRole('textbox');
        for (const [index, value] of ['10 mm', '10 mm', '6 mm', '4 mm'].entries()) await box.nth(index).fill(value);
        await field('widen').getByRole('textbox').fill('1 mm');
      };
      await post();
      await field('distance').getByLabel('길이 끝까지').check();
      await field('distance').getByLabel('길이 다음 면까지').check();
      assert.equal(await field('distance').getByLabel('길이 끝까지').isChecked(), false);
      await picture('4-until-next');
      await save();
      await volume(roof + 20 * (6 * 4 + 2 * 10 + Math.PI));
      await undo();
      await volume(roof);
      await post();
      await field('widen_corners').getByRole('combobox').selectOption('sharp');
      await form.getByLabel('미는 데까지').selectOption('until');
      await field('until').getByRole('combobox').fill('roof.start');
      await save();
      await volume(roof + 20 * 8 * 6);
      assert.equal(await page.evaluate(() => 'distance' in window.nuri.model.features.at(-1)), false);
      await add('split');
      await form.getByLabel('자르는 평면').selectOption('plane');
      await field('plane').getByRole('combobox').selectOption('yz');
      await field('offset').getByRole('textbox').fill('20 mm');
      await field('keep').getByRole('combobox').selectOption('negative');
      await save();
      await volume(roof / 2 + 20 * 8 * 6);
      await picture('5-split');
    });

    await step('그려 둔 두 스케치로 관을 밀고, 길을 나선으로 바꾼다', async () => {
      await open('road.toml');
      await add('sweep');
      assert.equal(await field('profile').getByRole('combobox').inputValue(), 'ring');
      assert.equal(await field('path').getByRole('combobox').inputValue(), 'road');
      await save();
      await volume(Math.PI * 16 * (20 + 15 * Math.PI));
      await picture('6-pipe');
      await undo();
      await page.waitForFunction(() => window.nuri.model.features.length === 2 && !window.nuri.model.building);
      await page.evaluate(() => window.nuri.model.startFeature('sketch', { plane: 'xz' }));
      await form.getByLabel('윤곽').selectOption('circle');
      await field('circle').getByLabel('원 중심 가로').fill('20 mm');
      await field('circle').getByLabel('원 중심 세로').fill('0');
      await field('circle').getByLabel('원 지름').fill('4 mm');
      await save();
      await page.waitForFunction(() => window.nuri.model.features.at(-1).circle);
      assert.equal(await page.evaluate(() => window.nuri.model.read.sketches.length), 3);
      await add('sweep');
      await field('profile').getByRole('combobox').selectOption('sketch1');
      await form.getByLabel('길', { exact: true }).selectOption('helix');
      await field('helix').getByLabel('감아 올라가는 길 radius').fill('20 mm');
      await field('helix').getByLabel('감아 올라가는 길 pitch').fill('8 mm');
      await field('helix').getByLabel('감아 올라가는 길 height').fill('8 mm');
      await save();
      await volume(Math.PI * 4 * 2 * Math.PI * 20, 1e-3);
      await picture('7-helix');
    });

    await step('매끈한 곡선이 있는 스케치를 열고, 지나는 점을 지우면 곡선도 지운다', async () => {
      await open('smooth.toml');
      await page.evaluate(() => window.nuri.model.editSketch('road'));
      await page.waitForFunction(() => window.nuri.sketch.isOpen);
      await page.evaluate(() => window.nuri.sketch.work);
      await page.waitForFunction(() => document.querySelectorAll('.sketch [data-name="wave"]').length === 1);
      const middle = await page.evaluate(() => {
        const { sketch } = window.nuri, points = sketch.path2d('wave');
        const [x, y] = sketch.pixel(sketch.seen.points.d);
        return { count: points.length, apart: Math.min(...points.map(([a, b]) => Math.hypot(a - x, b - y))) };
      });
      assert.ok(middle.count > 20 && middle.apart < 0.01, JSON.stringify(middle));
      await picture('8-smooth');
      const at = await page.evaluate(() => {
        const { sketch, view } = window.nuri, box = view.container.getBoundingClientRect(), [x, y] = sketch.pixel(sketch.seen.points.d);
        return [box.left + x, box.top + y];
      });
      await page.mouse.click(...at);
      await page.keyboard.press('Delete');
      await page.waitForFunction(() => !window.nuri.sketch.table.edges.some((edge) => edge.id === 'wave'));
      assert.deepEqual(await page.evaluate(() => Object.keys(window.nuri.sketch.table.points).sort()), ['a', 'b', 'c', 'm']);
    });

    assert.deepEqual(problems, []);
    console.log('모두 통과');
  } finally {
    await browser.close();
    server.kill();
    fs.rmSync(project, { recursive: true, force: true });
  }
}

main().catch((error) => {
  console.error(error);
  process.exitCode = 1;
});
