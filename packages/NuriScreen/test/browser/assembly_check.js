// 화면만으로 판 두 장과 볼트를 조립해 본다: 조립품 만들기, 부품 더하기, 면을 눌러 맞추기, 고치기, 끄기, 되돌리기.
// OpenCASCADE (NURI_CAD_PYTHON)와 Playwright가 필요하다. 사용: node packages/NuriScreen/test/browser/assembly_check.js [화면 사진을 둘 폴더]

const { spawn } = require('node:child_process');
const fs = require('node:fs');
const os = require('node:os');
const path = require('node:path');
const assert = require('node:assert/strict');
const { chromium, devices } = require('playwright');

const root = path.resolve(__dirname, '../../../..');
const pictures = process.argv[2];
const project = fs.mkdtempSync(path.join(os.tmpdir(), 'nuri-assembly-'));
const TOLERANCE_MM = 1e-6;

async function main() {
  if (!process.env.NURI_CAD_PYTHON) throw new Error('NURI_CAD_PYTHON이 없습니다 (docs/cad.md)');
  for (const name of ['plate', 'bolt']) fs.copyFileSync(path.join(root, 'examples/cad/bolted_plates', `${name}.toml`), path.join(project, `${name}.toml`));
  const server = spawn('julia', ['--startup-file=no', `--project=${root}`, path.join(root, 'bin/nuri.jl'), 'gui', project, '--port', '8761', '--no-browser'], { stdio: ['ignore', 'pipe', 'inherit'] });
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
    const panel = page.locator('#panel-assembly'), bar = page.locator('.guide-bar'), files = page.locator('#panel-files');
    const button = (name) => panel.getByRole('button', { name, exact: true });
    // 부품과 맞춤의 수가 이만큼이고, 새 형상이 3D에 보일 때까지 기다린다.
    const settled = (parts, mates) => page.waitForFunction(([partCount, mateCount]) => {
      const { assembly, shape } = window.nuri;
      return assembly.parts.length === partCount && assembly.mates.filter((mate) => !mate.off).length === mateCount && !assembly.building && !assembly.problem
        && new Set(shape.shapes[0]?.faces.map((face) => face.solid)).size === partCount && assembly.read.step.state === 'current';
    }, [parts, mates], { timeout: 60000 }).catch(async () => { throw new Error(`부품 ${parts}개, 맞춤 ${mates}개가 되지 않았습니다: ${await page.evaluate(() => JSON.stringify([window.nuri.assembly.problem, window.nuri.assembly.read]))}`); });
    const place = async (id, expected) => {
      const { shift_mm: shift } = await page.evaluate((part) => window.nuri.assembly.read.placement.parts.find((entry) => entry.id === part), id);
      shift.forEach((value, axis) => assert.ok(Math.abs(value - expected[axis]) < TOLERANCE_MM, `${id}의 자리 ${shift}, 기대 ${expected}`));
    };
    const addPart = async (file) => {
      await panel.getByLabel('더할 부품의 파일').selectOption(file);
      await button('부품 더하기').click();
    };
    // 이름이 name인 면이 보이는 점을 찾아 마우스로 누른다. 보이지 않으면 형상을 끌어서 돌린다.
    const spot = (name) => page.evaluate((wanted) => {
      const { view, shape } = window.nuri, box = view.container.getBoundingClientRect();
      const isWanted = ([x, y]) => { const face = view.faceAt(x, y); return Boolean(face) && shape.shapes[0].faces[face.number - 1].name === wanted; };
      view.draw();
      for (let y = 60; y < box.height; y += 9) for (let x = 5; x < box.width; x += 9) {
        // 둘레의 점도 같은 면이면 가장자리가 아니다.
        if (isWanted([x, y]) && [[2, 0], [-2, 0], [0, 2], [0, -2]].every(([across, down]) => isWanted([x + across, y + down])) && document.elementFromPoint(box.left + x, box.top + y) === view.canvas) return [box.left + x, box.top + y];
      }
      return null;
    }, name);
    const click = async (name) => {
      let found = await spot(name);
      for (let turns = 0; !found; turns += 1) {
        assert.ok(turns < 12, `면 ${name}이 보이지 않습니다`);
        const box = await page.locator('#view canvas').first().boundingBox(), [x, y] = [box.x + box.width / 2, box.y + box.height / 2];
        await page.mouse.move(x, y);
        await page.mouse.down();
        await page.mouse.move(x + 20, y - 60, { steps: 4 });
        await page.mouse.up();
        found = await spot(name);
      }
      await page.mouse.click(...found);
    };
    const mate = async (type, one, other) => {
      await click(one);
      await click(other);
      await bar.getByRole('button', { name: type, exact: true }).click();
    };

    await step('새 조립품은 비어 있다', async () => {
      await files.getByLabel('새 파일의 이름').fill('joint');
      await files.getByRole('button', { name: '새 조립품' }).click();
      await panel.getByText('빈 조립품입니다.').waitFor();
      assert.equal(await page.locator('#panel-conditions').isVisible(), false);
      assert.deepEqual(await panel.getByLabel('더할 부품의 파일').locator('option').allTextContents(), ['bolt.toml', 'plate.toml']);
    });
    await step('부품을 더하면 서로 겹치지 않게 놓인다', async () => {
      await addPart('plate.toml');
      await settled(1, 0);
      await addPart('plate.toml');
      await settled(2, 0);
      await addPart('bolt.toml');
      await settled(3, 0);
      assert.deepEqual(await page.evaluate(() => window.nuri.assembly.parts.map((part) => part.id)), ['plate', 'plate2', 'bolt']);
      assert.deepEqual(await page.evaluate(() => window.nuri.assembly.built.overlaps), []);
      await panel.locator('[data-part="plate"]').getByText('고정').waitFor();
      await panel.locator('[data-part="plate2"]').getByText('움직임 6개').waitFor();
      await picture(page, 'assembly-parts');
    });
    await step('두 면을 눌러 판을 포갠다', async () => {
      await click('plate/body.end');
      await bar.getByText('이제 다른 부품의 면을 누르십시오.').waitFor();
      await click('plate2/body.start');
      await picture(page, 'assembly-choose');
      await bar.getByRole('button', { name: '맞대기' }).click();
      await settled(3, 1);
      await panel.locator('[data-part="plate2"]').getByText('움직임 3개').waitFor();
      await mate('축 맞추기', 'plate/bolt.1.wall', 'plate2/bolt.1.wall');
      await settled(3, 2);
      await page.locator('#tools').getByRole('button', { name: '비스듬히' }).click();
      await mate('나란히', 'plate/body.side.bottom', 'plate2/body.side.bottom');
      await settled(3, 3);
      await place('plate2', [0, 0, 8]);
      await panel.locator('[data-part="plate2"]').getByText('자리 정해짐').waitFor();
    });
    await step('볼트를 구멍에 끼운다', async () => {
      await mate('축 맞추기', 'plate2/bolt.1.wall', 'bolt/shank.side.round');
      await settled(3, 4);
      await mate('맞대기', 'plate2/body.end', 'bolt/head.start');
      await settled(3, 5);
      await place('bolt', [20, 20, 16]);
      await page.locator('#tools').getByRole('button', { name: '비스듬히' }).click();
      await picture(page, 'assembly-done');
      assert.deepEqual(await page.evaluate(() => window.nuri.assembly.built.overlaps), []);
    });
    await step('띄운 거리를 고치고 되돌린다', async () => {
      await panel.locator('[data-mate="contact"]').click();
      assert.equal(await page.evaluate(() => window.nuri.selected.length), 2);
      await panel.getByLabel('contact 거리').fill('2 mm');
      await page.keyboard.press('Enter');
      await page.waitForFunction(() => window.nuri.assembly.mates[0].distance === '2 mm');
      await settled(3, 5);
      await place('plate2', [0, 0, 10]);
      await place('bolt', [20, 20, 18]);
      await button('되돌리기').click();
      await page.waitForFunction(() => window.nuri.assembly.mates[0].distance === undefined);
      await settled(3, 5);
      await place('bolt', [20, 20, 16]);
    });
    await step('맞춤을 끄면 다시 움직일 수 있고, 켜면 돌아온다', async () => {
      await panel.getByLabel('맞춤 contact2 켜기').click();
      await settled(3, 4);
      await panel.locator('[data-part="bolt"]').getByText('움직임 2개').waitFor();
      await panel.getByLabel('맞춤 contact2 켜기').click();
      await settled(3, 5);
    });
    await step('어긋나는 맞춤은 넣지 않고 이유를 보인다', async () => {
      const before = fs.readFileSync(path.join(project, 'joint.toml'), 'utf8');
      await page.evaluate(() => window.nuri.assembly.selectFaces((face) => ['plate/body.start', 'plate2/body.start'].includes(face.name)));
      await bar.getByRole('button', { name: '나란히' }).click();
      await page.getByText('contact와(과) 함께 맞출 수 없습니다').waitFor();
      assert.equal(fs.readFileSync(path.join(project, 'joint.toml'), 'utf8'), before);
      await page.evaluate(() => window.nuri.select([]));
    });
    await step('파고든 부품을 알린다', async () => {
      await panel.locator('[data-mate="contact2"]').click();
      await panel.getByLabel('contact2 거리').fill('-1 mm');
      await page.keyboard.press('Enter');
      // 머리 (지름 16)가 구멍 (지름 11) 둘레를 1 mm 파고든다.
      await page.waitForFunction((volume) => Math.abs((window.nuri.assembly.built?.overlaps[0]?.volume_mm3 ?? 0) / volume - 1) < 1e-6, Math.PI / 4 * (16 ** 2 - 11 ** 2), { timeout: 60000 });
      await panel.getByText('겹칩니다').waitFor();
      await bar.getByText('이미 맞춘 두 면입니다 (contact2).').waitFor();
      await picture(page, 'assembly-overlap');
      await button('되돌리기').click();
      await settled(3, 5);
    });
    await step('부품을 숨기면 덮인 면을 누를 수 있다', async () => {
      await panel.getByLabel('부품 plate2 보이기').click();
      await click('plate/body.end');
      assert.equal(await page.evaluate(() => window.nuri.face(window.nuri.selected[0]).name), 'plate/body.end');
      await picture(page, 'assembly-hidden');
      await panel.getByLabel('부품 plate2 보이기').click();
      await page.evaluate(() => window.nuri.select([]));
    });
    await step('부품의 치수를 바꾸면 자리가 따라간다', async () => {
      const file = path.join(project, 'plate.toml');
      fs.writeFileSync(`${file}.new`, fs.readFileSync(file, 'utf8').replace('"8 mm"', '"12 mm"'));
      fs.renameSync(`${file}.new`, file);
      await page.waitForFunction(() => Math.abs(window.nuri.assembly.built?.size_mm[2] - 34) < 1e-6 && !window.nuri.assembly.building, null, { timeout: 60000 }); // 28 mm 볼트가 판 24 mm 아래로 4 mm 나오고 머리가 6 mm다.
    });
    await step('부품을 지우면 그 맞춤도 지우고, 되돌리면 함께 돌아온다', async () => {
      await panel.getByLabel('부품 bolt 지우기').click();
      await settled(2, 3);
      await page.locator('body').press('Control+z');
      await settled(3, 5);
      await panel.locator('[data-part="bolt"]').getByText('움직임 1개').waitFor();
    });
    await step('조립품을 다른 조립품에 한 덩어리로 넣고 맞춘다', async () => {
      await files.getByRole('button', { name: '새로 읽기' }).click();
      await files.getByLabel('새 파일의 이름').fill('stack');
      await files.getByRole('button', { name: '새 조립품' }).click();
      await panel.getByText('빈 조립품입니다.').waitFor();
      assert.deepEqual(await panel.getByLabel('더할 부품의 파일').locator('option').allTextContents(), ['bolt.toml', 'joint.toml (조립품)', 'plate.toml']);
      await addPart('joint.toml');
      const solids = (partCount, mateCount, solidCount) => page.waitForFunction(([parts, mates, count]) => {
        const { assembly, shape } = window.nuri;
        return assembly.parts.length === parts && assembly.mates.length === mates && !assembly.building && !assembly.problem && new Set(shape.shapes[0]?.faces.map((face) => face.solid)).size === count;
      }, [partCount, mateCount, solidCount], { timeout: 60000 });
      await solids(1, 0, 3);
      await addPart('plate.toml');
      await solids(2, 0, 4);
      await click('joint/bolt/head.end');
      await click('plate/body.start');
      await bar.getByRole('button', { name: '맞대기' }).click();
      await solids(2, 1, 4);
      const lift = await page.evaluate(() => window.nuri.assembly.read.placement.parts[1].shift_mm[2]);
      assert.ok(Math.abs(lift - 30) < TOLERANCE_MM, `판의 높이 ${lift}`); // 판 24 mm와 볼트 머리 6 mm
      await picture(page, 'assembly-nested');
      // 한 덩어리로 숨는다.
      await panel.getByLabel('부품 joint 보이기').click();
      await click('plate/body.start');
      await panel.getByLabel('부품 joint 보이기').click();
      await page.evaluate(() => window.nuri.select([]));
    });
    await step('만든 STEP에서 조립품으로 돌아가고, 휴대폰에서도 열린다', async () => {
      await files.getByRole('button', { name: '새로 읽기' }).click();
      await files.locator('[data-path="joint.step"]').click();
      await files.getByRole('button', { name: '조립품 고치기' }).click();
      await page.waitForFunction(() => window.nuri.assembly.path === 'joint.toml' && window.nuri.assembly.read);
      const phone = await open(devices['iPhone 13'], '?file=joint.toml');
      await phone.waitForFunction(() => window.nuri.shape?.shapes.length && window.nuri.assembly.read);
      assert.equal(await phone.evaluate(() => document.documentElement.scrollWidth <= innerWidth), true);
      await picture(phone, 'assembly-phone');
    });
    // 어긋나는 맞춤 한 번만 서버가 400을 답한다.
    assert.deepEqual(problems.filter((text) => !text.includes('400 (Bad Request)')), []);
    assert.equal(problems.length, 1);
  } catch (error) {
    if (problems.length) console.error(problems);
    if (pictures) await browser.contexts()[0]?.pages()[0]?.screenshot({ path: path.join(pictures, 'assembly-failed.png') });
    throw error;
  } finally {
    await browser.close();
    server.removeAllListeners('exit');
    server.kill('SIGKILL');
    fs.rmSync(project, { recursive: true, force: true });
  }
}

main().then(() => console.log('조립품 화면 시험을 모두 통과했습니다.'), (error) => { console.error(error); process.exitCode = 1; });
