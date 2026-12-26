// 빈 모델에서 평면을 눌러 스케치를 그리고, 3D로 만들고, 작업 이력에서 고치고 되돌려 본다.
// OpenCASCADE (NURI_CAD_PYTHON)와 Playwright가 있는 곳에서 손으로 돌린다.
// 사용: node packages/NuriScreen/test/browser/history_check.js [화면 사진을 둘 폴더]

const { spawn } = require('node:child_process');
const fs = require('node:fs');
const os = require('node:os');
const path = require('node:path');
const assert = require('node:assert/strict');
const { chromium, devices } = require('playwright');

const root = path.resolve(__dirname, '../../../..');
const pictures = process.argv[2];
const project = fs.mkdtempSync(path.join(os.tmpdir(), 'nuri-history-'));

async function start() {
  const server = spawn('julia', ['--startup-file=no', `--project=${root}`, path.join(root, 'bin/nuri.jl'), 'gui', project, '--port', '8767', '--no-browser'], { stdio: ['ignore', 'pipe', 'inherit'] });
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

async function main() {
  if (!process.env.NURI_CAD_PYTHON) throw new Error('NURI_CAD_PYTHON이 없습니다 (docs/cad.md)');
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
    const sketch = page.locator('.sketch');
    const guide = page.locator('.guide-bar');
    const model = panel('model');
    const history = model.locator('.list');
    const picture = async (name) => pictures && page.screenshot({ path: path.join(pictures, `${name}.png`) });
    const step = async (name, work) => {
      await work();
      console.log('통과:', name);
    };
    const volume = (expected) => page.waitForFunction((value) => {
      const { model: now, shape } = window.nuri;
      return !now.building && !now.problem && now.built && Math.abs(now.built.volume_mm3 / value - 1) < 1e-6 && shape.shapes[0]?.faces.length === now.built.face_count;
    }, expected, { timeout: 60000 }).catch(async () => {
      throw new Error(`부피 ${expected}가 되지 않았습니다: ${await page.evaluate(() => JSON.stringify([window.nuri.model.built?.volume_mm3, window.nuri.model.problem]))}`);
    });
    const settled = () => page.evaluate(async () => {
      let work;
      do {
        work = window.nuri.sketch.work;
        await work;
      } while (work !== window.nuri.sketch.work);
      window.nuri.view.draw();
    });
    // 스케치의 자리 (mm)를 누른다.
    const click = async (...points) => {
      for (const point of points) {
        const at = await page.evaluate((place) => {
          const { sketch: editor, view } = window.nuri;
          view.draw();
          const box = view.container.getBoundingClientRect();
          const [x, y] = editor.pixel(place);
          return { x: box.left + x, y: box.top + y };
        }, point);
        await page.mouse.click(at.x, at.y);
        await settled();
      }
    };
    // 3D의 자리 (m)를 누른다.
    const clickSpace = async (point) => {
      const at = await page.evaluate((place) => {
        const { view } = window.nuri;
        view.draw();
        const box = view.container.getBoundingClientRect();
        const [x, y] = view.project(place);
        return { x: box.left + x, y: box.top + y };
      }, point);
      await page.mouse.click(at.x, at.y);
    };
    const drawing = () => page.waitForFunction(() => window.nuri.sketch.isOpen).then(settled);
    const finish = async () => {
      await sketch.getByRole('button', { name: '그리기 끝' }).click();
      await page.waitForFunction(() => !window.nuri.sketch.isOpen && window.nuri.model.feature && !window.nuri.model.feature.isNew);
    };
    const size = async (value) => {
      await sketch.locator('.rule').getByText('길이', { exact: true }).click();
      const input = sketch.getByLabel('길이 값');
      await input.fill(value);
      await input.press('Enter');
      await settled();
    };
    const field = (key) => panel('feature').locator(`[data-key="${key}"]`);
    const ids = () => page.evaluate(() => window.nuri.model.features.map((feature) => feature.id));
    const states = () => page.evaluate(() => window.nuri.model.read.features.map((feature) => feature.state));
    const press = (name) => model.getByRole('button', { name, exact: true }).click();
    const idle = () => page.waitForFunction(() => !window.nuri.model.building);
    const row = (id) => history.locator(`[data-feature="${id}"]`);
    const block = 60 * 40 * 20;
    const boss = Math.PI * 16 * 10; // 반지름 4, 높이 10

    await step('새 모델은 비어 있고, 평면을 누르면 스케치가 열린다', async () => {
      await panel('files').getByLabel('새 파일의 이름').fill('part');
      await panel('files').getByRole('button', { name: '새 CAD 모델' }).click();
      await guide.getByText('먼저 스케치를 그릴 평면을 누르십시오.').waitFor();
      assert.equal(await page.evaluate(() => window.nuri.shape.shapes.length), 0);
      await picture('1-plane');
      await clickSpace([0.06, -0.05, 0]); // 바닥 평면
      await drawing();
      assert.deepEqual(await page.evaluate(() => window.nuri.model.feature.values), { id: 'sketch1', type: 'sketch', plane: 'xy' });
    });
    await step('대충 그리고 치수를 적는다. 그리기를 끝내도 3D가 되지 않는다', async () => {
      await sketch.getByRole('button', { name: '사각형', exact: true }).click();
      await click([0, 0], [50, 30]);
      await sketch.getByRole('button', { name: '고르기', exact: true }).click();
      await click([25, 0]);
      await size('60 mm');
      const right = await page.evaluate(() => window.nuri.sketch.seen.points);
      const corner = Object.values(right).sort((a, b) => b[0] + b[1] - a[0] - a[1])[0];
      await click([corner[0], corner[1] / 2]);
      await size('40 mm');
      await picture('2-sketch');
      await finish();
      assert.deepEqual(await ids(), ['sketch1']);
      await idle();
      assert.equal(await page.evaluate(() => window.nuri.shape.shapes.length), 0);
      await model.getByText('아직 입체가 없습니다.').waitFor();
      await guide.getByText('스케치 sketch1로 할 일:').waitFor();
      assert.equal(await page.locator('.guide-lines .drawn.chosen').count(), 1);
      await picture('3-next');
    });
    await step('돌출을 눌러야 3D가 된다', async () => {
      await guide.getByRole('button', { name: /돌출/ }).click();
      assert.equal(await field('profile').locator('select').inputValue(), 'sketch1');
      assert.equal(await field('plane').isVisible(), false);
      await field('distance').locator('input').first().fill('20 mm');
      await panel('feature').getByRole('button', { name: '작업 더하기' }).click();
      await volume(block);
      await picture('4-solid');
    });
    await step('부품의 면을 눌러 두 번째 스케치를 그리고, 살을 더한다', async () => {
      await page.evaluate(() => window.nuri.select([]));
      await press('스케치');
      await guide.getByText('스케치를 그릴 평평한 면이나 평면을 누르십시오.').waitFor();
      await clickSpace([0.03, 0.02, 0.02]);
      await drawing();
      assert.equal(await page.evaluate(() => window.nuri.model.feature.values.face), 'extrude1.end');
      await sketch.getByRole('button', { name: '원', exact: true }).click();
      // 풀이가 늦어도 그린 직후의 "그리기 끝"을 받는다. locator.click()은 단추가 켜지기를 기다리므로 마우스로 누른다.
      await page.route('**/api/sketch_solve', async (route) => {
        await new Promise((resolve) => setTimeout(resolve, 1000));
        await route.continue();
      });
      await click([30, 20]);
      await clickSpace([0.034, 0.02, 0.02]);
      const end = await sketch.getByRole('button', { name: '그리기 끝' }).boundingBox();
      assert.equal(await page.evaluate(() => window.nuri.sketch.isEmpty), true);
      await page.mouse.click(end.x + end.width / 2, end.y + end.height / 2);
      await page.waitForFunction(() => !window.nuri.sketch.isOpen && window.nuri.model.feature && !window.nuri.model.feature.isNew);
      await page.unroute('**/api/sketch_solve');
      await press('돌출');
      assert.equal(await field('profile').locator('select').inputValue(), 'sketch2');
      await panel('feature').getByRole('button', { name: '작업 더하기' }).click();
      await volume(block + boss);
    });
    await step('만든 뒤에 스케치를 다시 열어 고치면 3D가 따라 바뀐다', async () => {
      // 여는 풀이가 늦어도 스케치를 잃지 않는다. 다 열리기 전에 칸을 적용하고, 다시 열어서 고친다.
      await page.route('**/api/sketch_solve', async (route) => {
        await new Promise((resolve) => setTimeout(resolve, 1000));
        await route.continue();
      });
      await row('sketch1').dblclick();
      await page.waitForFunction(() => window.nuri.sketch.isOpen);
      assert.equal(await page.evaluate(() => window.nuri.sketch.isEmpty), true);
      assert.ok(await page.evaluate(() => JSON.stringify(window.nuri.sketch.take())).then((text) => text.includes('60 mm')));
      await page.evaluate(() => window.nuri.model.choose(null));
      await row('sketch1').dblclick();
      await drawing();
      await page.unroute('**/api/sketch_solve');
      const value = await page.evaluate(() => window.nuri.sketch.table.rules.findIndex((rule) => rule.value === '60 mm'));
      assert.ok(value >= 0);
      await sketch.locator('.chip').getByText('60', { exact: true }).click();
      const input = sketch.getByLabel('길이 값');
      await input.fill('80 mm');
      await input.press('Enter');
      await settled();
      await finish();
      await volume(80 * 40 * 20 + boss);
      await press('되돌리기');
      await volume(block + boss);
    });
    await step('되돌리기와 다시 하기를 단추와 자판으로 한다', async () => {
      await press('되돌리기');
      await volume(block);
      assert.deepEqual(await ids(), ['sketch1', 'extrude1', 'sketch2']);
      await page.evaluate(() => document.activeElement.blur());
      await page.keyboard.press('Control+z');
      await page.waitForFunction(() => window.nuri.model.features.length === 2);
      await page.keyboard.press('Control+z');
      await page.waitForFunction(() => window.nuri.model.features.length === 1 && window.nuri.shape.shapes.length === 0);
      await press('다시 하기');
      await volume(block);
      await page.evaluate(() => document.activeElement.blur());
      await page.keyboard.press('Control+y');
      await page.waitForFunction(() => window.nuri.model.features.length === 3);
      await page.keyboard.press('Control+Shift+z');
      await volume(block + boss);
      // 앞에서 되돌린 80 mm 고치기도 남아 있다. 마지막까지 가면 단추가 꺼진다.
      await press('다시 하기');
      await volume(80 * 40 * 20 + boss);
      assert.equal(await model.getByRole('button', { name: '다시 하기' }).isDisabled(), true);
      await press('되돌리기');
      await volume(block + boss);
    });
    await step('구멍 (피처)을 더하고, 끄고 켠다', async () => {
      await page.evaluate(() => window.nuri.model.startFeature('hole', { face: 'extrude1.end', at: [['10 mm', '10 mm']], diameter: '6 mm' }));
      await panel('feature').getByRole('button', { name: '작업 더하기' }).click();
      await volume(block + boss - Math.PI * 9 * 20);
      await history.getByLabel('작업 hole1 켜기').click();
      await volume(block + boss);
      assert.deepEqual(await states(), ['on', 'on', 'on', 'on', 'off']);
      // 끈 작업의 값을 고쳐도 꺼진 채로 있다.
      await row('hole1').click();
      await field('diameter').locator('input').fill('8 mm');
      await panel('feature').getByRole('button', { name: '적용' }).click();
      await page.waitForFunction(() => window.nuri.model.features.at(-1).diameter === '8 mm');
      assert.deepEqual(await states(), ['on', 'on', 'on', 'on', 'off']);
      await history.getByLabel('작업 hole1 켜기').click();
      await volume(block + boss - Math.PI * 16 * 20);
    });
    await step('기대는 작업을 두고 스케치만 끄면 이유를 보이고, 다시 켤 수 있다', async () => {
      const before = block + boss - Math.PI * 16 * 20;
      const box = history.getByLabel('작업 sketch2 켜기');
      await box.click();
      await model.getByRole('button', { name: '이것만 끄기' }).click();
      await page.waitForFunction(() => window.nuri.model.problem);
      await box.click();
      await page.waitForFunction(() => !window.nuri.model.problem);
      await volume(before);
      assert.deepEqual(await states(), ['on', 'on', 'on', 'on', 'on']);
    });
    await step('고른 작업까지 돌아가서 보고, 그 자리에 작업을 끼운다', async () => {
      await row('extrude1').click();
      await press('여기까지 돌아가기');
      await volume(block);
      assert.deepEqual(await states(), ['on', 'on', 'later', 'later', 'later']);
      await picture('5-back');
      await page.evaluate(() => window.nuri.model.startFeature('chamfer', { between: [['extrude1.side.line1', 'extrude1.side.line2']], distance: '4 mm' }));
      const sides = await page.evaluate(() => window.nuri.shape.shapes[0].faces.map((face) => face.name).filter((name) => name.startsWith('extrude1.side.')));
      assert.equal(sides.length, 4);
      await panel('feature').getByRole('button', { name: '작업 더하기' }).click();
      await volume(block - 8 * 20);
      assert.deepEqual(await ids(), ['sketch1', 'extrude1', 'chamfer1', 'sketch2', 'extrude2', 'hole1']);
      await press('끝까지 다시 만들기');
      await volume(block - 8 * 20 + boss - Math.PI * 16 * 20);
    });
    await step('차례를 바꾼다', async () => {
      await row('hole1').click();
      await model.getByLabel('작업 hole1 위로').click();
      await page.waitForFunction(() => window.nuri.model.features.at(-1).id === 'extrude2');
      await volume(block - 8 * 20 + boss - Math.PI * 16 * 20);
      await model.getByLabel('작업 hole1 아래로').click();
      await page.waitForFunction(() => window.nuri.model.features.at(-1).id === 'hole1');
      await volume(block - 8 * 20 + boss - Math.PI * 16 * 20);
    });
    await step('자판으로 연 작업 질문은 그만두기에서 시작하고 취소하면 원래 조작으로 돌아간다', async () => {
      const before = await page.evaluate(() => window.nuri.model.read.revision);
      const focused = (node) => node.evaluate((element) => element === document.activeElement);
      const remove = model.getByLabel('작업 sketch2 지우기');
      const toggle = model.getByLabel('작업 sketch2 켜기');
      for (const [trigger, key, exit] of [[remove, 'Enter', 'Escape'], [toggle, 'Space', 'Enter']]) {
        await trigger.focus();
        await page.keyboard.press(key);
        const question = model.getByRole('alertdialog', { name: /sketch2/ });
        const cancel = question.getByRole('button', { name: '그만두기' });
        assert.equal(await focused(cancel), true);
        assert.ok(await question.evaluate((node) => document.getElementById(node.getAttribute('aria-describedby'))?.textContent.includes('extrude2')));
        // 같은 파일을 다시 그리면 원래 목록의 단추는 이미 사라져 있다.
        await page.evaluate(() => window.nuri.tell('model'));
        assert.equal(await focused(cancel), true);
        if (exit === 'Escape') {
          await page.keyboard.press('Shift+Tab');
          assert.equal(await focused(question.getByRole('button', { name: '이것만 지우기' })), true);
        }
        await page.keyboard.press(exit);
        assert.equal(await question.count(), 0);
        assert.equal(await focused(trigger), true);
        assert.equal(await history.locator('.feature.affected').count(), 0);
        assert.equal(await toggle.isChecked(), true);
        assert.equal(await page.evaluate(() => window.nuri.model.read.revision), before);
      }
    });
    await step('내용이 같은 다른 파일을 여는 동안에도 이전 질문으로 작업을 지울 수 없다', async () => {
      const original = path.join(project, 'part.toml');
      const copy = path.join(project, 'copy.toml');
      const before = fs.readFileSync(original, 'utf8');
      fs.copyFileSync(original, copy);
      const requested = [];
      const track = (request) => {
        if (request.url().endsWith('/api/feature_remove')) requested.push(request.postDataJSON().path);
      };
      page.on('request', track);
      const remove = model.getByLabel('작업 sketch2 지우기');
      const question = model.getByRole('alertdialog');
      const together = question.getByRole('button', { name: '함께 지우기' });
      await remove.press('Enter');
      await together.evaluate(async (oldButton) => {
        const loading = window.nuri.open('copy.toml');
        oldButton.click(); // 파일 이름은 이미 바뀌었고 아직 앞 모델의 단추가 남아 있다.
        await loading;
      });
      await page.waitForFunction(() => window.nuri.model.path === 'copy.toml' && window.nuri.model.read);
      assert.equal(await question.count(), 0);
      await remove.press('Enter');
      await together.evaluate(async (oldButton) => {
        await window.nuri.open('part.toml');
        oldButton.click(); // 화면에서 사라진 단추의 응답도 무효다.
      });
      await page.waitForFunction(() => window.nuri.model.path === 'part.toml' && window.nuri.model.read);
      page.off('request', track);
      assert.deepEqual(requested, []);
      assert.equal(await question.count(), 0);
      assert.equal(fs.readFileSync(original, 'utf8'), before);
      assert.equal(fs.readFileSync(copy, 'utf8'), before);
    });
    await step('가운데 작업을 지우면 기대는 작업을 먼저 보이고, 한 번에 되돌린다', async () => {
      const before = await page.evaluate(() => window.nuri.model.read.text);
      await model.getByLabel('작업 sketch2 지우기').click();
      const question = model.getByRole('alertdialog');
      await question.getByText('sketch2 (스케치)을(를) 지우면 이 작업도 만들 수 없습니다.').waitFor();
      assert.deepEqual(await question.locator('li').allInnerTexts(), ['· extrude2 (돌출)']);
      assert.equal(await history.locator('.feature.affected').count(), 1);
      await picture('6-remove');
      await question.getByRole('button', { name: '그만두기' }).click();
      assert.equal((await ids()).length, 6);
      await model.getByLabel('작업 sketch2 지우기').click();
      await question.getByRole('button', { name: '함께 지우기' }).click();
      await volume(block - 8 * 20 - Math.PI * 16 * 20);
      assert.deepEqual(await ids(), ['sketch1', 'extrude1', 'chamfer1', 'hole1']);
      await press('되돌리기');
      await volume(block - 8 * 20 + boss - Math.PI * 16 * 20);
      assert.equal(await page.evaluate(() => window.nuri.model.read.text), before);
    });
    await step('마지막 것부터 차례로 지워 빈 모델까지 돌아간다', async () => {
      for (const left of [5, 4, 3, 2, 1, 0]) {
        await press('마지막 작업 지우기');
        await page.waitForFunction((count) => window.nuri.model.features.length === count, left);
        await idle();
      }
      await page.waitForFunction(() => window.nuri.shape.shapes.length === 0);
      await guide.getByText('먼저 스케치를 그릴 평면을 누르십시오.').waitFor();
    });
    await step('앞 평면에 그린 스케치를 돌려서 만든다', async () => {
      await guide.getByRole('button', { name: '앞 평면 (xz)' }).click();
      await drawing();
      await sketch.getByRole('button', { name: '사각형', exact: true }).click();
      await click([10, 0], [30, 20]);
      await finish();
      await guide.getByRole('button', { name: /회전/ }).click();
      assert.equal(await field('plane').isVisible(), false);
      await panel('feature').getByRole('button', { name: '작업 더하기' }).click();
      await volume(Math.PI * (900 - 100) * 20);
    });
    await step('휴대폰 크기에서도 평면을 골라 스케치를 연다', async () => {
      const phone = await browser.newPage(devices['iPhone 13']);
      phone.on('pageerror', (error) => problems.push(error.stack));
      fs.writeFileSync(path.join(project, 'small.toml'), '[model]\nname = "small"\n');
      await phone.goto(`${address}?file=small.toml`);
      await phone.locator('.guide-bar').getByRole('button', { name: '바닥 평면 (xy)' }).tap();
      await phone.waitForFunction(() => window.nuri.sketch.isOpen);
      assert.equal(await phone.evaluate(() => document.documentElement.scrollWidth <= innerWidth), true);
    });
    assert.deepEqual(problems, []);
  } catch (error) {
    if (problems.length) console.error(problems);
    if (pictures) await browser.contexts()[0]?.pages()[0]?.screenshot({ path: path.join(pictures, 'failed.png') });
    throw error;
  } finally {
    await browser.close();
    server.removeAllListeners('exit');
    server.kill('SIGKILL');
    fs.rmSync(project, { recursive: true, force: true });
  }
}

main().then(() => console.log('작업 이력 시험을 모두 통과했습니다.'), (error) => {
  console.error(error);
  process.exitCode = 1;
});
